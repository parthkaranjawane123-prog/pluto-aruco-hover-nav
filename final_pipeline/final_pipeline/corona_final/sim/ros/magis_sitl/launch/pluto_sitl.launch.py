import os
import math
import random
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

IMU_PLUGIN = ('<plugin filename="ignition-gazebo-imu-system" '
              'name="gz::sim::systems::Imu"></plugin>')

IMU_SENSOR = """
      <!-- added by magis_sitl launch: ICM-20948 stand-in (sensor frame = body frame) -->
      <sensor name="pluto_imu" type="imu">
        <always_on>1</always_on>
        <update_rate>1000</update_rate>
        <topic>/pluto/imu</topic>
      </sensor>
"""


def _make_world(world_src):
    text = open(world_src).read()
    world_name = re.search(r'<world\s+name="([^"]+)"', text).group(1)
    inc = re.search(r'<include>\s*<uri>model://pluto</uri>.*?</include>', text, re.S)
    if not inc:
        raise RuntimeError(f'no model://pluto include found in {world_src}')
    name_m = re.search(r'<name>([^<]+)</name>', inc.group(0))
    pose_m = re.search(r'<pose>([^<]+)</pose>', inc.group(0))
    name = name_m.group(1).strip() if name_m else 'pluto'
    pose = [float(v) for v in pose_m.group(1).split()] if pose_m else [0.0] * 6
    text = text.replace(inc.group(0), '<!-- pluto spawned by magis_sitl launch -->')
    if 'systems::Imu' not in text:
        text = re.sub(r'(<world\s+name="[^"]+"\s*>)', r'\1\n    ' + IMU_PLUGIN, text, count=1)
    return text, world_name, name, pose


def _make_model(model_src):
    text = open(model_src).read()
    hz = os.environ.get('PLUTO_ODOM_HZ', '').strip()
    if hz:
        text = re.sub(r'<odom_publish_frequency>[^<]*</odom_publish_frequency>',
                      f'<odom_publish_frequency>{float(hz):g}</odom_publish_frequency>', text)
    m = re.search(r'<link\s+name="base_link"\s*>', text)
    if not m:
        raise RuntimeError(f'no base_link in {model_src}')
    end = text.index('</link>', m.end())
    return text[:end] + IMU_SENSOR + '    ' + text[end:]


SWARM_FILE = os.path.join(os.path.expanduser('~'), '.ros', 'pluto_swarm.yaml')

FW_NAMES = ['/pluto/command/motor_speed', '/pluto/odometry', '/pluto/imu',
            '/magis_sitl/motor_pwm', '/magis_sitl/battery_v', '/drone_attitude', '/drone_command', '/arm', '/disarm']


def _model_for_drone(model_text, entity_name, index):
    if index == 0:
        return model_text
    text = model_text.replace('<robotNamespace>pluto</robotNamespace>',
                              f'<robotNamespace>{entity_name}</robotNamespace>')
    return text.replace('<topic>/pluto/imu</topic>', f'<topic>/{entity_name}/imu</topic>')


def _bridge_yaml(drones):
    entries = [
        ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', 'GZ_TO_ROS'),
        ('/image_raw', '/camera', 'sensor_msgs/msg/Image', 'ignition.msgs.Image', 'GZ_TO_ROS'),
        ('/camera_info', '/camera_info', 'sensor_msgs/msg/CameraInfo', 'ignition.msgs.CameraInfo', 'GZ_TO_ROS'),
    ]
    for d in drones:
        ent, pre, gz = d['name'], d['ros_prefix'], d['gz_ns']
        entries += [
            (f'{pre}/pluto/imu', f'/{gz}/imu', 'sensor_msgs/msg/Imu', 'ignition.msgs.IMU', 'GZ_TO_ROS'),
            (f'{pre}/pluto/command/motor_speed', f'/{gz}/command/motor_speed',
             'actuator_msgs/msg/Actuators', 'ignition.msgs.Actuators', 'ROS_TO_GZ'),
            (f'{pre}/pluto/odometry', f'/model/{ent}/odometry', 'nav_msgs/msg/Odometry',
             'ignition.msgs.Odometry', 'GZ_TO_ROS'),
        ]
    return [dict(ros_topic_name=r, gz_topic_name=g, ros_type_name=rt, gz_type_name=gt, direction=dr)
            for r, g, rt, gt, dr in entries]


def _ask_drone_count():
    env = os.environ.get('PLUTO_DRONES', '').strip()
    if env:
        if env.isdigit() and 1 <= int(env) <= 10:
            return int(env)
        raise RuntimeError(f'PLUTO_DRONES={env!r}: must be a whole number 1-10')
    while True:
        try:
            raw = input("\\nHow many Pluto drones do you want to spawn? (1-10): ").strip()
        except EOFError:
            raise RuntimeError("Drone count must be entered from an interactive terminal.")

        if raw.isdigit() and 1 <= int(raw) <= 10:
            return int(raw)

        print("Enter a whole number between 1 and 10.")


def _formation_positions(count, centre_spacing):
    if count == 1:
        return [(0.0, 0.0)]

    if count == 2:
        half = centre_spacing / 2.0
        return [(-half, 0.0), (half, 0.0)]

    radius = centre_spacing / (2.0 * math.sin(math.pi / count))
    start_angle = math.pi / 4.0 if count == 4 else math.pi / 2.0

    return [
        (
            radius * math.cos(start_angle + 2.0 * math.pi * i / count),
            radius * math.sin(start_angle + 2.0 * math.pi * i / count),
        )
        for i in range(count)
    ]


def generate_launch_description():
    pkg_desc = get_package_share_directory('pluto_description')
    pkg_sitl = get_package_share_directory('magis_sitl')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    models_dir = os.path.join(pkg_desc, 'models')
    w = os.environ.get('PLUTO_WORLD', '').strip()
    world_text, world_name, model_name, pose = _make_world(
        os.path.join(pkg_desc, 'worlds', f'pluto_world_{w}.sdf' if w else 'pluto_world.sdf'))
    model_text = _make_model(os.path.join(models_dir, 'pluto', 'model.sdf'))

    drone_count = _ask_drone_count()

    body_width = 0.16
    edge_clearance = 0.30
    centre_spacing = body_width + edge_clearance

    positions = _formation_positions(drone_count, centre_spacing)
    spawn = os.environ.get('PLUTO_SPAWN_CAM', '').strip()
    if spawn:
        cam = [tuple(float(v) for v in s.split(',')) for s in spawn.split(';') if s.strip()]
        if len(cam) != drone_count:
            raise RuntimeError(f'PLUTO_SPAWN_CAM has {len(cam)} spots for {drone_count} drones')
        positions = [(-cy, -cx) for cx, cy in cam]

    tag_ids = random.SystemRandom().sample(range(10), drone_count)

    base_mesh_uri = 'model://pluto/meshes/apriltag_16h5_0.obj'
    if base_mesh_uri not in model_text:
        raise RuntimeError(
            f'AprilTag OBJ reference missing from model SDF: {base_mesh_uri}'
        )

    print(f'Spawning {drone_count} drone(s).', flush=True)
    print(f'Centre-to-centre spacing: {centre_spacing:.2f} m', flush=True)
    print(f'Unique AprilTag IDs: {tag_ids}', flush=True)

    tmp = tempfile.mkdtemp(prefix='magis_sitl_')
    world_file = os.path.join(tmp, 'world.sdf')
    open(world_file, 'w').write(world_text)

    spawn_nodes = []
    drones = []

    for index, ((x, y), tag_id) in enumerate(zip(positions, tag_ids)):
        entity_name = f'{model_name}_{index + 1}'
        drones.append({
            'index': index + 1,
            'name': entity_name,
            'namespace': '' if index == 0 else entity_name,
            'ros_prefix': '' if index == 0 else f'/{entity_name}',
            'gz_ns': model_name if index == 0 else entity_name,
            'tag_id': int(tag_id),
        })

        selected_mesh_uri = (
            f'model://pluto/meshes/apriltag_16h5_{tag_id}.obj'
        )
        drone_model_text = _model_for_drone(
            model_text.replace(base_mesh_uri, selected_mesh_uri), entity_name, index)

        model_file = os.path.join(tmp, f'{entity_name}.sdf')
        open(model_file, 'w').write(drone_model_text)

        spawn_nodes.append(Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{entity_name}',
            output='screen',
            arguments=[
                '-world', world_name,
                '-file', model_file,
                '-name', entity_name,
                '-x', f'{x:.6f}',
                '-y', f'{y:.6f}',
                '-z', '0.0',
                '-R', str(pose[3]),
                '-P', str(pose[4]),
                '-Y', str(pose[5]),
            ],
        ))

        print(
            f'{entity_name}: tag={tag_id}, '
            f'position=({x:.3f}, {y:.3f}, {pose[2]:.3f})',
            flush=True,
        )

    spawn_actions = [
        TimerAction(period=5.0 + index * 1.0, actions=[node])
        for index, node in enumerate(spawn_nodes)
    ]

    res_path = os.pathsep.join(p for p in [models_dir, os.environ.get('GZ_SIM_RESOURCE_PATH', '')] if p)
    ign_path = os.pathsep.join(p for p in [models_dir, os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')] if p)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [f'{world_file} -r ', LaunchConfiguration('gz_extra_args')]}.items(),
    )

    bridge_file = os.path.join(tmp, 'bridge.yaml')
    with open(bridge_file, 'w') as f:
        yaml.safe_dump(_bridge_yaml(drones), f, sort_keys=False)
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_file}],
    )

    def _firmware_nodes(context):
        base_port = int(LaunchConfiguration('msp_tcp_port').perform(context))
        fw = LaunchConfiguration('firmware').perform(context).strip()
        exe = 'magis_sitl_node' + (f'_{fw}' if fw else '')
        nodes = []
        for d in drones:
            d['msp_port'] = base_port + d['index'] - 1 if base_port > 0 else 0
            pre = d['ros_prefix']
            nodes.append(Node(
                package='magis_sitl', executable=exe, output='screen',
                name='magis_sitl_node' if d['index'] == 1 else f'magis_sitl_node_{d["index"]}',
                parameters=[{
                    'use_sim_time': True,
                    'motor_omega_max': LaunchConfiguration('motor_omega_max'),
                    'motor_pwm_exponent': LaunchConfiguration('motor_pwm_exponent'),
                    'msp_tcp_port': d['msp_port'],
                }],
                remappings=[(n, pre + n) for n in FW_NAMES] if pre else [],
            ))
            print(f'{d["name"]}: firmware MSP port {d["msp_port"]}, '
                  f'ROS namespace "{d["namespace"] or "/"}", AprilTag {d["tag_id"]}', flush=True)

        os.makedirs(os.path.dirname(SWARM_FILE), exist_ok=True)
        with open(SWARM_FILE, 'w') as f:
            yaml.safe_dump({
                'family': '16h5',
                'drones': [{k: d[k] for k in ('index', 'name', 'namespace', 'tag_id', 'msp_port')}
                           for d in drones],
            }, f, sort_keys=False)
        print(f'Drone list written to {SWARM_FILE}', flush=True)
        return nodes

    def _remove_swarm_file(*_):
        try:
            os.remove(SWARM_FILE)
        except OSError:
            pass

    firmware = OpaqueFunction(function=_firmware_nodes)
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=_remove_swarm_file))

    return LaunchDescription([
        DeclareLaunchArgument('firmware', default_value='',
                              description="'' = firmware/MagisV2 (GCS Gazebo swarm), '391' = stock MagisV2 3.9.1 (sim/sim2real)"),
        DeclareLaunchArgument('msp_tcp_port', default_value='0',
                              description='>0: serve firmware USART1/MSP on this TCP port for '
                                          'pluto_linking_node (Phase 2); 0: use /drone_command directly'),
        DeclareLaunchArgument('gz_extra_args', default_value='',
                              description="extra gz sim args, e.g. '-s' for headless"),
        DeclareLaunchArgument('motor_omega_max', default_value='2790.0',
                              description='Motor speed [rad/s] at 100% PWM duty and motor_v_ref (4.0 V), thrust scale 1 '
                                          'with motor_thrust_scale 1 (hardware fit 2026-11-20, see magis_sitl_node.cpp)'),
        DeclareLaunchArgument('motor_pwm_exponent', default_value='0.5',
                              description='omega ~ V * duty^exponent; 0.5 = real hover duty ~ V^-2 (p1 17 Nov), hover mean duty 0.63 at 4.0 V'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', res_path),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', ign_path),
        gz_sim, *spawn_actions, bridge, firmware, cleanup,
    ])
