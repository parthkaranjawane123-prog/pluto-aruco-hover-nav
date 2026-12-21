import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_MSP_PORT = 12323


def _share(pkg, *path):
    return os.path.join(get_package_share_directory(pkg), *path)


def _include(pkg, launch_file, args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(_share(pkg, 'launch', launch_file)),
                                    launch_arguments={k: str(v) for k, v in args.items()}.items())


def _setup(context, mission_file):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    cfg_dir = _share('pluto_swarm', 'config')
    params_file = os.path.join(cfg_dir, 'swarm.yaml')
    with open(params_file) as f:
        cfg = yaml.safe_load(f)
    sim = arg('sim').lower() == 'true'
    mode = cfg['sim'] if sim else cfg['hardware']
    view = arg('camera_view').lower() == 'true'
    apriltag = _include('drona', 'apriltag.launch.py', {
        'image': mode['image_topic'], 'camera_info': mode['camera_info_topic'],
        'draw': view, 'view': view})

    corona = mission_file == 'lqr_circle'
    gui = arg('gui').lower() != 'false'
    swarm = [] if corona else [
        Node(package='pluto_swarm', executable='swarm_controller.py', name='swarm_controller', output='screen',
             parameters=[{'params_file': params_file, 'mission_file': os.path.join(cfg_dir, mission_file),
                          'camera_info_topic': mode['camera_info_topic'],
                          'auto_start': bool(mode.get('auto_start', False))}])]
    if arg('rviz').lower() == 'true':
        swarm += [
            Node(package='pluto_swarm', executable='swarm_viz.py', name='swarm_viz', output='screen',
                 parameters=[{'swarm_file': cfg['swarm_file']}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='swarm_frame', output='log',
                 arguments=['--frame-id', 'world', '--child-frame-id', 'swarm']),
            Node(package='rviz2', executable='rviz2', name='swarm_rviz', output='log',
                 arguments=['-d', os.path.join(cfg_dir, 'swarm.rviz')]),
        ]

    if sim:
        n = int(arg('drones') or cfg['sim']['drones'])
        wait = 15.0 + 2.5 * n
        return [
            SetEnvironmentVariable('PLUTO_DRONES', str(n)),
            _include('magis_sitl', 'pluto_sitl.launch.py',
                     {'msp_tcp_port': SIM_MSP_PORT, 'gz_extra_args': '' if gui else '-s'}),
            TimerAction(period=wait, actions=[apriltag]),
            TimerAction(period=wait + 10.0, actions=[
                Node(package='pluto_control', executable='lqr_swarm.py', output='screen',
                     arguments=['--trajectory'] if corona else [], sigterm_timeout='30')]),
            TimerAction(period=wait + 20.0, actions=swarm),
        ]

    if corona:
        raise RuntimeError('circle.launch.py / gcs.launch.py are simulation-only. Real drones: the GCS Live tab ( start_gui.sh ) '
                           'or line.launch.py / circle_swarm.launch.py sim:=false (PID swarm). '
                           'See RUN.md.')
    drones = cfg['hardware']['drones']
    swarm_file = os.path.expanduser(cfg['swarm_file'])
    os.makedirs(os.path.dirname(swarm_file), exist_ok=True)
    entries = [{'index': i + 1, 'name': str(d['name']), 'namespace': '' if i == 0 else str(d['name']),
                'tag_id': int(d['tag_id']), 'ip': str(d['ip']), 'msp_port': int(d['port'])}
               for i, d in enumerate(drones)]
    with open(swarm_file, 'w') as f:
        yaml.safe_dump({'family': '16h5', 'drones': entries}, f, sort_keys=False)
    controllers = [
        Node(package='pluto_control', executable='control_sim.py', name='pluto_node', output='screen',
             namespace=e['namespace'] or None,
             parameters=[{'ip': e['ip'], 'port': e['msp_port']}],
             additional_env={'PLUTO_SWARM_CHILD': '1'})
        for e in entries]
    return [apriltag, *controllers, TimerAction(period=5.0, actions=swarm)]


def generate(mission_file):
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true', description='true: Gazebo simulation, false: real drones'),
        DeclareLaunchArgument('drones', default_value='', description='sim only: number of drones (default sim.drones)'),
        DeclareLaunchArgument('rviz', default_value='true', description='open RViz (commanded vs flown, height chart)'),
        DeclareLaunchArgument('camera_view', default_value='false', description='open the camera image with tag poses'),
        DeclareLaunchArgument('gui', default_value='', description='Gazebo 3D window (false = headless)'),
        OpaqueFunction(function=_setup, args=[mission_file]),
    ])
