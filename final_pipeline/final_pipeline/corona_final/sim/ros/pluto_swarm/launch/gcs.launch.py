import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn_rings(n):
    outer = min(n, 7) if n >= 10 else 6
    rings = [(outer, 0.52, 0.0), (n - outer, 0.22, math.pi / max(1, n - outer))]
    return ';'.join(f'{r * math.cos(a0 + 2 * math.pi * k / m):.3f},{r * math.sin(a0 + 2 * math.pi * k / m):.3f}'
                    for m, r, a0 in rings for k in range(m))


def _sim2real(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    n = int(arg('drones') or 4)
    gui = arg('gui').lower() != 'false'
    ws = os.environ.get('PLUTO_WS') or os.path.abspath(os.path.join(get_package_share_directory('pluto_swarm'),
                                                                    '..', '..', '..', '..'))
    s2r = os.path.join(ws, 'sim', 'sim2real')
    logd = os.path.join(os.environ.get('PLUTO_LOGS') or os.path.join(os.environ.get('PLUTO_WS') or os.environ.get('PLUTO_ROOT') or os.getcwd(), 'logs', 'runtime'), 'gazebo', 'sim2real')
    os.makedirs(logd, exist_ok=True)
    py = '/usr/bin/python3' if os.path.exists('/usr/bin/python3') else 'python3'
    camera_model = arg('camera_model')
    if camera_model not in ('synthetic', 'render'):
        raise ValueError('camera_model must be synthetic or render')
    wait = 15.0 + 2.5 * n
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('magis_sitl'), 'launch', 'pluto_sitl.launch.py')),
        launch_arguments={'firmware': '391', 'msp_tcp_port': str(SIM_MSP_PORT),
                          'gz_extra_args': '' if gui else '-s'}.items())
    tags = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('drona'), 'launch', 'apriltag.launch.py')),
        launch_arguments={'image': '/image_raw', 'camera_info': '/camera_info', 'draw': 'false',
                          'view': 'false'}.items())
    bridge = ExecuteProcess(cmd=[py, os.path.join(ws, 'sim', 'ros', 'pluto_control', 'swarm_bridge.py')],
                            output='log')
    links = [ExecuteProcess(cmd=[py, '-u', os.path.join(s2r, 'elq_sitl_link.py'), '--name', f'drone{i}',
                                 '--sim', f'pluto_{i}', '--port', str(SIM_MSP_PORT + i - 1), '--cam-model', camera_model,
                                 '--cam-scale', '1', '--cam-scale-xy', '1', '--cam-h-bias', '0,0',
                                 '--params', os.path.join(ws, 'config', 'params', 'params_d3_final.yaml'),
                                 '--log-dir', logd], output='log')
             for i in range(1, n + 1)]
    gcs = Node(package='pluto_swarm', executable='gcs_link_elq.py', name='gcs_link_elq', output='screen',
               parameters=[{'drones': n, 'camera_model': camera_model}])
    spawn = [SetEnvironmentVariable('PLUTO_SPAWN_CAM', _spawn_rings(n))] if n >= 8 and not os.environ.get('PLUTO_SPAWN_CAM') else []
    return spawn + [SetEnvironmentVariable('PLUTO_DRONES', str(n)), SetEnvironmentVariable('PLUTO_WORLD', ''),
            SetEnvironmentVariable('PYTHONNOUSERSITE', '1'),
            SetEnvironmentVariable('ELQ_SIM_TIME', os.environ.get('ELQ_SIM_TIME', '1')), sim,
            TimerAction(period=wait, actions=[tags, bridge] if camera_model == 'render' else []),
            TimerAction(period=wait + 8.0, actions=links + [gcs])]


SIM_MSP_PORT = 12323


def generate_launch_description():
    args = [
        DeclareLaunchArgument('drones', default_value='', description='number of Gazebo drones (default sim.drones)'),
        DeclareLaunchArgument('max_speed', default_value='1.1', description='accepted for the GCS, not used'),
        DeclareLaunchArgument('camera_model', default_value='synthetic',
                              description='synthetic: tested low-noise camera; render: image + AprilTag'),
        DeclareLaunchArgument('rviz', default_value='false', description='also open RViz'),
        DeclareLaunchArgument('gui', default_value='', description='Gazebo 3D window (false = headless)'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_sim2real)])
