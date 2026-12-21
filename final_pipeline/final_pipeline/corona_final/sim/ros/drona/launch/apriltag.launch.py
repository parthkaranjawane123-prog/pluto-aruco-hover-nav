import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('drona'), 'config', 'tags_16h5.yaml')
    image = LaunchConfiguration('image')

    apriltag = Node(
        package='apriltag_ros', executable='apriltag_node', name='apriltag', output='screen',
        parameters=[LaunchConfiguration('params_file')],
        remappings=[('image_rect', image),
                    ('camera_info', LaunchConfiguration('camera_info')),
                    ('detections', '/apriltag/detections')],
    )

    draw = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('apriltag_draw'), 'launch', 'draw.launch.py')),
        launch_arguments={'camera': '/', 'image': image, 'tags': '/apriltag/detections'}.items(),
        condition=IfCondition(LaunchConfiguration('draw')),
    )

    bridge = Node(package='drona', executable='apriltag_pose_bridge.py', output='screen',
                  parameters=[{'tag_id': LaunchConfiguration('tag_id')}])

    draw_on = ["'", LaunchConfiguration('draw'), "' == 'true'"]
    overlay = Node(package='drona', executable='apriltag_pose_overlay.py', output='screen',
                   parameters=[{
                       'image': PythonExpression(["'/image_tags' if "] + draw_on + [" else '", image, "'"]),
                       'draw_tags': PythonExpression(['not ('] + draw_on + [')']),
                   }],
                   condition=IfCondition(LaunchConfiguration('view')))

    view = Node(package='rqt_image_view', executable='rqt_image_view', output='screen',
                arguments=['/apriltag/image_pose'], condition=IfCondition(LaunchConfiguration('view')))

    cm = Node(package='drona', executable='apriltag_pose_cm.py', output='screen',
              condition=IfCondition(LaunchConfiguration('cm')))

    return LaunchDescription([
        DeclareLaunchArgument('image', default_value='/image_raw', description='camera image topic'),
        DeclareLaunchArgument('camera_info', default_value='/camera_info', description='camera_info topic'),
        DeclareLaunchArgument('params_file', default_value=cfg, description='apriltag_ros parameters'),
        DeclareLaunchArgument('draw', default_value='true',
                              description='start the official apriltag_draw (/image_tags)'),
        DeclareLaunchArgument('view', default_value='true',
                              description='open rqt_image_view on /apriltag/image_pose'),
        DeclareLaunchArgument('cm', default_value='false',
                              description='start apriltag_pose_cm.py (cm table + rqt_plot)'),
        DeclareLaunchArgument('tag_id', default_value='-1',
                              description='no sim drone list (real drone): only use this tag (-1 = any)'),
        apriltag, draw, bridge, overlay, view, cm,
    ])
