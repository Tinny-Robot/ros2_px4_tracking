import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_ros2_px4_tracking = get_package_share_directory('ros2_px4_tracking')
    pkg_mavros = get_package_share_directory('mavros')

    # Config files
    config_file = os.path.join(pkg_ros2_px4_tracking, 'config', 'px4_config.yaml')
    pluginlists_file = os.path.join(pkg_ros2_px4_tracking, 'config', 'px4_pluginlists.yaml')
    apriltag_config = os.path.join(pkg_ros2_px4_tracking, 'config', 'tags_36h11.yaml')

    # Arguments
    fcu_url = LaunchConfiguration('fcu_url')
    gcs_url = LaunchConfiguration('gcs_url')
    tgt_system = LaunchConfiguration('tgt_system')
    tgt_component = LaunchConfiguration('tgt_component')
    log_output = LaunchConfiguration('log_output')

    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='udp://:14540@localhost:14557'),
        DeclareLaunchArgument('gcs_url', default_value=''),
        DeclareLaunchArgument('tgt_system', default_value='1'),
        DeclareLaunchArgument('tgt_component', default_value='1'),
        DeclareLaunchArgument('log_output', default_value='screen'),

        # MAVROS Node
        Node(
            package='mavros',
            executable='mavros_node',
            name='mavros',
            output='screen',
            parameters=[
                config_file,
                pluginlists_file,
                {'fcu_url': fcu_url},
                {'gcs_url': gcs_url},
                {'target_system_id': tgt_system},
                {'target_component_id': tgt_component},
                {'fcu_protocol': 'v2.0'}
            ]
        ),

        # ROS GZ Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
            ],
            remappings=[
                ('/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image', '/camera/image_raw'),
                ('/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/camera_info', '/camera/camera_info')
            ],
            output='screen'
        ),

        # AprilTag Node
        Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag',
            remappings=[
                ('image_rect', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
                ('detections', '/tag_detections')
            ],
            parameters=[apriltag_config],
            output='screen'
        ),

        # Tracker Launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros2_px4_tracking, 'launch', 'tracker.launch.py')
            )
        )
    ])
