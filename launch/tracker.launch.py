from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('ros2_px4_tracking')
    
    track_tag = LaunchConfiguration('track_tag')
    drone_frame = LaunchConfiguration('drone_frame')

    return LaunchDescription([
        DeclareLaunchArgument(
            'track_tag',
            default_value='true',
            description='Set to true to track'),
        DeclareLaunchArgument(
            'drone_frame',
            default_value='drone_link',
            description='Drone frame'),

        # TF
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_drone_to_camera',
            arguments=['0.1', '0', '-0.1', '-1.57', '0', '-3.1415', drone_frame, 'cgo3_camera_optical_frame']
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_world_to_map',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'map']
        ),
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     name='tf_world_to_odom',
        #     arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
        # ),

        # Position controller
        Node(
            package='ros2_px4_tracking',
            executable='mavros_offboard_controller.py',
            name='mavros_offboard_controller_node',
            output='screen',
            parameters=[{
                'horizontal_controller/kP': 1.3,
                'horizontal_controller/kI': 0.02,
                'vertical_controller/kP': 2.0,
                'vertical_controller/kI': 0.01,
                'horizontal_controller/vMAX': 2.0,
                'vertical_controller/vUpMAX': 1.0,
                'vertical_controller/vDownMAX': 0.5
            }]
        ),

        # Tag setpoint publisher
        Node(
            condition=IfCondition(track_tag),
            package='ros2_px4_tracking',
            executable='apriltag_setpoint_publisher.py',
            name='apriltag_setpoint_publisher_node',
            output='screen',
            parameters=[{
                'tag_id': 0,
                'drone_frame_id': drone_frame,
                'tag_frame_id': 'tag_0',
                'tags_topic': 'tag_detections',
                'setpoint_topic': 'setpoint/relative_pos',
                'alt_from_tag': 3.0
            }]
        ),

        # KF tracker
        Node(
            package='ros2_px4_tracking',
            executable='kf_tracker_node',
            name='kf_tracker_node',
            output='screen',
            remappings=[('measurement/pose', 'tag/pose')],
            parameters=[{
                'tracking_frame_id': drone_frame,
                'dt_pred': 0.05,
                'do_kf_update_step': True,
                'q_std': 1.0,
                'r_std': 0.1,
                'measurement_off_time': 2.0,
                'print_debug_msg': False
            }]
        ),

        # Rviz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rvizvisualisation',
            output='log',
            arguments=['-d', PathJoinSubstitution([pkg_share, 'rviz', 'rviz.rviz'])]
        )
    ])
