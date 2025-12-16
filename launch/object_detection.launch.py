#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('dual_camera_system')

    # Configuration file
    config_file = os.path.join(pkg_dir, 'config', 'object_detection_config.yaml')

    # Launch arguments
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )

    use_cameras_arg = DeclareLaunchArgument(
        'use_cameras',
        default_value='true',
        description='Launch camera nodes'
    )

    box_threshold_arg = DeclareLaunchArgument(
        'box_threshold',
        default_value='0.35',
        description='GroundingDINO box confidence threshold'
    )

    text_threshold_arg = DeclareLaunchArgument(
        'text_threshold',
        default_value='0.25',
        description='GroundingDINO text matching threshold'
    )

    # Direct camera nodes (same configuration as mapping.launch.py)
    left_camera_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_left',
        parameters=[{
            'serial_no': '419622073822',
            'enable_color': True,
            'enable_depth': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x15',
            'depth_module.depth_profile': '848x480x15',
            'align_depth.enable': False,
            'pointcloud__neon_.enable': True,
            'pointcloud__neon_.allow_no_texture_points': True,
            'pointcloud__neon_.stream_filter': 0,       # color
            'pointcloud__neon_.stream_index_filter': 0
        }],
        condition=IfCondition(LaunchConfiguration('use_cameras'))
    )

    right_camera_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_right',
        parameters=[{
            'serial_no': '033422072712',
            'enable_color': True,
            'enable_depth': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x15',
            'depth_module.depth_profile': '848x480x15',
            'align_depth.enable': True,
            'pointcloud__neon_.enable': True,
            'pointcloud__neon_.allow_no_texture_points': True,
            'pointcloud__neon_.stream_filter': 0,       # color
            'pointcloud__neon_.stream_index_filter': 0,
        }],
        condition=IfCondition(LaunchConfiguration('use_cameras'))
    )

    # Object Detection 3D Node
    object_detection_node = Node(
        package='dual_camera_system',
        executable='object_detection_3d',
        name='object_detection_3d',
        output='screen',
        parameters=[
            config_file,
            {
                'box_threshold': LaunchConfiguration('box_threshold'),
                'text_threshold': LaunchConfiguration('text_threshold'),
            }
        ],
        remappings=[
            # Remap topics if needed
        ]
    )

    # Point Cloud Merger Node (for 3D map)
    pointcloud_merger_node = Node(
        package='dual_camera_system',
        executable='pointcloud_merger',
        name='pointcloud_merger',
        output='screen',
        parameters=[{
            # Add any specific parameters if needed
        }]
    )

    # Static Transform Publisher for base_link
    base_link_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link']
    )

    # Camera Frame Publisher (for TF visualization)
    camera_frame_publisher = Node(
        package='dual_camera_system',
        executable='camera_frame_publisher',
        name='camera_frame_publisher',
        output='screen'
    )

    # RViz visualization
    rviz_config_file = os.path.join(pkg_dir, 'config', 'object_detection_visualization.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )

    # Example query publisher node (for testing)
    example_query_node = Node(
        package='dual_camera_system',
        executable='example_query_publisher',
        name='example_query_publisher',
        output='screen',
        parameters=[{
            'query_interval': 10.0,  # Publish example query every 10 seconds
            'example_objects': ['cup', 'bottle', 'laptop']
        }]
    )

    return LaunchDescription([
        # Arguments
        use_rviz_arg,
        use_cameras_arg,
        box_threshold_arg,
        text_threshold_arg,

        # Nodes
        left_camera_node,
        right_camera_node,
        object_detection_node,
        pointcloud_merger_node,
        base_link_tf,
        camera_frame_publisher,
        rviz_node,
        # example_query_node,  # Uncomment for testing
    ])

if __name__ == '__main__':
    generate_launch_description()