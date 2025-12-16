#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    # Declare arguments
    enable_depth = DeclareLaunchArgument(
        'enable_depth',
        default_value='true',
        description='Enable depth stream'
    )
    
    enable_pointcloud = DeclareLaunchArgument(
        'enable_pointcloud',
        default_value='false',
        description='Enable pointcloud'
    )
    
    # Camera nodes with device serial numbers
    camera_left_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_left',
        parameters=[{
            'serial_no': '419622073822',  # Left camera serial
            'enable_color': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x15',
            'rgb_camera.color_format': 'BGR8',
        }],
        output='screen'
    )
    
    camera_right_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_right',
        parameters=[{
            'serial_no': '033422072712',  # Right camera serial
            'enable_color': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x15',
            'rgb_camera.color_format': 'BGR8',
        }],
        output='screen'
    )

    camera_top_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_top',
        parameters=[{
            'serial_no': '338622070751',  # Top camera serial
            'enable_color': True,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x15',
            'rgb_camera.color_format': 'BGR8',
        }],
        output='screen'
    )

    return LaunchDescription([
        enable_depth,
        enable_pointcloud,
        camera_left_node,
        camera_right_node,
        camera_top_node,
    ])