#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('dual_camera_system')
    
    # Declare launch arguments
    calibration_mode = DeclareLaunchArgument(
        'mode',
        default_value='stereo',
        description='Calibration mode: stereo (left-right extrinsics) or base (base-to-cameras)',
        choices=['stereo', 'base', 'generate_board']
    )
    
    # Board parameters
    squares_x = DeclareLaunchArgument(
        'squares_x',
        default_value='4',
        description='Number of squares in X direction'
    )
    
    squares_y = DeclareLaunchArgument(
        'squares_y',
        default_value='6',
        description='Number of squares in Y direction'
    )
    
    square_length = DeclareLaunchArgument(
        'square_length',
        default_value='0.046',
        description='Square size in meters (46mm default)'
    )
    
    marker_length = DeclareLaunchArgument(
        'marker_length',
        default_value='0.035',
        description='ArUco marker size in meters (35mm default)'
    )
    
    # Base calibration specific parameters
    board_x = DeclareLaunchArgument(
        'board_x',
        default_value=' 0.5637134',
        description='Board X position in base frame (meters)'
    )
    
    board_y = DeclareLaunchArgument(
        'board_y',
        default_value='-0.1516032',
        description='Board Y position in base frame (meters)'
    )
    
    board_z = DeclareLaunchArgument(
        'board_z',
        default_value='0.1560714',
        description='Board Z position in base frame (meters)'
    )
    
    board_roll = DeclareLaunchArgument(
        'board_roll',
        default_value='0.0',
        description='Board roll angle in degrees'
    )
    
    board_pitch = DeclareLaunchArgument(
        'board_pitch',
        default_value='0.0',
        description='Board pitch angle in degrees'
    )
    
    board_yaw = DeclareLaunchArgument(
        'board_yaw',
        default_value='0.0',
        description='Board yaw angle in degrees'
    )
    
    calibration_dir = DeclareLaunchArgument(
        'calibration_dir',
        default_value='/home/orin/ros2_ws/calibration_data',
        description='Directory to save calibration data'
    )
    
    # Camera launch files
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('dual_camera_system'),
                'launch',
                'cameras.launch.py'
            ])
        ])
    )
    
    # Stereo calibration node
    stereo_calibration_node = Node(
        package='dual_camera_system',
        executable='charuco_stereo_calibration.py',
        name='charuco_stereo_calibration',
        output='screen',
        parameters=[{
            'squares_x': LaunchConfiguration('squares_x'),
            'squares_y': LaunchConfiguration('squares_y'),
            'square_length': LaunchConfiguration('square_length'),
            'marker_length': LaunchConfiguration('marker_length'),
            'calibration_dir': LaunchConfiguration('calibration_dir'),
            'min_pairs': 50,
            'max_pairs': 200
        }]
    )
    
    # Base calibration node
    base_calibration_node = Node(
        package='dual_camera_system',
        executable='charuco_base_calibration.py',
        name='charuco_base_calibration',
        output='screen',
        parameters=[{
            'squares_x': LaunchConfiguration('squares_x'),
            'squares_y': LaunchConfiguration('squares_y'),
            'square_length': LaunchConfiguration('square_length'),
            'marker_length': LaunchConfiguration('marker_length'),
            'calibration_dir': LaunchConfiguration('calibration_dir'),
            'board_x': LaunchConfiguration('board_x'),
            'board_y': LaunchConfiguration('board_y'),
            'board_z': LaunchConfiguration('board_z'),
            'board_roll': LaunchConfiguration('board_roll'),
            'board_pitch': LaunchConfiguration('board_pitch'),
            'board_yaw': LaunchConfiguration('board_yaw'),
            'num_frames_average': 5
        }]
    )
    
    
    # RViz config file
    rviz_config_file = os.path.join(pkg_dir, 'config', 'charuco_calibration.rviz')
    
    # RViz visualization node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )
    
    # Camera frame publisher for TF visualization
    camera_frame_publisher = Node(
        package='dual_camera_system',
        executable='camera_frame_publisher',
        name='camera_frame_publisher',
        output='screen'
    )
    
    # Static transform for base_link
    base_link_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link']
    )
    
    # Build launch description based on mode
    ld = LaunchDescription()
    
    # Add arguments
    ld.add_action(calibration_mode)
    ld.add_action(squares_x)
    ld.add_action(squares_y)
    ld.add_action(square_length)
    ld.add_action(marker_length)
    ld.add_action(board_x)
    ld.add_action(board_y)
    ld.add_action(board_z)
    ld.add_action(board_roll)
    ld.add_action(board_pitch)
    ld.add_action(board_yaw)
    ld.add_action(calibration_dir)
    
    # Always launch cameras
    ld.add_action(camera_launch)
    
    # Note: In a real implementation, you would use conditional actions
    # based on the mode parameter. For simplicity, we'll document the usage:
    # 
    # For stereo calibration:
    #   ros2 launch dual_camera_system charuco_calibration.launch.py mode:=stereo
    #
    # For base calibration:
    #   ros2 launch dual_camera_system charuco_calibration.launch.py mode:=base \
    #     board_x:=0.5 board_y:=0.0 board_z:=0.0
    #
    # To generate board:
    #   ros2 launch dual_camera_system charuco_calibration.launch.py mode:=generate_board
    
    # Add visualization nodes
    ld.add_action(base_link_tf)
    ld.add_action(camera_frame_publisher)
    ld.add_action(rviz_node)

    # Add calibration node based on mode (conditionally)
    def add_calibration_nodes(context):
        mode = context.launch_configurations.get('mode', 'stereo')

        nodes_to_launch = []
        if mode == 'stereo':
            nodes_to_launch.append(stereo_calibration_node)
        elif mode == 'base':
            nodes_to_launch.append(base_calibration_node)
        else:
            # If mode is unknown, launch both (backward compatibility)
            nodes_to_launch.append(stereo_calibration_node)
            nodes_to_launch.append(base_calibration_node)

        return nodes_to_launch

    ld.add_action(OpaqueFunction(function=add_calibration_nodes))

    return ld