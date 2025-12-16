#!/usr/bin/env python3
"""
Camera Verification Launch File
카메라 연결 확인 및 실시간 화면 표시를 위한 런치 파일
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Launch description 생성"""

    # Launch arguments
    display_width_arg = DeclareLaunchArgument(
        'display_width',
        default_value='480',
        description='Display width for each camera view'
    )

    display_height_arg = DeclareLaunchArgument(
        'display_height',
        default_value='360',
        description='Display height for each camera view'
    )

    # 왼쪽 카메라 노드
    camera_left_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_left',
        parameters=[{
            'serial_no': '419622073822',  # Left camera serial
            'enable_color': True,
            'enable_depth': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x30',
            'rgb_camera.color_format': 'BGR8',
            'enable_sync': True,
        }],
        output='screen',
        emulate_tty=True,
    )

    # 오른쪽 카메라 노드
    camera_right_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_right',
        parameters=[{
            'serial_no': '033422072712',  # Right camera serial
            'enable_color': True,
            'enable_depth': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '848x480x30',
            'rgb_camera.color_format': 'BGR8',
            'enable_sync': True,
        }],
        output='screen',
        emulate_tty=True,
    )

    # 상단 카메라 노드 (USB 2.1 - lower resolution)
    camera_top_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_top',
        parameters=[{
            'serial_no': '338622070751',  # Top camera serial
            'enable_color': True,
            'enable_depth': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '640x480x30',
            'rgb_camera.color_format': 'BGR8',
            'enable_sync': True,
        }],
        output='screen',
        emulate_tty=True,
    )

    # 그리퍼 카메라 노드 (USB 2.1 - lower resolution)
    camera_gripper_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='camera_gripper',
        parameters=[{
            'serial_no': '335622072328',  # Gripper camera serial
            'enable_color': True,
            'enable_depth': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'rgb_camera.color_profile': '640x480x30',
            'rgb_camera.color_format': 'BGR8',
            'enable_sync': True,
        }],
        output='screen',
        emulate_tty=True,
    )

    # 카메라 확인 노드
    camera_verification_node = Node(
        package='dual_camera_system',
        executable='camera_verification',
        name='camera_verification',
        parameters=[{
            'display_width': LaunchConfiguration('display_width'),
            'display_height': LaunchConfiguration('display_height'),
        }],
        output='screen',
        emulate_tty=True,
    )

    # 시작 메시지
    start_message = LogInfo(
        msg=[
            '\n',
            '='*70, '\n',
            '  Camera Verification Launch\n',
            '='*70, '\n',
            '  Starting quad Intel RealSense D435 camera verification...\n',
            '  - Left Camera:    Serial 419622073822\n',
            '  - Right Camera:   Serial 033422072712\n',
            '  - Top Camera:     Serial 338622070751\n',
            '  - Gripper Camera: Serial 335622072328\n',
            '\n',
            '  A window will open showing all four camera streams.\n',
            '  Press Q in the window to quit.\n',
            '='*70, '\n',
        ]
    )

    return LaunchDescription([
        display_width_arg,
        display_height_arg,
        start_message,
        camera_left_node,
        camera_right_node,
        camera_top_node,
        camera_gripper_node,
        camera_verification_node,
    ])
