# launch/visualization_headless.launch.py - RViz2 없이 데이터만 발행
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Static Transform Publisher for base_link origin
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link']
        ),
        
        # Marker visualization node
        Node(
            package='dual_camera_system',
            executable='marker_visualizer',
            name='marker_visualizer',
            output='screen'
        ),
        
        # Camera frame visualization
        Node(
            package='dual_camera_system',  
            executable='camera_frame_publisher',
            name='camera_frame_publisher',
            output='screen'
        ),
    ])