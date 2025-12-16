# launch/visualization.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('dual_camera_system')
    
    # RViz config 파일 경로
    rviz_config_file = os.path.join(pkg_dir, 'config', 'calibration_visualization.rviz')
    
    # 사용자가 RViz config를 제공할 수 있도록 argument 추가
    declare_rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=rviz_config_file,
        description='Path to RViz config file'
    )
    
    return LaunchDescription([
        declare_rviz_config_arg,
        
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
        
        # Camera frame visualization (if calibration exists)
        Node(
            package='dual_camera_system',  
            executable='camera_frame_publisher',
            name='camera_frame_publisher',
            output='screen'
        ),
        
        # RViz2 with debugging
        ExecuteProcess(
            cmd=['bash', '-c', f'echo "=== RViz2 Debug Info ===" && echo "DISPLAY=$DISPLAY" && echo "Config file: {rviz_config_file}" && echo "File exists: $(test -f {rviz_config_file} && echo YES || echo NO)" && echo "Starting RViz2..." && rviz2 -d {rviz_config_file}'],
            additional_env={'DISPLAY': ':1'},
            output='screen'
        ),
    ])