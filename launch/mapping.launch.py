# # launch/mapping.launch.py
# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import ExecuteProcess
# import os
# from ament_index_python.packages import get_package_share_directory

# def generate_launch_description():
#     pkg_dir = get_package_share_directory('dual_camera_system')
    
#     # RViz config 파일 경로 (3D 맵핑용 설정)
#     rviz_config_file = os.path.join(pkg_dir, 'config', 'mapping_visualization.rviz')
    
#     return LaunchDescription([
#         # 왼쪽 카메라
#         Node(
#             package='realsense2_camera',
#             executable='realsense2_camera_node',
#             name='camera',
#             namespace='camera_left',
#             parameters=[{
#                 'serial_no': '419622073822',
#                 'enable_color': True,
#                 'enable_depth': True,
#                 'color_width': 848,
#                 'color_height': 480,
#                 'depth_width': 848,
#                 'depth_height': 480,
#                 'color_fps': 30.0,
#                 'depth_fps': 30.0,
#                 'align_depth.enable': True,
#                 #'inter_cam_sync_mode': 1,  # Master
#                 'pointcloud__neon_.enable': True,
#                 'pointcloud__neon_.stream_filter': 2,  # texture
#                 'pointcloud__neon_.stream_index_filter': 0,
#             }]
#         ),
        
#         # 오른쪽 카메라
#         Node(
#             package='realsense2_camera',
#             executable='realsense2_camera_node',
#             name='camera',
#             namespace='camera_right',
#             parameters=[{
#                 'serial_no': '033422072712',
#                 'enable_color': True,
#                 'enable_depth': True,
#                 'color_width': 848,
#                 'color_height': 480,
#                 'depth_width': 848,
#                 'depth_height': 480,
#                 'color_fps': 30.0,
#                 'depth_fps': 30.0,
#                 'align_depth.enable': True,
#                 #'inter_cam_sync_mode': 2,  # Slave
#                 'pointcloud__neon_.enable': True,
#                 'pointcloud__neon_.stream_filter': 2,  # texture
#                 'pointcloud__neon_.stream_index_filter': 0,
#             }]
#         ),
        
#         # Static Transform Publisher for base_link origin
#         Node(
#             package='tf2_ros',
#             executable='static_transform_publisher',
#             name='base_link_publisher',
#             arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link']
#         ),
        
#         # Point Cloud Merger (캘리브레이션 기반 통합)
#         Node(
#             package='dual_camera_system',
#             executable='pointcloud_merger',
#             name='pointcloud_merger',
#             output='screen'
#         ),
        
#         # RViz2 for 3D mapping visualization
#         ExecuteProcess(
#             cmd=['bash', '-c', f'sleep 3 && echo "=== 3D Mapping RViz2 시작 ===" && echo "DISPLAY=$DISPLAY" && echo "Config file: {rviz_config_file}" && rviz2 -d {rviz_config_file}'],
#             additional_env={'DISPLAY': ':1'},
#             output='screen'
#         ),
#     ])


from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('dual_camera_system')
    rviz_config_file = os.path.join(pkg_dir, 'config', 'mapping_visualization.rviz')

    return LaunchDescription([
        # 왼쪽 카메라
        Node(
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
            }]
        ),

        # 오른쪽 카메라
        Node(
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
            }]
        ),

        # 위쪽 카메라 (Triple camera system)
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            namespace='camera_top',
            parameters=[{
                'serial_no': '338622070751',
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
            }]
        ),

        # Static Transform Publisher for base_link origin
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link']
        ),

        # Point Cloud Merger (Triple camera - filtered만 발행)
        Node(
            package='dual_camera_system',
            executable='pointcloud_merger',
            name='pointcloud_merger',
            output='screen'
        ),

        # RViz2
        ExecuteProcess(
            cmd=['bash', '-c', f'sleep 3 && echo "=== 3D Mapping RViz2 시작 ===" && echo "DISPLAY=$DISPLAY" && echo "Config file: {rviz_config_file}" && rviz2 -d {rviz_config_file}'],
            additional_env={'DISPLAY': ':1'},
            output='screen'
        ),
    ])



#ros2 launch dual_camera_system mapping.launch.py
#\source install/setup.bash
#colcon build --packages-select dual_camera_system