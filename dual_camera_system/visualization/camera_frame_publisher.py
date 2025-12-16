# #!/usr/bin/env python3

# import rclpy
# from rclpy.node import Node
# from tf2_ros import StaticTransformBroadcaster
# from geometry_msgs.msg import TransformStamped, Point
# from visualization_msgs.msg import Marker, MarkerArray
# from std_msgs.msg import ColorRGBA
# import yaml
# import os
# import numpy as np
# from ament_index_python.packages import get_package_share_directory

# class CameraFramePublisher(Node):
#     def __init__(self):
#         super().__init__('camera_frame_publisher')
        
#         # Static transform broadcaster
#         self.static_broadcaster = StaticTransformBroadcaster(self)
        
#         # 카메라 시각화용 마커 발행
#         self.camera_marker_pub = self.create_publisher(MarkerArray, '/camera_frames', 10)
        
#         # 타이머로 주기적으로 발행
#         self.timer = self.create_timer(1.0, self.publish_camera_markers)
        
#         # 캘리브레이션 결과 로드
#         self.load_calibration_result()
        
#         # TF 발행
#         self.publish_static_transforms()
        
#         self.get_logger().info('Camera frame publisher started')
    
#     def load_calibration_result(self):
#         """캘리브레이션 결과 로드"""
#         try:
#             package_dir = get_package_share_directory('dual_camera_system')
#             calib_file = os.path.join(package_dir, 'config', 'calibration_result.yaml')
            
#             with open(calib_file, 'r') as f:
#                 self.calibration_data = yaml.safe_load(f)
                
#             self.get_logger().info('Loaded calibration result for visualization')
#             self.get_logger().info(f'Left camera: ({self.calibration_data["camera_left"]["position"][0]:.3f}, {self.calibration_data["camera_left"]["position"][1]:.3f}, {self.calibration_data["camera_left"]["position"][2]:.3f})')
#             self.get_logger().info(f'Right camera: ({self.calibration_data["camera_right"]["position"][0]:.3f}, {self.calibration_data["camera_right"]["position"][1]:.3f}, {self.calibration_data["camera_right"]["position"][2]:.3f})')
#             self.get_logger().info(f'Distance between cameras: {self.calibration_data["relative_transform"]["distance"]:.3f}m')
            
#         except Exception as e:
#             self.get_logger().warn(f'No calibration result found: {e}')
#             self.calibration_data = None
    
#     def publish_static_transforms(self):
#         """캘리브레이션 결과 기반으로 TF 발행"""
#         if not self.calibration_data:
#             return
        
#         transforms = []
        
#         for camera_name in ['camera_left', 'camera_right']:
#             if camera_name not in self.calibration_data:
#                 continue
            
#             calib = self.calibration_data[camera_name]
            
#             # base_link → camera_link 변환
#             transform = TransformStamped()
#             transform.header.stamp = self.get_clock().now().to_msg()
#             transform.header.frame_id = 'base_link'
#             transform.child_frame_id = f'{camera_name}_link'
            
#             # 위치
#             transform.transform.translation.x = calib['position'][0]
#             transform.transform.translation.y = calib['position'][1]
#             transform.transform.translation.z = calib['position'][2]
            
#             # 회전 (쿼터니언)
#             quat = calib['rotation_quaternion']
#             transform.transform.rotation.x = quat[0]
#             transform.transform.rotation.y = quat[1]
#             transform.transform.rotation.z = quat[2]
#             transform.transform.rotation.w = quat[3]
            
#             transforms.append(transform)
            
#             # camera_link → camera_color_optical_frame (RealSense 규약)
#             optical_transform = TransformStamped()
#             optical_transform.header.stamp = self.get_clock().now().to_msg()
#             optical_transform.header.frame_id = f'{camera_name}_link'
#             optical_transform.child_frame_id = f'{camera_name}_color_optical_frame'
            
#             # RealSense 좌표계 변환: Z forward, X right, Y down → X right, Y down, Z forward
#             optical_transform.transform.translation.x = 0.0
#             optical_transform.transform.translation.y = 0.0
#             optical_transform.transform.translation.z = 0.0
#             optical_transform.transform.rotation.x = -0.5
#             optical_transform.transform.rotation.y = 0.5
#             optical_transform.transform.rotation.z = -0.5
#             optical_transform.transform.rotation.w = 0.5
            
#             transforms.append(optical_transform)
        
#         if transforms:
#             self.static_broadcaster.sendTransform(transforms)
#             self.get_logger().info('Published static transforms for camera frames')
    
#     def publish_camera_markers(self):
#         """카메라를 시각화하는 마커들 발행"""
#         if not self.calibration_data:
#             self.get_logger().warn('No calibration data available, cannot publish camera markers')
#             return
        
#         self.get_logger().info('Publishing camera markers', throttle_duration_sec=5.0)
        
#         marker_array = MarkerArray()
        
#         for i, camera_name in enumerate(['camera_left', 'camera_right']):
#             if camera_name not in self.calibration_data:
#                 continue
            
#             calib = self.calibration_data[camera_name]
            
#             # 카메라 본체 (큐브)
#             camera_marker = Marker()
#             camera_marker.header.frame_id = f'{camera_name}_link'
#             camera_marker.header.stamp = self.get_clock().now().to_msg()
#             camera_marker.ns = 'cameras'
#             camera_marker.id = i
#             camera_marker.type = Marker.CUBE
#             camera_marker.action = Marker.ADD
            
#             # 위치 (카메라 링크 기준이므로 원점)
#             camera_marker.pose.position.x = 0.0
#             camera_marker.pose.position.y = 0.0
#             camera_marker.pose.position.z = 0.0
#             camera_marker.pose.orientation.x = 0.0
#             camera_marker.pose.orientation.y = 0.0
#             camera_marker.pose.orientation.z = 0.0
#             camera_marker.pose.orientation.w = 1.0
            
#             # 크기 (RealSense D435 크기 근사)
#             camera_marker.scale.x = 0.09  # 90mm
#             camera_marker.scale.y = 0.025  # 25mm 
#             camera_marker.scale.z = 0.025  # 25mm
            
#             # 색상
#             if camera_name == 'camera_left':
#                 camera_marker.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.8)  # 청록색
#             else:
#                 camera_marker.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.8)  # 주황색
            
#             marker_array.markers.append(camera_marker)
            
#             # 카메라 FOV 시각화 (선분들)
#             fov_marker = Marker()
#             fov_marker.header = camera_marker.header
#             fov_marker.ns = 'camera_fov'
#             fov_marker.id = i
#             fov_marker.type = Marker.LINE_LIST
#             fov_marker.action = Marker.ADD
            
#             # FOV 선분들 (간단한 피라미드 형태)
#             fov_distance = 0.5  # 50cm
#             fov_width = 0.3     # 30cm
#             fov_height = 0.2    # 20cm
            
#             # 카메라 중심에서 FOV 모서리로 가는 선분들
#             points = [
#                 # 중심 → 좌상
#                 [0, 0, 0], [fov_distance, -fov_width/2, fov_height/2],
#                 # 중심 → 우상  
#                 [0, 0, 0], [fov_distance, fov_width/2, fov_height/2],
#                 # 중심 → 좌하
#                 [0, 0, 0], [fov_distance, -fov_width/2, -fov_height/2],
#                 # 중심 → 우하
#                 [0, 0, 0], [fov_distance, fov_width/2, -fov_height/2],
#                 # FOV 사각형
#                 [fov_distance, -fov_width/2, fov_height/2], [fov_distance, fov_width/2, fov_height/2],
#                 [fov_distance, fov_width/2, fov_height/2], [fov_distance, fov_width/2, -fov_height/2],
#                 [fov_distance, fov_width/2, -fov_height/2], [fov_distance, -fov_width/2, -fov_height/2],
#                 [fov_distance, -fov_width/2, -fov_height/2], [fov_distance, -fov_width/2, fov_height/2],
#             ]
            
#             for point in points:
#                 p = Point()
#                 p.x, p.y, p.z = float(point[0]), float(point[1]), float(point[2])
#                 fov_marker.points.append(p)
            
#             fov_marker.scale.x = 0.005  # 선 두께
#             fov_marker.color = camera_marker.color
#             fov_marker.color.a = 0.6  # 더 투명하게
            
#             marker_array.markers.append(fov_marker)
            
#             # 카메라 라벨
#             text_marker = Marker()
#             text_marker.header = camera_marker.header
#             text_marker.ns = 'camera_labels'
#             text_marker.id = i
#             text_marker.type = Marker.TEXT_VIEW_FACING
#             text_marker.action = Marker.ADD
            
#             text_marker.pose.position.x = 0.0
#             text_marker.pose.position.y = 0.0
#             text_marker.pose.position.z = 0.05
#             text_marker.pose.orientation.w = 1.0
            
#             text_marker.scale.z = 0.03
#             text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
#             text_marker.text = camera_name.replace('_', ' ').title()
            
#             marker_array.markers.append(text_marker)

#         if not self.markers_published:
#             self.get_logger().info(f'Publishing {len(marker_array.markers)} camera markers')
#             self.markers_published = True


#         self.camera_marker_pub.publish(marker_array)

# def main(args=None):
#     rclpy.init(args=args)
#     publisher = CameraFramePublisher()
#     rclpy.spin(publisher)
#     publisher.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import yaml
import os
import numpy as np
from ament_index_python.packages import get_package_share_directory

class CameraFramePublisher(Node):
    def __init__(self):
        super().__init__('camera_frame_publisher')
        
        # Static transform broadcaster
        self.static_broadcaster = StaticTransformBroadcaster(self)
        
        # 카메라 시각화용 마커 발행
        self.camera_marker_pub = self.create_publisher(MarkerArray, '/camera_frames', 10)
        
        # 초기 빈 마커 발행 (토픽 생성 보장)
        self.publish_empty_markers()
        
        # 타이머로 주기적으로 발행
        self.timer = self.create_timer(1.0, self.publish_camera_markers)
        
        # 캘리브레이션 결과 로드 시도
        self.calibration_data = None
        self.load_attempts = 0
        self.max_load_attempts = 30  # 30초간 시도
        
        # 캘리브레이션 로드 타이머
        self.load_timer = self.create_timer(1.0, self.try_load_calibration)
        
        self.markers_published = False
        self.get_logger().info('Camera frame publisher started')
    
    def publish_empty_markers(self):
        """초기 빈 마커 발행 - 토픽 생성을 위해"""
        empty_array = MarkerArray()
        
        # 최소한의 마커 하나 추가 (바로 DELETE)
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "initialization"
        marker.id = 0
        marker.action = Marker.DELETE  # 바로 삭제
        empty_array.markers.append(marker)
        
        self.camera_marker_pub.publish(empty_array)
        self.get_logger().info('Published initial marker to create topic')
    
    def try_load_calibration(self):
        """캘리브레이션 결과 로드 시도"""
        if self.calibration_data is not None:
            # 이미 로드됨
            self.load_timer.cancel()
            return
        
        if self.load_attempts >= self.max_load_attempts:
            self.get_logger().warn('Maximum calibration load attempts reached, using default positions')
            self.use_default_calibration()
            self.load_timer.cancel()
            return
        
        self.load_attempts += 1
        self.load_calibration_result()
    
    def use_default_calibration(self):
        """기본 캘리브레이션 데이터 사용"""
        self.calibration_data = {
            'camera_left': {
                'position': [0.0, -0.3, 0.8],  # 왼쪽 30cm, 높이 80cm
                'rotation_quaternion': [0.0, 0.0, 0.0, 1.0],
                'rotation_euler': [0.0, 0.0, 0.0]
            },
            'camera_right': {
                'position': [0.0, 0.3, 0.8],  # 오른쪽 30cm, 높이 80cm
                'rotation_quaternion': [0.0, 0.0, 0.0, 1.0],
                'rotation_euler': [0.0, 0.0, 0.0]
            },
            'relative_transform': {
                'distance': 0.6
            }
        }
        self.get_logger().info('Using default camera positions for visualization')
        self.publish_static_transforms()
    
    def load_calibration_result(self):
        """캘리브레이션 결과 로드"""
        try:
            package_dir = get_package_share_directory('dual_camera_system')
            calib_file = os.path.join(package_dir, 'config', 'calibration_result.yaml')
            
            if not os.path.exists(calib_file):
                self.get_logger().debug(f'Calibration file not found yet (attempt {self.load_attempts}/{self.max_load_attempts})')
                return
            
            with open(calib_file, 'r') as f:
                self.calibration_data = yaml.safe_load(f)
                
            self.get_logger().info('Loaded calibration result for visualization')
            self.get_logger().info(f'Left camera: ({self.calibration_data["camera_left"]["position"][0]:.3f}, '
                                  f'{self.calibration_data["camera_left"]["position"][1]:.3f}, '
                                  f'{self.calibration_data["camera_left"]["position"][2]:.3f})')
            self.get_logger().info(f'Right camera: ({self.calibration_data["camera_right"]["position"][0]:.3f}, '
                                  f'{self.calibration_data["camera_right"]["position"][1]:.3f}, '
                                  f'{self.calibration_data["camera_right"]["position"][2]:.3f})')
            self.get_logger().info(f'Distance between cameras: {self.calibration_data["relative_transform"]["distance"]:.3f}m')
            
            # TF 발행
            self.publish_static_transforms()
            
        except Exception as e:
            self.get_logger().debug(f'Failed to load calibration (attempt {self.load_attempts}): {e}')
    
    def publish_static_transforms(self):
        """캘리브레이션 결과 기반으로 TF 발행"""
        if not self.calibration_data:
            return
        
        transforms = []
        
        for camera_name in ['camera_left', 'camera_right']:
            if camera_name not in self.calibration_data:
                continue
            
            calib = self.calibration_data[camera_name]
            
            # base_link → camera_link 변환
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = f'{camera_name}_link'
            
            # 위치
            transform.transform.translation.x = calib['position'][0]
            transform.transform.translation.y = calib['position'][1]
            transform.transform.translation.z = calib['position'][2]
            
            # 회전 (쿼터니언)
            quat = calib['rotation_quaternion']
            transform.transform.rotation.x = quat[0]
            transform.transform.rotation.y = quat[1]
            transform.transform.rotation.z = quat[2]
            transform.transform.rotation.w = quat[3]
            
            transforms.append(transform)
            
            # camera_link → camera_color_optical_frame (RealSense 규약)
            optical_transform = TransformStamped()
            optical_transform.header.stamp = self.get_clock().now().to_msg()
            optical_transform.header.frame_id = f'{camera_name}_link'
            optical_transform.child_frame_id = f'{camera_name}_color_optical_frame'
            
            # RealSense 좌표계 변환 (캘리브레이션 결과 그대로 사용)
            # camera_link의 Z축이 이미 마커를 향하고 있으므로 변환 없이 동일하게 설정
            optical_transform.transform.translation.x = 0.0
            optical_transform.transform.translation.y = 0.0
            optical_transform.transform.translation.z = 0.0
            optical_transform.transform.rotation.x = 0.0
            optical_transform.transform.rotation.y = 0.0
            optical_transform.transform.rotation.z = 0.0
            optical_transform.transform.rotation.w = 1.0
            
            transforms.append(optical_transform)
        
        if transforms:
            self.static_broadcaster.sendTransform(transforms)
            self.get_logger().info('Published static transforms for camera frames')
    
    def publish_camera_markers(self):
        """카메라를 시각화하는 마커들 발행"""
        # 캘리브레이션 데이터가 없어도 기본 마커는 발행
        if not self.calibration_data:
            # 빈 마커 배열이라도 발행하여 토픽 유지
            marker_array = MarkerArray()
            self.camera_marker_pub.publish(marker_array)
            return
        
        marker_array = MarkerArray()
        
        for i, camera_name in enumerate(['camera_left', 'camera_right']):
            if camera_name not in self.calibration_data:
                continue
            
            calib = self.calibration_data[camera_name]
            
            # 카메라 본체 (큐브)
            camera_marker = Marker()
            camera_marker.header.frame_id = f'{camera_name}_link'
            camera_marker.header.stamp = self.get_clock().now().to_msg()
            camera_marker.ns = 'cameras'
            camera_marker.id = i
            camera_marker.type = Marker.CUBE
            camera_marker.action = Marker.ADD
            
            # 위치 (카메라 링크 기준이므로 원점)
            camera_marker.pose.position.x = 0.0
            camera_marker.pose.position.y = 0.0
            camera_marker.pose.position.z = 0.0
            camera_marker.pose.orientation.x = 0.0
            camera_marker.pose.orientation.y = 0.0
            camera_marker.pose.orientation.z = 0.0
            camera_marker.pose.orientation.w = 1.0
            
            # 크기 (RealSense D435 크기 근사)
            camera_marker.scale.x = 0.09  # 90mm
            camera_marker.scale.y = 0.025  # 25mm 
            camera_marker.scale.z = 0.025  # 25mm
            
            # 색상
            if camera_name == 'camera_left':
                camera_marker.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.8)  # 청록색
            else:
                camera_marker.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.8)  # 주황색
            
            marker_array.markers.append(camera_marker)
            
            # 카메라 FOV 시각화 (선분들) - RealSense optical frame 기준
            fov_marker = Marker()
            fov_marker.header.frame_id = f'{camera_name}_color_optical_frame'  # optical frame 사용
            fov_marker.header.stamp = self.get_clock().now().to_msg()
            fov_marker.ns = 'camera_fov'
            fov_marker.id = i
            fov_marker.type = Marker.LINE_LIST
            fov_marker.action = Marker.ADD
            
            # FOV 선분들 (RealSense optical frame: Z축이 앞쪽, X축이 오른쪽, Y축이 아래쪽)
            fov_distance = 0.5  # 50cm
            fov_width = 0.3     # 30cm  
            fov_height = 0.2    # 20cm
            
            # 카메라 중심에서 FOV 모서리로 가는 선분들 (Z축 방향으로)
            points = [
                # 중심 → 좌상 (X-, Y-)
                [0, 0, 0], [-fov_width/2, -fov_height/2, fov_distance],
                # 중심 → 우상 (X+, Y-)  
                [0, 0, 0], [fov_width/2, -fov_height/2, fov_distance],
                # 중심 → 좌하 (X-, Y+)
                [0, 0, 0], [-fov_width/2, fov_height/2, fov_distance],
                # 중심 → 우하 (X+, Y+)
                [0, 0, 0], [fov_width/2, fov_height/2, fov_distance],
                # FOV 사각형 (Z축 끝면)
                [-fov_width/2, -fov_height/2, fov_distance], [fov_width/2, -fov_height/2, fov_distance],
                [fov_width/2, -fov_height/2, fov_distance], [fov_width/2, fov_height/2, fov_distance],
                [fov_width/2, fov_height/2, fov_distance], [-fov_width/2, fov_height/2, fov_distance],
                [-fov_width/2, fov_height/2, fov_distance], [-fov_width/2, -fov_height/2, fov_distance],
            ]
            
            for point in points:
                p = Point()
                p.x, p.y, p.z = float(point[0]), float(point[1]), float(point[2])
                fov_marker.points.append(p)
            
            fov_marker.scale.x = 0.005  # 선 두께
            fov_marker.color = camera_marker.color
            fov_marker.color.a = 0.6  # 더 투명하게
            
            marker_array.markers.append(fov_marker)
            
            # 카메라 라벨
            text_marker = Marker()
            text_marker.header = camera_marker.header
            text_marker.ns = 'camera_labels'
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            text_marker.pose.position.x = 0.0
            text_marker.pose.position.y = 0.0
            text_marker.pose.position.z = 0.05
            text_marker.pose.orientation.w = 1.0
            
            text_marker.scale.z = 0.03
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text_marker.text = camera_name.replace('_', ' ').title()
            
            marker_array.markers.append(text_marker)

        if not self.markers_published and len(marker_array.markers) > 0:
            self.get_logger().info(f'Publishing {len(marker_array.markers)} camera markers')
            self.markers_published = True
            
        self.camera_marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    publisher = CameraFramePublisher()
    rclpy.spin(publisher)
    publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()