#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Vector3
from std_msgs.msg import ColorRGBA
import yaml
import os
from ament_index_python.packages import get_package_share_directory

class MarkerVisualizer(Node):
    def __init__(self):
        super().__init__('marker_visualizer')
        
        # ArUco 마커들을 RViz에서 시각화
        self.marker_pub = self.create_publisher(MarkerArray, '/aruco_markers', 10)
        
        # 초기 발행 후 주기적으로 유지 (RViz2를 위해 필요)
        self.timer = self.create_timer(1.0, self.publish_markers)
        self.markers_published = False
        
        # 마커 정보 로드
        self.load_marker_positions()
        
        self.get_logger().info('Marker visualizer started')
    
    def load_marker_positions(self):
        """ArUco 마커 위치 정보 로드"""
        try:
            package_dir = get_package_share_directory('dual_camera_system')
            marker_file = os.path.join(package_dir, 'config', 'marker_positions.yaml')
            
            with open(marker_file, 'r') as f:
                data = yaml.safe_load(f)
                self.marker_configs = data['markers']
                self.marker_size = data['aruco']['marker_size']
                
            self.get_logger().info(f'Loaded {len(self.marker_configs)} ArUco markers for visualization')
            
        except Exception as e:
            self.get_logger().error(f'Failed to load marker positions: {e}')
            self.marker_configs = {}
    
    def publish_markers(self):
        """ArUco 마커들을 MarkerArray로 발행"""
        if not self.marker_configs:
            self.get_logger().warn('No marker configs loaded, cannot publish markers')
            return
        
        # 처음 한 번만 로그 출력
        if not self.markers_published:
            self.get_logger().info(f'Publishing markers, config count: {len(self.marker_configs)}')
        
        marker_array = MarkerArray()
        
        for marker_id, config in self.marker_configs.items():
            # 마커 큐브
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'aruco_markers'
            marker.id = int(marker_id)
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # 위치
            position = config['position']
            marker.pose.position.x = float(position[0])
            marker.pose.position.y = float(position[1])  
            marker.pose.position.z = float(position[2])
            
            # 방향 (기본값)
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0
            
            # 크기
            marker.scale.x = self.marker_size
            marker.scale.y = self.marker_size  
            marker.scale.z = 0.01  # 얇은 판 형태
            
            # 마커 수명 설정 (영구)
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 0
            
            # 색상 (마커 ID별로 다르게)
            colors = [
                ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.8),  # 빨강
                ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.8),  # 초록
                ColorRGBA(r=0.0, g=0.0, b=1.0, a=0.8),  # 파랑
                ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.8),  # 노랑
            ]
            marker.color = colors[int(marker_id) % len(colors)]
            
            marker_array.markers.append(marker)
            
            # 텍스트 라벨 추가
            text_marker = Marker()
            text_marker.header = marker.header
            text_marker.ns = 'aruco_labels'
            text_marker.id = int(marker_id) + 100  # ID 충돌 방지
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            text_marker.pose = marker.pose
            text_marker.pose.position.z += 0.05  # 마커 위에 텍스트
            
            text_marker.scale.z = 0.05  # 텍스트 크기
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)  # 흰색
            text_marker.text = f'ID:{marker_id}'
            
            # 텍스트 수명 설정 (영구)
            text_marker.lifetime.sec = 0
            text_marker.lifetime.nanosec = 0
            
            marker_array.markers.append(text_marker)
        
        # 처음 한 번만 로그 출력
        if not self.markers_published:
            self.get_logger().info(f'Publishing {len(marker_array.markers)} markers')
            self.markers_published = True
        
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    visualizer = MarkerVisualizer()
    rclpy.spin(visualizer)
    visualizer.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()