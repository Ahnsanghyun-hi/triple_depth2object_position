#!/usr/bin/env python3
"""
Camera Verification Node
카메라 연결 확인 및 실시간 화면 표시
캘리브레이션 전 스텝으로 양쪽 카메라가 정상 작동하는지 확인합니다.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import threading
from typing import Optional
import time


class CameraVerification(Node):
    """네 개의 Intel RealSense D435 카메라 연결 확인 노드"""

    def __init__(self):
        super().__init__('camera_verification')

        # Parameters
        self.declare_parameter('display_width', 480)
        self.declare_parameter('display_height', 360)
        self.declare_parameter('window_name', 'Camera Verification - Quad View (2x2)')

        # Get parameters
        self.display_width = self.get_parameter('display_width').value
        self.display_height = self.get_parameter('display_height').value
        self.window_name = self.get_parameter('window_name').value

        # Camera status tracking
        self.left_image: Optional[np.ndarray] = None
        self.right_image: Optional[np.ndarray] = None
        self.top_image: Optional[np.ndarray] = None
        self.gripper_image: Optional[np.ndarray] = None
        self.left_info: Optional[CameraInfo] = None
        self.right_info: Optional[CameraInfo] = None
        self.top_info: Optional[CameraInfo] = None
        self.gripper_info: Optional[CameraInfo] = None

        # Statistics
        self.left_frame_count = 0
        self.right_frame_count = 0
        self.top_frame_count = 0
        self.gripper_frame_count = 0
        self.left_fps = 0.0
        self.right_fps = 0.0
        self.top_fps = 0.0
        self.gripper_fps = 0.0
        self.left_last_time = time.time()
        self.right_last_time = time.time()
        self.top_last_time = time.time()
        self.gripper_last_time = time.time()

        # Thread safety
        self.image_lock = threading.Lock()

        # OpenCV bridge
        self.bridge = CvBridge()

        # ROS2 Subscribers
        self.left_image_sub = self.create_subscription(
            Image,
            '/camera_left/camera/color/image_raw',
            self.left_image_callback,
            10
        )

        self.right_image_sub = self.create_subscription(
            Image,
            '/camera_right/camera/color/image_raw',
            self.right_image_callback,
            10
        )

        self.left_info_sub = self.create_subscription(
            CameraInfo,
            '/camera_left/camera/color/camera_info',
            self.left_info_callback,
            10
        )

        self.right_info_sub = self.create_subscription(
            CameraInfo,
            '/camera_right/camera/color/camera_info',
            self.right_info_callback,
            10
        )

        self.top_image_sub = self.create_subscription(
            Image,
            '/camera_top/camera/color/image_raw',
            self.top_image_callback,
            10
        )

        self.top_info_sub = self.create_subscription(
            CameraInfo,
            '/camera_top/camera/color/camera_info',
            self.top_info_callback,
            10
        )

        self.gripper_image_sub = self.create_subscription(
            Image,
            '/camera_gripper/camera/color/image_raw',
            self.gripper_image_callback,
            10
        )

        self.gripper_info_sub = self.create_subscription(
            CameraInfo,
            '/camera_gripper/camera/color/camera_info',
            self.gripper_info_callback,
            10
        )

        # Timer for display update
        self.create_timer(0.033, self.display_callback)  # ~30 FPS display

        # Startup message
        self.get_logger().info('='*60)
        self.get_logger().info('Camera Verification Node Started')
        self.get_logger().info('='*60)
        self.get_logger().info('Waiting for camera streams...')
        self.get_logger().info('Expected cameras:')
        self.get_logger().info('  - Left:    Serial 419622073822')
        self.get_logger().info('  - Right:   Serial 033422072712')
        self.get_logger().info('  - Top:     Serial 338622070751')
        self.get_logger().info('  - Gripper: Serial 335622072328')
        self.get_logger().info('')
        self.get_logger().info('Press Q to quit')
        self.get_logger().info('='*60)

    def left_image_callback(self, msg: Image):
        """왼쪽 카메라 이미지 콜백"""
        try:
            with self.image_lock:
                self.left_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                self.left_frame_count += 1

                # FPS 계산 (매 30 프레임마다)
                if self.left_frame_count % 30 == 0:
                    current_time = time.time()
                    elapsed = current_time - self.left_last_time
                    if elapsed > 0:
                        self.left_fps = 30.0 / elapsed
                    self.left_last_time = current_time

        except Exception as e:
            self.get_logger().error(f'Left image callback error: {e}')

    def right_image_callback(self, msg: Image):
        """오른쪽 카메라 이미지 콜백"""
        try:
            with self.image_lock:
                self.right_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                self.right_frame_count += 1

                # FPS 계산 (매 30 프레임마다)
                if self.right_frame_count % 30 == 0:
                    current_time = time.time()
                    elapsed = current_time - self.right_last_time
                    if elapsed > 0:
                        self.right_fps = 30.0 / elapsed
                    self.right_last_time = current_time

        except Exception as e:
            self.get_logger().error(f'Right image callback error: {e}')

    def left_info_callback(self, msg: CameraInfo):
        """왼쪽 카메라 정보 콜백"""
        if self.left_info is None:
            self.left_info = msg
            self.get_logger().info('✓ Left camera info received')
            self.get_logger().info(f'  Resolution: {msg.width}x{msg.height}')
            self.get_logger().info(f'  Frame ID: {msg.header.frame_id}')

    def right_info_callback(self, msg: CameraInfo):
        """오른쪽 카메라 정보 콜백"""
        if self.right_info is None:
            self.right_info = msg
            self.get_logger().info('✓ Right camera info received')
            self.get_logger().info(f'  Resolution: {msg.width}x{msg.height}')
            self.get_logger().info(f'  Frame ID: {msg.header.frame_id}')

    def top_image_callback(self, msg: Image):
        """상단 카메라 이미지 콜백"""
        try:
            with self.image_lock:
                self.top_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                self.top_frame_count += 1

                # FPS 계산 (매 30 프레임마다)
                if self.top_frame_count % 30 == 0:
                    current_time = time.time()
                    elapsed = current_time - self.top_last_time
                    if elapsed > 0:
                        self.top_fps = 30.0 / elapsed
                    self.top_last_time = current_time

        except Exception as e:
            self.get_logger().error(f'Top image callback error: {e}')

    def top_info_callback(self, msg: CameraInfo):
        """상단 카메라 정보 콜백"""
        if self.top_info is None:
            self.top_info = msg
            self.get_logger().info('✓ Top camera info received')
            self.get_logger().info(f'  Resolution: {msg.width}x{msg.height}')
            self.get_logger().info(f'  Frame ID: {msg.header.frame_id}')

    def gripper_image_callback(self, msg: Image):
        """그리퍼 카메라 이미지 콜백"""
        try:
            with self.image_lock:
                self.gripper_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
                self.gripper_frame_count += 1

                # FPS 계산 (매 30 프레임마다)
                if self.gripper_frame_count % 30 == 0:
                    current_time = time.time()
                    elapsed = current_time - self.gripper_last_time
                    if elapsed > 0:
                        self.gripper_fps = 30.0 / elapsed
                    self.gripper_last_time = current_time

        except Exception as e:
            self.get_logger().error(f'Gripper image callback error: {e}')

    def gripper_info_callback(self, msg: CameraInfo):
        """그리퍼 카메라 정보 콜백"""
        if self.gripper_info is None:
            self.gripper_info = msg
            self.get_logger().info('✓ Gripper camera info received')
            self.get_logger().info(f'  Resolution: {msg.width}x{msg.height}')
            self.get_logger().info(f'  Frame ID: {msg.header.frame_id}')

    def create_status_image(self, camera_name: str, connected: bool,
                           frame_count: int, fps: float) -> np.ndarray:
        """카메라 상태 표시 이미지 생성"""
        img = np.zeros((self.display_height, self.display_width, 3), dtype=np.uint8)

        if connected:
            # 연결됨 - 녹색 배경
            img[:] = (0, 40, 0)
            color = (0, 255, 0)
            status_text = "CONNECTED"
        else:
            # 연결 안됨 - 빨간색 배경
            img[:] = (0, 0, 40)
            color = (0, 0, 255)
            status_text = "WAITING..."

        # 카메라 이름
        cv2.putText(img, camera_name, (20, 50),
                   cv2.FONT_HERSHEY_DUPLEX, 1.2, (255, 255, 255), 2)

        # 상태
        cv2.putText(img, status_text, (20, 100),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)

        if connected:
            # 프레임 카운트
            cv2.putText(img, f"Frames: {frame_count}", (20, 140),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

            # FPS
            cv2.putText(img, f"FPS: {fps:.1f}", (20, 170),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        else:
            # 대기 메시지
            cv2.putText(img, "Check camera connection", (20, 140),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
            cv2.putText(img, "and ROS2 topics", (20, 170),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return img

    def display_callback(self):
        """디스플레이 업데이트 콜백"""
        with self.image_lock:
            left_img = self.left_image.copy() if self.left_image is not None else None
            right_img = self.right_image.copy() if self.right_image is not None else None
            top_img = self.top_image.copy() if self.top_image is not None else None
            gripper_img = self.gripper_image.copy() if self.gripper_image is not None else None

        # 왼쪽 디스플레이
        if left_img is not None:
            display_left = cv2.resize(left_img, (self.display_width, self.display_height))

            # 상태 오버레이
            cv2.putText(display_left, "LEFT CAMERA", (10, 30),
                       cv2.FONT_HERSHEY_DUPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(display_left, f"FPS: {self.left_fps:.1f}", (10, 60),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
            cv2.putText(display_left, f"Frames: {self.left_frame_count}", (10, 85),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        else:
            display_left = self.create_status_image(
                "LEFT CAMERA", False, self.left_frame_count, self.left_fps
            )

        # 오른쪽 디스플레이
        if right_img is not None:
            display_right = cv2.resize(right_img, (self.display_width, self.display_height))

            # 상태 오버레이
            cv2.putText(display_right, "RIGHT CAMERA", (10, 30),
                       cv2.FONT_HERSHEY_DUPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(display_right, f"FPS: {self.right_fps:.1f}", (10, 60),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
            cv2.putText(display_right, f"Frames: {self.right_frame_count}", (10, 85),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        else:
            display_right = self.create_status_image(
                "RIGHT CAMERA", False, self.right_frame_count, self.right_fps
            )

        # 상단 디스플레이
        if top_img is not None:
            display_top = cv2.resize(top_img, (self.display_width, self.display_height))

            # 상태 오버레이
            cv2.putText(display_top, "TOP CAMERA", (10, 30),
                       cv2.FONT_HERSHEY_DUPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(display_top, f"FPS: {self.top_fps:.1f}", (10, 60),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
            cv2.putText(display_top, f"Frames: {self.top_frame_count}", (10, 85),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        else:
            display_top = self.create_status_image(
                "TOP CAMERA", False, self.top_frame_count, self.top_fps
            )

        # 그리퍼 디스플레이
        if gripper_img is not None:
            display_gripper = cv2.resize(gripper_img, (self.display_width, self.display_height))

            # 상태 오버레이
            cv2.putText(display_gripper, "GRIPPER CAMERA", (10, 30),
                       cv2.FONT_HERSHEY_DUPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(display_gripper, f"FPS: {self.gripper_fps:.1f}", (10, 60),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
            cv2.putText(display_gripper, f"Frames: {self.gripper_frame_count}", (10, 85),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        else:
            display_gripper = self.create_status_image(
                "GRIPPER CAMERA", False, self.gripper_frame_count, self.gripper_fps
            )

        # 2x2 그리드로 결합
        # 상단 행: LEFT | RIGHT
        top_row = np.hstack([display_left, display_right])
        # 하단 행: TOP | GRIPPER
        bottom_row = np.hstack([display_top, display_gripper])
        # 수직으로 결합
        combined = np.vstack([top_row, bottom_row])

        # 하단에 전체 상태 표시
        status_bar = np.zeros((60, combined.shape[1], 3), dtype=np.uint8)
        status_bar[:] = (40, 40, 40)

        # 전체 상태 메시지
        left_status = "✓" if left_img is not None else "✗"
        right_status = "✓" if right_img is not None else "✗"
        top_status = "✓" if top_img is not None else "✗"
        gripper_status = "✓" if gripper_img is not None else "✗"

        status_msg = f"Left: {left_status}  |  Right: {right_status}  |  Top: {top_status}  |  Gripper: {gripper_status}  |  Press 'Q' to quit"

        if left_img is not None and right_img is not None and top_img is not None and gripper_img is not None:
            text_color = (0, 255, 0)
            status_msg = "All cameras ready! " + status_msg
        else:
            text_color = (0, 165, 255)

        cv2.putText(status_bar, status_msg, (20, 35),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, text_color, 1)

        # 최종 결합
        final_display = np.vstack([combined, status_bar])

        # 화면 표시
        cv2.imshow(self.window_name, final_display)

        # 키 입력 처리
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q') or key == ord('Q'):
            self.get_logger().info('Quit requested by user')
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def destroy_node(self):
        """노드 종료 시 정리"""
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    """메인 엔트리 포인트"""
    rclpy.init(args=args)

    node = CameraVerification()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


