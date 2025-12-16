#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
import json
from datetime import datetime
import threading
from typing import List, Tuple, Optional

class CharucoStereoCalibration(Node):
    def __init__(self):
        super().__init__('charuco_stereo_calibration')
        
        # Parameters
        self.declare_parameter('squares_x', 4)
        self.declare_parameter('squares_y', 6)
        self.declare_parameter('square_length', 0.046)  # 46mm in meters
        self.declare_parameter('marker_length', 0.035)  # 35mm in meters
        self.declare_parameter('min_pairs', 50)
        self.declare_parameter('max_pairs', 200)
        self.declare_parameter('calibration_dir', '/home/orin/ros2_ws/calibration_data')
        
        # Get parameters
        self.squares_x = self.get_parameter('squares_x').value
        self.squares_y = self.get_parameter('squares_y').value
        self.square_length = self.get_parameter('square_length').value
        self.marker_length = self.get_parameter('marker_length').value
        self.min_pairs = self.get_parameter('min_pairs').value
        self.max_pairs = self.get_parameter('max_pairs').value
        self.calibration_dir = self.get_parameter('calibration_dir').value
        
        # Create calibration directory
        os.makedirs(self.calibration_dir, exist_ok=True)
        
        # ChArUco board setup
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_length,
            self.marker_length,
            self.aruco_dict
        )
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict)
        self.charuco_detector = cv2.aruco.CharucoDetector(self.board)

        # Board coordinate transform: bottom-left origin with Y-axis upward
        self.board_height = self.square_length * self.squares_y
        
        # Camera intrinsics storage
        self.left_camera_info = None
        self.right_camera_info = None
        self.top_camera_info = None
        self.left_K = None
        self.right_K = None
        self.top_K = None
        self.left_D = None
        self.right_D = None
        self.top_D = None

        # Image synchronization
        self.left_image = None
        self.right_image = None
        self.top_image = None
        self.image_lock = threading.Lock()

        # Calibration data collection (two stereo pairs)
        self.left_right_pairs = []  # Left-Right stereo pair
        self.right_top_pairs = []   # Right-Top stereo pair
        self.collecting = False
        
        # ROS setup
        self.bridge = CvBridge()
        
        # Subscribers
        self.left_image_sub = self.create_subscription(
            Image, '/camera_left/camera/color/image_raw',
            self.left_image_callback, 10
        )
        self.right_image_sub = self.create_subscription(
            Image, '/camera_right/camera/color/image_raw',
            self.right_image_callback, 10
        )
        self.top_image_sub = self.create_subscription(
            Image, '/camera_top/camera/color/image_raw',
            self.top_image_callback, 10
        )
        self.left_info_sub = self.create_subscription(
            CameraInfo, '/camera_left/camera/color/camera_info',
            self.left_info_callback, 10
        )
        self.right_info_sub = self.create_subscription(
            CameraInfo, '/camera_right/camera/color/camera_info',
            self.right_info_callback, 10
        )
        self.top_info_sub = self.create_subscription(
            CameraInfo, '/camera_top/camera/color/camera_info',
            self.top_info_callback, 10
        )
        
        # Timer for processing
        self.create_timer(0.1, self.process_images)
        
        self.get_logger().info('ChArUco Stereo Calibration Node started')
        self.get_logger().info(f'Board: {self.squares_x}x{self.squares_y}, '
                               f'Square: {self.square_length*1000:.1f}mm, '
                               f'Marker: {self.marker_length*1000:.1f}mm')
        self.get_logger().info('Press SPACE to collect frame pair, C to calibrate, Q to quit')
        
    def left_info_callback(self, msg):
        if self.left_camera_info is None:
            self.left_camera_info = msg
            self.left_K = np.array(msg.k).reshape(3, 3)
            self.left_D = np.array(msg.d)
            self.get_logger().info(f'Left camera intrinsics received')
            
    def right_info_callback(self, msg):
        if self.right_camera_info is None:
            self.right_camera_info = msg
            self.right_K = np.array(msg.k).reshape(3, 3)
            self.right_D = np.array(msg.d)
            self.get_logger().info(f'Right camera intrinsics received')

    def top_info_callback(self, msg):
        if self.top_camera_info is None:
            self.top_camera_info = msg
            self.top_K = np.array(msg.k).reshape(3, 3)
            self.top_D = np.array(msg.d)
            self.get_logger().info(f'Top camera intrinsics received')

    def left_image_callback(self, msg):
        with self.image_lock:
            self.left_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def right_image_callback(self, msg):
        with self.image_lock:
            self.right_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def top_image_callback(self, msg):
        with self.image_lock:
            self.top_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
    def detect_charuco(self, image):
        """Detect ChArUco corners in image"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Direct ChArUco detection using the new API
        charuco_corners, charuco_ids, marker_corners, marker_ids = self.charuco_detector.detectBoard(gray)

        if charuco_corners is not None and len(charuco_corners) > 4:
            return charuco_corners, charuco_ids
        return None, None
        
    def process_images(self):
        with self.image_lock:
            if self.left_image is None or self.right_image is None or self.top_image is None:
                return
            if self.left_K is None or self.right_K is None or self.top_K is None:
                return

            left_img = self.left_image.copy()
            right_img = self.right_image.copy()
            top_img = self.top_image.copy()

        # Detect ChArUco in all three images
        left_corners, left_ids = self.detect_charuco(left_img)
        right_corners, right_ids = self.detect_charuco(right_img)
        top_corners, top_ids = self.detect_charuco(top_img)

        # Visualize detections
        display_left = left_img.copy()
        display_right = right_img.copy()
        display_top = top_img.copy()

        if left_corners is not None:
            cv2.aruco.drawDetectedCornersCharuco(display_left, left_corners, left_ids)

        if right_corners is not None:
            cv2.aruco.drawDetectedCornersCharuco(display_right, right_corners, right_ids)

        if top_corners is not None:
            cv2.aruco.drawDetectedCornersCharuco(display_top, top_corners, top_ids)

        # Status text
        status_lr = f"L-R pairs: {len(self.left_right_pairs)}/{self.min_pairs}"
        status_rt = f"R-T pairs: {len(self.right_top_pairs)}/{self.min_pairs}"
        cv2.putText(display_left, status_lr, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(display_right, status_lr, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(display_right, status_rt, (10, 60),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(display_top, status_rt, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Check common points for Left-Right pair
        if left_corners is not None and right_corners is not None:
            common_lr = np.intersect1d(left_ids.flatten(), right_ids.flatten())
            if len(common_lr) >= 4:
                cv2.putText(display_left, f"L-R common: {len(common_lr)}",
                           (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Check common points for Right-Top pair
        if right_corners is not None and top_corners is not None:
            common_rt = np.intersect1d(right_ids.flatten(), top_ids.flatten())
            if len(common_rt) >= 4:
                cv2.putText(display_top, f"R-T common: {len(common_rt)}",
                           (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Resize for better display (make them smaller to fit 3 cameras)
        h, w = display_left.shape[:2]
        display_width = 480
        display_height = int(h * display_width / w)
        display_left = cv2.resize(display_left, (display_width, display_height))
        display_right = cv2.resize(display_right, (display_width, display_height))
        display_top = cv2.resize(display_top, (display_width, display_height))

        # Combine displays
        combined = np.hstack([display_left, display_right, display_top])
        cv2.imshow('Triple Camera ChArUco Detection - Left | Right | Top', combined)

        key = cv2.waitKey(1) & 0xFF

        if key == ord(' '):  # Space - collect frame triplet
            self.collect_frame_triplet(left_corners, left_ids, right_corners, right_ids,
                                      top_corners, top_ids)
        elif key == ord('c'):  # C - calibrate
            min_pairs = min(len(self.left_right_pairs), len(self.right_top_pairs))
            if min_pairs >= self.min_pairs:
                self.run_stereo_calibration()
            else:
                self.get_logger().warn(f'Need at least {self.min_pairs} pairs, '
                                      f'have L-R: {len(self.left_right_pairs)}, '
                                      f'R-T: {len(self.right_top_pairs)}')
        elif key == ord('q'):  # Q - quit
            cv2.destroyAllWindows()
            rclpy.shutdown()
            
    def collect_frame_triplet(self, left_corners, left_ids, right_corners, right_ids,
                              top_corners, top_ids):
        """Collect a synchronized frame triplet for dual stereo calibration"""

        # Check Left-Right pair
        lr_collected = False
        if left_corners is not None and right_corners is not None:
            common_lr = np.intersect1d(left_ids.flatten(), right_ids.flatten())

            if len(common_lr) >= 6:
                # Extract common points for Left-Right
                left_points = []
                right_points = []
                obj_points_lr = []

                for id in common_lr:
                    left_idx = np.where(left_ids.flatten() == id)[0][0]
                    left_points.append(left_corners[left_idx])

                    right_idx = np.where(right_ids.flatten() == id)[0][0]
                    right_points.append(right_corners[right_idx])

                    # Get object point and flip Y coordinate
                    obj_pt_orig = self.board.getChessboardCorners()[id]
                    obj_pt = obj_pt_orig.copy()
                    obj_pt[1] = self.board_height - obj_pt_orig[1]
                    obj_points_lr.append(obj_pt)

                left_points = np.array(left_points, dtype=np.float32)
                right_points = np.array(right_points, dtype=np.float32)
                obj_points_lr = np.array(obj_points_lr, dtype=np.float32)

                self.left_right_pairs.append({
                    'object_points': obj_points_lr,
                    'left_points': left_points,
                    'right_points': right_points,
                    'timestamp': datetime.now().isoformat()
                })
                lr_collected = True
                self.get_logger().info(f'L-R pair {len(self.left_right_pairs)} collected '
                                      f'({len(common_lr)} common points)')

        # Check Right-Top pair
        rt_collected = False
        if right_corners is not None and top_corners is not None:
            common_rt = np.intersect1d(right_ids.flatten(), top_ids.flatten())

            if len(common_rt) >= 6:
                # Extract common points for Right-Top
                right_points_rt = []
                top_points = []
                obj_points_rt = []

                for id in common_rt:
                    right_idx = np.where(right_ids.flatten() == id)[0][0]
                    right_points_rt.append(right_corners[right_idx])

                    top_idx = np.where(top_ids.flatten() == id)[0][0]
                    top_points.append(top_corners[top_idx])

                    # Get object point and flip Y coordinate
                    obj_pt_orig = self.board.getChessboardCorners()[id]
                    obj_pt = obj_pt_orig.copy()
                    obj_pt[1] = self.board_height - obj_pt_orig[1]
                    obj_points_rt.append(obj_pt)

                right_points_rt = np.array(right_points_rt, dtype=np.float32)
                top_points = np.array(top_points, dtype=np.float32)
                obj_points_rt = np.array(obj_points_rt, dtype=np.float32)

                self.right_top_pairs.append({
                    'object_points': obj_points_rt,
                    'right_points': right_points_rt,
                    'top_points': top_points,
                    'timestamp': datetime.now().isoformat()
                })
                rt_collected = True
                self.get_logger().info(f'R-T pair {len(self.right_top_pairs)} collected '
                                      f'({len(common_rt)} common points)')

        if not lr_collected and not rt_collected:
            self.get_logger().warn('No valid stereo pairs detected in this frame')

        # Check if we have enough data
        min_pairs = min(len(self.left_right_pairs), len(self.right_top_pairs))
        if min_pairs >= self.max_pairs:
            self.get_logger().info(f'Maximum pairs ({self.max_pairs}) reached')
            self.run_stereo_calibration()
            
    def run_stereo_calibration(self):
        """Run dual stereo calibration: Left-Right and Right-Top"""
        self.get_logger().info('='*70)
        self.get_logger().info('RUNNING DUAL STEREO CALIBRATION')
        self.get_logger().info(f'Left-Right pairs: {len(self.left_right_pairs)}')
        self.get_logger().info(f'Right-Top pairs: {len(self.right_top_pairs)}')
        self.get_logger().info('='*70)

        # ============== CALIBRATION 1: Left-Right ===============
        self.get_logger().info('\n[1/2] Calibrating Left-Right stereo pair...')

        obj_points_lr = []
        left_points = []
        right_points = []

        for pair in self.left_right_pairs:
            obj_points_lr.append(pair['object_points'])
            left_points.append(pair['left_points'])
            right_points.append(pair['right_points'])

        image_size = (self.left_image.shape[1], self.left_image.shape[0])
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.0001)

        ret_lr, _, _, _, _, R_lr, T_lr, E_lr, F_lr = cv2.stereoCalibrate(
            obj_points_lr, left_points, right_points,
            self.left_K, self.left_D,
            self.right_K, self.right_D,
            image_size,
            criteria=criteria,
            flags=cv2.CALIB_FIX_INTRINSIC
        )

        self.get_logger().info(f'Left-Right RMS error: {ret_lr:.4f} pixels')

        if ret_lr > 1.0:
            self.get_logger().warn(f'High RMS error ({ret_lr:.4f}), consider recollecting data')
        else:
            self.get_logger().info(f'Good calibration quality (RMS < 1.0 px)')

        T_left_to_right = np.eye(4)
        T_left_to_right[:3, :3] = R_lr
        T_left_to_right[:3, 3] = T_lr.flatten()

        # ============== CALIBRATION 2: Right-Top ===============
        self.get_logger().info('\n[2/2] Calibrating Top-Right stereo pair...')

        obj_points_tr = []
        top_points = []
        right_points_tr = []

        for pair in self.right_top_pairs:
            obj_points_tr.append(pair['object_points'])
            top_points.append(pair['top_points'])
            right_points_tr.append(pair['right_points'])

        # Calculate TOP -> RIGHT (same direction as LEFT -> RIGHT)
        ret_tr, _, _, _, _, R_tr, T_tr, E_tr, F_tr = cv2.stereoCalibrate(
            obj_points_tr, top_points, right_points_tr,
            self.top_K, self.top_D,
            self.right_K, self.right_D,
            image_size,
            criteria=criteria,
            flags=cv2.CALIB_FIX_INTRINSIC
        )

        self.get_logger().info(f'Top-Right RMS error: {ret_tr:.4f} pixels')

        if ret_tr > 1.0:
            self.get_logger().warn(f'High RMS error ({ret_tr:.4f}), consider recollecting data')
        else:
            self.get_logger().info(f'Good calibration quality (RMS < 1.0 px)')

        T_top_to_right = np.eye(4)
        T_top_to_right[:3, :3] = R_tr
        T_top_to_right[:3, 3] = T_tr.flatten()

        # ============== SAVE RESULTS ===============
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        calib_file = os.path.join(self.calibration_dir, f'triple_stereo_calibration_{timestamp}.json')

        calibration_data = {
            'timestamp': datetime.now().isoformat(),
            'camera_serials': {
                'left': '419622073822',
                'right': '033422072712',
                'top': '338622070751'
            },
            'board_config': {
                'squares_x': self.squares_x,
                'squares_y': self.squares_y,
                'square_length_m': self.square_length,
                'marker_length_m': self.marker_length
            },
            'left_right_calibration': {
                'rms_error': float(ret_lr),
                'num_pairs': len(self.left_right_pairs),
                'rotation_left_to_right': R_lr.tolist(),
                'translation_left_to_right': T_lr.tolist(),
                'transform_left_to_right': T_left_to_right.tolist(),
                'essential_matrix': E_lr.tolist(),
                'fundamental_matrix': F_lr.tolist()
            },
            'top_right_calibration': {
                'rms_error': float(ret_tr),
                'num_pairs': len(self.right_top_pairs),
                'rotation_top_to_right': R_tr.tolist(),
                'translation_top_to_right': T_tr.tolist(),
                'transform_top_to_right': T_top_to_right.tolist(),
                'essential_matrix': E_tr.tolist(),
                'fundamental_matrix': F_tr.tolist()
            }
        }

        with open(calib_file, 'w') as f:
            json.dump(calibration_data, f, indent=2)

        self.get_logger().info(f'\nCalibration saved to: {calib_file}')

        # Save simplified format
        simple_file = os.path.join(self.calibration_dir, 'triple_stereo_extrinsics_latest.npz')
        np.savez(simple_file,
                 R_left_to_right=R_lr,
                 T_left_to_right=T_lr,
                 transform_left_to_right=T_left_to_right,
                 rms_error_lr=ret_lr,
                 R_top_to_right=R_tr,
                 T_top_to_right=T_tr,
                 transform_top_to_right=T_top_to_right,
                 rms_error_tr=ret_tr)

        self.get_logger().info(f'Simplified calibration saved to: {simple_file}')

        # Print summary
        self.get_logger().info('\n' + '='*70)
        self.get_logger().info('TRIPLE CAMERA STEREO CALIBRATION COMPLETE')
        self.get_logger().info('='*70)
        self.get_logger().info('\nLeft → Right:')
        self.get_logger().info(f'  Translation: {T_lr.flatten()}')
        self.get_logger().info(f'  Distance: {np.linalg.norm(T_lr):.4f} m')
        self.get_logger().info(f'  Rotation (deg): {cv2.Rodrigues(R_lr)[0].flatten() * 180/np.pi}')
        self.get_logger().info(f'  RMS Error: {ret_lr:.4f} px')
        self.get_logger().info('\nTop → Right:')
        self.get_logger().info(f'  Translation: {T_tr.flatten()}')
        self.get_logger().info(f'  Distance: {np.linalg.norm(T_tr):.4f} m')
        self.get_logger().info(f'  Rotation (deg): {cv2.Rodrigues(R_tr)[0].flatten() * 180/np.pi}')
        self.get_logger().info(f'  RMS Error: {ret_tr:.4f} px')
        self.get_logger().info('='*70)
        
def main(args=None):
    rclpy.init(args=args)
    node = CharucoStereoCalibration()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
        
if __name__ == '__main__':
    main()