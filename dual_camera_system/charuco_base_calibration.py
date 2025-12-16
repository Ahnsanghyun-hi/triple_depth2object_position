#!/usr/bin/env python3
"""
ChArUco Base Calibration Node - Dual Camera Direct Measurement
Directly measures RIGHT and TOP cameras, computes LEFT from stereo
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
from datetime import datetime
from scipy.spatial.transform import Rotation
import threading
from typing import Optional

class CharucoBaseCalibration(Node):
    def __init__(self):
        super().__init__('charuco_base_calibration')

        # Parameters
        self.declare_parameter('board_x', 0.0)
        self.declare_parameter('board_y', 0.0)
        self.declare_parameter('board_z', 0.0)
        self.declare_parameter('board_roll', 0.0)
        self.declare_parameter('board_pitch', 0.0)
        self.declare_parameter('board_yaw', 0.0)
        self.declare_parameter('num_frames_average', 5)

        # ChArUco board parameters
        self.squares_x = 4
        self.squares_y = 6
        self.square_length = 0.046  # 46mm
        self.marker_length = 0.035  # 35mm

        # Calibration directory
        self.calibration_dir = os.path.expanduser('~/ros2_ws/calibration_data')
        os.makedirs(self.calibration_dir, exist_ok=True)

        # Get board position (user input in robot frame)
        board_x = self.get_parameter('board_x').value
        board_y = self.get_parameter('board_y').value
        board_z = self.get_parameter('board_z').value
        board_roll = np.radians(self.get_parameter('board_roll').value)
        board_pitch = np.radians(self.get_parameter('board_pitch').value)
        board_yaw = np.radians(self.get_parameter('board_yaw').value)

        # T_base_board: base → board (robot frame)
        R_base_board = Rotation.from_euler('xyz', [board_roll, board_pitch, board_yaw]).as_matrix()
        self.T_base_board = np.eye(4)
        self.T_base_board[:3, :3] = R_base_board
        self.T_base_board[:3, 3] = [board_x, board_y, board_z]

        self.num_frames_average = self.get_parameter('num_frames_average').value

        # ChArUco board setup
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_length,
            self.marker_length,
            self.aruco_dict
        )
        self.charuco_detector = cv2.aruco.CharucoDetector(self.board)

        # Transform board coordinate system
        self.board_height = self.square_length * self.squares_y

        # Camera info for RIGHT and TOP
        self.right_camera_info = None
        self.right_K = None
        self.right_D = None

        self.top_camera_info = None
        self.top_K = None
        self.top_D = None

        # Image buffers
        self.right_image = None
        self.top_image = None
        self.image_lock = threading.Lock()

        # Pose estimation storage (separate for each camera)
        self.right_pose_estimations = []
        self.top_pose_estimations = []
        self.collecting = False

        # Load stereo calibration
        self.T_left_to_right = None
        self.T_top_to_right = None
        self.load_stereo_calibration()

        # ROS setup
        self.bridge = CvBridge()

        # Subscribers - RIGHT camera
        self.right_image_sub = self.create_subscription(
            Image, '/camera_right/camera/color/image_raw',
            self.right_image_callback, 10
        )
        self.right_info_sub = self.create_subscription(
            CameraInfo, '/camera_right/camera/color/camera_info',
            self.right_info_callback, 10
        )

        # Subscribers - TOP camera
        self.top_image_sub = self.create_subscription(
            Image, '/camera_top/camera/color/image_raw',
            self.top_image_callback, 10
        )
        self.top_info_sub = self.create_subscription(
            CameraInfo, '/camera_top/camera/color/camera_info',
            self.top_info_callback, 10
        )

        # Timer for processing
        self.create_timer(0.033, self.process_images)  # 30 Hz

        self.get_logger().info('='*70)
        self.get_logger().info('ChArUco Base Calibration - Dual Camera Direct Measurement')
        self.get_logger().info('RIGHT and TOP cameras measured directly, LEFT from stereo')
        self.get_logger().info(f'Board position: [{board_x:.3f}, {board_y:.3f}, {board_z:.3f}]')
        self.get_logger().info('Press SPACE to collect frames, C to compute, Q to quit')
        self.get_logger().info('='*70)

    def load_stereo_calibration(self):
        """Load stereo calibration for LEFT camera computation"""
        triple_file = os.path.join(self.calibration_dir, 'triple_stereo_extrinsics_latest.npz')
        if os.path.exists(triple_file):
            data = np.load(triple_file)
            self.T_left_to_right = data['transform_left_to_right']
            self.T_top_to_right = data['transform_top_to_right']
            self.get_logger().info('Stereo calibration loaded (for LEFT camera and validation)')
        else:
            self.get_logger().warn('No stereo calibration found!')

    def right_info_callback(self, msg):
        if self.right_camera_info is None:
            self.right_camera_info = msg
            self.right_K = np.array(msg.k).reshape(3, 3)
            self.right_D = np.array(msg.d)
            self.get_logger().info('RIGHT camera intrinsics received')

    def top_info_callback(self, msg):
        if self.top_camera_info is None:
            self.top_camera_info = msg
            self.top_K = np.array(msg.k).reshape(3, 3)
            self.top_D = np.array(msg.d)
            self.get_logger().info('TOP camera intrinsics received')

    def right_image_callback(self, msg):
        with self.image_lock:
            self.right_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def top_image_callback(self, msg):
        with self.image_lock:
            self.top_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def estimate_board_pose(self, image, K, D):
        """Detect board and estimate pose"""
        if K is None or D is None:
            return None, None, None, None

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        charuco_corners, charuco_ids, marker_corners, marker_ids = self.charuco_detector.detectBoard(gray)

        if charuco_corners is not None and len(charuco_corners) >= 4:
            # Get board's corner positions
            obj_points_original = self.board.getChessboardCorners()[charuco_ids.flatten()]

            # Transform to bottom-left origin with Y-axis upward
            # Flip Y coordinates: Y_new = board_height - Y_old
            obj_points = obj_points_original.copy()
            obj_points[:, 1] = self.board_height - obj_points_original[:, 1]

            ret, rvec, tvec = cv2.solvePnP(
                obj_points, charuco_corners,
                K, D
            )

            if ret:
                return rvec, tvec, charuco_corners, charuco_ids

        return None, None, None, None

    def process_images(self):
        """Process images from both cameras and handle user input"""
        with self.image_lock:
            if self.right_image is None or self.top_image is None:
                return
            right_img = self.right_image.copy()
            top_img = self.top_image.copy()

        # Estimate board pose for both cameras
        right_rvec, right_tvec, right_corners, right_ids = self.estimate_board_pose(
            right_img, self.right_K, self.right_D
        )
        top_rvec, top_tvec, top_corners, top_ids = self.estimate_board_pose(
            top_img, self.top_K, self.top_D
        )

        # Visualize RIGHT camera
        right_display = right_img.copy()
        if right_rvec is not None:
            cv2.aruco.drawDetectedCornersCharuco(right_display, right_corners, right_ids)
            cv2.drawFrameAxes(right_display, self.right_K, self.right_D, right_rvec, right_tvec, 0.1)
            cv2.putText(right_display, f"RIGHT: Board detected ({len(right_corners)} points)",
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            cv2.putText(right_display, "RIGHT: Board not detected", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Visualize TOP camera
        top_display = top_img.copy()
        if top_rvec is not None:
            cv2.aruco.drawDetectedCornersCharuco(top_display, top_corners, top_ids)
            cv2.drawFrameAxes(top_display, self.top_K, self.top_D, top_rvec, top_tvec, 0.1)
            cv2.putText(top_display, f"TOP: Board detected ({len(top_corners)} points)",
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            cv2.putText(top_display, "TOP: Board not detected", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Combine displays side by side
        combined = np.hstack([right_display, top_display])

        # Add collection status
        if self.collecting:
            status_text = f"COLLECTING: RIGHT {len(self.right_pose_estimations)}/{self.num_frames_average}, TOP {len(self.top_pose_estimations)}/{self.num_frames_average}"
            cv2.putText(combined, status_text, (10, combined.shape[0] - 20),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        cv2.imshow('ChArUco Base Calibration - RIGHT (left) | TOP (right)', combined)

        # Handle collecting
        if self.collecting:
            # Collect RIGHT camera pose
            if right_rvec is not None and len(self.right_pose_estimations) < self.num_frames_average:
                R_cam_board, _ = cv2.Rodrigues(right_rvec)
                T_cam_board = np.eye(4)
                T_cam_board[:3, :3] = R_cam_board
                T_cam_board[:3, 3] = right_tvec.flatten()

                self.right_pose_estimations.append({
                    'rvec': right_rvec.copy(),
                    'tvec': right_tvec.copy(),
                    'T_cam_board': T_cam_board.copy(),
                    'num_points': len(right_corners)
                })

                self.get_logger().info(f'RIGHT: Collected frame {len(self.right_pose_estimations)}/{self.num_frames_average}')

            # Collect TOP camera pose
            if top_rvec is not None and len(self.top_pose_estimations) < self.num_frames_average:
                R_cam_board, _ = cv2.Rodrigues(top_rvec)
                T_cam_board = np.eye(4)
                T_cam_board[:3, :3] = R_cam_board
                T_cam_board[:3, 3] = top_tvec.flatten()

                self.top_pose_estimations.append({
                    'rvec': top_rvec.copy(),
                    'tvec': top_tvec.copy(),
                    'T_cam_board': T_cam_board.copy(),
                    'num_points': len(top_corners)
                })

                self.get_logger().info(f'TOP: Collected frame {len(self.top_pose_estimations)}/{self.num_frames_average}')

            # Auto-compute when both cameras have enough frames
            if (len(self.right_pose_estimations) >= self.num_frames_average and
                len(self.top_pose_estimations) >= self.num_frames_average):
                self.collecting = False
                self.compute_calibration()

        # Keyboard input
        key = cv2.waitKey(1) & 0xFF

        if key == ord(' '):  # Space - start collecting
            if right_rvec is not None and top_rvec is not None:
                self.collecting = True
                self.right_pose_estimations = []
                self.top_pose_estimations = []
                self.get_logger().info('Starting frame collection for RIGHT and TOP cameras...')
            else:
                self.get_logger().warn('Board not detected in one or both cameras!')

        elif key == ord('c'):  # C - compute
            if len(self.right_pose_estimations) > 0 and len(self.top_pose_estimations) > 0:
                self.compute_calibration()
            else:
                self.get_logger().warn('No poses collected for one or both cameras')

        elif key == ord('q'):  # Q - quit
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def robust_average_poses(self, poses):
        """Compute robust average of multiple pose estimations"""
        # Extract all translations
        translations = np.array([p['tvec'].flatten() for p in poses])

        # Extract all rotations as quaternions for averaging
        quaternions = []
        for p in poses:
            R, _ = cv2.Rodrigues(p['rvec'])
            q = Rotation.from_matrix(R).as_quat()
            quaternions.append(q)
        quaternions = np.array(quaternions)

        # Robust averaging using median for translation
        avg_translation = np.median(translations, axis=0)

        # Average quaternions (simple mean and renormalize)
        avg_quat = np.mean(quaternions, axis=0)
        avg_quat = avg_quat / np.linalg.norm(avg_quat)

        # Convert back to rotation matrix
        avg_rotation = Rotation.from_quat(avg_quat).as_matrix()

        # Build average transformation
        T_avg = np.eye(4)
        T_avg[:3, :3] = avg_rotation
        T_avg[:3, 3] = avg_translation

        return T_avg

    def compute_calibration(self):
        """Compute camera positions - RIGHT and TOP directly, LEFT from stereo"""
        if len(self.right_pose_estimations) == 0 or len(self.top_pose_estimations) == 0:
            self.get_logger().warn('Need poses from both RIGHT and TOP cameras')
            return

        self.get_logger().info('\n' + '='*70)
        self.get_logger().info(f'COMPUTING CALIBRATION')
        self.get_logger().info(f'RIGHT: {len(self.right_pose_estimations)} poses, TOP: {len(self.top_pose_estimations)} poses')
        self.get_logger().info('='*70)

        # Compute RIGHT camera position (direct measurement)
        T_right_board_avg = self.robust_average_poses(self.right_pose_estimations)
        T_board_right = np.linalg.inv(T_right_board_avg)
        T_base_to_right = self.T_base_board @ T_board_right

        pos_right = T_base_to_right[:3, 3]
        rot_right = Rotation.from_matrix(T_base_to_right[:3, :3])
        euler_right = rot_right.as_euler('xyz', degrees=True)

        self.get_logger().info(f'RIGHT camera (direct): [{pos_right[0]:.3f}, {pos_right[1]:.3f}, {pos_right[2]:.3f}] m')
        self.get_logger().info(f'RIGHT orientation: [R:{euler_right[0]:.1f}, P:{euler_right[1]:.1f}, Y:{euler_right[2]:.1f}] deg')

        # Compute TOP camera position (direct measurement)
        T_top_board_avg = self.robust_average_poses(self.top_pose_estimations)
        T_board_top = np.linalg.inv(T_top_board_avg)
        T_base_to_top = self.T_base_board @ T_board_top

        pos_top = T_base_to_top[:3, 3]
        rot_top = Rotation.from_matrix(T_base_to_top[:3, :3])
        euler_top = rot_top.as_euler('xyz', degrees=True)

        self.get_logger().info(f'TOP camera (direct): [{pos_top[0]:.3f}, {pos_top[1]:.3f}, {pos_top[2]:.3f}] m')
        self.get_logger().info(f'TOP orientation: [R:{euler_top[0]:.1f}, P:{euler_top[1]:.1f}, Y:{euler_top[2]:.1f}] deg')

        # Compute LEFT camera from stereo calibration
        T_base_to_left = None
        if self.T_left_to_right is not None:
            T_right_to_left = np.linalg.inv(self.T_left_to_right)
            T_base_to_left = T_base_to_right @ T_right_to_left
            pos_left = T_base_to_left[:3, 3]
            rot_left = Rotation.from_matrix(T_base_to_left[:3, :3])
            euler_left = rot_left.as_euler('xyz', degrees=True)
            self.get_logger().info(f'LEFT camera (from stereo): [{pos_left[0]:.3f}, {pos_left[1]:.3f}, {pos_left[2]:.3f}] m')
            self.get_logger().info(f'LEFT orientation: [R:{euler_left[0]:.1f}, P:{euler_left[1]:.1f}, Y:{euler_left[2]:.1f}] deg')

        # Validation: Compare direct TOP measurement with stereo-based calculation
        if self.T_top_to_right is not None:
            T_right_to_top_stereo = np.linalg.inv(self.T_top_to_right)
            T_base_to_top_stereo = T_base_to_right @ T_right_to_top_stereo
            pos_top_stereo = T_base_to_top_stereo[:3, 3]

            error = np.linalg.norm(pos_top - pos_top_stereo)
            self.get_logger().info(f'\nValidation: TOP direct vs stereo error = {error*1000:.1f} mm')
            if error > 0.05:  # 5cm threshold
                self.get_logger().warn(f'Large discrepancy detected! Check calibration quality.')

        # Display baselines
        baseline_lr = np.linalg.norm(pos_right - pos_left) if T_base_to_left is not None else 0
        baseline_rt = np.linalg.norm(pos_right - pos_top)
        self.get_logger().info(f'Baseline Left-Right: {baseline_lr:.3f} m')
        self.get_logger().info(f'Baseline Right-Top: {baseline_rt:.3f} m')

        self.get_logger().info('='*70)

        # Save results
        self.save_calibration(T_base_to_right, T_base_to_top, T_base_to_left)

    def save_calibration(self, T_right, T_top, T_left):
        """Save calibration results in both NPZ and JSON formats"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        # Save detailed JSON file
        calib_file = os.path.join(self.calibration_dir, f'triple_base_calibration_{timestamp}.json')

        import json

        def transform_to_dict(T, name):
            if T is None:
                return None
            pos = T[:3, 3]
            rot = Rotation.from_matrix(T[:3, :3])
            euler = rot.as_euler('xyz', degrees=True)
            quat = rot.as_quat()
            return {
                'transform': T.tolist(),
                'position': {'x': float(pos[0]), 'y': float(pos[1]), 'z': float(pos[2])},
                'quaternion_xyzw': quat.tolist(),
                'euler_deg': euler.tolist()
            }

        calibration_data = {
            'timestamp': datetime.now().isoformat(),
            'num_frames_right': len(self.right_pose_estimations),
            'num_frames_top': len(self.top_pose_estimations),
            'measurement_method': {
                'right': 'direct',
                'top': 'direct',
                'left': 'stereo'
            },
            'board_config': {
                'squares_x': self.squares_x,
                'squares_y': self.squares_y,
                'square_length_m': self.square_length,
                'marker_length_m': self.marker_length
            },
            'board_pose_in_base': {
                'transform': self.T_base_board.tolist(),
                'position': self.T_base_board[:3, 3].tolist(),
                'euler_deg': Rotation.from_matrix(self.T_base_board[:3, :3]).as_euler('xyz', degrees=True).tolist()
            },
            'right_camera': transform_to_dict(T_right, 'right'),
            'top_camera': transform_to_dict(T_top, 'top')
        }

        # Add left if available
        if T_left is not None:
            calibration_data['left_camera'] = transform_to_dict(T_left, 'left')

        with open(calib_file, 'w') as f:
            json.dump(calibration_data, f, indent=2)

        self.get_logger().info(f'Detailed calibration saved to: {calib_file}')

        # Save simplified NPZ format for easy loading
        simple_file = os.path.join(self.calibration_dir, 'triple_base_to_cameras_latest.npz')
        save_dict = {
            'T_base_to_right': T_right,
            'T_base_to_top': T_top,
            'T_base_board': self.T_base_board,
            'T_top_to_right': self.T_top_to_right
        }

        if T_left is not None:
            save_dict['T_base_to_left'] = T_left
            save_dict['T_left_to_right'] = self.T_left_to_right

        np.savez(simple_file, **save_dict)
        self.get_logger().info(f'Simplified calibration saved to: {simple_file}')

def main(args=None):
    rclpy.init(args=args)
    node = CharucoBaseCalibration()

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
