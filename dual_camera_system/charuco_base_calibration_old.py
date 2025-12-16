#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
import json
from datetime import datetime
import threading
from scipy.spatial.transform import Rotation

class CharucoBaseCalibration(Node):
    def __init__(self):
        super().__init__('charuco_base_calibration')
        
        # Parameters
        self.declare_parameter('squares_x', 4)
        self.declare_parameter('squares_y', 6)
        self.declare_parameter('square_length', 0.046)  # 46mm in meters
        self.declare_parameter('marker_length', 0.035)  # 35mm in meters
        self.declare_parameter('calibration_dir', '/home/orin/ros2_ws/calibration_data')
        self.declare_parameter('num_frames_average', 5)  # Frames to average for robust estimation
        
        # Board position in base frame (user must measure and set these)
        self.declare_parameter('board_x', 0.5637134)  # X position in base frame (meters)
        self.declare_parameter('board_y', -0.1516032)  # Y position in base frame (meters)
        self.declare_parameter('board_z', 0.1560714)  # Z position in base frame (meters)
        self.declare_parameter('board_roll', 0.0)  # Roll in degrees
        self.declare_parameter('board_pitch', 0.0)  # Pitch in degrees
        self.declare_parameter('board_yaw', 0.0)  # Yaw in degrees
        
        # Get parameters
        self.squares_x = self.get_parameter('squares_x').value
        self.squares_y = self.get_parameter('squares_y').value
        self.square_length = self.get_parameter('square_length').value
        self.marker_length = self.get_parameter('marker_length').value
        self.calibration_dir = self.get_parameter('calibration_dir').value
        self.num_frames_average = self.get_parameter('num_frames_average').value
        
        # Get board pose in base frame
        board_x = self.get_parameter('board_x').value
        board_y = self.get_parameter('board_y').value
        board_z = self.get_parameter('board_z').value
        board_roll = np.radians(self.get_parameter('board_roll').value)
        board_pitch = np.radians(self.get_parameter('board_pitch').value)
        board_yaw = np.radians(self.get_parameter('board_yaw').value)
        
        # Construct T_base_board transformation matrix
        # User input is already in robot coordinate frame
        R_base_board = Rotation.from_euler('xyz', [board_roll, board_pitch, board_yaw]).as_matrix()
        self.T_base_board = np.eye(4)
        self.T_base_board[:3, :3] = R_base_board
        self.T_base_board[:3, 3] = [board_x, board_y, board_z]

        self.get_logger().info(f'Board position in base frame: [{board_x:.3f}, {board_y:.3f}, {board_z:.3f}]')
        self.get_logger().info(f'Board orientation (deg): [R:{np.degrees(board_roll):.1f}, '
                              f'P:{np.degrees(board_pitch):.1f}, Y:{np.degrees(board_yaw):.1f}]')
        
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
        
        # Camera intrinsics
        self.camera_info = None
        self.K = None
        self.D = None
        
        # Image buffer
        self.current_image = None
        self.image_lock = threading.Lock()
        
        # Pose estimation storage
        self.pose_estimations = []
        self.collecting = False

        self.get_logger().info('='*70)
        self.get_logger().info('NODE INITIALIZED: pose_estimations cleared')
        self.get_logger().info(f'NODE INITIALIZED: len(pose_estimations) = {len(self.pose_estimations)}')
        self.get_logger().info('='*70)

        # Transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Load stereo calibration if available
        self.T_left_to_right = None
        self.T_right_to_top = None
        self.load_stereo_calibration()

        # ROS setup
        self.bridge = CvBridge()

        # Subscribers (now using RIGHT camera as reference)
        self.image_sub = self.create_subscription(
            Image, '/camera_right/camera/color/image_raw',
            self.image_callback, 10
        )
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera_right/camera/color/camera_info',
            self.info_callback, 10
        )
        
        # Timer for processing
        self.create_timer(0.033, self.process_image)  # 30 Hz
        
        self.get_logger().info('ChArUco Base Calibration Node started')
        self.get_logger().info('Press SPACE to start collecting frames, C to compute calibration, Q to quit')
        
    def load_stereo_calibration(self):
        """Load previously computed triple stereo calibration"""
        # Stereo calibration은 optical frame 그대로 사용
        # (카메라 간 상대 위치는 optical frame에서 유지)

        # Try to load triple camera calibration first
        triple_file = os.path.join(self.calibration_dir, 'triple_stereo_extrinsics_latest.npz')
        if os.path.exists(triple_file):
            data = np.load(triple_file)
            self.T_left_to_right = data['transform_left_to_right']
            self.T_right_to_top = data['transform_right_to_top']

            self.get_logger().info('Triple camera stereo calibration loaded successfully')
            self.get_logger().info(f'T_left_to_right (optical): {self.T_left_to_right[:3, 3]}')
            self.get_logger().info(f'T_right_to_top (optical): {self.T_right_to_top[:3, 3]}')
            self.get_logger().info('Left → Right → Top chain established (in optical frame)')
        else:
            # Fallback to old dual camera calibration
            stereo_file = os.path.join(self.calibration_dir, 'stereo_extrinsics_latest.npz')
            if os.path.exists(stereo_file):
                data = np.load(stereo_file)
                self.T_left_to_right = data['transform_left_to_right']
                self.get_logger().warn('Only dual camera calibration found. Run triple stereo calibration for full 3-camera support.')
            else:
                self.get_logger().error('No stereo calibration found. Run stereo calibration first!')
                self.get_logger().error('Expected file: ' + triple_file)
            
    def info_callback(self, msg):
        if self.camera_info is None:
            self.camera_info = msg
            self.K = np.array(msg.k).reshape(3, 3)
            self.D = np.array(msg.d)
            self.get_logger().info(f'Camera intrinsics received')
            
    def image_callback(self, msg):
        with self.image_lock:
            self.current_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
    def estimate_board_pose(self, image):
        """Estimate ChArUco board pose using PnP"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        # Direct ChArUco detection using the new API
        charuco_corners, charuco_ids, marker_corners, marker_ids = self.charuco_detector.detectBoard(gray)

        if charuco_corners is not None and len(charuco_corners) >= 4:
            # Estimate pose using cv2.solvePnP
            obj_points = self.board.getChessboardCorners()[charuco_ids.flatten()]
            ret, rvec, tvec = cv2.solvePnP(
                obj_points, charuco_corners,
                self.K, self.D
            )

            if ret:
                return rvec, tvec, charuco_corners, charuco_ids
                    
        return None, None, None, None
        
    def process_image(self):
        with self.image_lock:
            if self.current_image is None or self.K is None:
                # Show waiting screen if no image received yet
                if self.K is None:
                    waiting_img = np.zeros((480, 640, 3), dtype=np.uint8)
                    cv2.putText(waiting_img, "Waiting for camera info...", (50, 240),
                               cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                    cv2.imshow('ChArUco Base Calibration', waiting_img)
                    cv2.waitKey(1)
                elif self.current_image is None:
                    waiting_img = np.zeros((480, 640, 3), dtype=np.uint8)
                    cv2.putText(waiting_img, "Waiting for camera image...", (50, 240),
                               cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                    cv2.imshow('ChArUco Base Calibration', waiting_img)
                    cv2.waitKey(1)
                return
            image = self.current_image.copy()
            
        # Estimate board pose
        rvec, tvec, corners, ids = self.estimate_board_pose(image)
        
        # Visualize
        display = image.copy()
        
        if rvec is not None:
            # Draw detected corners
            cv2.aruco.drawDetectedCornersCharuco(display, corners, ids)

            # Draw coordinate axes with flipped Y and Z for robot coordinate system
            # Convert rvec to rotation matrix
            R_cam_board_opencv, _ = cv2.Rodrigues(rvec)

            # Apply Y/Z flip to show robot coordinate frame
            T_flip_viz = np.eye(3)
            T_flip_viz[1, 1] = -1  # Flip Y
            T_flip_viz[2, 2] = -1  # Flip Z
            R_cam_board_robot = R_cam_board_opencv @ T_flip_viz

            # Convert back to rvec
            rvec_robot, _ = cv2.Rodrigues(R_cam_board_robot)

            # Draw axes in robot coordinate frame
            cv2.drawFrameAxes(display, self.K, self.D, rvec_robot, tvec, 0.1)
            
            # Convert to transformation matrix
            R_cam_board, _ = cv2.Rodrigues(rvec)
            T_cam_board_optical = np.eye(4)
            T_cam_board_optical[:3, :3] = R_cam_board
            T_cam_board_optical[:3, 3] = tvec.flatten()

            # Visualization에서 사용한 것과 동일한 변환 적용
            # Board의 Y/Z축을 flip하여 robot 좌표계와 align
            T_flip = np.eye(4)
            T_flip[1, 1] = -1  # Flip Y
            T_flip[2, 2] = -1  # Flip Z

            # T_cam_optical → board_robot
            T_cam_optical_to_board_robot = T_cam_board_optical @ T_flip

            # Debug: Print transformation before and after conversion
            if self.collecting and len(self.pose_estimations) == 0:
                self.get_logger().info(f'DEBUG: T_cam_board (optical): {T_cam_board_optical[:3, 3]}')
                self.get_logger().info(f'DEBUG: T_cam → board_robot: {T_cam_optical_to_board_robot[:3, 3]}')

            # If collecting, store the pose
            if self.collecting and len(self.pose_estimations) < self.num_frames_average:
                self.pose_estimations.append({
                    'rvec': rvec.copy(),
                    'tvec': tvec.copy(),
                    'T_cam_board': T_cam_optical_to_board_robot.copy(),  # Camera optical → board robot
                    'num_points': len(corners)
                })

                self.get_logger().info(f'COLLECTING: Frame {len(self.pose_estimations)}/{self.num_frames_average} stored')
                self.get_logger().info(f'COLLECTING: T_cam_board stored = {T_cam_optical_to_board_robot[:3, 3]}')

                status = f"Collecting: {len(self.pose_estimations)}/{self.num_frames_average}"
                cv2.putText(display, status, (10, 30),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                
                if len(self.pose_estimations) >= self.num_frames_average:
                    self.collecting = False
                    self.compute_calibration()
            else:
                cv2.putText(display, f"Board detected ({len(corners)} points)", (10, 30),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            cv2.putText(display, "Board not detected", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            
        cv2.imshow('ChArUco Base Calibration', display)
        
        key = cv2.waitKey(1) & 0xFF
        
        if key == ord(' '):  # Space - start collecting
            if rvec is not None:
                self.collecting = True
                self.pose_estimations = []
                self.get_logger().info('='*70)
                self.get_logger().info('SPACE PRESSED: Starting frame collection...')
                self.get_logger().info(f'SPACE PRESSED: pose_estimations cleared, len = {len(self.pose_estimations)}')
                self.get_logger().info(f'SPACE PRESSED: collecting = {self.collecting}')
                self.get_logger().info('='*70)
            else:
                self.get_logger().warn('Board not detected, cannot start collection')
                
        elif key == ord('c'):  # C - compute calibration
            if len(self.pose_estimations) > 0:
                self.compute_calibration()
            else:
                self.get_logger().warn('No poses collected yet')
                
        elif key == ord('q'):  # Q - quit
            cv2.destroyAllWindows()
            rclpy.shutdown()
            
    def robust_average_poses(self, poses):
        """Compute robust average of multiple pose estimations"""
        self.get_logger().info(f'robust_average_poses: Averaging {len(poses)} poses')

        # Extract all transformations (already in robot frame from storage)
        translations = np.array([p['T_cam_board'][:3, 3] for p in poses])
        self.get_logger().info(f'Translations shape: {translations.shape}')

        # Extract all rotations as quaternions for averaging
        quaternions = []
        for i, p in enumerate(poses):
            R = p['T_cam_board'][:3, :3]
            self.get_logger().info(f'Pose {i} R shape: {R.shape}')
            self.get_logger().info(f'Pose {i} R:\n{R}')
            q = Rotation.from_matrix(R).as_quat()
            quaternions.append(q)
        quaternions = np.array(quaternions)

        # Robust averaging using median for translation
        avg_translation = np.median(translations, axis=0)
        self.get_logger().info(f'Average translation: {avg_translation}')

        # Average quaternions (simple mean and renormalize)
        avg_quat = np.mean(quaternions, axis=0)
        avg_quat = avg_quat / np.linalg.norm(avg_quat)
        self.get_logger().info(f'Average quaternion: {avg_quat}')

        # Convert back to rotation matrix
        avg_rotation = Rotation.from_quat(avg_quat).as_matrix()
        self.get_logger().info(f'Average rotation shape: {avg_rotation.shape}')
        self.get_logger().info(f'Average rotation:\n{avg_rotation}')

        # Build average transformation
        T_avg = np.eye(4)
        T_avg[:3, :3] = avg_rotation
        T_avg[:3, 3] = avg_translation

        self.get_logger().info(f'T_avg final:\n{T_avg}')
        self.get_logger().info(f'T_avg[3,:] = {T_avg[3,:]}')  # Should be [0, 0, 0, 1]

        return T_avg
        
    def compute_calibration(self):
        """Compute final calibration from collected poses (RIGHT camera as reference)"""
        if len(self.pose_estimations) == 0:
            self.get_logger().error('No poses collected')
            return

        self.get_logger().info(f'Computing calibration from {len(self.pose_estimations)} poses...')
        self.get_logger().info('Using RIGHT camera as reference')

        # Compute robust average of T_right_board (right camera to board)
        T_right_board_avg = self.robust_average_poses(self.pose_estimations)

        self.get_logger().info('\n' + '='*70)
        self.get_logger().info('BOARD COORDINATE SYSTEM DEBUG')
        self.get_logger().info('='*70)
        self.get_logger().info(f'T_base_board (user input):')
        self.get_logger().info(f'{self.T_base_board}')
        self.get_logger().info(f'T_base_board translation: {self.T_base_board[:3, 3]}')
        self.get_logger().info('')
        self.get_logger().info(f'T_top_board_avg (measured by camera):')
        self.get_logger().info(f'{T_top_board_avg}')
        self.get_logger().info(f'T_top_board translation: {T_top_board_avg[:3, 3]}')

        # T_top_board_avg는 cam_optical → board_robot
        # Inverse: board_robot → cam_optical
        T_board_to_cam_optical = np.linalg.inv(T_top_board_avg)
        self.get_logger().info('')
        self.get_logger().info(f'T_board_robot → cam_optical (inverse):')
        self.get_logger().info(f'{T_board_to_cam_optical}')
        self.get_logger().info(f'Translation: {T_board_to_cam_optical[:3, 3]}')

        # Camera optical → robot 변환
        T_cam_optical_to_robot = np.array([
            [0,  0,  1, 0],  # X_robot = Z_optical
            [-1, 0,  0, 0],  # Y_robot = -X_optical
            [0, -1,  0, 0],  # Z_robot = -Y_optical
            [0,  0,  0, 1]
        ], dtype=float)

        # board_robot → cam_robot
        T_board_to_cam_robot = T_board_to_cam_optical @ T_cam_optical_to_robot
        self.get_logger().info('')
        self.get_logger().info(f'T_board_robot → cam_robot:')
        self.get_logger().info(f'Translation: {T_board_to_cam_robot[:3, 3]}')

        # Compute T_base_cam_top = T_base_board @ T_board_cam
        T_base_cam_top = self.T_base_board @ T_board_to_cam_robot
        self.get_logger().info('')
        self.get_logger().info(f'T_base_cam_top = T_base_board @ T_board_cam:')
        self.get_logger().info(f'{T_base_cam_top}')
        self.get_logger().info(f'T_base_cam_top translation: {T_base_cam_top[:3, 3]}')
        self.get_logger().info('='*70)

        # Compute other cameras using stereo chain: Left ← Right ← Top
        T_base_cam_left = None
        T_base_cam_right = None

        if self.T_right_to_top is not None and self.T_left_to_right is not None:
            # TEST: Stereo를 board와 동일한 좌표계로 가정 (board_robot frame)
            # Base calibration에서 board_robot을 사용했으므로
            # Stereo도 같은 좌표계일 수 있음

            self.get_logger().info('\n' + '='*70)
            self.get_logger().info('STEREO CHAIN - ASSUMING BOARD_ROBOT FRAME')
            self.get_logger().info('='*70)

            # Stereo를 그대로 적용 (board_robot frame 가정)
            T_top_right = np.linalg.inv(self.T_right_to_top)
            T_base_cam_right = T_base_cam_top @ T_top_right

            T_right_left = np.linalg.inv(self.T_left_to_right)
            T_base_cam_left = T_base_cam_right @ T_right_left

            self.get_logger().info(f'T_right_to_top (stereo): {self.T_right_to_top[:3, 3]}')
            self.get_logger().info(f'T_left_to_right (stereo): {self.T_left_to_right[:3, 3]}')
            self.get_logger().info(f'T_base_cam_right: {T_base_cam_right[:3, 3]}')
            self.get_logger().info(f'T_base_cam_left: {T_base_cam_left[:3, 3]}')
            self.get_logger().info('='*70)

            self.get_logger().info('\n' + '='*70)
            self.get_logger().info('FINAL CAMERA POSITIONS IN BASE FRAME')
            self.get_logger().info('='*70)
            self.get_logger().info(f'Top:   {T_base_cam_top[:3, 3]}')
            self.get_logger().info(f'Right: {T_base_cam_right[:3, 3]}')
            self.get_logger().info(f'Left:  {T_base_cam_left[:3, 3]}')
            self.get_logger().info('='*70)

            self.get_logger().info('Computed all three camera transforms from Top camera reference')
        else:
            self.get_logger().warn('Stereo calibration incomplete. Only Top camera transform available.')
            self.get_logger().warn('Run triple stereo calibration to get all camera transforms.')
            
        # Save calibration results
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        calib_file = os.path.join(self.calibration_dir, f'triple_base_calibration_{timestamp}.json')

        # Extract position and orientation for top camera
        pos_top = T_base_cam_top[:3, 3]
        rot_top = Rotation.from_matrix(T_base_cam_top[:3, :3])
        euler_top = rot_top.as_euler('xyz', degrees=True)
        quat_top = rot_top.as_quat()

        calibration_data = {
            'timestamp': datetime.now().isoformat(),
            'reference_camera': 'top',
            'num_frames_averaged': len(self.pose_estimations),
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
            'board_pose_in_base': {
                'transform': self.T_base_board.tolist(),
                'position': self.T_base_board[:3, 3].tolist(),
                'euler_deg': Rotation.from_matrix(self.T_base_board[:3, :3]).as_euler('xyz', degrees=True).tolist()
            },
            'top_camera': {
                'transform_base_to_camera': T_base_cam_top.tolist(),
                'position': pos_top.tolist(),
                'quaternion_xyzw': quat_top.tolist(),
                'euler_deg': euler_top.tolist()
            }
        }

        # Add left and right cameras if available
        if T_base_cam_left is not None:
            pos_left = T_base_cam_left[:3, 3]
            rot_left = Rotation.from_matrix(T_base_cam_left[:3, :3])
            euler_left = rot_left.as_euler('xyz', degrees=True)
            quat_left = rot_left.as_quat()

            calibration_data['left_camera'] = {
                'transform_base_to_camera': T_base_cam_left.tolist(),
                'position': pos_left.tolist(),
                'quaternion_xyzw': quat_left.tolist(),
                'euler_deg': euler_left.tolist()
            }

        if T_base_cam_right is not None:
            pos_right = T_base_cam_right[:3, 3]
            rot_right = Rotation.from_matrix(T_base_cam_right[:3, :3])
            euler_right = rot_right.as_euler('xyz', degrees=True)
            quat_right = rot_right.as_quat()

            calibration_data['right_camera'] = {
                'transform_base_to_camera': T_base_cam_right.tolist(),
                'position': pos_right.tolist(),
                'quaternion_xyzw': quat_right.tolist(),
                'euler_deg': euler_right.tolist()
            }
            
        with open(calib_file, 'w') as f:
            json.dump(calibration_data, f, indent=2)

        self.get_logger().info(f'Calibration saved to: {calib_file}')

        # Save simplified format
        simple_file = os.path.join(self.calibration_dir, 'triple_base_to_cameras_latest.npz')
        save_dict = {
            'T_base_to_top': T_base_cam_top,
            'T_base_board': self.T_base_board
        }
        if T_base_cam_left is not None:
            save_dict['T_base_to_left'] = T_base_cam_left
        if T_base_cam_right is not None:
            save_dict['T_base_to_right'] = T_base_cam_right
        if self.T_left_to_right is not None:
            save_dict['T_left_to_right'] = self.T_left_to_right
        if self.T_right_to_top is not None:
            save_dict['T_right_to_top'] = self.T_right_to_top

        np.savez(simple_file, **save_dict)
        self.get_logger().info(f'Simplified calibration saved to: {simple_file}')

        # Print summary
        self.get_logger().info('='*70)
        self.get_logger().info('TRIPLE CAMERA BASE CALIBRATION COMPLETE')
        self.get_logger().info('='*70)
        self.get_logger().info(f'Top camera position: [{pos_top[0]:.3f}, {pos_top[1]:.3f}, {pos_top[2]:.3f}] m')
        self.get_logger().info(f'Top camera orientation: [R:{euler_top[0]:.1f}, P:{euler_top[1]:.1f}, Y:{euler_top[2]:.1f}] deg')

        if T_base_cam_left is not None:
            self.get_logger().info(f'Left camera position: [{pos_left[0]:.3f}, {pos_left[1]:.3f}, {pos_left[2]:.3f}] m')
            self.get_logger().info(f'Left camera orientation: [R:{euler_left[0]:.1f}, P:{euler_left[1]:.1f}, Y:{euler_left[2]:.1f}] deg')

        if T_base_cam_right is not None:
            self.get_logger().info(f'Right camera position: [{pos_right[0]:.3f}, {pos_right[1]:.3f}, {pos_right[2]:.3f}] m')
            self.get_logger().info(f'Right camera orientation: [R:{euler_right[0]:.1f}, P:{euler_right[1]:.1f}, Y:{euler_right[2]:.1f}] deg')

        if T_base_cam_left is not None and T_base_cam_right is not None:
            baseline_lr = np.linalg.norm(pos_right - pos_left)
            baseline_rt = np.linalg.norm(pos_top - pos_right)
            self.get_logger().info(f'Left-Right baseline: {baseline_lr:.3f} m')
            self.get_logger().info(f'Right-Top baseline: {baseline_rt:.3f} m')

        self.get_logger().info('='*70)

        # Broadcast transforms
        self.broadcast_transforms(T_base_cam_top, T_base_cam_left, T_base_cam_right)
        
    def broadcast_transforms(self, T_base_top, T_base_left=None, T_base_right=None):
        """Broadcast the calibrated transforms for all three cameras"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'

        # Top camera transform
        t.child_frame_id = 'camera_top_calibrated'
        t.transform.translation.x = T_base_top[0, 3]
        t.transform.translation.y = T_base_top[1, 3]
        t.transform.translation.z = T_base_top[2, 3]

        q = Rotation.from_matrix(T_base_top[:3, :3]).as_quat()
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)

        # Left camera transform if available
        if T_base_left is not None:
            t.child_frame_id = 'camera_left_calibrated'
            t.transform.translation.x = T_base_left[0, 3]
            t.transform.translation.y = T_base_left[1, 3]
            t.transform.translation.z = T_base_left[2, 3]

            q = Rotation.from_matrix(T_base_left[:3, :3]).as_quat()
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]

            self.tf_broadcaster.sendTransform(t)

        # Right camera transform if available
        if T_base_right is not None:
            t.child_frame_id = 'camera_right_calibrated'
            t.transform.translation.x = T_base_right[0, 3]
            t.transform.translation.y = T_base_right[1, 3]
            t.transform.translation.z = T_base_right[2, 3]

            q = Rotation.from_matrix(T_base_right[:3, :3]).as_quat()
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]

            self.tf_broadcaster.sendTransform(t)
            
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