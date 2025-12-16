#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
import numpy as np
import yaml
import os
import time
import threading
from ament_index_python.packages import get_package_share_directory

# CuPy for GPU acceleration
try:
    import cupy as cp
    CUPY_AVAILABLE = True
except ImportError:
    CUPY_AVAILABLE = False
    print("Warning: CuPy not available, falling back to CPU processing")


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class PointCloudMerger(Node):
    def __init__(self):
        super().__init__('pointcloud_merger')

        # 구독용 QoS: 현재 토픽이 RELIABLE로 퍼블리시되고 있으므로 맞춤
        self.sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )
        # 발행용 QoS: 시각화에 유리하도록 BestEffort
        self.pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # 캘리브레이션 로드
        self.load_calibration()

        # 메시지 버퍼(메시지 자체만 저장) - Triple camera
        self.left_msg = None
        self.right_msg = None
        self.top_msg = None
        self.buf_lock = threading.Lock()

        # 구독 - LEFT, RIGHT, TOP cameras
        self.left_pc_sub = self.create_subscription(
            PointCloud2, '/camera_left/camera/depth/color/points',
            self.left_pc_callback, qos_profile=self.sub_qos
        )
        self.right_pc_sub = self.create_subscription(
            PointCloud2, '/camera_right/camera/depth/color/points',
            self.right_pc_callback, qos_profile=self.sub_qos
        )
        self.top_pc_sub = self.create_subscription(
            PointCloud2, '/camera_top/camera/depth/color/points',
            self.top_pc_callback, qos_profile=self.sub_qos
        )

        # 발행
        self.filtered_pc_pub = self.create_publisher(
            PointCloud2, '/filtered_pointcloud', qos_profile=self.pub_qos
        )

        # 파라미터(성능/품질 트레이드오프)
        self.voxel_size = 0.001       # 1 cm 그리드(속도↑). 더 촘촘히 원하면 0.005
        self.random_cap_n = None     # e.g., 80000 (상한), 기본 None
        self.sync_tolerance = 0.30   # 좌우 프레임 타임스탬프 허용 편차(초)
        self.max_age = 0.50          # 오래된 프레임 버리기(초)

        # 통합 타이머 (10Hz)
        self.merge_timer = self.create_timer(0.1, self.merge_clouds)

        # GPU 가속 설정 - Triple camera
        self.use_gpu = CUPY_AVAILABLE
        if self.use_gpu:
            # 변환 행렬을 GPU 메모리에 미리 올려놓기
            self.left_R_gpu = cp.asarray(self.left_transform[:3, :3].astype(np.float32))
            self.left_t_gpu = cp.asarray(self.left_transform[:3, 3].astype(np.float32))
            self.right_R_gpu = cp.asarray(self.right_transform[:3, :3].astype(np.float32))
            self.right_t_gpu = cp.asarray(self.right_transform[:3, 3].astype(np.float32))
            self.top_R_gpu = cp.asarray(self.top_transform[:3, :3].astype(np.float32))
            self.top_t_gpu = cp.asarray(self.top_transform[:3, 3].astype(np.float32))

        self.get_logger().info('PointCloud Merger initialized (Triple Camera System)')
        self.get_logger().info(f'GPU Acceleration: {self.use_gpu}')
        self.get_logger().info(f'Left camera position:  {self.left_transform[:3,3]}')
        self.get_logger().info(f'Right camera position: {self.right_transform[:3,3]}')
        self.get_logger().info(f'Top camera position:   {self.top_transform[:3,3]}')

    def load_calibration(self):
        """Load ChArUco calibration results (Triple camera system)"""
        try:
            # Load ChArUco calibration results
            calib_dir = '/home/orin/ros2_ws/calibration_data'
            base_calib_file = os.path.join(calib_dir, 'triple_base_to_cameras_latest.npz')

            if os.path.exists(base_calib_file):
                # Load ChArUco calibration
                data = np.load(base_calib_file)

                # Load all three cameras
                self.left_transform = data['T_base_to_left']
                self.right_transform = data['T_base_to_right']
                self.top_transform = data['T_base_to_top']

                # Calculate distances between cameras
                left_pos = self.left_transform[:3, 3]
                right_pos = self.right_transform[:3, 3]
                top_pos = self.top_transform[:3, 3]

                dist_lr = np.linalg.norm(right_pos - left_pos)
                dist_rt = np.linalg.norm(top_pos - right_pos)
                dist_lt = np.linalg.norm(top_pos - left_pos)

                self.get_logger().info('ChArUco calibration loaded successfully (Triple system)')
                self.get_logger().info(f'Left camera:  [{left_pos[0]:.3f}, {left_pos[1]:.3f}, {left_pos[2]:.3f}] m')
                self.get_logger().info(f'Right camera: [{right_pos[0]:.3f}, {right_pos[1]:.3f}, {right_pos[2]:.3f}] m')
                self.get_logger().info(f'Top camera:   [{top_pos[0]:.3f}, {top_pos[1]:.3f}, {top_pos[2]:.3f}] m')
                self.get_logger().info(f'Baselines - L-R: {dist_lr:.3f}m, R-T: {dist_rt:.3f}m, L-T: {dist_lt:.3f}m')
            else:
                raise FileNotFoundError(f'ChArUco calibration not found: {base_calib_file}')

        except Exception as e:
            self.get_logger().error(f'Failed to load ChArUco calibration: {e}')
            self.get_logger().warn('Using identity transforms - run calibration first!')
            self.left_transform = np.eye(4)
            self.right_transform = np.eye(4)
            self.top_transform = np.eye(4)

    # 콜백은 가볍게: 메시지 참조만 저장
    def left_pc_callback(self, msg):
        with self.buf_lock:
            self.left_msg = msg

    def right_pc_callback(self, msg):
        with self.buf_lock:
            self.right_msg = msg

    def top_pc_callback(self, msg):
        with self.buf_lock:
            self.top_msg = msg

    def transform_pointcloud(self, cloud_msg, transform_matrix, camera_id='left'):
        """PointCloud2 → Nx3 float32 → (R,t) 변환 with GPU acceleration
        Returns: (numpy array, cupy array or None) - CPU result and GPU result if using GPU
        """
        try:
            pts = None

            # 빠른 경로: numpy 버전(일부 환경엔 없음)
            if hasattr(point_cloud2, "read_points_numpy"):
                arr = point_cloud2.read_points_numpy(
                    cloud_msg, field_names=("x", "y", "z"), skip_nans=True
                )
                if arr is None or arr.size == 0:
                    return None, None

                if isinstance(arr, np.ndarray) and arr.dtype.names is not None:
                    # 구조화 배열 → Nx3
                    pts = np.column_stack((arr["x"], arr["y"], arr["z"]))
                else:
                    pts = np.asarray(arr)  # copy 인자 쓰지 않음

                if pts.dtype != np.float32:
                    pts = pts.astype(np.float32, copy=False)

            else:
                # 호환 경로: 제너레이터 → 리스트 → Nx3
                gen = point_cloud2.read_points(
                    cloud_msg, field_names=("x", "y", "z"), skip_nans=True
                )
                pts = np.asarray(list(gen), dtype=np.float32)

            if pts is None or pts.size == 0 or pts.ndim != 2 or pts.shape[1] != 3:
                self.get_logger().warn(f'Invalid point array shape: {None if pts is None else pts.shape}')
                return None, None

            # 유효 깊이 필터 (0.1m ~ 3.0m)
            z = pts[:, 2]
            mask = (z > 0.1) & (z < 3.0)
            if not np.any(mask):
                return None, None
            pts = pts[mask]

            # GPU 가속 변환
            if self.use_gpu:
                # 미리 준비된 GPU 행렬 사용
                if camera_id == 'left':
                    R_gpu = self.left_R_gpu
                    t_gpu = self.left_t_gpu
                elif camera_id == 'right':
                    R_gpu = self.right_R_gpu
                    t_gpu = self.right_t_gpu
                elif camera_id == 'top':
                    R_gpu = self.top_R_gpu
                    t_gpu = self.top_t_gpu
                else:
                    raise ValueError(f'Unknown camera_id: {camera_id}')

                # CPU → GPU
                pts_gpu = cp.asarray(pts)

                # GPU에서 변환 수행
                xyz_transformed_gpu = pts_gpu @ R_gpu.T + t_gpu

                # GPU 결과 반환 (CPU로 복사하지 않음)
                return None, xyz_transformed_gpu

            else:
                # CPU 변환 (fallback)
                R = transform_matrix[:3, :3]
                t = transform_matrix[:3, 3]
                if R.dtype != np.float32:
                    R = R.astype(np.float32, copy=False)
                if t.dtype != np.float32:
                    t = t.astype(np.float32, copy=False)
                xyz_transformed = pts @ R.T + t
                return xyz_transformed, None

        except Exception as e:
            self.get_logger().warn(f'Failed to transform pointcloud: {e}', throttle_duration_sec=1.0)
            return None, None 

    def merge_clouds(self):
        start_time = time.time()

        # 버퍼 스냅샷 - Triple camera
        with self.buf_lock:
            lmsg = self.left_msg
            rmsg = self.right_msg
            tmsg = self.top_msg

        if lmsg is None or rmsg is None or tmsg is None:
            return

        # 스탬프 동기 확인 - Triple camera
        t_left = stamp_to_sec(lmsg.header.stamp)
        t_right = stamp_to_sec(rmsg.header.stamp)
        t_top = stamp_to_sec(tmsg.header.stamp)
        now = self.get_clock().now().nanoseconds * 1e-9

        # 너무 오래된 프레임은 폐기
        if (now - t_left) > self.max_age or (now - t_right) > self.max_age or (now - t_top) > self.max_age:
            with self.buf_lock:
                if (now - t_left) > self.max_age:
                    self.left_msg = None
                if (now - t_right) > self.max_age:
                    self.right_msg = None
                if (now - t_top) > self.max_age:
                    self.top_msg = None
            return

        # 세 프레임의 시간차 확인 (가장 오래된 것 제거)
        times = [t_left, t_right, t_top]
        max_diff = max(times) - min(times)

        if max_diff > self.sync_tolerance:
            with self.buf_lock:
                oldest_time = min(times)
                if t_left == oldest_time:
                    self.left_msg = None
                elif t_right == oldest_time:
                    self.right_msg = None
                else:
                    self.top_msg = None
            return

        # 여기서 변환/병합 수행 - Triple camera
        t0 = time.time()
        left_cpu, left_gpu = self.transform_pointcloud(lmsg, self.left_transform, camera_id='left')
        right_cpu, right_gpu = self.transform_pointcloud(rmsg, self.right_transform, camera_id='right')
        top_cpu, top_gpu = self.transform_pointcloud(tmsg, self.top_transform, camera_id='top')
        t1 = time.time()

        # 다음 라운드를 위해 버퍼 비우기
        with self.buf_lock:
            self.left_msg = None
            self.right_msg = None
            self.top_msg = None

        # GPU 파이프라인 vs CPU 파이프라인
        if self.use_gpu and left_gpu is not None and right_gpu is not None and top_gpu is not None:
            # GPU 연속 처리 파이프라인 - Triple camera
            # Merge on GPU
            merged_gpu = cp.vstack([left_gpu, right_gpu, top_gpu])
            t2 = time.time()

            # Filter on GPU
            filtered_gpu = self.filter_table_area_gpu(merged_gpu)
            t3 = time.time()

            if filtered_gpu is None or len(filtered_gpu) == 0:
                return

            # Downsample on GPU
            final_gpu = self.voxel_downsample_hashed_gpu(filtered_gpu, voxel_size=self.voxel_size)
            t4 = time.time()

            if final_gpu is None or len(final_gpu) == 0:
                return

            # GPU → CPU (한 번만)
            final_points = cp.asnumpy(final_gpu)
            merged_count = len(merged_gpu)

        else:
            # CPU 파이프라인 (fallback) - Triple camera
            if left_cpu is None or right_cpu is None or top_cpu is None:
                return

            merged = np.vstack([left_cpu, right_cpu, top_cpu]).astype(np.float32, copy=False)
            t2 = time.time()

            # 테이블 영역 필터
            filtered = self.filter_table_area(merged)
            t3 = time.time()

            # 다운샘플
            final_points = self.voxel_downsample_hashed(filtered, voxel_size=self.voxel_size)
            if self.random_cap_n is not None:
                final_points = self.random_cap(final_points, self.random_cap_n)
            t4 = time.time()

            if final_points is None or len(final_points) == 0:
                return

            merged_count = len(merged)

        # 메시지 생성/발행
        msg = self.create_pointcloud2_msg(final_points)
        t5 = time.time()
        self.filtered_pc_pub.publish(msg)
        t6 = time.time()

        # 로깅(쓰로틀)
        transform_time = (t1 - t0) * 1000.0
        merge_time = (t2 - t1) * 1000.0
        filter_time = (t3 - t2) * 1000.0
        downsample_time = (t4 - t3) * 1000.0
        msg_time = (t5 - t4) * 1000.0
        publish_time = (t6 - t5) * 1000.0
        total_time = (t6 - start_time) * 1000.0

        self.get_logger().info(
            f'Timing - Transform:{transform_time:.1f}ms, Merge:{merge_time:.1f}ms, Filter:{filter_time:.1f}ms, '
            f'Downsample:{downsample_time:.1f}ms, Msg:{msg_time:.1f}ms, '
            f'Publish:{publish_time:.1f}ms, Total:{total_time:.1f}ms',
            throttle_duration_sec=0.5
        )
        self.get_logger().info(
            f'Points - Merged:{merged_count}, Final:{len(final_points)}',
            throttle_duration_sec=0.5
        )

    def filter_table_area(self, points):
        if points is None or len(points) == 0:
            return np.empty((0, 3), dtype=np.float32)
        # 로봇 좌표계 기준 (m)
        x_min, x_max = 0.2, 1.0
        y_min, y_max = -0.6, 0.6
        z_min, z_max = 0.0, 1.0
        mask = (
            (points[:, 0] >= x_min) & (points[:, 0] <= x_max) &
            (points[:, 1] >= y_min) & (points[:, 1] <= y_max) &
            (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
        )
        return points[mask]

    def filter_table_area_gpu(self, points_gpu):
        """GPU에서 테이블 영역 필터링"""
        if points_gpu is None or len(points_gpu) == 0:
            return None
        # 로봇 좌표계 기준 (m)
        x_min, x_max = 0.2, 1.0
        y_min, y_max = -0.6, 0.6
        z_min, z_max = 0.0, 1.0
        mask = (
            (points_gpu[:, 0] >= x_min) & (points_gpu[:, 0] <= x_max) &
            (points_gpu[:, 1] >= y_min) & (points_gpu[:, 1] <= y_max) &
            (points_gpu[:, 2] >= z_min) & (points_gpu[:, 2] <= z_max)
        )
        return points_gpu[mask]

    def voxel_downsample_hashed(self, points, voxel_size=0.01):
        if points is None or len(points) == 0:
            return np.empty((0, 3), dtype=np.float32)
        idx = np.floor(points / voxel_size).astype(np.int64, copy=False)
        key = (idx[:, 0] << 42) ^ (idx[:, 1] << 21) ^ idx[:, 2]
        _, unique_idx = np.unique(key, return_index=True)
        return points[unique_idx]

    def voxel_downsample_hashed_gpu(self, points_gpu, voxel_size=0.01):
        """GPU에서 voxel downsampling"""
        if points_gpu is None or len(points_gpu) == 0:
            return None
        idx = cp.floor(points_gpu / voxel_size).astype(cp.int64)
        key = (idx[:, 0] << 42) ^ (idx[:, 1] << 21) ^ idx[:, 2]
        _, unique_idx = cp.unique(key, return_index=True)
        return points_gpu[unique_idx]

    def random_cap(self, points, cap=80000):
        if points is None or len(points) == 0 or cap is None:
            return points
        n = len(points)
        if n <= cap:
            return points
        sel = np.random.choice(n, cap, replace=False)
        return points[sel]

    def create_pointcloud2_msg(self, points):
        msg = PointCloud2()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.is_bigendian = False
        msg.is_dense = True
        msg.height = 1

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.fields = fields
        msg.point_step = 12

        if points is None or len(points) == 0:
            msg.width = 0
            msg.row_step = 0
            msg.data = b''
            return msg

        pts = np.asarray(points, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] != 3:
            self.get_logger().warn(f'Invalid point array shape: {pts.shape}')
            msg.width = 0
            msg.row_step = 0
            msg.data = b''
            return msg

        dtype = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4')])
        arr = np.empty(pts.shape[0], dtype=dtype)
        arr['x'] = pts[:, 0]
        arr['y'] = pts[:, 1]
        arr['z'] = pts[:, 2]

        msg.width = pts.shape[0]
        msg.row_step = msg.point_step * msg.width
        msg.data = arr.tobytes()
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudMerger()
    try:
        executor = MultiThreadedExecutor(num_threads=4)  # 콜백 경합 완화
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()