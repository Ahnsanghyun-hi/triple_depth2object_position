#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
import message_filters
from sensor_msgs.msg import Image, PointCloud2, CameraInfo
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from geometry_msgs.msg import Point
from visualization_msgs.msg import MarkerArray, Marker
from cv_bridge import CvBridge
import cv2
import numpy as np
import json
import os
import threading
import time
from typing import List, Dict, Tuple, Optional

# Fallback message classes (will be replaced after building)
class DetectedObject3D:
    def __init__(self):
        self.object_name = ""
        self.position = Point()
        self.confidence = 0.0
        self.source_camera = ""

class ObjectDetectionResult:
    def __init__(self):
        self.header = None
        self.detected_objects = []
        self.not_found_objects = []

from .florence2_wrapper import Florence2Wrapper

class ObjectDetection3D(Node):
    """
    ROS2 node for 3D object detection using dual cameras and Florence-2
    """

    def __init__(self):
        super().__init__('object_detection_3d')

        # QoS profiles
        self.qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # Initialize Florence-2 with segmentation enabled
        self.detector = Florence2Wrapper(
            model_name="microsoft/Florence-2-base",
            box_threshold=0.3
        )

        # CV Bridge
        self.bridge = CvBridge()

        # Camera intrinsics
        self.left_camera_info = None
        self.right_camera_info = None

        # Load calibration data
        self.load_calibration()

        # Thread locks
        self.detection_lock = threading.Lock()

        # Current detection request
        self.current_objects_to_find = []
        self.detection_in_progress = False

        # Subscribers for camera info
        self.left_info_sub = self.create_subscription(
            CameraInfo, '/camera_left/camera/color/camera_info',
            self.left_info_callback, 10
        )
        self.right_info_sub = self.create_subscription(
            CameraInfo, '/camera_right/camera/color/camera_info',
            self.right_info_callback, 10
        )

        # Synchronized subscribers for dual camera input
        self.left_image_sub = message_filters.Subscriber(
            self, Image, '/camera_left/camera/color/image_raw'
        )
        self.left_pc_sub = message_filters.Subscriber(
            self, PointCloud2, '/camera_left/camera/depth/color/points'
        )
        self.right_image_sub = message_filters.Subscriber(
            self, Image, '/camera_right/camera/color/image_raw'
        )
        self.right_pc_sub = message_filters.Subscriber(
            self, PointCloud2, '/camera_right/camera/depth/color/points'
        )

        # Time synchronizer
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.left_image_sub, self.left_pc_sub, self.right_image_sub, self.right_pc_sub],
            queue_size=10, slop=0.1
        )
        self.ts.registerCallback(self.synchronized_callback)

        # Publishers
        self.result_pub = self.create_publisher(
            String, '/object_detection_result', 10  # Use String for now
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, '/detection_markers', 10
        )

        # Debug image publishers
        self.debug_left_pub = self.create_publisher(
            Image, '/debug_detection_left', 10
        )
        self.debug_right_pub = self.create_publisher(
            Image, '/debug_detection_right', 10
        )

        # Debug parameters
        self.save_debug_images = True  # Set to False to disable saving
        self.debug_dir = '/tmp/object_detection_debug'
        os.makedirs(self.debug_dir, exist_ok=True)

        self.get_logger().info(f'Debug images will be saved to: {self.debug_dir}')

        # Service-like subscriber for detection requests
        self.query_sub = self.create_subscription(
            String, '/object_query', self.query_callback, 10
        )

        self.get_logger().info('Object Detection 3D node initialized with Florence-2')
        if not self.detector.is_available():
            self.get_logger().warn('Florence-2 not available - using dummy detection')

    def load_calibration(self):
        """Load camera calibration data"""
        try:
            import os
            calib_file = '/home/orin/ros2_ws/calibration_data/base_to_cameras_latest.npz'

            if os.path.exists(calib_file):
                data = np.load(calib_file)
                self.T_base_to_left = data['T_base_to_left']

                if 'T_base_to_right' in data:
                    self.T_base_to_right = data['T_base_to_right']
                else:
                    # Compute from stereo if available
                    if 'T_left_to_right' in data:
                        T_left_to_right = data['T_left_to_right']
                        self.T_base_to_right = self.T_base_to_left @ T_left_to_right
                    else:
                        self.get_logger().error('Right camera calibration not found')
                        self.T_base_to_right = np.eye(4)

                self.get_logger().info('Calibration loaded successfully')
            else:
                self.get_logger().error(f'Calibration file not found: {calib_file}')
                # Use identity transforms as fallback
                self.T_base_to_left = np.eye(4)
                self.T_base_to_right = np.eye(4)

        except Exception as e:
            self.get_logger().error(f'Failed to load calibration: {e}')
            self.T_base_to_left = np.eye(4)
            self.T_base_to_right = np.eye(4)

    def left_info_callback(self, msg):
        if self.left_camera_info is None:
            self.left_camera_info = msg
            self.get_logger().info('Left camera info received')

    def right_info_callback(self, msg):
        if self.right_camera_info is None:
            self.right_camera_info = msg
            self.get_logger().info('Right camera info received')

    def query_callback(self, msg):
        """Handle object detection query"""
        self.get_logger().info(f'Query received: {msg.data}')
        try:
            # Parse JSON list of objects to find
            objects_to_find = json.loads(msg.data)

            if not isinstance(objects_to_find, list):
                self.get_logger().error('Query must be a JSON list of object names')
                return

            with self.detection_lock:
                self.current_objects_to_find = objects_to_find
                self.detection_in_progress = True

            self.get_logger().info(f'Starting detection for objects: {objects_to_find}')
            self.get_logger().info('Waiting for synchronized camera data...')

        except json.JSONDecodeError as e:
            self.get_logger().error(f'Invalid JSON in query: {e}')
        except Exception as e:
            self.get_logger().error(f'Error processing query: {e}')

    def synchronized_callback(self, left_img_msg, left_pc_msg, right_img_msg, right_pc_msg):
        """Process synchronized camera data"""
        # self.get_logger().info('Synchronized callback triggered!')

        with self.detection_lock:
            if not self.detection_in_progress or not self.current_objects_to_find:
                return

            objects_to_find = self.current_objects_to_find.copy()
            self.detection_in_progress = False

        self.get_logger().info(f'Processing detection for: {objects_to_find}')

        try:
            # Convert images
            left_image = self.bridge.imgmsg_to_cv2(left_img_msg, 'bgr8')
            right_image = self.bridge.imgmsg_to_cv2(right_img_msg, 'bgr8')

            # Run detection on both cameras
            left_detections = self.detector.detect_objects(left_image, objects_to_find)
            right_detections = self.detector.detect_objects(right_image, objects_to_find)

            # Create debug images
            debug_left_img = self.draw_detections(left_image.copy(), left_detections, "Left Camera")
            debug_right_img = self.draw_detections(right_image.copy(), right_detections, "Right Camera")

            # Save debug images
            if self.save_debug_images:
                self.save_debug_image(debug_left_img, "left", objects_to_find)
                self.save_debug_image(debug_right_img, "right", objects_to_find)

            # Publish debug images
            self.publish_debug_images(debug_left_img, debug_right_img)

            # Process detections and get 3D coordinates
            detected_objects = self.process_detections(
                left_detections, right_detections,
                left_pc_msg, right_pc_msg,
                objects_to_find
            )

            # Publish results
            self.publish_results(detected_objects, objects_to_find)
            self.publish_markers(detected_objects)

            # Log detection summary for debugging
            self.log_detection_summary(left_detections, right_detections, objects_to_find)

        except Exception as e:
            self.get_logger().error(f'Error in detection pipeline: {e}')

    def process_detections(self, left_detections, right_detections, left_pc_msg, right_pc_msg, objects_to_find):
        """
        Process detections from both cameras and compute 3D coordinates

        Args:
            left_detections: List of dicts from Florence-2 for left camera
            right_detections: List of dicts from Florence-2 for right camera
            left_pc_msg: Left camera point cloud
            right_pc_msg: Right camera point cloud
            objects_to_find: List of object names to detect

        Returns:
            List of DetectedObject3D with 3D positions
        """
        detected_objects = []

        # Group detections by object name
        left_dict = {det['label']: det for det in left_detections}
        right_dict = {det['label']: det for det in right_detections}

        for obj_name in objects_to_find:
            left_det = left_dict.get(obj_name)
            right_det = right_dict.get(obj_name)

            coords_3d = []
            source_info = []
            confidences = []

            # Process left camera detection
            if left_det:
                bbox = left_det['bbox']
                mask = left_det.get('mask')  # May be None
                confidence = left_det['confidence']

                # Use mask if available, otherwise fall back to bbox
                if mask is not None:
                    coord_3d = self.mask_to_3d_coordinate(
                        mask, left_pc_msg, self.T_base_to_left, self.left_camera_info
                    )
                else:
                    coord_3d = self.bbox_to_3d_coordinate(
                        bbox, left_pc_msg, self.T_base_to_left, self.left_camera_info
                    )

                if coord_3d is not None:
                    coords_3d.append(coord_3d)
                    source_info.append('left')
                    confidences.append(confidence)

            # Process right camera detection
            if right_det:
                bbox = right_det['bbox']
                mask = right_det.get('mask')  # May be None
                confidence = right_det['confidence']

                # Use mask if available, otherwise fall back to bbox
                if mask is not None:
                    coord_3d = self.mask_to_3d_coordinate(
                        mask, right_pc_msg, self.T_base_to_right, self.right_camera_info
                    )
                else:
                    coord_3d = self.bbox_to_3d_coordinate(
                        bbox, right_pc_msg, self.T_base_to_right, self.right_camera_info
                    )

                if coord_3d is not None:
                    coords_3d.append(coord_3d)
                    source_info.append('right')
                    confidences.append(confidence)

            # Compute final coordinate
            if coords_3d:
                if len(coords_3d) == 1:
                    # Single detection
                    final_coord = coords_3d[0]
                    source = source_info[0]
                    final_confidence = confidences[0]
                else:
                    # Average coordinates weighted by confidence
                    weights = np.array(confidences)
                    weights = weights / np.sum(weights)
                    final_coord = np.average(coords_3d, axis=0, weights=weights)
                    source = 'both'
                    final_confidence = np.mean(confidences)

                # Create detected object
                detected_obj = DetectedObject3D()
                detected_obj.object_name = obj_name
                detected_obj.position.x = float(final_coord[0])
                detected_obj.position.y = float(final_coord[1])
                detected_obj.position.z = float(final_coord[2])
                detected_obj.confidence = float(final_confidence)
                detected_obj.source_camera = source

                detected_objects.append(detected_obj)

                self.get_logger().info(
                    f'Detected {obj_name} at [{final_coord[0]:.3f}, {final_coord[1]:.3f}, {final_coord[2]:.3f}] '
                    f'(confidence: {final_confidence:.3f}, source: {source})'
                )

        return detected_objects

    def mask_to_3d_coordinate(self, mask, pc_msg, transform_matrix, camera_info):
        """
        Convert segmentation mask to 3D coordinate using point cloud

        Args:
            mask: Binary segmentation mask (H, W) with 255 for object pixels
            pc_msg: PointCloud2 message
            transform_matrix: Transform from camera to base frame
            camera_info: CameraInfo message

        Returns:
            3D coordinate in base frame or None
        """
        try:
            if mask is None or camera_info is None:
                return None

            # Get mask dimensions and find object pixels
            mask_binary = (mask > 128).astype(np.uint8)
            object_pixels = np.argwhere(mask_binary > 0)  # Returns (row, col) = (y, x)

            if len(object_pixels) == 0:
                self.get_logger().warn('Mask has no object pixels')
                return None

            self.get_logger().info(f'Mask contains {len(object_pixels)} object pixels')

            # Convert point cloud to organized array (H x W x 3)
            # Extract width and height from point cloud message
            height = pc_msg.height
            width = pc_msg.width

            # Read all points from point cloud
            points_list = list(point_cloud2.read_points(
                pc_msg, field_names=("x", "y", "z"), skip_nans=False
            ))

            if len(points_list) == 0:
                self.get_logger().warn('Point cloud is empty')
                return None

            # Reshape to organized point cloud (H, W, 3)
            points_array = np.array(points_list, dtype=np.float32).reshape((height, width, 3))

            # Get camera intrinsics
            K = np.array(camera_info.k).reshape((3, 3))
            fx, fy = K[0, 0], K[1, 1]
            cx, cy = K[0, 2], K[1, 2]

            # Collect 3D points for object pixels only
            object_points_3d = []

            for pixel in object_pixels:
                y, x = pixel  # argwhere returns (row, col)

                # Skip if pixel is outside point cloud bounds
                if y >= height or x >= width:
                    continue

                # Get 3D point at this pixel
                point_3d = points_array[y, x]
                px, py, pz = point_3d

                # Filter valid depths
                if not (np.isnan(px) or np.isnan(py) or np.isnan(pz)) and 0.1 < pz < 5.0:
                    object_points_3d.append([px, py, pz])

            if len(object_points_3d) == 0:
                self.get_logger().warn('No valid 3D points found in masked region')
                return None

            object_points_3d = np.array(object_points_3d)
            self.get_logger().info(f'Extracted {len(object_points_3d)} valid 3D points from mask')

            # Use median to be robust to outliers
            centroid = np.median(object_points_3d, axis=0)

            self.get_logger().info(f'Object centroid in camera frame: [{centroid[0]:.3f}, {centroid[1]:.3f}, {centroid[2]:.3f}]')

            # Transform to base coordinate system
            centroid_homo = np.append(centroid, 1.0)
            base_coord = (transform_matrix @ centroid_homo)[:3]

            self.get_logger().info(f'Object position in base frame: [{base_coord[0]:.3f}, {base_coord[1]:.3f}, {base_coord[2]:.3f}]')

            return base_coord

        except Exception as e:
            self.get_logger().error(f'Failed to compute 3D coordinate from mask: {e}')
            import traceback
            self.get_logger().error(traceback.format_exc())
            return None

    def bbox_to_3d_coordinate(self, bbox, pc_msg, transform_matrix, camera_info):
        """
        Fallback: Convert 2D bounding box to 3D coordinate using point cloud
        Used when segmentation mask is not available

        Args:
            bbox: Bounding box (x1, y1, x2, y2)
            pc_msg: PointCloud2 message
            transform_matrix: Transform from camera to base frame
            camera_info: CameraInfo message

        Returns:
            3D coordinate in base frame or None
        """
        try:
            if camera_info is None:
                return None

            x1, y1, x2, y2 = bbox

            # Create a simple bbox "mask" for compatibility
            height = pc_msg.height
            width = pc_msg.width

            # Calculate bbox center
            center_x = int((x1 + x2) / 2)
            center_y = int((y1 + y2) / 2)

            # Sample a small region around center
            sample_size = min(10, (x2-x1)//3, (y2-y1)//3)

            # Read points in bbox region
            points_list = list(point_cloud2.read_points(
                pc_msg, field_names=("x", "y", "z"), skip_nans=False
            ))

            if len(points_list) == 0:
                return None

            points_array = np.array(points_list, dtype=np.float32).reshape((height, width, 3))

            # Sample points in center region
            valid_points = []
            for dy in range(-sample_size, sample_size+1):
                for dx in range(-sample_size, sample_size+1):
                    py = center_y + dy
                    px = center_x + dx

                    if 0 <= py < height and 0 <= px < width:
                        point = points_array[py, px]
                        if not np.any(np.isnan(point)) and 0.1 < point[2] < 5.0:
                            valid_points.append(point)

            if len(valid_points) == 0:
                return None

            valid_points = np.array(valid_points)
            centroid = np.median(valid_points, axis=0)

            # Transform to base frame
            centroid_homo = np.append(centroid, 1.0)
            base_coord = (transform_matrix @ centroid_homo)[:3]

            return base_coord

        except Exception as e:
            self.get_logger().error(f'Failed to compute 3D coordinate from bbox: {e}')
            return None

    def publish_results(self, detected_objects, objects_to_find):
        """Publish detection results as JSON string"""
        # Find objects that were not detected
        detected_names = [obj.object_name for obj in detected_objects]
        not_found = [name for name in objects_to_find if name not in detected_names]

        # Create result dictionary
        result_dict = {
            'timestamp': self.get_clock().now().nanoseconds,
            'detected_objects': {},
            'not_found_objects': not_found
        }

        # Add detected objects with their coordinates
        for obj in detected_objects:
            result_dict['detected_objects'][obj.object_name] = {
                'position': {
                    'x': float(obj.position.x),
                    'y': float(obj.position.y),
                    'z': float(obj.position.z)
                },
                'confidence': float(obj.confidence),
                'source_camera': obj.source_camera
            }

        # Publish as JSON string
        msg = String()
        msg.data = json.dumps(result_dict, indent=2)
        self.result_pub.publish(msg)

        # Log summary
        self.get_logger().info(f'Detection complete: {len(detected_objects)} found, {len(not_found)} not found')

        # Log detailed results
        for obj in detected_objects:
            self.get_logger().info(
                f'  {obj.object_name}: [{obj.position.x:.3f}, {obj.position.y:.3f}, {obj.position.z:.3f}] '
                f'(conf: {obj.confidence:.3f}, source: {obj.source_camera})'
            )

    def publish_markers(self, detected_objects):
        """Publish visualization markers"""
        marker_array = MarkerArray()

        for i, obj in enumerate(detected_objects):
            # Create sphere marker
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'detected_objects'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position = obj.position
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1

            # Color based on confidence
            marker.color.r = 1.0 - obj.confidence
            marker.color.g = obj.confidence
            marker.color.b = 0.0
            marker.color.a = 0.8

            marker.lifetime.sec = 30  # 30 seconds

            marker_array.markers.append(marker)

            # Create text marker
            text_marker = Marker()
            text_marker.header.frame_id = 'base_link'
            text_marker.header.stamp = self.get_clock().now().to_msg()
            text_marker.ns = 'object_labels'
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD

            text_marker.pose.position = obj.position
            text_marker.pose.position.z += 0.15  # Offset above sphere
            text_marker.pose.orientation.w = 1.0

            text_marker.scale.z = 0.1  # Text size

            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0

            text_marker.text = f"{obj.object_name}\n({obj.confidence:.2f})"
            text_marker.lifetime.sec = 30

            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

    def draw_detections(self, image, detections, camera_name):
        """
        Draw detection results on image for debugging

        Args:
            image: Image to draw on
            detections: List of dicts from Florence-2
            camera_name: Name to display

        Returns:
            Image with drawn detections
        """
        import cv2

        # Add camera name at top
        cv2.putText(image, camera_name, (10, 30),
                   cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)

        # Draw each detection
        for det in detections:
            obj_name = det['label']
            bbox = det['bbox']
            confidence = det['confidence']
            mask = det.get('mask')

            x1, y1, x2, y2 = bbox

            # Choose color based on confidence
            if confidence > 0.7:
                color = (0, 255, 0)  # Green for high confidence
            elif confidence > 0.5:
                color = (0, 255, 255)  # Yellow for medium confidence
            else:
                color = (0, 0, 255)  # Red for low confidence

            # Draw segmentation mask if available (semi-transparent overlay)
            if mask is not None:
                # Create colored overlay
                mask_overlay = np.zeros_like(image)
                mask_binary = (mask > 128).astype(np.uint8)

                # Apply color to mask
                mask_overlay[mask_binary > 0] = color

                # Blend with original image
                image = cv2.addWeighted(image, 1.0, mask_overlay, 0.3, 0)

            # Draw bounding box
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)

            # Draw label
            label = f"{obj_name}: {confidence:.2f}"
            if mask is not None:
                label += " [M]"  # Indicate mask available

            label_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)[0]
            cv2.rectangle(image, (x1, y1-label_size[1]-10), (x1+label_size[0], y1), color, -1)
            cv2.putText(image, label, (x1, y1-5),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)

        # Add detection count
        count_text = f"Detections: {len(detections)}"
        cv2.putText(image, count_text, (10, image.shape[0]-20),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        return image

    def save_debug_image(self, image, camera_side, objects_queried):
        """Save debug image to file"""
        import cv2
        from datetime import datetime

        try:
            self.get_logger().info(f"Attempting to save debug image: {camera_side}")
            self.get_logger().info(f"Image shape: {image.shape if image is not None else 'None'}")
            self.get_logger().info(f"Debug directory: {self.debug_dir}")
            self.get_logger().info(f"Save enabled: {self.save_debug_images}")

            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            objects_str = "_".join(objects_queried).replace(" ", "-")
            filename = f"debug_{camera_side}_{timestamp}_{objects_str}.jpg"
            filepath = os.path.join(self.debug_dir, filename)

            self.get_logger().info(f"Attempting to write to: {filepath}")
            success = cv2.imwrite(filepath, image)

            if success:
                self.get_logger().info(f"Debug image saved successfully: {filepath}")
                # Check if file actually exists
                if os.path.exists(filepath):
                    file_size = os.path.getsize(filepath)
                    self.get_logger().info(f"File verified, size: {file_size} bytes")
                else:
                    self.get_logger().error(f"File was not created: {filepath}")
            else:
                self.get_logger().error(f"cv2.imwrite failed for: {filepath}")

        except Exception as e:
            self.get_logger().error(f"Failed to save debug image: {e}")
            import traceback
            self.get_logger().error(f"Traceback: {traceback.format_exc()}")

    def publish_debug_images(self, left_image, right_image):
        """Publish debug images as ROS topics"""
        try:
            # Convert OpenCV images to ROS messages
            left_msg = self.bridge.cv2_to_imgmsg(left_image, 'bgr8')
            right_msg = self.bridge.cv2_to_imgmsg(right_image, 'bgr8')

            left_msg.header.stamp = self.get_clock().now().to_msg()
            right_msg.header.stamp = self.get_clock().now().to_msg()
            left_msg.header.frame_id = 'camera_left_color_optical_frame'
            right_msg.header.frame_id = 'camera_right_color_optical_frame'

            self.debug_left_pub.publish(left_msg)
            self.debug_right_pub.publish(right_msg)

        except Exception as e:
            self.get_logger().warn(f"Failed to publish debug images: {e}")

    def log_detection_summary(self, left_detections, right_detections, objects_queried):
        """Log detailed detection information for debugging"""
        self.get_logger().info("="*60)
        self.get_logger().info("DETECTION DEBUG SUMMARY (Florence-2)")
        self.get_logger().info(f"Queried objects: {objects_queried}")
        self.get_logger().info(f"Left camera detections: {len(left_detections)}")
        for det in left_detections:
            has_mask = "with mask" if det.get('mask') is not None else "bbox only"
            self.get_logger().info(f"  - {det['label']}: bbox={det['bbox']}, conf={det['confidence']:.3f} ({has_mask})")

        self.get_logger().info(f"Right camera detections: {len(right_detections)}")
        for det in right_detections:
            has_mask = "with mask" if det.get('mask') is not None else "bbox only"
            self.get_logger().info(f"  - {det['label']}: bbox={det['bbox']}, conf={det['confidence']:.3f} ({has_mask})")

        if not left_detections and not right_detections:
            self.get_logger().warn("No detections found in either camera!")
            self.get_logger().info("Possible issues:")
            self.get_logger().info("- Florence-2 model not loaded (using dummy detection)")
            self.get_logger().info("- Object not visible or too small")
            self.get_logger().info("- Detection thresholds too high")
            self.get_logger().info("- Object name doesn't match what's in the scene")

        self.get_logger().info("="*60)

def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetection3D()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()