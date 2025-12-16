#!/usr/bin/env python3
"""
Interactive test script for object detection system
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import sys

class ObjectDetectionTester(Node):
    def __init__(self):
        super().__init__('object_detection_tester')

        # Publisher for queries
        self.query_pub = self.create_publisher(String, '/object_query', 10)

        # Subscriber for results (String with JSON)
        self.result_sub = self.create_subscription(
            String,
            '/object_detection_result',
            self.result_callback,
            10
        )

        self.waiting_for_result = False
        self.get_logger().info('Object Detection Tester ready')

    def result_callback(self, msg):
        """Handle detection results (JSON format)"""
        if not self.waiting_for_result:
            return

        self.waiting_for_result = False

        try:
            result = json.loads(msg.data)

            print("\n" + "="*50)
            print("DETECTION RESULTS")
            print("="*50)

            detected_objects = result.get('detected_objects', {})
            not_found_objects = result.get('not_found_objects', [])

            if detected_objects:
                print(f"Found {len(detected_objects)} objects:")
                for obj_name, info in detected_objects.items():
                    pos = info['position']
                    print(f"  - {obj_name}:")
                    print(f"    Position: [{pos['x']:.3f}, {pos['y']:.3f}, {pos['z']:.3f}]")
                    print(f"    Confidence: {info['confidence']:.3f}")
                    print(f"    Source: {info['source_camera']}")
                    print()
            else:
                print("No objects detected")

            if not_found_objects:
                print(f"Not found ({len(not_found_objects)}): {', '.join(not_found_objects)}")

            print("="*50)
            print()

        except json.JSONDecodeError as e:
            print(f"Error parsing result JSON: {e}")
        except Exception as e:
            print(f"Error processing result: {e}")

    def send_query(self, objects):
        """Send detection query"""
        msg = String()
        msg.data = json.dumps(objects)

        self.get_logger().info(f'Sending query: {objects}')
        self.query_pub.publish(msg)
        self.waiting_for_result = True

def main():
    rclpy.init()
    tester = ObjectDetectionTester()

    print("\n" + "="*60)
    print("OBJECT DETECTION SYSTEM TESTER")
    print("="*60)
    print("Enter object names to detect (comma-separated)")
    print("Examples:")
    print("  cup")
    print("  cup, bottle")
    print("  red cup, laptop, mouse")
    print("  bottle on table")
    print()
    print("Type 'quit' to exit")
    print("="*60)

    try:
        while rclpy.ok():
            # Get user input
            try:
                user_input = input("\nEnter objects to detect: ").strip()
            except (EOFError, KeyboardInterrupt):
                break

            if user_input.lower() in ['quit', 'exit', 'q']:
                break

            if not user_input:
                continue

            # Parse input
            objects = [obj.strip() for obj in user_input.split(',') if obj.strip()]

            if not objects:
                print("Please enter at least one object name")
                continue

            # Send query
            tester.send_query(objects)

            # Wait for result
            print("Detecting... (this may take a few seconds)")

            # Spin until we get a result or timeout
            start_time = rclpy.clock.Clock().now()
            timeout = rclpy.duration.Duration(seconds=30.0)

            while tester.waiting_for_result and rclpy.ok():
                rclpy.spin_once(tester, timeout_sec=0.1)

                # Check timeout
                if rclpy.clock.Clock().now() - start_time > timeout:
                    print("Timeout waiting for detection result")
                    tester.waiting_for_result = False
                    break

    except KeyboardInterrupt:
        pass

    print("\nExiting...")
    tester.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()