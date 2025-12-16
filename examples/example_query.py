#!/usr/bin/env python3

"""
Example script to send object detection queries to the ROS2 system.
This demonstrates how to query the object detection system programmatically.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
import time


class ObjectQueryExample(Node):
    def __init__(self):
        super().__init__('object_query_example')

        # Publisher for object queries
        self.query_publisher = self.create_publisher(String, '/object_query', 10)

        # Subscriber for detection results
        self.result_subscription = self.create_subscription(
            String,
            '/object_detection_result',
            self.result_callback,
            10
        )

        self.get_logger().info('Object Query Example Node initialized')

        # Flag to track if we received a response
        self.response_received = False

    def send_query(self, objects_to_detect):
        """Send a detection query for specified objects."""
        query = String()
        query.data = json.dumps(objects_to_detect)

        self.get_logger().info(f'Sending query for objects: {objects_to_detect}')
        self.query_publisher.publish(query)

    def result_callback(self, msg):
        """Handle detection results."""
        try:
            result = json.loads(msg.data)

            self.get_logger().info('=' * 50)
            self.get_logger().info('Detection Results Received:')

            # Process detected objects
            if 'detected_objects' in result:
                for obj in result['detected_objects']:
                    self.get_logger().info(f"  - {obj['label']}:")
                    self.get_logger().info(f"    Position: ({obj['position']['x']:.3f}, "
                                         f"{obj['position']['y']:.3f}, {obj['position']['z']:.3f}) m")
                    self.get_logger().info(f"    Confidence: {obj['confidence']:.2%}")
                    self.get_logger().info(f"    Source: {obj['source_camera']}")

            # List objects not found
            if 'not_found_objects' in result:
                if result['not_found_objects']:
                    self.get_logger().info(f"  Objects not found: {result['not_found_objects']}")

            self.get_logger().info('=' * 50)
            self.response_received = True

        except json.JSONDecodeError as e:
            self.get_logger().error(f'Failed to parse result: {e}')


def main(args=None):
    rclpy.init(args=args)

    node = ObjectQueryExample()

    # Example queries
    queries = [
        # Single object query
        ["bottle"],

        # Multiple objects query
        ["can", "cup", "bottle"],

        # Complex objects
        ["laptop", "keyboard", "mouse"],

        # Specific descriptions
        ["red can", "blue bottle", "white cup"]
    ]

    try:
        # Send each query with a delay
        for i, query in enumerate(queries, 1):
            node.get_logger().info(f'\n--- Query {i}/{len(queries)} ---')
            node.send_query(query)

            # Wait for response (timeout after 10 seconds)
            node.response_received = False
            timeout = time.time() + 10

            while not node.response_received and time.time() < timeout:
                rclpy.spin_once(node, timeout_sec=0.1)

            if not node.response_received:
                node.get_logger().warning('No response received within timeout')

            # Wait before next query
            if i < len(queries):
                node.get_logger().info('Waiting 3 seconds before next query...')
                time.sleep(3)

        node.get_logger().info('\nAll queries completed!')

    except KeyboardInterrupt:
        node.get_logger().info('Interrupted by user')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()