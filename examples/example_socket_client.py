#!/usr/bin/env python3

"""
Example socket client for external applications to communicate with the object detection system.
This demonstrates how non-ROS applications can interface with the system.
"""

import socket
import json
import time
import argparse


class ObjectDetectionClient:
    def __init__(self, host='localhost', port=5000):
        """Initialize the socket client."""
        self.host = host
        self.port = port
        self.socket = None

    def connect(self):
        """Connect to the object detection server."""
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.connect((self.host, self.port))
            self.socket.settimeout(10.0)  # 10 second timeout
            print(f"Connected to object detection server at {self.host}:{self.port}")
            return True
        except Exception as e:
            print(f"Failed to connect: {e}")
            return False

    def disconnect(self):
        """Disconnect from the server."""
        if self.socket:
            self.socket.close()
            self.socket = None
            print("Disconnected from server")

    def detect_objects(self, objects_list):
        """
        Send a detection request and receive results.

        Args:
            objects_list: List of object names to detect

        Returns:
            Detection results dictionary or None if failed
        """
        if not self.socket:
            print("Not connected to server")
            return None

        try:
            # Send request
            request = {"objects": objects_list}
            request_json = json.dumps(request)
            self.socket.send(request_json.encode())
            print(f"Sent request for: {objects_list}")

            # Receive response
            response = self.socket.recv(4096).decode()
            result = json.loads(response)

            return result

        except socket.timeout:
            print("Request timed out")
            return None
        except Exception as e:
            print(f"Error during detection: {e}")
            return None

    def print_results(self, results):
        """Pretty print detection results."""
        if not results:
            print("No results to display")
            return

        print("\n" + "=" * 60)
        print("DETECTION RESULTS")
        print("=" * 60)

        if 'detected_objects' in results:
            for obj in results['detected_objects']:
                print(f"\n📍 {obj['label'].upper()}")
                print(f"   Position: X={obj['position']['x']:.3f}m, "
                      f"Y={obj['position']['y']:.3f}m, "
                      f"Z={obj['position']['z']:.3f}m")
                print(f"   Confidence: {obj['confidence']*100:.1f}%")
                print(f"   Camera: {obj['source_camera']}")

        if 'not_found_objects' in results:
            if results['not_found_objects']:
                print(f"\n❌ Not found: {', '.join(results['not_found_objects'])}")

        print("=" * 60 + "\n")


def run_interactive_mode(client):
    """Run the client in interactive mode."""
    print("\n=== Interactive Object Detection ===")
    print("Enter object names separated by commas (e.g., bottle, can, cup)")
    print("Type 'quit' to exit\n")

    while True:
        try:
            user_input = input("Objects to detect> ").strip()

            if user_input.lower() == 'quit':
                break

            if not user_input:
                print("Please enter at least one object name")
                continue

            # Parse object list
            objects = [obj.strip() for obj in user_input.split(',')]

            # Send detection request
            results = client.detect_objects(objects)

            # Display results
            client.print_results(results)

        except KeyboardInterrupt:
            print("\nInterrupted")
            break
        except Exception as e:
            print(f"Error: {e}")


def run_batch_mode(client, queries):
    """Run the client with predefined queries."""
    print("\n=== Batch Detection Mode ===")

    for i, query in enumerate(queries, 1):
        print(f"\n--- Query {i}/{len(queries)} ---")

        results = client.detect_objects(query)
        client.print_results(results)

        if i < len(queries):
            time.sleep(2)  # Wait between queries


def main():
    parser = argparse.ArgumentParser(
        description='Object Detection Socket Client Example'
    )
    parser.add_argument(
        '--host',
        default='localhost',
        help='Server hostname (default: localhost)'
    )
    parser.add_argument(
        '--port',
        type=int,
        default=5000,
        help='Server port (default: 5000)'
    )
    parser.add_argument(
        '--mode',
        choices=['interactive', 'batch'],
        default='interactive',
        help='Running mode (default: interactive)'
    )

    args = parser.parse_args()

    # Create client
    client = ObjectDetectionClient(args.host, args.port)

    # Connect to server
    if not client.connect():
        print("Failed to connect to server. Make sure the server is running:")
        print("  python3 object_detection_socket_server.py")
        return

    try:
        if args.mode == 'interactive':
            run_interactive_mode(client)
        else:
            # Predefined batch queries
            batch_queries = [
                ["bottle"],
                ["can", "bottle"],
                ["laptop", "keyboard", "mouse"],
                ["red can", "blue bottle"],
                ["person", "chair", "table"]
            ]
            run_batch_mode(client, batch_queries)

    finally:
        client.disconnect()


if __name__ == '__main__':
    main()