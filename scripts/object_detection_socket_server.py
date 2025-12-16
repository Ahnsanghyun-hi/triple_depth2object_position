#!/usr/bin/env python3
"""
Socket server for object detection system
Handles launch/stop commands and processes object detection queries
"""
import socket
import threading
import json
import subprocess
import signal
import sys
import os
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class ObjectDetectionSocketServer(Node):
    def __init__(self):
        super().__init__('object_detection_socket_server')

        # Publisher for queries
        self.query_pub = self.create_publisher(String, '/object_query', 10)

        # Subscriber for results
        self.result_sub = self.create_subscription(
            String,
            '/object_detection_result',
            self.result_callback,
            10
        )

        self.launch_process = None
        self.detection_result = None
        self.waiting_for_result = False
        self.result_ready_event = threading.Event()

        self.get_logger().info('Object Detection Socket Server initialized')

    def result_callback(self, msg):
        """Handle detection results from ROS2 topic"""
        if not self.waiting_for_result:
            return

        try:
            self.detection_result = json.loads(msg.data)
            self.waiting_for_result = False
            self.result_ready_event.set()
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Error parsing result JSON: {e}")
            self.detection_result = {"error": "Failed to parse detection result"}
            self.waiting_for_result = False
            self.result_ready_event.set()

    def launch_object_detection(self):
        """Launch object_detection.launch.py"""
        if self.launch_process and self.launch_process.poll() is None:
            return {"status": "error", "message": "Object detection is already running"}

        try:
            launch_file = "/home/orin/ros2_ws/src/dual_camera_system/launch/object_detection.launch.py"
            cmd = ["ros2", "launch", launch_file]

            # Set environment variables
            env = os.environ.copy()
            env['DISPLAY'] = ':1'

            self.launch_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                preexec_fn=os.setsid,
                env=env
            )

            # Wait a bit for launch to initialize
            time.sleep(3)

            if self.launch_process.poll() is None:
                self.get_logger().info("Object detection launched successfully")
                return {"status": "success", "message": "Object detection launched"}
            else:
                return {"status": "error", "message": "Failed to launch object detection"}

        except Exception as e:
            self.get_logger().error(f"Error launching object detection: {e}")
            return {"status": "error", "message": f"Launch error: {str(e)}"}

    def stop_object_detection(self):
        """Stop object detection launch"""
        if not self.launch_process or self.launch_process.poll() is not None:
            return {"status": "error", "message": "Object detection is not running"}

        try:
            # Send SIGTERM to the process group
            os.killpg(os.getpgid(self.launch_process.pid), signal.SIGTERM)

            # Wait for graceful shutdown
            try:
                self.launch_process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                # Force kill if needed
                os.killpg(os.getpgid(self.launch_process.pid), signal.SIGKILL)
                self.launch_process.wait()

            self.launch_process = None
            self.get_logger().info("Object detection stopped successfully")
            return {"status": "success", "message": "Object detection stopped"}

        except Exception as e:
            self.get_logger().error(f"Error stopping object detection: {e}")
            return {"status": "error", "message": f"Stop error: {str(e)}"}

    def process_object_query(self, objects):
        """Process object detection query"""
        if not self.launch_process or self.launch_process.poll() is not None:
            return {"status": "error", "message": "Object detection is not running"}

        try:
            # Reset result state
            self.detection_result = None
            self.result_ready_event.clear()
            self.waiting_for_result = True

            # Send query
            msg = String()
            msg.data = json.dumps(objects)
            self.query_pub.publish(msg)

            # Wait for result with timeout
            if self.result_ready_event.wait(timeout=30.0):
                if self.detection_result:
                    # Process the result to include detailed info
                    processed_result = self.process_detection_result(self.detection_result)
                    return {"status": "success", "data": processed_result}
                else:
                    return {"status": "error", "message": "No detection result received"}
            else:
                self.waiting_for_result = False
                return {"status": "error", "message": "Detection timeout"}

        except Exception as e:
            self.get_logger().error(f"Error processing query: {e}")
            self.waiting_for_result = False
            return {"status": "error", "message": f"Query error: {str(e)}"}

    def process_detection_result(self, result):
        """Process detection result to include detailed information"""
        detected_objects = result.get('detected_objects', {})
        not_found_objects = result.get('not_found_objects', [])

        # Create detailed result with object coordinates and info
        object_dict = {}
        detailed_info = {
            "detection_summary": {
                "total_requested": len(detected_objects) + len(not_found_objects),
                "found": len(detected_objects),
                "not_found": len(not_found_objects)
            },
            "not_found_objects": not_found_objects,
            "detection_details": {}
        }

        for obj_name, info in detected_objects.items():
            # Object coordinates for the dictionary
            position = info.get('position', {})
            object_dict[obj_name] = [
                position.get('x', 0.0),
                position.get('y', 0.0),
                position.get('z', 0.0)
            ]

            # Detailed information
            detailed_info["detection_details"][obj_name] = {
                "confidence": info.get('confidence', 0.0),
                "source_camera": info.get('source_camera', 'unknown'),
                "position": position,
                "camera_coordinates": info.get('camera_coordinates', {}),
                "merged_position": position
            }

        return {
            "object_coordinates": object_dict,
            "detailed_info": detailed_info
        }


class SocketServerHandler:
    def __init__(self, ros_node):
        self.ros_node = ros_node
        self.server_socket = None
        self.running = False

    def start_server(self, host='0.0.0.0', port=8888):
        """Start socket server"""
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        try:
            self.server_socket.bind((host, port))
            self.server_socket.listen(5)
            self.running = True

            print(f"Socket server started on {host}:{port}")
            print("Waiting for connections...")

            while self.running:
                try:
                    client_socket, addr = self.server_socket.accept()
                    print(f"Connection from {addr}")

                    # Handle client in a separate thread
                    client_thread = threading.Thread(
                        target=self.handle_client,
                        args=(client_socket, addr)
                    )
                    client_thread.daemon = True
                    client_thread.start()

                except socket.error:
                    if self.running:
                        print("Socket error occurred")
                    break

        except Exception as e:
            print(f"Server error: {e}")
        finally:
            self.cleanup()

    def handle_client(self, client_socket, addr):
        """Handle individual client connection"""
        try:
            while True:
                # Receive data
                data = client_socket.recv(4096).decode('utf-8')
                if not data:
                    break

                print(f"Received from {addr}: {data}")

                try:
                    request = json.loads(data)
                    response = self.process_request(request)

                    # Send response
                    response_json = json.dumps(response)
                    client_socket.send(response_json.encode('utf-8'))

                except json.JSONDecodeError:
                    error_response = {"status": "error", "message": "Invalid JSON format"}
                    client_socket.send(json.dumps(error_response).encode('utf-8'))

        except Exception as e:
            print(f"Client handler error: {e}")
        finally:
            client_socket.close()
            print(f"Connection with {addr} closed")

    def process_request(self, request):
        """Process client request"""
        command = request.get('command')

        if command == 'launch':
            return self.ros_node.launch_object_detection()

        elif command == 'stop':
            return self.ros_node.stop_object_detection()

        elif command == 'detect':
            objects = request.get('objects', [])
            if not objects:
                return {"status": "error", "message": "No objects specified"}
            return self.ros_node.process_object_query(objects)

        else:
            return {"status": "error", "message": f"Unknown command: {command}"}

    def cleanup(self):
        """Cleanup server resources"""
        self.running = False
        if self.server_socket:
            self.server_socket.close()


def signal_handler(signum, frame):
    """Handle shutdown signals"""
    print("\nShutting down server...")
    sys.exit(0)


def main():
    # Set up signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # Initialize ROS2
    rclpy.init()

    # Create ROS2 node
    ros_node = ObjectDetectionSocketServer()

    # Create socket server
    socket_handler = SocketServerHandler(ros_node)

    # Start ROS2 spinning in a separate thread
    ros_thread = threading.Thread(target=lambda: rclpy.spin(ros_node))
    ros_thread.daemon = True
    ros_thread.start()

    try:
        # Start socket server (blocking)
        socket_handler.start_server(host='0.0.0.0', port=8888)

    except KeyboardInterrupt:
        print("\nServer interrupted")
    finally:
        # Cleanup
        socket_handler.cleanup()
        if ros_node.launch_process and ros_node.launch_process.poll() is None:
            ros_node.stop_object_detection()
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()