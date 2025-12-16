#!/usr/bin/env python3
"""
Test script for socket communication system
"""
import json
import socket
import time
import threading


def test_socket_connection():
    """Test basic socket connection"""
    print("Testing socket connection...")

    try:
        # Create test socket
        test_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        test_socket.settimeout(5)

        # Try to connect to localhost
        test_socket.connect(('localhost', 8888))
        print("✓ Successfully connected to localhost:8888")

        # Send test message
        test_msg = {"command": "test"}
        test_socket.send(json.dumps(test_msg).encode('utf-8'))

        # Close connection
        test_socket.close()

        return True

    except Exception as e:
        print(f"✗ Connection test failed: {e}")
        return False


def test_launch_command():
    """Test launch command"""
    print("\nTesting launch command...")

    try:
        client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        client_socket.connect(('localhost', 8888))

        command = {"command": "launch"}
        client_socket.send(json.dumps(command).encode('utf-8'))

        response = client_socket.recv(4096).decode('utf-8')
        result = json.loads(response)

        client_socket.close()

        if result.get("status") == "success":
            print("✓ Launch command successful")
            return True
        else:
            print(f"✗ Launch command failed: {result.get('message')}")
            return False

    except Exception as e:
        print(f"✗ Launch test failed: {e}")
        return False


def test_detect_command():
    """Test object detection command"""
    print("\nTesting detect command...")

    try:
        client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        client_socket.connect(('localhost', 8888))

        command = {
            "command": "detect",
            "objects": ["cup", "bottle"]
        }
        client_socket.send(json.dumps(command).encode('utf-8'))

        # Wait for response (detection might take time)
        client_socket.settimeout(35)
        response = client_socket.recv(8192).decode('utf-8')
        result = json.loads(response)

        client_socket.close()

        print(f"Detection result: {result.get('status')}")
        if result.get("status") == "success":
            print("✓ Detect command successful")
            data = result.get("data", {})
            coords = data.get("object_coordinates", {})
            print(f"  Found objects: {list(coords.keys())}")
            return True
        else:
            print(f"✗ Detect command failed: {result.get('message')}")
            return False

    except Exception as e:
        print(f"✗ Detection test failed: {e}")
        return False


def test_stop_command():
    """Test stop command"""
    print("\nTesting stop command...")

    try:
        client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        client_socket.connect(('localhost', 8888))

        command = {"command": "stop"}
        client_socket.send(json.dumps(command).encode('utf-8'))

        response = client_socket.recv(4096).decode('utf-8')
        result = json.loads(response)

        client_socket.close()

        if result.get("status") == "success":
            print("✓ Stop command successful")
            return True
        else:
            print(f"✗ Stop command failed: {result.get('message')}")
            return False

    except Exception as e:
        print(f"✗ Stop test failed: {e}")
        return False


def main():
    print("="*50)
    print("SOCKET COMMUNICATION TEST")
    print("="*50)
    print("Make sure the socket server is running before starting this test!")
    print("Run: python3 object_detection_socket_server.py")
    print("-"*50)

    input("Press Enter when server is ready...")

    # Test sequence
    tests = [
        ("Connection Test", test_socket_connection),
        ("Launch Command", test_launch_command),
        ("Detect Command", test_detect_command),
        ("Stop Command", test_stop_command)
    ]

    passed = 0
    total = len(tests)

    for test_name, test_func in tests:
        print(f"\n{'='*20} {test_name} {'='*20}")

        if test_func():
            passed += 1

        time.sleep(1)  # Brief pause between tests

    print("\n" + "="*50)
    print("TEST SUMMARY")
    print("="*50)
    print(f"Passed: {passed}/{total}")

    if passed == total:
        print("🎉 All tests passed!")
    else:
        print("⚠️  Some tests failed")

    print("="*50)


if __name__ == '__main__':
    main()