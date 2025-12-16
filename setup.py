import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'triple_depth2object_position'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Include config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        # Include RViz configs
        (os.path.join('share', package_name, 'config'),
            glob('config/*.rviz')),
        # Include message files
        (os.path.join('share', package_name, 'msg'),
            glob('msg/*.msg')),
        # Include scripts
        (os.path.join('share', package_name, 'scripts'),
            glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your_email@example.com',
    description='ROS2 package for 3D object detection and mapping using dual Intel RealSense D435 cameras',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'charuco_stereo_calibration = dual_camera_system.charuco_stereo_calibration:main',
            'charuco_base_calibration = dual_camera_system.charuco_base_calibration:main',
            'marker_visualizer = dual_camera_system.visualization.marker_visualizer:main',
            'camera_frame_publisher = dual_camera_system.visualization.camera_frame_publisher:main',
            'pointcloud_merger = dual_camera_system.mapping.pointcloud_merger:main',
            'object_detection_3d = dual_camera_system.detection.object_detection_3d:main',
            'test_query_publisher = dual_camera_system.test_query_publisher:main',
        ],
    },
)