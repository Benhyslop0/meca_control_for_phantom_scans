import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'meca_camera'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),   # finds src_camera (it has __init__.py)
    data_files=[
        # registers the package with ROS 2 (needs resource/meca_camera to exist)
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # installs package.xml
        ('share/' + package_name, ['package.xml']),
        # installs any launch files in launch/
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        #file with camera data points in mask
        (os.path.join('share', package_name, 'data'), glob('yolo_stuff/model_training_images/3d_point_datav1.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='benhyslop',
    maintainer_email='you@example.com',
    description='RealSense camera node, image listener and YOLO data capture',
    license='MIT',
    entry_points={
        'console_scripts': [
            # <executable name> = <python package>.<file>:<function>
            'camera_listener = src_camera.listener_node:main',
            'camera_node = src_camera.listener_node:main',
            'csv_reader = src_camera.csv_reader:main',
            'base_link_pointcloud = src_camera.csv_reader:transformer_main',
        ],
    },
)
