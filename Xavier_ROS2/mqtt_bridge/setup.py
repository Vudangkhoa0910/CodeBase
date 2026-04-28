from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'mqtt_bridge'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,  
    maintainer='KhoaVD',
    maintainer_email='robot.alphaasimov@gmail.com',
    description='ROS2 MQTT Bridge Package',
    license='MIT',
    url='https://github.com/alphaasimov/mqtt_bridge',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mqtt_bridge_node_bulldog = mqtt_bridge.mqtt_bridge_node_bulldog:main',
        ],
    },
)