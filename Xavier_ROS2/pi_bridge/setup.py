from setuptools import setup
import os
from glob import glob

package_name = 'pi_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'hook'), glob('hook/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='khoavd',
    description='Pi ROS1 ↔ Xavier ROS2 TCP bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pi_bridge_client = pi_bridge.pi_bridge_client:main',
        ],
    },
)
