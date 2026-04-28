from setuptools import setup

package_name = 'imu_tl720d'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/imu_tl720d.launch.py']),
        # Ensure a ROS2 discoverable executable lives at lib/package_name/imu_node
        ('lib/' + package_name, ['scripts/imu_node']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TranDoanManh',
    maintainer_email='doanmanhtran1995@gmail.com',
    description='ROS2 node for TL720D IMU via CAN bus',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'imu_node = imu_tl720d.imu_node:main',
        ],
    },
)


