from setuptools import find_packages, setup

package_name = 'collect_map_gps'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/scan_map.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TranDoanManh',
    maintainer_email='doanmanhtran1995@gmail.com',
    description='ROS2 package for collecting map using GPS',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'write_node = collect_map_gps.write_node_in_graph:main',
            'pubkey_node = collect_map_gps.pub_key:main',
        ],
    },
)
