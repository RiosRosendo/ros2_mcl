from setuptools import setup
import os
from glob import glob

package_name = 'ros2_mcl'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rosendorios',
    maintainer_email='a01198515@tec.mx',
    description='Monte Carlo Localization in ROS2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mcl_node = ros2_mcl.mcl_node:main',
            'robot_simulator = ros2_mcl.robot_simulator:main',
            'map_publisher = ros2_mcl.map_publisher:main',
            'odom_tf_publisher = ros2_mcl.odom_tf_publisher:main',
        ],
    },
)
