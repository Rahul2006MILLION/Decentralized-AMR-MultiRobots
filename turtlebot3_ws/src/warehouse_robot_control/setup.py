from setuptools import setup
from glob import glob
import os

package_name = 'warehouse_robot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Warehouse Robotics Team',
    maintainer_email='student@example.com',
    description='ROS 2 controller and P2P agents for warehouse AMRs',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_control = warehouse_robot_control.robot_controller:main',
            'two_robot_intersection = warehouse_robot_control.two_robot_intersection:main',
            'p2p_agent = warehouse_robot_control.p2p_agent:main',
        ],
    },
)
