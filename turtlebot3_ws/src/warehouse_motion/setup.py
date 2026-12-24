from setuptools import find_packages, setup

package_name = 'warehouse_motion'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rahul-jain',
    maintainer_email='rahul-jain@localhost',
    description='ROS 2 Gazebo warehouse robot motion controller',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_control = warehouse_motion.robot_controller:main',
        ],
    },
)
