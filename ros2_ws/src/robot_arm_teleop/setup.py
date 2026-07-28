from setuptools import find_packages, setup

package_name = 'robot_arm_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'rclpy',
        'geometry_msgs',
        'moveit_msgs',
    ],
    zip_safe=True,
    maintainer='sergio',
    maintainer_email='sergarac28@gmail.com',
    description='Teleoperation package to receive the end effector position through the users input and send it to MoveIt2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_arm_teleop = robot_arm_teleop.robot_arm_teleop:main',
        ],
    },
)
