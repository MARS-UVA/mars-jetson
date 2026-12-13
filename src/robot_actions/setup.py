from setuptools import setup


setup(
    name='robot_actions',
    version='0.0.0',
    packages=['robot_actions'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_actions']),
        ('share/robot_actions', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MARS',
    maintainer_email='ericzn248@gmail.com',
    description='ROS 2 action servers for robot-specific operations.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'dig_node = robot_actions.dig:main',
        'dump_node = robot_actions.dump:main',
        'raise_arms = robot_actions.raise_arms:main',
        'empty_drums = robot_actions.empty_drums:main',
        'spin = robot_actions.spin:main',
        'drive_straight = robot_actions.drive_straight:main',
    ]},
)
