from setuptools import find_packages, setup

package_name = 'ros2_gazebo_maze_generator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rafael Carbonell Lázaro',
    maintainer_email='rafapenya96@gmail.com',
    description='Random maze generator for ROS 2 / Gazebo Harmonic',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'generate_maze = ros2_gazebo_maze_generator.generate_maze:main',
        ],
    },
)
