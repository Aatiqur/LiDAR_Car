
from setuptools import find_packages, setup

package_name = 'esp32_ros_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shourv',
    maintainer_email='shourv@todo.todo',
    description='ESP32 ROS 2 serial bridge',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bridge_node = esp32_ros_bridge.bridge_node:main',
        ],
    },
)
