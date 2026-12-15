from glob import glob
import os

from setuptools import setup

package_name = 'maturo_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@localhost',
    description='Maturo micro-ROS 小车 SLAM 建图工具包',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_tf_bridge = maturo_slam.odom_tf_bridge:main',
            'live_map_view = maturo_slam.live_map_view:main',
            'save_map = maturo_slam.save_map:main',
        ],
    },
)