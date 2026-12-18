from glob import glob
from setuptools import setup

package_name = 'maturo_map'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='Maturo 小车完整建图工具链',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'tf_bridge = maturo_map.tf_bridge:main',
            'scan_filter = maturo_map.scan_filter:main',
            'live_map = maturo_map.live_map:main',
            'save_map = maturo_map.save_map:main',
            'map_quality = maturo_map.map_quality:main',
            'map_to_world = maturo_map.map_to_world:main',
            'sim_build = maturo_map.sim_build:main',
            'sim_manager = maturo_map.sim_manager:main',
            'sim_world = maturo_map.sim_world:main',
            'explore = maturo_map.explore:main',
        ],
    },
)