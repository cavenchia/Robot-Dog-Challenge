from glob import glob
from setuptools import setup

package_name = 'lite3_obstacle_crossing'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='caven',
    maintainer_email='cavenchia@gmail.com',
    description='Find, approach and cross obstacles with the DEEP Robotics Lite3.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_detector = lite3_obstacle_crossing.obstacle_detector:main',
            'crossing_manager = lite3_obstacle_crossing.crossing_manager:main',
            'mission_runner = lite3_obstacle_crossing.mission_runner:main',
            'terrain_gate = lite3_obstacle_crossing.terrain_gate:main',
            'gait_check = lite3_obstacle_crossing.gait_check:main',
            'teleop_override = lite3_obstacle_crossing.teleop_override:main',
            'scene_spotter = lite3_obstacle_crossing.scene_spotter:main',
            'scene_agnes = lite3_obstacle_crossing.scene_agnes:main',
            'mock_ai_server = lite3_obstacle_crossing.mock_ai_server:main',
            'scene_check = lite3_obstacle_crossing.scene_check:main',
            'ai_gait_test = lite3_obstacle_crossing.ai_gait_test:main',
            'drone_launch = lite3_obstacle_crossing.drone_launch:main',
        ],
    },
)
