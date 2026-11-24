from glob import glob
from setuptools import setup

package_name = 'lite3_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='caven',
    maintainer_email='cavenchia@gmail.com',
    description='Online SLAM + Nav2 for the Lite3 (Mid-360 + Gemini 335).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'flat_base = lite3_navigation.flat_base:main',
            'loc_guard = lite3_navigation.loc_guard:main',
            'scan_gate = lite3_navigation.scan_gate:main',
            'body_crop = lite3_navigation.body_crop:main',
            'cloud_relay = lite3_navigation.cloud_relay:main',
            'odom_level = lite3_navigation.odom_level:main',
            'imu_gate = lite3_navigation.imu_gate:main',
            'imu_restamp = lite3_navigation.imu_restamp:main',
            'lab_launch_report = lite3_navigation.lab_launch_report:main',
            'grid_costmap = lite3_navigation.grid_costmap:main',
        ],
    },
)
