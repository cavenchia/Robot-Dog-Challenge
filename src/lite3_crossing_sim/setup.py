from glob import glob
from setuptools import setup

package_name = 'lite3_crossing_sim'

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
    description='Headless kinematic Lite3 + fake Nav2 + depth camera for testing obstacle crossing.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_lite3 = lite3_crossing_sim.fake_lite3:main',
            'fake_nav2 = lite3_crossing_sim.fake_nav2:main',
            'override_script = lite3_crossing_sim.override_script:main',
        ],
    },
)
