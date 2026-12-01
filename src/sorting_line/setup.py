from glob import glob

from setuptools import find_packages, setup

package_name = 'sorting_line'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='michal',
    maintainer_email='michalkaczmarek2004@gmail.com',
    description='Quality control and sorting line: state machine, sensors and robot executor.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'line_manager = sorting_line.line_manager:main',
            'fake_gate = sorting_line.fake_gate:main',
            'fake_robot = sorting_line.fake_robot:main',
            'conveyor_driver = sorting_line.conveyor_driver:main',
            'presence_sensor = sorting_line.presence_sensor:main',
            'gate_detector = sorting_line.gate_detector:main',
            'product_spawner = sorting_line.product_spawner:main',
            'bin_monitor = sorting_line.bin_monitor:main',
            'robot_executor = sorting_line.robot_executor:main',
        ],
    },
)
