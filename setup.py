from glob import glob

from setuptools import find_packages, setup

package_name = 'stud_zhyzhko_vacuum_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='therapy',
    maintainer_email='therapy@todo.todo',
    description='Vacuum robot that returns to the nearest charging station',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'turtle_tf_broadcaster = stud_zhyzhko_vacuum_pkg.turtle_tf_broadcaster:main',
            'charging_stations = stud_zhyzhko_vacuum_pkg.charging_stations:main',
            'robot_controller = stud_zhyzhko_vacuum_pkg.robot_controller:main',
        ],
    },
)
