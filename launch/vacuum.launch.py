import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node

PKG = 'stud_zhyzhko_vacuum_pkg'


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory(PKG), 'config', 'stations.yaml')
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node',
             on_exit=Shutdown()),
        Node(package=PKG, executable='turtle_tf_broadcaster', output='screen'),
        Node(package=PKG, executable='charging_stations', output='screen',
             parameters=[config]),
        Node(package=PKG, executable='robot_controller', output='screen',
             parameters=[config]),
    ])
