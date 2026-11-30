"""Rover Pro tracked (flipper) model in Gazebo: kept for the old name.

Same as pro_tracked_sim.launch.py, which also takes headless, rviz, sensors and
publish_odom_tf. The world argument defaults to maze.sdf here, as before.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    tracked = os.path.join(get_package_share_directory('roverrobotics_gazebo'),
                           'launch', 'pro_tracked_sim.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='maze.sdf',
                              description='World file to use in Gazebo'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(tracked),
            launch_arguments={'world': LaunchConfiguration('world')}.items()),
    ])
