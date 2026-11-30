"""Rover Pro, tracked (flipper) configuration, in Gazebo Harmonic (gz-sim 8).

Drive it like the real robot: publish /cmd_vel (linear.x, angular.z; angular.y = raw
flipper effort, e.g. the PS4/PS5 teleop with topics_pro.yaml). pro_sim_cmd_vel.py turns
that into track and flipper commands with the measured flipper speed curve.

  ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py
  ros2 launch roverrobotics_gazebo pro_tracked_sim.launch.py headless:=true rviz:=false

Arguments: world (file in roverrobotics_gazebo/worlds or an absolute path), headless,
rviz, sensors (lidar + IMU, need GPU rendering), track_model (rollers | tracked),
publish_odom_tf, x_pose/y_pose/z_pose/yaw.

track_model rollers (default) builds every belt from overlapping driven rollers (DiffDrive,
one belt speed per side), so the Pro climbs steps and stairs with its flippers; tracked is
the gz TrackedVehicle model, which only pushes along each belt and stops at every edge.
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True   # no __pycache__ in share/
import rr_gz_common  # noqa: E402
sys.dont_write_bytecode = _dwb


def _truthy(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _gazebo(context):
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(get_package_share_directory('roverrobotics_gazebo'), 'worlds', world)
    if _truthy(LaunchConfiguration('sim_guard').perform(context)):
        rr_gz_common.refuse_if_running()
    gz_sim = rr_gz_common.gz_server(world, _truthy(LaunchConfiguration('headless').perform(context)))

    bridges = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/rover_pro/tracks/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/rover_pro/flipper/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
        '/odometry/wheels@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    remaps = []
    if _truthy(LaunchConfiguration('publish_odom_tf').perform(context)):
        # odom -> base_link from the TrackedVehicle system (gz /tf_gazebo) onto ROS /tf
        bridges.append('/tf_gazebo@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        remaps.append(('/tf_gazebo', '/tf'))
    if _truthy(LaunchConfiguration('sensors').perform(context)):
        bridges += ['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU']
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='pro_gz_bridge',
        arguments=bridges,
        remappings=remaps,
        parameters=[{'use_sim_time': True}],
        output='screen')
    return [gz_sim, bridge]


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('roverrobotics_description'),
                        'urdf', 'flipper.urdf')
    rviz_config = os.path.join(get_package_share_directory('roverrobotics_description'),
                               'rviz', 'urdf.rviz')
    robot_desc = ParameterValue(
        Command(['xacro ', urdf, ' sensors:=', LaunchConfiguration('sensors'),
                 ' sim_wheels:=', PythonExpression(
                     ["'true' if '", LaunchConfiguration('track_model'), "' == 'rollers' else 'false'"])]),
        value_type=str)

    args = [
        DeclareLaunchArgument('world', default_value='pro_tracks.sdf',
                              description='World file in roverrobotics_gazebo/worlds, or a path'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Server only, no Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument('sensors', default_value='true',
                              description='Lidar and IMU on the payload (GPU rendering)'),
        DeclareLaunchArgument('track_model', default_value='rollers',
                              choices=['rollers', 'tracked'],
                              description='rollers: driven roller rows along every belt (climbs '
                                          'steps and stairs); tracked: gz TrackedVehicle '
                                          '(stops at edges)'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true',
                              description='Bridge odom -> base_link to /tf (false when an '
                                          'EKF publishes it)'),
        DeclareLaunchArgument('sim_guard', default_value='true',
                              description='Refuse to start if a simulation already runs in this GZ_PARTITION'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('z_pose', default_value='0.02'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rover',
        arguments=['-topic', '/robot_description', '-name', 'rover_pro',
                   '-x', LaunchConfiguration('x_pose'), '-y', LaunchConfiguration('y_pose'),
                   '-z', LaunchConfiguration('z_pose'), '-Y', LaunchConfiguration('yaw')],
        output='screen')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
        output='screen')

    cmd_vel = Node(
        package='roverrobotics_gazebo',
        executable='pro_sim_cmd_vel.py',
        parameters=[{'use_sim_time': True}],
        output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription(args + [
        OpaqueFunction(function=_gazebo),
        robot_state_publisher,
        spawn,
        cmd_vel,
        rviz,
    ])
