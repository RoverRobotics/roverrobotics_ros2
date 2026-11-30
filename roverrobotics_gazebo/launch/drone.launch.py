"""Spawn the quadcopter (models/rover_quad) into a running Gazebo world and bridge it to ROS.

  ros2 launch roverrobotics_gazebo drone.launch.py x:=0 y:=24 z:=0.05

ROS interface (namespace /quad):
  /quad/cmd_vel        geometry_msgs/Twist  body-frame velocity (linear x y z, angular z) -> MulticopterVelocityControl
  /quad/enable         std_msgs/Bool        false stops the motors (after landing), true re-arms
  /quad/odom           nav_msgs/Odometry    ground-truth odometry, 30 Hz
  /quad/camera/down/image, /quad/camera/down/camera_info     downward camera, 640x480 @ 15 Hz
  /quad/camera/front/image, /quad/camera/front/camera_info   forward camera (11 deg down), 640x480 @ 15 Hz
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, OpaqueFunction

from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('roverrobotics_gazebo')
    cfg = context.launch_configurations
    model = os.path.join(share, 'models', 'rover_quad', 'model.sdf')
    # the model origin sits 0.16 m above the feet
    z = float(cfg['z']) + 0.16
    bridges = [
        '/quad/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/quad/enable@std_msgs/msg/Bool]gz.msgs.Boolean',
        '/quad/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/quad/camera/down/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/quad/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        '/quad/camera/front/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/quad/camera/front/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
    ]
    if cfg['bridge_clock'].lower() in ('1', 'true', 'yes'):
        bridges.insert(0, '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
    return [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-file', model, '-name', 'quad', '-x', cfg['x'], '-y', cfg['y'], '-z', str(z),
                        '-Y', cfg['yaw']]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='quad_gz_bridge',
             output='screen', arguments=bridges, parameters=[{'use_sim_time': True}],
             remappings=[('/quad/gazebo/command/twist', '/quad/cmd_vel')]),
    ]


def generate_launch_description():
    share = get_package_share_directory('roverrobotics_gazebo')
    return LaunchDescription([
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='24.0', description='default: proving ground drone pad'),
        DeclareLaunchArgument('z', default_value='0.05', description='height of the surface under the feet'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('bridge_clock', default_value='false',
                              description='Also bridge /clock (when nothing else does)'),
        OpaqueFunction(function=_nodes),
    ])
