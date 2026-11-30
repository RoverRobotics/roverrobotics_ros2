"""Rover test worlds (Gazebo Harmonic): Rover Land proving ground and sidewalk, any Rover robot, optional drone.

  ros2 launch roverrobotics_gazebo world.launch.py world:=proving_ground robot:=pro spawn_zone:=ramp_15
  ros2 launch roverrobotics_gazebo world.launch.py world:=sidewalk robot:=max_4wd spawn_zone:=footpath_north
  ros2 launch roverrobotics_gazebo world.launch.py robot:=none drone:=true headless:=true

Arguments:
  world        proving_ground (Rover Land; alias rover_land) | sidewalk | path to an .sdf (then give x/y/z/yaw via spawn_zone:=custom)
  robot        pro (tracked, flippers) | pro_4wd | pro_2wd | zero | mini | mini_2wd | miti | miti_65 |
               miti_neo | max (= max_4wd = max_150) | max_4wd | max_150 | max_150_neo | max_130 |
               max_130_neo | max_2wd | mega | none
  spawn_zone   a zone name from worlds/zones.yaml (default: first zone of the world); list_zones:=true prints them;
               custom (or x/y/z/yaw given without spawn_zone): spawn at x, y, z, yaw
  drone        true: spawn the quadcopter at drone_zone (default drone_pad, or next to the robot)
  camera       true: mount a forward RGB camera on the robot (/front_camera/image)
  headless     true: server only, no Gazebo GUI
  rviz         true: start RViz
  traffic      sidewalk world only (default true): run scripts/city_traffic.py (crossing signals on
               /city/crossing_<a|b>/state, scripted vehicles); false leaves the signals and vehicles still
"""

import math
import os
import sys

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_dwb, sys.dont_write_bytecode = sys.dont_write_bytecode, True   # no __pycache__ in share/
import rr_gz_common  # noqa: E402
sys.dont_write_bytecode = _dwb

PKG = 'roverrobotics_gazebo'
SPAWN_NODE = 'spawn_rover'    # ros_gz_sim create node that spawns the robot; the camera mast waits for it
XYZ_DEFAULTS = {'x': '0.0', 'y': '0.0', 'z': '0.05', 'yaw': '0.0'}

# robot key -> (URDF in roverrobotics_description/urdf, camera mount x, z above base_link)
WHEELED = {
    'pro_4wd': ('rover_4wd.urdf', 0.25, 0.26),
    'pro_2wd': ('rover_2wd.urdf', 0.25, 0.26),
    'zero': ('rover_2wd.urdf', 0.25, 0.26),        # no Zero URDF exists; the 2WD + castor base stands in
    'mini': ('mini.urdf', 0.25, 0.27),
    'mini_2wd': ('mini_2wd.urdf', 0.25, 0.27),
    'miti': ('miti.urdf', 0.25, 0.33),
    'miti_65': ('miti_65.urdf', 0.25, 0.29),
    'miti_neo': ('miti_neo.urdf', 0.25, 0.34),
    'max': ('max_150.urdf', 0.30, 0.39),           # Max 4WD, 15 in wheels (same as max_4wd)
    'max_4wd': ('max_150.urdf', 0.30, 0.39),
    'max_150': ('max_150.urdf', 0.30, 0.39),       # same as max / max_4wd
    'max_150_neo': ('max_150_neo.urdf', 0.30, 0.40),
    'max_130': ('max_130.urdf', 0.30, 0.37),
    'max_130_neo': ('max_130_neo.urdf', 0.30, 0.38),
    'max_2wd': ('rover_2wd.urdf', 0.25, 0.26),     # no Max 2WD URDF exists; the 2WD + castor base stands in
    'mega': ('mega.urdf', 0.55, 0.62),            # front of the payload deck, above the chassis lip
}
# URDFs without the rplidar accessory (sensor includes commented out) carry no gz Sensors system, so
# cameras (camera:=true mast, drone, any camera spawned later) would never render; for these a static
# helper model loads it once.
NO_SENSORS_SYSTEM = {'mini_2wd', 'max_130_neo', 'max_150_neo'}
SENSORS_HELPER_SDF = ('<?xml version="1.0"?><sdf version="1.9"><model name="rr_sensors_system"><static>true</static>'
                      '<pose>0 0 -5 0 0 0</pose><link name="l"/>'
                      '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
                      '<render_engine>ogre2</render_engine></plugin></model></sdf>')
PRO_CAMERA = (0.25, 0.22)
WORLDS = {'proving_ground': 'rover_proving_ground.sdf', 'sidewalk': 'rover_sidewalk.sdf'}
WORLD_ALIASES = {'rover_land': 'proving_ground'}   # the proving ground is branded "Rover Land"


def _truthy(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def _is_robot_spawn(action):
    try:
        # node_name is e.g. '<node_namespace_unspecified>/spawn_rover'
        return str(getattr(action, 'node_name', '')).split('/')[-1] == SPAWN_NODE
    except RuntimeError:     # a Node whose name is not expanded yet
        return False


def _camera_mast_sdf(robot_model):
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><model name="front_camera_mast">
  <link name="camera_link">
    <gravity>false</gravity>
    <inertial><mass>0.05</mass><inertia><ixx>1e-5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-5</iyy><iyz>0</iyz><izz>1e-5</izz></inertia></inertial>
    <visual name="body"><geometry><box><size>0.03 0.09 0.03</size></box></geometry>
      <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
    <sensor name="front_camera" type="camera">
      <always_on>1</always_on><update_rate>15</update_rate>
      <topic>/front_camera/image</topic>
      <camera><horizontal_fov>1.2</horizontal_fov><image><width>1280</width><height>720</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>60</far></clip></camera>
    </sensor>
  </link>
  <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
    <parent_link>camera_link</parent_link>
    <child_model>{robot_model}</child_model>
    <child_link>base_link</child_link>
    <detach_topic>/front_camera_mast/detach</detach_topic>
  </plugin>
</model></sdf>'''


def _launch(context):
    share = get_package_share_directory(PKG)
    desc_share = get_package_share_directory('roverrobotics_description')
    world_arg = context.launch_configurations['world']
    world_arg = WORLD_ALIASES.get(world_arg, world_arg)
    robot = context.launch_configurations['robot']
    zone_name = context.launch_configurations['spawn_zone']
    drone = _truthy(context.launch_configurations['drone'])
    camera = _truthy(context.launch_configurations['camera'])
    headless = context.launch_configurations['headless']
    rviz = context.launch_configurations['rviz']

    with open(os.path.join(share, 'worlds', 'zones.yaml')) as fh:
        all_zones = yaml.safe_load(fh)
    if world_arg in WORLDS:
        world_path = os.path.join(share, 'worlds', WORLDS[world_arg])
        zones = all_zones.get(world_arg, {})
    else:
        world_path = world_arg if os.path.isabs(world_arg) else os.path.join(share, 'worlds', world_arg)
        zones = {}
    zones = dict(zones)
    zones['custom'] = {k: float(context.launch_configurations[k]) for k in ('x', 'y', 'z', 'yaw')}

    if _truthy(context.launch_configurations['list_zones']):
        lines = ['%-22s x %7.2f  y %7.2f  z %5.2f  yaw %6.2f  %s' % (n, z['x'], z['y'], z['z'], z['yaw'],
                                                                     z.get('description', ''))
                 for n, z in zones.items()]
        return [LogInfo(msg='Zones for %s:\n' % world_arg + '\n'.join(lines)), Shutdown()]

    given_xyz = [k for k in ('x', 'y', 'z', 'yaw') if context.launch_configurations[k] != XYZ_DEFAULTS[k]]
    notes = []
    if not zone_name:
        if given_xyz:
            zone_name = 'custom'
            notes.append('%s given without spawn_zone: using spawn_zone:=custom' % '/'.join(given_xyz))
        else:
            zone_name = next(iter(zones)) if len(zones) > 1 else 'custom'
    elif given_xyz and zone_name != 'custom':
        notes.append('WARNING: %s ignored, spawn_zone:=%s sets the pose (use spawn_zone:=custom)'
                     % ('/'.join(given_xyz), zone_name))
    if zone_name not in zones:
        raise RuntimeError('spawn_zone %r not in zones.yaml for %r; choose from: %s'
                           % (zone_name, world_arg, ', '.join(zones)))
    zp = zones[zone_name]
    x, y, z, yaw = (float(zp['x']), float(zp['y']), float(zp['z']), float(zp['yaw']))

    if robot != 'pro' and robot != 'none' and robot not in WHEELED:
        raise RuntimeError('robot %r unknown; choose pro, none or one of %s' % (robot, ', '.join(WHEELED)))
    if camera and robot == 'none':
        notes.append('WARNING: camera:=true ignored with robot:=none (the camera mounts on a robot)')
    rr_gz_common.refuse_if_running()

    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        LogInfo(msg='world %s, robot %s at %s (%.2f, %.2f, %.2f, yaw %.2f)%s'
                % (os.path.basename(world_path), robot, zone_name, x, y, z, yaw,
                   ', drone' if drone else '')),
    ] + [LogInfo(msg=n) for n in notes]
    clock_bridged = False
    robot_model = None

    if robot == 'pro':
        robot_model = 'rover_pro'
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'pro_tracked_sim.launch.py')),
            launch_arguments={'world': world_path, 'headless': headless, 'rviz': rviz,
                              'x_pose': str(x), 'y_pose': str(y), 'z_pose': str(z),
                              'yaw': str(yaw), 'sim_guard': 'false'}.items()))
        clock_bridged = True
        cam_x, cam_z = PRO_CAMERA
    else:
        actions.append(rr_gz_common.gz_server(world_path, _truthy(headless)))
        if robot in WHEELED:
            robot_model = 'rover'
            urdf, cam_x, cam_z = WHEELED[robot]
            import xacro
            robot_desc = xacro.process_file(os.path.join(desc_share, 'urdf', urdf)).toxml()
            actions += [
                Node(package='robot_state_publisher', executable='robot_state_publisher',
                     parameters=[{'use_sim_time': True, 'robot_description': robot_desc}], output='screen'),
                Node(package='ros_gz_sim', executable='create', output='screen', name=SPAWN_NODE,
                     arguments=['-string', robot_desc, '-name', robot_model, '-x', str(x), '-y', str(y),
                                '-z', str(z), '-Y', str(yaw)]),
                Node(package='ros_gz_bridge', executable='parameter_bridge', name='rover_gz_bridge',
                     output='screen', parameters=[{'use_sim_time': True}],
                     arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                                '/odometry/wheels@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                                '/tf_gazebo@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU'],
                     remappings=[('/tf_gazebo', '/tf')]),
            ]
            clock_bridged = True
            if _truthy(rviz):
                actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                                    arguments=['-d', os.path.join(desc_share, 'rviz', 'urdf.rviz')],
                                    parameters=[{'use_sim_time': True}]))

    if camera and robot_model:
        c, s = math.cos(yaw), math.sin(yaw)
        mast = Node(package='ros_gz_sim', executable='create', output='screen',
                    arguments=['-string', _camera_mast_sdf(robot_model), '-name', 'front_camera_mast',
                               '-x', str(x + c * cam_x), '-y', str(y + s * cam_x), '-z', str(z + cam_z),
                               '-Y', str(yaw)])
        # spawn the mast once the robot exists: after its `create` node has exited (the robot is in the
        # world then), not on a wall-clock timer that a slow first start can outrun
        actions += [
            RegisterEventHandler(OnProcessExit(
                target_action=_is_robot_spawn,
                on_exit=[TimerAction(period=1.0, actions=[mast])])),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='front_camera_bridge',
                 output='screen', parameters=[{'use_sim_time': True}],
                 arguments=['/front_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                            '/front_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),
            Node(package='tf2_ros', executable='static_transform_publisher', name='front_camera_tf',
                 arguments=['--x', str(cam_x), '--z', str(cam_z), '--frame-id', 'base_link',
                            '--child-frame-id', 'front_camera_link'],
                 parameters=[{'use_sim_time': True}]),
            Node(package='tf2_ros', executable='static_transform_publisher', name='front_camera_optical_tf',
                 # child = the frame_id gz stamps on the images (optical convention, z forward)
                 arguments=['--roll', str(-math.pi / 2), '--yaw', str(-math.pi / 2), '--frame-id',
                            'front_camera_link', '--child-frame-id',
                            'front_camera_mast/camera_link/front_camera'],
                 parameters=[{'use_sim_time': True}]),
        ]

    if drone:
        dz = context.launch_configurations['drone_zone']
        if dz in zones:
            d = zones[dz]
            dx, dy, dzz, dyaw = float(d['x']), float(d['y']), float(d['z']), float(d['yaw'])
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy, dzz, dyaw = x - 1.5 * s, y + 1.5 * c, z, yaw
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'drone.launch.py')),
            launch_arguments={'x': str(dx), 'y': str(dy), 'z': str(dzz), 'yaw': str(dyaw),
                              'bridge_clock': 'false' if clock_bridged else 'true'}.items()))
        clock_bridged = True

    # always for robots without one (so any camera added later, e.g. from the gz GUI, renders);
    # robot:=none only when a camera or the drone is requested
    if robot in NO_SENSORS_SYSTEM or (robot == 'none' and (camera or drone)):
        actions.append(Node(package='ros_gz_sim', executable='create', output='screen',
                            arguments=['-string', SENSORS_HELPER_SDF, '-name', 'rr_sensors_system']))

    # signals + scripted traffic of the sidewalk (city) world, only for that world
    if os.path.basename(world_path) == WORLDS['sidewalk'] and _truthy(context.launch_configurations['traffic']):
        cfg = os.path.join(os.path.dirname(world_path), 'city_traffic.yaml')
        if not os.path.exists(cfg):
            cfg = os.path.join(share, 'worlds', 'city_traffic.yaml')
        actions.append(Node(package=PKG, executable='city_traffic.py', name='city_traffic', output='screen',
                            arguments=[cfg], respawn=True, respawn_delay=2.0))

    if not clock_bridged:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
                            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='proving_ground',
                              description='proving_ground (alias rover_land) | sidewalk | path to an .sdf'),
        DeclareLaunchArgument('robot', default_value='pro',
                              description='pro | ' + ' | '.join(WHEELED) + ' | none'),
        DeclareLaunchArgument('spawn_zone', default_value='',
                              description='Zone name from worlds/zones.yaml (empty: first zone)'),
        DeclareLaunchArgument('list_zones', default_value='false', description='Print the zones and exit'),
        DeclareLaunchArgument('drone', default_value='false', description='Spawn the quadcopter'),
        DeclareLaunchArgument('drone_zone', default_value='drone_pad',
                              description='Zone for the drone (falls back to 1.5 m left of the robot)'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='Mount a forward camera on the robot (/front_camera/image)'),
        DeclareLaunchArgument('headless', default_value='false', description='Server only, no GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument('traffic', default_value='true',
                              description='Sidewalk world: run the crossing signals and scripted traffic'),
        DeclareLaunchArgument('x', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('y', default_value='0.0', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('z', default_value='0.05', description='spawn_zone:=custom only'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn_zone:=custom only'),
        OpaqueFunction(function=_launch),
    ])
