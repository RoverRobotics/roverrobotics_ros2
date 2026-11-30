"""Shared by world.launch.py and pro_tracked_sim.launch.py (not a launch file itself).

- gz_server(): runs `gz sim` directly (no shell) with short SIGTERM/SIGKILL escalation, so a server that
  ignores Ctrl-C is terminated after a few seconds instead of keeping the launch alive.
- other_sim_running(): refuses a second simulation in the same GZ_PARTITION. Two servers in one
  partition both answer the spawn service and both publish /clock, /tf and /odometry/wheels, and one
  /cmd_vel drives both robots.
"""

import importlib.util
import os
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory

from launch.actions import ExecuteProcess, Shutdown


def _ros_gz_paths():
    """Model and plugin paths that packages export (<gazebo_ros gazebo_model_path=...>), computed the
    same way as ros_gz_sim's gz_sim.launch.py."""
    path = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    spec = importlib.util.spec_from_file_location('rr_ros_gz_sim_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.GazeboRosPaths.get_paths()


def gz_server(world_path, headless, extra_resource_paths=()):
    model_paths, plugin_paths = _ros_gz_paths()
    env = {
        'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(
            p for p in (os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''), os.environ.get('LD_LIBRARY_PATH', ''),
                        plugin_paths) if p),
        'GZ_SIM_RESOURCE_PATH': os.pathsep.join(
            p for p in (os.environ.get('GZ_SIM_RESOURCE_PATH', ''), *extra_resource_paths, model_paths) if p),
    }
    cmd = [shutil.which('gz') or 'gz', 'sim', '-r', '-v', '2']
    if headless:
        cmd += ['-s', '--headless-rendering']
    cmd.append(world_path)
    return ExecuteProcess(cmd=cmd, name='gazebo', output='screen', additional_env=env,
                          sigterm_timeout='3', sigkill_timeout='3', on_exit=Shutdown())


def other_sim_running(timeout=4.0):
    """Name of a world already served in this GZ_PARTITION, or None."""
    try:
        out = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=timeout).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    for line in out.splitlines():
        if line.startswith('/world/') and line.endswith('/control'):
            return line.split('/')[2]
    return None


def refuse_if_running():
    world = other_sim_running()
    if world:
        raise RuntimeError(
            'A Gazebo simulation (world %r) is already running in GZ_PARTITION=%r. Stop it first, or run '
            'the second one with its own GZ_PARTITION and ROS_DOMAIN_ID; otherwise both robots share '
            '/clock, /tf, /odometry/wheels and /cmd_vel.' % (world, os.environ.get('GZ_PARTITION', '')))
