"""Localization stack for the sewer robots: IMU + wheel/drum odometry (+ hydrostatic depth for the screw robot) -> `<ns>/loc/odom`,
plus the lidar adapter and (optionally) FAST-LIO2 for mapping.  Start it in a second terminal while cavus_sim.launch.py is running
with the SAME robot / world arguments:

  ros2 launch cavus_sim localization.launch.py                       # wheel robot, realistic world
  ros2 launch cavus_sim localization.launch.py robot:=screw
  ros2 launch cavus_sim localization.launch.py fastlio:=true         # also start FAST-LIO2 (needs the fast_lio package, see README)
"""
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SCALE = {"wheel": 0.77, "screw": 1.0}          # odometer calibration (true distance / odometer distance), see README


def spawn_pose(share, world, robot):
    """x y z yaw of the robot in the world file (the robot is lowered in through a manhole at a known place)"""
    legacy = world in ("both", "wheel", "screw")
    f = (f"sewer_{world}.sdf" if legacy else f"sewer_{robot}.sdf" if world == "pipes" else f"sewer_{world}_{robot}.sdf")
    txt = open(os.path.join(share, "worlds", f)).read()
    m = re.search(rf"<uri>model://cavus_{robot}</uri>.*?<pose>([^<]+)</pose>", txt, re.S)
    v = [float(a) for a in m.group(1).split()]
    return [v[0], v[1], v[2], v[5]]


def launch_setup(context):
    share = get_package_share_directory("cavus_sim")
    robot = LaunchConfiguration("robot").perform(context)
    world = LaunchConfiguration("world").perform(context)
    fastlio = LaunchConfiguration("fastlio").perform(context).lower() in ("true", "1")
    scale = LaunchConfiguration("speed_scale").perform(context)
    scale = SCALE[robot] if scale == "auto" else float(scale)
    sim = {"use_sim_time": True}
    pose = spawn_pose(share, world, robot)
    cpp = LaunchConfiguration("cpp").perform(context).lower() in ("true", "1")     # C++ nodes of package cavus_sim_cpp
    nodes = [
        Node(package="cavus_sim", executable="drive_odom", namespace=robot, name="drive_odom", output="screen",
             parameters=[{"robot": robot}, sim]),
        Node(package="cavus_sim_cpp" if cpp else "cavus_sim", executable="pipe_localizer_cpp" if cpp else "pipe_localizer", namespace=robot, name="pipe_localizer", output="screen",
             parameters=[{"ns": robot, "init_pose": pose, "speed_scale": scale, "use_depth": robot == "screw"}, sim]),
        Node(package="cavus_sim", executable="loc_eval", namespace=robot, name="loc_eval", output="screen", parameters=[sim]),
        Node(package="cavus_sim_cpp" if cpp else "cavus_sim", executable="lidar_adapter_cpp" if cpp else "lidar_adapter", namespace=robot, name="lidar_adapter", output="screen", parameters=[sim]),
    ]
    if robot == "screw":
        nodes.append(Node(package="cavus_sim", executable="depth_sensor", namespace=robot, name="depth_sensor", output="screen", parameters=[sim]))
    if fastlio:
        nodes.append(Node(package="fast_lio", executable="fastlio_mapping", name="fastlio_mapping", output="screen",
                          parameters=[os.path.join(share, "config", f"fast_lio_{robot}.yaml"), sim],
                          remappings=[("/Odometry", f"/{robot}/fastlio/odom"), ("/cloud_registered", f"/{robot}/fastlio/cloud"),
                                      ("/Laser_map", f"/{robot}/fastlio/map")]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="wheel", description="wheel | screw (same as cavus_sim.launch.py)"),
        DeclareLaunchArgument("world", default_value="realistic", description="same as cavus_sim.launch.py"),
        DeclareLaunchArgument("fastlio", default_value="false", description="start FAST-LIO2 as well (package fast_lio must be installed)"),
        DeclareLaunchArgument("cpp", default_value="false", description="use the C++ nodes (package cavus_sim_cpp) for the localizer and the lidar adapter"),
        DeclareLaunchArgument("speed_scale", default_value="auto", description="odometer calibration factor, auto = value measured in the sim"),
        OpaqueFunction(function=launch_setup),
    ])
