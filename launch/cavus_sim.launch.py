"""Cavus sewer simulation: Gazebo Harmonic + ROS 2 Humble.

ONE robot in ONE world per launch:
ros2 launch cavus_sim cavus_sim.launch.py                                   # wheel robot, realistic German-style sewer (clay pipes, DN400)
ros2 launch cavus_sim cavus_sim.launch.py robot:=screw                      # screw robot, same route as DN600 with standing sewage
ros2 launch cavus_sim cavus_sim.launch.py world:=realistic_uk               # UK style: brick arch + cement invert
ros2 launch cavus_sim cavus_sim.launch.py world:=pipes robot:=wheel         # the old straight 30 m test pipe
ros2 launch cavus_sim cavus_sim.launch.py gui:=false rviz:=true             # headless gazebo (server only)
(world:=wheel | screw | both still select the old straight-pipe worlds.)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_NAME = "cavus_sewer"
# apt's gz.msgs10 python files were generated with an old protoc; a newer pip protobuf (e.g. in ~/.local) refuses to load them.
# The pure-python implementation always works (slower, irrelevant for these small messages).
PB_ENV = {"PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION": "python"}


def robots_for(world):
    return {"both": ["wheel", "screw"], "wheel": ["wheel"], "screw": ["screw"]}[world]


def bridge_args(ns):
    a = [
        f"/{ns}/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
        f"/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        f"/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
        f"/{ns}/ptz/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        f"/{ns}/ptz/roll_cmd@std_msgs/msg/Float64]gz.msgs.Double",
        f"/{ns}/ptz/swivel_cmd@std_msgs/msg/Float64]gz.msgs.Double",
    ]
    a += [f"/{ns}/insta/{f}@sensor_msgs/msg/Image[gz.msgs.Image" for f in ("front", "back", "left", "right", "up", "down")]
    if ns == "wheel":
        a.append("/wheel/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist")
    else:
        a += ["/screw/drum_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
              "/screw/drum_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double"]
    return a


def launch_setup(context):
    share = get_package_share_directory("cavus_sim")
    world = LaunchConfiguration("world").perform(context)
    robot = LaunchConfiguration("robot").perform(context)
    legacy = world in ("both", "wheel", "screw")
    if not legacy:
        assert robot in ("wheel", "screw"), "robot must be wheel or screw"
    closed = LaunchConfiguration("closed").perform(context).lower() in ("true", "1")
    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1")
    autonomous = LaunchConfiguration("autonomous").perform(context).lower() in ("true", "1")
    sweep = LaunchConfiguration("ptz_sweep").perform(context).lower() in ("true", "1")
    insta_w = int(LaunchConfiguration("insta_width").perform(context))
    if legacy:
        robots = robots_for(world)
        sdf = os.path.join(share, "worlds", f"sewer_{world}{'_closed' if closed else ''}.sdf")
        path_file = ""
        rviz_name = world
    elif world == "pipes":
        robots = [robot]
        sdf = os.path.join(share, "worlds", f"sewer_{robot}{'_closed' if closed else ''}.sdf")
        path_file = ""
        rviz_name = robot
    else:                                                  # realistic | realistic_uk
        robots = [robot]
        sdf = os.path.join(share, "worlds", f"sewer_{world}_{robot}.sdf")
        path_file = os.path.join(share, "worlds", "paths", f"realistic_{robot}.json")
        rviz_name = robot
    sim = {"use_sim_time": True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {'' if gui else '-s --headless-rendering '}{sdf}", "on_exit_shutdown": "true"}.items())

    bridge_list = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    for r in robots:
        bridge_list += bridge_args(r)
    nodes = [gz,
             Node(package="ros_gz_bridge", executable="parameter_bridge", name="cavus_bridge", output="screen",
                  arguments=bridge_list, parameters=[sim])]
    for r in robots:
        urdf = os.path.join(share, "urdf", f"cavus_{r}.urdf")
        desc = open(urdf).read()
        nodes += [
            Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=r, name="robot_state_publisher",
                 parameters=[{"robot_description": desc, "frame_prefix": f"{r}/", "use_sim_time": True}], output="screen"),
            Node(package="cavus_sim", executable="odom_tf", namespace=r, name="odom_tf", parameters=[{"ns": r}, sim], output="screen"),
            Node(package="cavus_sim", executable="ptz_controller", namespace=r, name="ptz_controller",
                 parameters=[{"sweep": sweep, "spin_rate": ParameterValue(LaunchConfiguration("ptz_spin_rate"), value_type=float)}, sim], output="screen"),
            Node(package="cavus_sim", executable="insta360_stitcher", namespace=r, name="insta360_stitcher",
                 parameters=[{"width": insta_w}, sim], output="screen"),
        ]
        if r == "screw":
            # only used when the gz python bindings are missing; if this ros_gz version has no EntityWrench bridge it just exits
            nodes.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="wrench_bridge", output="log",
                              arguments=[f"/world/{WORLD_NAME}/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench"],
                              parameters=[sim]))
            nodes.append(Node(package="cavus_sim", executable="screw_drive", namespace=r, name="screw_drive",
                              parameters=[{"world": WORLD_NAME, "path_file": path_file}, sim], additional_env=PB_ENV, output="screen"))
        if autonomous:
            nodes.append(Node(package="cavus_sim", executable="auto_drive", namespace=r, name="auto_drive",
                              parameters=[{"speed": ParameterValue(LaunchConfiguration("wheel_speed"), value_type=float) if r == "wheel" else 0.12,
                                       "path_file": path_file, "steer": r == "wheel"}, sim], output="screen"))
    follow = LaunchConfiguration("follow").perform(context)
    if follow == "auto":
        follow = robots[0]
    if gui and follow in ("wheel", "screw") and follow in robots:
        ox, oy, oz = [float(v) for v in LaunchConfiguration("follow_offset").perform(context).split()]
        # chase camera: |x| metres behind the robot, z metres above it
        nodes.append(Node(package="cavus_sim", executable="gui_follow", namespace=follow, name="gui_follow", output="screen",
                          parameters=[{"dist": abs(ox), "height": oz}, sim], additional_env=PB_ENV))
    nodes.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="screen", condition=IfCondition(LaunchConfiguration("rviz")),
                      arguments=["-d", os.path.join(share, "rviz", f"cavus_{rviz_name}.rviz")], parameters=[sim]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory("cavus_sim")
    res = os.pathsep.join([os.path.join(share, "models"), os.path.join(share, "worlds")])
    old = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="realistic", description="realistic | realistic_uk | pipes (old straight pipe) | both | wheel | screw (old worlds)"),
        DeclareLaunchArgument("robot", default_value="wheel", description="wheel | screw (one robot per launch; ignored by the old both/wheel/screw worlds)"),
        DeclareLaunchArgument("closed", default_value="false", description="true = solid outer pipe wall (no cut-away from outside)"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI (false = server only)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("ptz_spin_rate", default_value="0.25", description="PTZ roll speed [rad/s], + = clockwise seen from behind, - = counter-clockwise"),
        DeclareLaunchArgument("wheel_speed", default_value="0.15", description="autonomous driving speed of the wheel robot [m/s]"),
        DeclareLaunchArgument("follow", default_value="auto", description="Gazebo GUI camera follows: auto | wheel | screw | none"),
        DeclareLaunchArgument("follow_offset", default_value="-1.0 0 0.35", description="chase camera 'x y z': |x| m behind, z m above the followed robot"),
        DeclareLaunchArgument("autonomous", default_value="true", description="drive the robots up and down the pipes"),
        DeclareLaunchArgument("ptz_sweep", default_value="true", description="PTZ scans automatically until it gets a ptz/cmd"),
        DeclareLaunchArgument("insta_width", default_value="1024", description="width of the stitched equirectangular image"),
        DeclareLaunchArgument("gpu", default_value="false", description="true = run Gazebo rendering (cameras, lidar, GUI) on the NVIDIA GPU of a hybrid-graphics laptop (PRIME render offload)"),
        SetEnvironmentVariable("__NV_PRIME_RENDER_OFFLOAD", "1", condition=IfCondition(LaunchConfiguration("gpu"))),
        SetEnvironmentVariable("__GLX_VENDOR_LIBRARY_NAME", "nvidia", condition=IfCondition(LaunchConfiguration("gpu"))),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", res + (os.pathsep + old if old else "")),
        OpaqueFunction(function=launch_setup),
    ])
