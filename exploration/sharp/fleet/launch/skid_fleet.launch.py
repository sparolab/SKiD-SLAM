"""SKiD-SLAM map fusion (the repository root, FAST-LIO front end) over a fleet whose rovers already run SOLiD's
FAST-LIO SLAM (FAST-LIO + solid_node) in their own namespaces; it reads <ns>/<odom> and <ns>/<cloud> of each.

The rovers are robot0, robot1, ... in SKiD-SLAM: map fusion anchors the global map on robot number 0.

  ros2 launch skid_fleet.launch.py odom_ns:=/rover1,/rover2,/rover3 params:=<env>/config/skid/<env>.yaml save_dir:=...
  odom_ns entries "." mean no namespace (MARE's level rover).
  team_graph:=FILE also starts ../nodes/team_graph.py (one pose graph over all robots, topic /team_graph; FILE: JSON lines) and lets
  every map fusion publish the loops it holds.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "nodes")


def with_held_loops(path):
    """Copy of a settings file with mapfusion.publish_held_loops on."""
    with open(path) as f:
        d = yaml.safe_load(f)
    d["/**"]["ros__parameters"]["mapfusion"]["publish_held_loops"] = True
    out = tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="skid_fleet_", delete=False)
    with out:
        yaml.safe_dump(d, out, sort_keys=False)
    return out.name


def robots(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    prefixes = ["" if p.strip() == "." else p.strip().rstrip("/") for p in get("odom_ns").split(",") if p.strip()]
    params, graph = get("params").split(","), get("team_graph")
    if graph:
        params = [with_held_loops(p) for p in params]
    names = [f"robot{i}" for i in range(len(prefixes))]
    robot_launch = os.path.join(get_package_share_directory("skid_slam"), "launch", "include", "robot.launch.py")
    team = [Node(executable="python3", arguments=[os.path.join(NODES, "team_graph.py")], name="team_graph", output="screen",
                 parameters=[{"use_sim_time": True, "robots": ",".join(names), "save": graph}])] if graph else []
    return team + [IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch), launch_arguments={
        "robot": name, "peers": ",".join(n for n in names if n != name), "params": params[i % len(params)],
        "robot_initial": names[0], "use_sim_time": "true", "save_poses": "true", "save_dir": get("save_dir"),
        "frontend": "fastlio", "fastlio_odom": f"{prefix}/{get('odom')}", "fastlio_cloud": f"{prefix}/{get('cloud')}",
    }.items()) for i, (prefix, name) in enumerate(zip(prefixes, names))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("odom_ns", description="comma-separated odometry namespaces, robot0 first (\".\": none)"),
        DeclareLaunchArgument("params", description="SKiD-SLAM settings: one file, or one per robot (comma-separated)"),
        DeclareLaunchArgument("save_dir", description="keyframe poses are written here on shutdown"),
        DeclareLaunchArgument("odom", default_value="solid/odometry"),
        DeclareLaunchArgument("cloud", default_value="cloud_registered_body"),
        DeclareLaunchArgument("team_graph", default_value="", description="file for the team's pose graph; empty: off"),
        OpaqueFunction(function=robots),
    ])
