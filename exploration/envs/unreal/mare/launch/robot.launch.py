"""Our own ROS nodes of one MARE robot (scripts/run.sh), in the topics a GNC rover has: no namespace for robot 1,
/rover<number> with its own /rover<number>/tf else. nodes/unreal_lidar.py (lidar/points), and for a humanoid
nodes/h1_link.py (cmd_vel, odom, imu/data, TF); a rover's other nodes are GNC's.
Ports as for the rovers: 3003 and 3007 + 100 (number - 1)."""
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ENV = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
sys.path.insert(0, os.path.normpath(os.path.join(ENV, '..', '..', '..', 'sharp', 'fleet')))
from config import Robot  # noqa: E402


def nodes(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    R, ns, up = Robot(ENV, get('robot')), get('rover'), 100 * (int(get('number')) - 1)
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')] if ns else []
    node = lambda name, extra: Node(
        executable='python3', arguments=[os.path.join(ENV, 'nodes', name + '.py')], name=name, namespace=ns, output='screen',
        respawn=True, parameters=[{'use_sim_time': True}, R.node(name, extra)], remappings=tf)
    out = [node('unreal_lidar', {'port': 3007 + up, 'pixel_centres': get('pixel_centres') == '1'})]
    if R.get('model').get('humanoid'):
        adapter = R.node('planner_adapter')
        out.append(node('h1_link', {'port': 3003 + up, 'seed': up, 'imu_xyz': R.get('eval')['lever'],
                                    'lidar_xyz': adapter['lidar_xyz'], 'lidar_quat': adapter['lidar_quat']}))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot'), DeclareLaunchArgument('rover', default_value=''),
                              DeclareLaunchArgument('number', default_value='1'),
                              DeclareLaunchArgument('pixel_centres', default_value='0'), OpaqueFunction(function=nodes)])
