"""SOLiD's FAST-LIO SLAM on MARE (run in $JAZZY_CT on rmw_zenoh, scripts/odometry.sh / cute_mare.launch.py): FAST-LIO
(fastlio/odometry, the base_link pose in its start frame) and solid_node (solid/odometry: the same pose with the rover's
own SOLiD loop closures). solid:=false runs FAST-LIO alone. rover:=rover2 (FLEET > 1) runs them in /rover2 on that
rover's GNC topics (/rover2/lidar/points, /rover2/imu/data), with their TF in /rover2/tf."""
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

CFG = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'fastlio'))
ENV = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
sys.path.insert(0, os.path.normpath(os.path.join(ENV, '..', '..', '..', 'sharp', 'fleet')))
from config import Robot, run_options  # noqa: E402


def nodes(context):
    rover = LaunchConfiguration('rover').perform(context)
    gnc = '/' + rover if rover else ''        # the rover's GNC topics
    sim = {'use_sim_time': True}
    R = Robot(ENV, LaunchConfiguration('robot').perform(context))   # extrinsics etc.: config/robots/<robot>.yaml
    n = [
        Node(package='fast_lio', executable='fastlio_mapping', name='fastlio', output='screen',
             parameters=[R.file('fastlio/fast_lio_mare.yaml'), sim,
                         {'common.lid_topic': gnc + '/lidar/points', 'common.imu_topic': gnc + '/imu/data'}],
             remappings=[('/Odometry', 'fastlio/odometry'), ('/cloud_registered', 'fastlio/cloud_registered'),
                         ('/cloud_registered_body', 'cloud_registered_body'), ('/cloud_effected', 'fastlio/cloud_effected'),
                         ('/Laser_map', 'fastlio/map'), ('/path', 'fastlio/path')]),
        Node(package='solid_ros', executable='solid_node', name='solid', output='screen',
             condition=IfCondition(LaunchConfiguration('solid')),
             parameters=[sim, {'config': R.file('fastlio/solid_mare.yaml')}],
             remappings=[('cloud', gnc + '/lidar/points'), ('odom', 'fastlio/odometry')]),
    ]
    if not rover:
        return n
    return [GroupAction([PushRosNamespace(rover), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static')] + n)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('solid', default_value='true'),
        DeclareLaunchArgument('robot', default_value=str(run_options(ENV)['robot']), description='config/robots/<robot>.yaml'),
        DeclareLaunchArgument('rover', default_value='', description='empty: the level rover; rover2, ...: FLEET'),
        OpaqueFunction(function=nodes),
    ])
