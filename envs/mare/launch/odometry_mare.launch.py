"""SOLiD's FAST-LIO SLAM on MARE (run in $JAZZY_CT on rmw_zenoh, scripts/odometry.sh): FAST-LIO (fastlio/odometry, the
base_link pose in its start frame) and solid_node (solid/odometry: the same pose with the rover's own SOLiD loop
closures). solid:=false runs FAST-LIO alone."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CFG = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'fastlio'))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('solid', default_value='true'),
        Node(package='fast_lio', executable='fastlio_mapping', name='fastlio', output='screen',
             parameters=[os.path.join(CFG, 'fast_lio_mare.yaml'), {'use_sim_time': True}],
             remappings=[('/Odometry', 'fastlio/odometry'), ('/cloud_registered', 'fastlio/cloud_registered'),
                         ('/cloud_registered_body', 'cloud_registered_body'), ('/cloud_effected', 'fastlio/cloud_effected'),
                         ('/Laser_map', 'fastlio/map'), ('/path', 'fastlio/path')]),
        Node(package='solid_ros', executable='solid_node', name='solid', output='screen',
             condition=IfCondition(LaunchConfiguration('solid')),
             parameters=[{'use_sim_time': True, 'config': os.path.join(CFG, 'solid_mare.yaml')}],
             remappings=[('cloud', '/lidar/points'), ('odom', 'fastlio/odometry')]),
    ])
