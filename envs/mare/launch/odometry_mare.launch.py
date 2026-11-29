"""FAST-LIO on MARE (run in $JAZZY_CT on rmw_zenoh, scripts/odometry.sh). Topics: fastlio/odometry (IMU = base_link
pose in FAST-LIO's start frame), fastlio/cloud_registered, cloud_registered_body."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node

CFG = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'fastlio'))


def generate_launch_description():
    return LaunchDescription([
        Node(package='fast_lio', executable='fastlio_mapping', name='fastlio', output='screen',
             parameters=[os.path.join(CFG, 'fast_lio_mare.yaml'), {'use_sim_time': True}],
             remappings=[('/Odometry', 'fastlio/odometry'), ('/cloud_registered', 'fastlio/cloud_registered'),
                         ('/cloud_registered_body', 'cloud_registered_body'), ('/cloud_effected', 'fastlio/cloud_effected'),
                         ('/Laser_map', 'fastlio/map'), ('/path', 'fastlio/path')]),
    ])
