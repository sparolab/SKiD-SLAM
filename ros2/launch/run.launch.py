"""SKiD-SLAM, three robots (ROS 2 port of ros1/launch/run.launch).

  ros2 launch skid_slam run.launch.py config:=majang rviz:=true
  ros2 launch skid_slam run.launch.py fusion:=false   # without skid_slam_mapFusion
  ros2 launch skid_slam run.launch.py frontend:=fastlio fastlio_params:=<fast_lio.yaml> solid_config:=<solid.yaml>

mode:=mapping (default) is all of the above. mode:=exploration (SKiD-SLAM++) exists in ROS 1 only for now
(roslaunch skid_slam run.launch mode:=exploration); here it stops with that message before anything starts.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

PROJECT = 'skid_slam'


def check_mode(context):
    """First action of the launch: any mode but mapping ends it here, with one line and a non-zero exit code."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode == 'exploration':
        raise RuntimeError('mode:=exploration: exploration is ROS 1 only for now '
                           '(roslaunch skid_slam run.launch mode:=exploration config:=campus)')
    if mode != 'mapping':
        raise RuntimeError('unknown mode:=%s (use mode:=mapping; mode:=exploration is ROS 1 only for now)' % mode)
    return []


def generate_launch_description():
    share = get_package_share_directory(PROJECT)

    config = LaunchConfiguration('config')
    params = LaunchConfiguration('params')
    robots = [LaunchConfiguration('robot0'), LaunchConfiguration('robot1'), LaunchConfiguration('robot2')]

    ld = LaunchDescription([
        # mapping (default) | exploration (ROS 1 only for now)
        DeclareLaunchArgument('mode', default_value='mapping', description='mapping | exploration (ROS 1 only)'),
        OpaqueFunction(function=check_mode),
        # Dataset config: one of config/params/*.yaml (majang, planetary_analog)
        DeclareLaunchArgument('config', default_value='majang'),
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [share, 'config', 'params', [config, '.yaml']])),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('fusion', default_value='true',
                              description='start skid_slam_mapFusion for every robot'),
        DeclareLaunchArgument('frontend', default_value='liosam', description='liosam | fastlio'),
        DeclareLaunchArgument('fastlio_params', default_value='',
                              description='FAST-LIO parameter file (frontend:=fastlio)'),
        DeclareLaunchArgument('solid_config', default_value='',
                              description='SOLiD parameter file for solid_node (frontend:=fastlio)'),

        # Results (written on shutdown to <save_dir>/<robot>/)
        DeclareLaunchArgument('save_map', default_value='false'),
        DeclareLaunchArgument('save_poses', default_value='false'),
        DeclareLaunchArgument('save_scans', default_value='false'),
        DeclareLaunchArgument('save_whole_map', default_value='false'),
        DeclareLaunchArgument('save_dir', default_value='/tmp/skid_slam'),

        # Robot names must end with a digit; robot0 anchors the global map
        DeclareLaunchArgument('robot0', default_value='jackal0'),
        DeclareLaunchArgument('robot1', default_value='jackal1'),
        DeclareLaunchArgument('robot2', default_value='jackal2'),
    ])

    for i, robot in enumerate(robots):
        peers = [r for j, r in enumerate(robots) if j != i]
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'include', 'robot.launch.py')),
            launch_arguments={
                'robot': robot,
                'peers': [peers[0], ',', peers[1]],
                'params': params,
                'robot_initial': robots[0],
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'save_map': LaunchConfiguration('save_map'),
                'save_poses': LaunchConfiguration('save_poses'),
                'save_scans': LaunchConfiguration('save_scans'),
                'save_whole_map': LaunchConfiguration('save_whole_map'),
                'save_dir': LaunchConfiguration('save_dir'),
                'fusion': LaunchConfiguration('fusion'),
                'frontend': LaunchConfiguration('frontend'),
                'fastlio_params': LaunchConfiguration('fastlio_params'),
                'solid_config': LaunchConfiguration('solid_config'),
            }.items(),
        ))

    ld.add_action(Node(
        package='rviz2',
        executable='rviz2',
        name='skid_slam_rviz',
        arguments=['-d', os.path.join(share, 'config', 'rviz', 'skid_slam.rviz')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
    ))
    return ld
