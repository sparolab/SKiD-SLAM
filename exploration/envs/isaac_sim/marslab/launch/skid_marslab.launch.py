"""SKiD-SLAM (the repository root, FAST-LIO front end) for the MarsLab rovers.

Runs next to the exploration stacks (scripts/run.sh) and reads each rover's FAST-LIO, which the stack
already runs (SOLiD's FAST-LIO SLAM): <ns>/solid/odometry and <ns>/cloud_registered_body. SKiD-SLAM robot names end in their
number and robot0 anchors the global map, so the MarsLab rovers rover, rover2, ... are robot0, robot1, ... here.

  ros2 launch launch/skid_marslab.launch.py                       # FLEET=2: rover + rover2
  ros2 launch launch/skid_marslab.launch.py rovers:=rover,rover2,rover3   # FLEET=3
  ros2 launch launch/skid_marslab.launch.py rovers:=rover ns:=''  # one rover, stack without namespace
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

import sys
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from scene import DEFAULT as DEFAULT_SCENE, merged  # noqa: E402
PARAMS = os.path.normpath(os.path.join(HERE, '..', 'config', 'skid', 'marslab.yaml'))




def robots(context):
    rovers = [r.strip() for r in LaunchConfiguration('rovers').perform(context).split(',') if r.strip()]
    ns_mode = LaunchConfiguration('ns').perform(context)   # 'auto': <rover>_explore (FLEET>1), '': none
    names = [f'robot{i}' for i in range(len(rovers))]   # map fusion anchors on robot number 0
    params = merged(PARAMS, LaunchConfiguration('scene').perform(context), 'skid.yaml')
    robot_launch = os.path.join(get_package_share_directory('skid_slam'), 'launch', 'include', 'robot.launch.py')
    out = []
    for rover, name in zip(rovers, names):
        prefix = f'/{rover}_explore' if ns_mode == 'auto' else (f'/{ns_mode}' if ns_mode else '')
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={
                'robot': name,
                'peers': ','.join(n for n in names if n != name),
                'params': params,
                'robot_initial': names[0],
                'use_sim_time': 'true',
                'save_poses': 'true',
                'save_dir': LaunchConfiguration('save_dir').perform(context),
                'frontend': 'fastlio',
                'fastlio_odom': f'{prefix}/solid/odometry',
                'fastlio_cloud': f'{prefix}/cloud_registered_body',
            }.items()))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rovers', default_value='rover,rover2', description='MarsLab rover namespaces'),
        DeclareLaunchArgument('ns', default_value='auto',
                              description="stack namespace: auto (<rover>_explore), '' or a fixed one"),
        DeclareLaunchArgument('save_dir', default_value='/ws/exploration/envs/isaac_sim/marslab/runs/skid'),
        DeclareLaunchArgument('scene', default_value=DEFAULT_SCENE, description='settings from config/scenes/<scene>/'),
        OpaqueFunction(function=robots),
    ])
