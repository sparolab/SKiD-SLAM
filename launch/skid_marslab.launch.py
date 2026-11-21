"""SKiD-SLAM (thirdparty/SKiD-SLAM, FAST-LIO front end) for the MarsLab rovers.

Runs next to the exploration stacks (scripts/run.sh) and reads each rover's FAST-LIO, which the stack
already runs (SOLiD's FAST-LIO SLAM): <ns>/solid/odometry and <ns>/cloud_registered_body. SKiD-SLAM robot names must end in a
digit, so the MarsLab rovers rover, rover2, ... are rover1, rover2, ... here; rover1 anchors the global map.

  ros2 launch launch/skid_marslab.launch.py                       # FLEET=2: rover + rover2
  ros2 launch launch/skid_marslab.launch.py rovers:=rover ns:=''  # one rover, stack without namespace
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.realpath(__file__))
PARAMS = os.path.normpath(os.path.join(HERE, '..', 'config', 'skid', 'marslab.yaml'))


def skid_name(rover):
    # rover -> rover1, rover2 -> rover2
    return rover if rover[-1].isdigit() else rover + '1'


def robots(context):
    rovers = [r.strip() for r in LaunchConfiguration('rovers').perform(context).split(',') if r.strip()]
    ns_mode = LaunchConfiguration('ns').perform(context)   # 'auto': <rover>_explore (FLEET>1), '': none
    names = [skid_name(r) for r in rovers]
    robot_launch = os.path.join(get_package_share_directory('skid_slam'), 'launch', 'include', 'robot.launch.py')
    out = []
    for rover, name in zip(rovers, names):
        prefix = f'/{rover}_explore' if ns_mode == 'auto' else (f'/{ns_mode}' if ns_mode else '')
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={
                'robot': name,
                'peers': ','.join(n for n in names if n != name),
                'params': PARAMS,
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
        DeclareLaunchArgument('save_dir', default_value='/ws/runs/skid'),
        OpaqueFunction(function=robots),
    ])
