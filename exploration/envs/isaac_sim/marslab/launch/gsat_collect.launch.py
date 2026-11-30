"""GSAT data collection on MarsLab.

ros2 launch launch/gsat_collect.launch.py scene:=main_crater [route:=floor] [out:=/ws/exploration/envs/isaac_sim/marslab/runs/gsat_data]
  route:=<name>  standalone: starts the adapter and drives the route <name> from config/scenes/<scene>/routes.yaml
  route:=none    next to a running exploration stack (gbplanner_marslab / cute_marslab launch)
Writes <out>/<scene>_<route>/original/{lidar/*.bin, supervision.csv}. Needs gsat_ws sourced. All on sim time."""
import os, sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from scene import routes  # noqa: E402
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'gsat'))


def py(name, **kw):
    return Node(executable='python3', arguments=[os.path.join(NODES, name + '.py')], name=name, output='screen', **kw)


def nodes(context):
    scene, route = LaunchConfiguration('scene').perform(context), LaunchConfiguration('route').perform(context)
    out = os.path.join(LaunchConfiguration('out').perform(context), f'{scene}_{route}', 'original')
    sim = {'use_sim_time': True}
    ld = [py('gsat_cloud', parameters=[sim]), py('cmd_ramp', parameters=[sim]),
          Node(package='gsat_ros', executable='data_collection', name='data_collection_node', output='screen',
               parameters=[os.path.join(CFG, 'data_collection_marslab.yaml'), sim, {'marslab.output_dir': out}])]
    if route != 'none':
        prm = routes(scene)[route]['route_drive']['ros__parameters']
        ld += [py('marslab_adapter', parameters=[sim]), py('route_drive', parameters=[sim, prm])]
    return ld


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='main_crater'),
        DeclareLaunchArgument('route', default_value='floor'),
        DeclareLaunchArgument('out', default_value='/ws/exploration/envs/isaac_sim/marslab/runs/gsat_data'),
        OpaqueFunction(function=nodes),
    ])
