"""GBPlanner (ROS 2 port) on MarsLab: adapter, elevation map, planner, PCI, follower. All on sim time.

One stack drives one MarsLab rover. `rover:=` is the rover's MarsLab namespace (rover, rover2, ...);
`ns:=` puts the whole stack, including its own TF tree (/<ns>/tf), under a namespace so several stacks
can run side by side. Without `ns` the topics are the single-robot ones (/odom, /input_pointcloud, ...)."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

HERE = os.path.dirname(os.path.realpath(__file__))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'gbplanner_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
ODOM_CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'odometry'))
# Absolute names inside GBPlanner / PCI, kept per stack.
PLANNER_REMAPS = [('/robot_status', 'robot_status'), ('/gbplanner_path', 'gbplanner_path'),
                  ('/pci_general/path_following', 'pci_general/path_following')]


def stack(context):
    src = LaunchConfiguration('odometry').perform(context)
    rover = LaunchConfiguration('rover').perform(context)
    ns = LaunchConfiguration('ns').perform(context)
    sim = {'use_sim_time': True}
    py = lambda name, extra=None: Node(executable='python3', arguments=[os.path.join(NODES, name)], name=name[:-3],
                                       parameters=[sim] + ([extra] if extra else []), output='screen')
    # The adapter publishes odom + TF world->Body_Chassis from ground truth or from the estimator's odometry.
    nodes = [py('marslab_adapter.py', {'rover': rover,
                                       'odom_source': {'gt': 'gt', 'kiss': 'kiss/odometry', 'fastlio': 'fastlio/odometry'}[src]})]
    if src == 'fastlio':
        # IMU at the Body_Chassis origin, so FAST-LIO's IMU pose is the body pose relative to its start.
        nodes += [py('lidar_rt.py', {'output': f'/{rover}/lidar/points_rt'}),
                  Node(package='spark_fast_lio', executable='spark_lio_mapping', name='lio_mapping', output='screen',
                       parameters=[os.path.join(ODOM_CFG, 'fastlio_marslab.yaml'), sim],
                       remappings=[('lidar', f'/{rover}/lidar/points_rt'), ('imu', f'/{rover}/imu'),
                                   ('odometry', 'fastlio/odometry')])]
    elif src == 'kiss':
        nodes.append(Node(package='kiss_icp', executable='kiss_icp_node', name='kiss_icp_node', output='screen',
                          parameters=[os.path.join(ODOM_CFG, 'kiss_marslab.yaml'), sim],
                          remappings=[('pointcloud_topic', 'input_pointcloud')]))
    nodes += [
        py('elevation_map.py'),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'gbplanner_config.yaml'), os.path.join(CFG, 'voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')}],
             remappings=[('odometry', 'odom'), ('/pointcloud', 'input_pointcloud'), ('pointcloud', 'input_pointcloud')]
             + PLANNER_REMAPS),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'pci_config.yaml')],
             remappings=[('command/trajectory', 'gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', 'odom')] + PLANNER_REMAPS),
        py('follower.py', {'cmd_topic': f'/{rover}/cmd_vel'}),
    ]
    if not ns:
        return nodes
    return [GroupAction([PushRosNamespace(ns), SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static')] + nodes)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odometry', default_value='fastlio', description='fastlio | gt | kiss'),
        DeclareLaunchArgument('rover', default_value='rover', description='MarsLab rover namespace'),
        DeclareLaunchArgument('ns', default_value='', description='namespace of this stack (empty: single robot)'),
        OpaqueFunction(function=stack),
    ])
