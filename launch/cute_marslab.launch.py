"""CUTE-Planner on MarsLab (ROS 2): GBPlanner (gbplanner3 port, cute_enable) + CUTE height mapping and
heuristic traversability (/travel_map), with the same adapter / elevation map / PCI / follower as
gbplanner_marslab.launch.py. Needs cute_ws (thirdparty/CUTE_planner/ros2_ws) sourced: PLANNER=cute scripts/run.sh. All on sim time."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'cute_ros2'))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))


ODOM_CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'odometry'))


def odometry_nodes(context):
    # The adapter publishes /odom + TF from ground truth or from the estimator's odometry topic.
    src = LaunchConfiguration('odometry').perform(context)
    sim = {'use_sim_time': True}
    adapter = Node(executable='python3', arguments=[os.path.join(NODES, 'marslab_adapter.py')], name='marslab_adapter',
                   output='screen', parameters=[sim, {'odom_source': {'gt': 'gt', 'kiss': '/kiss/odometry', 'fastlio': '/fastlio/odometry'}[src]}])
    if src == 'gt':
        return [adapter]
    if src == 'fastlio':
        # IMU at the Body_Chassis origin, so FAST-LIO's IMU pose is the body pose relative to its start.
        return [adapter,
                Node(executable='python3', arguments=[os.path.join(NODES, 'lidar_rt.py')], name='lidar_rt',
                     output='screen', parameters=[sim]),
                Node(package='spark_fast_lio', executable='spark_lio_mapping', name='lio_mapping', output='screen',
                     parameters=[os.path.join(ODOM_CFG, 'fastlio_marslab.yaml'), sim],
                     remappings=[('lidar', '/rover/lidar/points_rt'), ('imu', '/rover/imu'),
                                 ('odometry', '/fastlio/odometry')])]
    return [adapter, Node(package='kiss_icp', executable='kiss_icp_node', name='kiss_icp_node', output='screen',
                          parameters=[os.path.join(ODOM_CFG, 'kiss_marslab.yaml'), sim],
                          remappings=[('pointcloud_topic', '/input_pointcloud')])]


def generate_launch_description():
    sim = {'use_sim_time': True}
    odom = '/odom'   # robot odometry from the adapter: GT or the estimator chosen with odometry:=
    py = lambda name, extra=None: Node(executable='python3', arguments=[os.path.join(NODES, name)], name=name[:-3],
                                       parameters=[sim] + ([extra] if extra else []), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('odometry', default_value='fastlio', description='fastlio | gt | kiss'),
        OpaqueFunction(function=odometry_nodes),
        py('elevation_map.py'),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen',
             parameters=[os.path.join(CFG, 'height_mapping.yaml'), sim]),
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
             parameters=[sim]),
        Node(package='gbplanner', executable='gbplanner_node', name='gbplanner_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'gbplanner_config.yaml'), os.path.join(CFG, 'voxblox_config.yaml'),
                         {'behavior_tree_path': os.path.join(CFG, 'main_tree.xml')}],
             remappings=[('odometry', odom), ('/pointcloud', '/input_pointcloud'), ('pointcloud', '/input_pointcloud')]),
        Node(package='pci_general', executable='pci_general_ros_node', name='pci_general_ros_node', output='screen',
             parameters=[sim, os.path.join(CFG, 'pci_config.yaml')],
             remappings=[('command/trajectory', '/gbp/trajectory'), ('planner_server', 'gbplanner_ros'),
                         ('planner_homing_server', 'gbplanner/homing'), ('odometry', odom)]),
        py('follower.py'),
    ])
