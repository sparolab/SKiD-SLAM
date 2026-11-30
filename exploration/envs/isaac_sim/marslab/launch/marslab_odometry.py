"""Robot odometry for the MarsLab stacks (imported by gbplanner_marslab / cute_marslab launch files).

  gt       MarsLab ground truth
  fastlio  SOLiD's FAST-LIO SLAM from ../../../thirdparty/SOLiD (built in skid_ws): FAST-LIO
           (hku-mars/FAST_LIO ROS 2, Mars gravity and C++17 patches from config/fastlio/) + solid_node, which closes
           the rover's own loops; the robot uses FAST-LIO's pose (fastlio/odometry).
  solid    the same nodes; the robot uses solid_node's loop-closed pose (solid/odometry).
  kiss     KISS-ICP (../../../thirdparty/sparo-kiss-icp, odom_ws)

All topics are relative, so they land in the stack's namespace; FAST-LIO's absolute topic names are remapped into it.
"""
import os
import sys
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from scene import DEFAULT as DEFAULT_SCENE, merged  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
NODES = os.path.normpath(os.path.join(HERE, '..', 'nodes'))
ODOM_CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'odometry'))
FASTLIO_CFG = os.path.normpath(os.path.join(HERE, '..', 'config', 'fastlio'))
SOURCE = {'gt': 'gt', 'kiss': 'kiss/odometry', 'fastlio': 'fastlio/odometry', 'solid': 'solid/odometry'}


def odometry_nodes(src, rover, sim, scene=DEFAULT_SCENE, robot=None):
    """(odom_source for the adapter, extra nodes) for odometry:=src on MarsLab rover `rover` in `scene`
    (config/scenes/<scene>/fast_lio.yaml and solid.yaml override config/fastlio/)."""
    py = lambda name, extra: Node(executable='python3', arguments=[os.path.join(NODES, name)], name=name[:-3],
                                  parameters=[sim, extra], output='screen')
    if src == 'gt':
        return SOURCE[src], []
    if src == 'kiss':
        return SOURCE[src], [Node(package='kiss_icp', executable='kiss_icp_node', name='kiss_icp_node', output='screen',
                                  parameters=[os.path.join(ODOM_CFG, 'kiss_marslab.yaml'), sim],
                                  remappings=[('pointcloud_topic', 'input_pointcloud')])]
    if src not in ('fastlio', 'solid'):
        raise RuntimeError(f"odometry must be fastlio, solid, gt or kiss, got '{src}'")
    lidar = f'/{rover}/lidar/points_rt'   # self-filtered scan with per-point time and ring (nodes/lidar_rt.py)
    imu = f'/{rover}/imu_reliable'        # FAST-LIO subscribes to the IMU as reliable, MarsLab publishes best effort
    return SOURCE[src], [
        py('lidar_rt.py', {'output': lidar}),
        py('imu_reliable.py', {'input': f'/{rover}/imu', 'output': imu}),
        # IMU at the Body_Chassis origin, so FAST-LIO's IMU pose is the body pose relative to its start.
        Node(package='fast_lio', executable='fastlio_mapping', name='fastlio', output='screen',
             parameters=[merged(os.path.join(FASTLIO_CFG, 'fast_lio_marslab.yaml'), scene, 'fast_lio.yaml', robot), sim,
                         {'common.lid_topic': lidar, 'common.imu_topic': imu}],
             remappings=[('/Odometry', 'fastlio/odometry'), ('/cloud_registered', 'fastlio/cloud_registered'),
                         ('/cloud_registered_body', 'cloud_registered_body'), ('/cloud_effected', 'fastlio/cloud_effected'),
                         ('/Laser_map', 'fastlio/map'), ('/path', 'fastlio/path')]),
        Node(package='solid_ros', executable='solid_node', name='solid', output='screen',
             parameters=[sim, {'config': merged(os.path.join(FASTLIO_CFG, 'solid_marslab.yaml'), scene, 'solid.yaml', robot)}],
             remappings=[('cloud', lidar), ('odom', 'fastlio/odometry')]),
    ]
