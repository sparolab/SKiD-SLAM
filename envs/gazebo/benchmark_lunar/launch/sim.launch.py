"""benchmark_lunar's lunar world (moon.world: Apollo 15-like heightmap, 1.62 m/s^2) in a headless gzserver with FLEET
Scout v2 rovers (urdf/scout_skidpp.urdf.xacro), run in the Gazebo container (scripts/run.sh). Rover k is in the
namespace rover<k> (rover1, rover2, ...), with its robot_state_publisher on rover<k>/tf_static. Rover 1 spawns where
benchmark_lunar's moon.launch.py puts its Scout; rover k is SPACING m to its left."""
import math
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.realpath(__file__))
XACRO = os.path.normpath(os.path.join(HERE, '..', 'urdf', 'scout_skidpp.urdf.xacro'))
X0, Y0, Z0, YAW0 = -4.55, 1.50, 2.2, -0.49        # benchmark_lunar's moon.launch.py


def generate(context):
    fleet = int(LaunchConfiguration('fleet').perform(context))
    spacing = float(LaunchConfiguration('spacing').perform(context))
    world = os.path.join(get_package_share_directory('scout_gazebo'), 'worlds', 'moon.world')
    out = [ExecuteProcess(cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
                               world], output='screen')]
    for k in range(1, fleet + 1):
        ns = 'rover%d' % k
        d = spacing * (k - 1)        # to the rover's left: +y in its heading frame
        x, y = X0 - d * math.sin(YAW0), Y0 + d * math.cos(YAW0)
        desc = ParameterValue(Command(['xacro ', XACRO, ' ns:=', ns, ' lidar:=', LaunchConfiguration('lidar'),
                                       ' lidar_lasers:=', LaunchConfiguration('lidar_lasers'),
                                       ' lidar_samples:=', LaunchConfiguration('lidar_samples'),
                                       ' lidar_gpu:=', LaunchConfiguration('lidar_gpu'),
                                       ' imu_rate:=', LaunchConfiguration('imu_rate'),
                                       ' wheel_mu:=', LaunchConfiguration('wheel_mu')]), value_type=str)
        out += [
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='screen',
                 parameters=[{'robot_description': desc, 'use_sim_time': True}],
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
            TimerAction(period=8.0 + 4.0 * k, actions=[Node(
                package='gazebo_ros', executable='spawn_entity.py', output='screen',
                arguments=['-topic', '/%s/robot_description' % ns, '-entity', ns,
                           '-x', str(x), '-y', str(y), '-z', str(Z0), '-Y', str(YAW0)])]),
        ]
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fleet', default_value='1'),
        DeclareLaunchArgument('spacing', default_value='10'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_gpu', default_value='true'),
        DeclareLaunchArgument('imu_rate', default_value='100'),
        DeclareLaunchArgument('wheel_mu', default_value='0.5'),
        DeclareLaunchArgument('lidar_lasers', default_value='32'),
        DeclareLaunchArgument('lidar_samples', default_value='1024'),
        OpaqueFunction(function=generate),
    ])
