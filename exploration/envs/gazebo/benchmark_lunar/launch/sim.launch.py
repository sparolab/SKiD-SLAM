"""benchmark_lunar's lunar world (moon.world: Apollo 15-like heightmap, 1.62 m/s^2) in a headless gzserver with FLEET
rovers of one robot model (config/robots/<robot>.yaml, `model:`: its xacro and xacro arguments), run in the Gazebo
container (scripts/run.sh). Rover k is in the namespace rover<k> (rover1, rover2, ...), with its robot_state_publisher on
rover<k>/tf_static. Rover 1 spawns where benchmark_lunar's moon.launch.py puts its Scout; rover k is SPACING m to its
left."""
import math
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.realpath(__file__))
ENV = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.normpath(os.path.join(ENV, '..', '..', 'common')))
from config import Robot, run_options  # noqa: E402

X0, Y0, YAW0 = -4.55, 1.50, -0.49        # benchmark_lunar's moon.launch.py


def generate(context):
    fleet = int(LaunchConfiguration('fleet').perform(context))
    spacing = float(LaunchConfiguration('spacing').perform(context))
    robot = Robot(ENV, LaunchConfiguration('robot').perform(context))
    model = robot.get('model')
    xacro_file = os.path.join(ENV, model['urdf'])
    xacro_args = model.get('xacro_args', {}) or {}
    world = os.path.join(get_package_share_directory('scout_gazebo'), 'worlds', 'moon.world')
    out = [ExecuteProcess(cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so',
                               world], output='screen')]
    for k in range(1, fleet + 1):
        ns = 'rover%d' % k
        d = spacing * (k - 1)        # to the rover's left: +y in its heading frame
        x, y = X0 - d * math.sin(YAW0), Y0 + d * math.cos(YAW0)
        cmd = ['xacro ', xacro_file, ' ns:=', ns]
        for a, v in xacro_args.items():
            cmd += [' %s:=' % a, str(v).lower() if isinstance(v, bool) else str(v)]
        desc = ParameterValue(Command(cmd), value_type=str)
        out += [
            Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='screen',
                 parameters=[{'robot_description': desc, 'use_sim_time': True}],
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
            TimerAction(period=8.0 + 4.0 * k, actions=[Node(
                package='gazebo_ros', executable='spawn_entity.py', output='screen',
                arguments=['-topic', '/%s/robot_description' % ns, '-entity', ns,
                           '-x', str(x), '-y', str(y), '-z', str(model.get('spawn_z', 2.2)), '-Y', str(YAW0)])]),
        ]
    return out


def generate_launch_description():
    opts = run_options(ENV)
    return LaunchDescription([
        DeclareLaunchArgument('fleet', default_value=str(opts['fleet'])),
        DeclareLaunchArgument('spacing', default_value=str(opts['fleet_spacing'])),
        DeclareLaunchArgument('robot', default_value=str(opts['robot']), description='config/robots/<robot>.yaml'),
        OpaqueFunction(function=generate),
    ])
