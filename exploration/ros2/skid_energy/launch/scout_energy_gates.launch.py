"""Per-robot gates of skid_energy (ROS 2): the stop_arbiter, speed_arbiter, energy_waypoint_mux and
tare_exploration_input_gate nodes of the ROS 1 launch/_scout_energy_nodes.launch, with the same arguments,
parameters and topic names. energy_system_node (battery and power model on Gazebo Classic state) is not ported
yet, so enable_energy defaults to false here: the battery stop input is then disabled, as in ROS 1 with
enable_energy:=false.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns = lc('robot_namespace')
    sim = {'use_sim_time': lc('use_sim_time') == 'true'}
    mux = {'pose_reference_mode': lc('pose_reference_mode'),
           'expected_navigation_frame': lc('expected_navigation_frame'),
           'tare_waypoint_topic': lc('nominal_waypoint_topic'),
           'energy_waypoint_topic': 'energy_return_waypoint',
           'energy_return_active_topic': 'energy_return_active',
           'output_waypoint_topic': 'way_point_selected',
           'energy_waypoint_timeout_s': 2.0,
           'tare_waypoint_hold_s': float(lc('tare_waypoint_hold_s'))}
    if lc('cooperative_enabled') == 'true':
        mux.update({'cooperative_waypoint_topic': 'mtare/waypoint',
                    'cooperative_commit_topic': '/fleet/mtare/commit',
                    'cooperative_ack_topic': 'mtare/waypoint_mux_switched'})
    return [
        Node(package='skid_energy', executable='stop_arbiter_node', name='stop_arbiter', namespace=ns,
             output='screen', parameters=[sim, {
                 'existing_stop_topic': 'stop', 'battery_stop_topic': 'battery_stop_request',
                 'operator_stop_topic': 'operator_stop_request', 'output_stop_topic': 'final_stop',
                 'existing_enabled': True, 'battery_enabled': lc('enable_energy') == 'true',
                 'operator_enabled': True,
                 # once the periodic battery request has been seen, its loss fails closed
                 'battery_timeout_s': 1.0, 'battery_stale_policy': 'full_stop',
                 # operator requests are events: a stop holds until the operator publishes 0
                 'operator_timeout_s': 0.0, 'operator_stale_policy': 'hold_last',
                 'publish_rate_hz': 20.0}]),
        Node(package='skid_energy', executable='speed_arbiter_node', name='speed_arbiter', namespace=ns,
             output='screen', parameters=[sim, {
                 'existing_speed_topic': 'speed', 'battery_speed_limit_topic': 'battery_speed_limit',
                 'output_speed_topic': 'final_speed', 'enable_battery_limit': False}]),
        Node(package='skid_energy', executable='energy_waypoint_mux', name='energy_waypoint_mux', namespace=ns,
             output='screen', parameters=[sim, mux]),
        Node(package='skid_energy', executable='tare_exploration_input_gate', name='tare_exploration_input_gate',
             namespace=ns, output='screen', parameters=[sim, {
                 'input_topic': lc('tare_scan_topic'), 'output_topic': 'registered_scan_tare',
                 'suspend_topic': 'energy_exploration_suspended'}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot1'),
        DeclareLaunchArgument('enable_energy', default_value='false'),
        DeclareLaunchArgument('pose_reference_mode', default_value='global_known'),
        DeclareLaunchArgument('expected_navigation_frame', default_value='map'),
        DeclareLaunchArgument('nominal_waypoint_topic', default_value='way_point_raw'),
        DeclareLaunchArgument('tare_scan_topic', default_value='registered_scan'),
        DeclareLaunchArgument('cooperative_enabled', default_value='false'),
        DeclareLaunchArgument('tare_waypoint_hold_s', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
