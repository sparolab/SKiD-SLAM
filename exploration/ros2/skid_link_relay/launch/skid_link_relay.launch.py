"""One link relay per simulation (ROS 2 twin of skid_link_relay.launch).

robots: the robot namespaces as a YAML list. SKID_RELAY_LINK_MODE=ideal|rssi (default ideal: every message delivered
at once). rssi: a directed link is up while the RF sim's distance_only RSSI is >= SKID_RELAY_THRESHOLD_DBM (default
-70); positions from model_poses_topic (tf2_msgs/TFMessage), radio settings from the RF sim node's parameters;
link_drops.csv and link_state.csv beside link_log.csv.
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _relay(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robots = yaml.safe_load(lc('robots'))
    params = {
        'robots': [str(r) for r in robots],
        'link_log': lc('link_log'),
        'link_mode': lc('link_mode'),
        # set explicitly so that the run's value reads back (the node's default is the same 2.0 s)
        'new_topic_hold_s': float(os.environ.get('SKID_RELAY_NEW_TOPIC_HOLD_S', '2.0')),
        'use_sim_time': lc('use_sim_time').lower() == 'true',
    }
    if params['link_mode'] == 'rssi':
        params['threshold_dbm'] = float(lc('threshold_dbm'))
        params['model_poses_topic'] = lc('model_poses_topic')
    # SKID_COOP_ASK_MISSING=on|off (default off: no parameter is set): the numbered announcements and requests of coop_view
    if os.environ.get('SKID_COOP_ASK_MISSING', 'off') == 'on':
        params['ask_missing'] = True
    return [Node(package='skid_link_relay', executable='skid_link_relay_node', name='skid_link_relay',
                 output='screen', parameters=[params], on_exit=Shutdown())]  # required="true"


def generate_launch_description():
    env = os.environ.get
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='[robot1, robot2, robot3]'),
        DeclareLaunchArgument('link_log', default_value=os.path.join(env('SKID_RUN_DIR', '/tmp'), 'link_log.csv')),
        DeclareLaunchArgument('link_mode', default_value=env('SKID_RELAY_LINK_MODE', 'ideal')),
        DeclareLaunchArgument('threshold_dbm', default_value=env('SKID_RELAY_THRESHOLD_DBM', '-70')),
        DeclareLaunchArgument('model_poses_topic', default_value='/skid/model_poses'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_relay),
    ])
