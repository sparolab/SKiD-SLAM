"""coop_node for one robot (ROS 2): the coop_node block of skid_exploration's skid_robot.launch (ROS 1).

The parameters come from the same SKID_* variables with the same defaults, so a profile (configs/*.env) gives the
same node in ROS 1 and ROS 2. One exception: SKID_COOP_KEEP_MATE_MAP is on unless set to off (the node adds up the
teammates' team_known messages; off = the ROS 1 node of 6b88be5..388f144, for replays of runs recorded with it).
Started only when SKID_COOP_CBBA=on and SKID_GB_COOP=on, as in ROS 1 (start=true overrides).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _env(name, default):
    return os.environ.get(name, default)


def _on(name):
    return _env(name, 'off') == 'on'


def coop_params(robot, index, mates, platform, log_dir, config_dir):
    p = {
        'robot': robot, 'mates': mates, 'platform': platform, 'config_dir': config_dir, 'log_dir': log_dir,
        'keep_while_progressing': _on('SKID_COOP_KEEP'),
        'no_exhausted_pin': _on('SKID_COOP_NO_EXHAUSTED_PIN'),
        'way_progress': _on('SKID_COOP_WAY_PROGRESS'),
        'continue_deadline': _on('SKID_STEER_CONTINUE_DEADLINE'),
        'continue_rekey': _on('SKID_COOP_CONTINUE_REKEY'),
        'gain_envelope': _on('SKID_COOP_GAIN_ENVELOPE'),
        'unreachable_giveback': _on('SKID_COOP_UNREACHABLE_GIVEBACK'),
        'unreachable_margin_m': float(_env('SKID_COOP_UNREACHABLE_MARGIN_M', '0.45')),
        'consumed_confirm_plans': 3 if _on('SKID_COOP_CONSUMED_CONFIRM') else 1,
        'air_band_top_m': float(_env('SKID_DRONE_MAX_AGL', '5.0')) if _on('SKID_COOP_AIR_BAND') else 0.0,
        'agreed_region': _on('SKID_COOP_AGREED_REGION'),
        'meet_mode': _env('SKID_MEET', 'off'),
        'idle_round': _on('SKID_COOP_IDLE_ROUND'),
        'max_gap_s': float(_env('SKID_MEET_MAX_GAP_S', '360')),
        'meet_ways_only': _on('SKID_MEET_WAYS_ONLY'),
        'meet_timebox': _on('SKID_MEET_TIMEBOX'),
        'meet_refill': _on('SKID_MEET_REFILL'),
        'meet_window': _on('SKID_MEET_WINDOW'),
        'meet_copresence': _on('SKID_MEET_COPRESENCE'),
        'release_on_arrival': _on('SKID_COOP_RELEASE_ON_ARRIVAL'),
        'keep_target': _on('SKID_COOP_KEEP_TARGET'),
        'free_local': _on('SKID_COOP_FREE_LOCAL'),
        'idle_gap': _on('SKID_COOP_IDLE_GAP'),
        'auction_min_gap_s': float(_env('SKID_COOP_AUCTION_MIN_GAP_S', '0')),
        'intra_natural': _on('SKID_INTRA_NATURAL'),
        'meet_mate_proximity_m': float(_env('SKID_MEET_MATE_PROXIMITY_M', '0')),
        'free_explore_s': float(_env('SKID_COOP_FREE_EXPLORE_S', '0')),
        'meet_near': _on('SKID_MEET_NEAR'),
        'keep_mate_map': _env('SKID_COOP_KEEP_MATE_MAP', 'on') != 'off',
    }
    # set only when on, as in ROS 1 (the node's default otherwise)
    for env, name in (('SKID_COOP_FIRST_AUCTION_WHOLE_TEAM', 'first_auction_whole_team'),
                      ('SKID_MEET_APPROACH', 'meet_approach'), ('SKID_COOP_GIVEBACK_ZONE', 'giveback_zone'),
                      ('SKID_COOP_MEETING_JOIN', 'meeting_join'), ('SKID_COOP_TARGET_SPACING', 'target_spacing'),
                      ('SKID_COOP_HEARD_ONLY', 'heard_only'), ('SKID_COOP_CONSUMED_SEEN', 'consumed_seen')):
        if _on(env):
            p[name] = True
    if _on('SKID_MEET_MATE_REGISTER'):
        p['meet_mate_register'] = True
        p['meet_mate_register_timeout_s'] = float(_env('SKID_MEET_MATE_REGISTER_TIMEOUT_S', '60'))
        at = _env('SKID_MEET_MATE_REGISTER_AT', 'closest')
        if at != 'closest':
            p['meet_mate_register_at'] = at
            p['meet_mate_register_m'] = float(_env('SKID_MEET_MATE_REGISTER_M', '5'))
            p['meet_mate_register_dbm'] = float(_env('SKID_MEET_MATE_REGISTER_DBM', '-40'))
            p['meet_mate_register_max_wait_s'] = float(_env('SKID_MEET_MATE_REGISTER_MAX_WAIT_S', '120'))
    return p


def _node(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    start = lc('start')
    if start == 'auto':
        if not (_on('SKID_COOP_CBBA') and _env('SKID_GB_COOP', 'off') == 'on'):
            return []
    elif start != 'true':
        return []
    robot, index = lc('robot'), lc('index')
    platform = lc('platform') or _env('SKID_R%s_PLATFORM' % index, 'scout')
    config_dir = os.path.join(get_package_share_directory('skid_hardware'), 'config', 'coop')
    params = coop_params(robot, index, lc('mates'), platform, lc('log_dir'), config_dir)
    params['use_sim_time'] = lc('use_sim_time') == 'true'
    return [Node(package='skid_coop', executable='coop_node', name='coop_node', namespace=robot, output='screen',
                 parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('index', default_value='1'),
        DeclareLaunchArgument('mates', default_value=''),
        DeclareLaunchArgument('log_dir', default_value=''),
        DeclareLaunchArgument('platform', default_value='', description="'' = SKID_R<index>_PLATFORM or scout"),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start', default_value='auto', description='auto (SKID_COOP_CBBA and SKID_GB_COOP on), true, false'),
        OpaqueFunction(function=_node),
    ])
