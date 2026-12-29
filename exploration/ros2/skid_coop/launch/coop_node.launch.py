"""coop_node for one robot (ROS 2): the coop_node block of skid_exploration's skid_robot.launch (ROS 1).

The parameters come from the same SKID_* variables with the same defaults, so a profile (configs/*.env) gives the
same node in ROS 1 and ROS 2. The teammates' team_known messages always add up, as in ROS 1 (no variable).
Started only when SKID_COOP_CBBA=on and SKID_GB_COOP=on, as in ROS 1 (start=true overrides).

The values are checked first, as ROS 1's run script (scripts/run_scene.sh) checks them before any launch file runs:
a switch that is neither on nor off, a word that is not one of a variable's values, a number that is none, or a
variable set without the one it needs stops the launch with the run script's sentence, and no node starts
(check_values). A switch the run script does not check (ROS 1 takes any other word as off there, silently) is
refused here too.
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
    """A switch: on or off (not set: off). Any other word is refused: `true` or `ON` must not be a silent off."""
    value = _env(name, 'off')
    if value not in ('on', 'off'):
        raise RuntimeError('%s must be on or off.' % name)
    return value == 'on'


def _word(name, default, words):
    value = _env(name, default)
    if value not in words:
        raise RuntimeError('%s must be %s.' % (name, ', '.join(words[:-1]) + ' or ' + words[-1]))
    return value


def _number(name, default, what, low=None, above=None):
    """A decimal number as the run script takes it (digits and one point; a sign only where a level in dBm is meant)."""
    import re
    value = _env(name, default)
    signed = low is None and above is None
    if not re.fullmatch(r'-?[0-9]+([.][0-9]+)?' if signed else r'[0-9]+([.][0-9]+)?', value) \
            or (above is not None and not float(value) > above) or (low is not None and float(value) < low):
        raise RuntimeError('%s must be %s.' % (name, what))
    return float(value)


SWITCHES = ('SKID_COOP_CBBA', 'SKID_COOP_KEEP', 'SKID_COOP_NO_EXHAUSTED_PIN', 'SKID_COOP_WAY_PROGRESS',
            'SKID_STEER_CONTINUE_DEADLINE', 'SKID_COOP_CONTINUE_REKEY', 'SKID_COOP_GAIN_ENVELOPE',
            'SKID_COOP_UNREACHABLE_GIVEBACK', 'SKID_COOP_CONSUMED_CONFIRM', 'SKID_COOP_AIR_BAND',
            'SKID_COOP_AGREED_REGION', 'SKID_COOP_IDLE_ROUND', 'SKID_INTRA_NATURAL',
            'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM', 'SKID_MEET_APPROACH', 'SKID_COOP_NO_MOTION_GIVEBACK',
            'SKID_AERIAL_ESCAPE_BY_TIME', 'SKID_COOP_IGNORE_EMPTY_OK', 'SKID_COOP_LOG_DROPPED', 'SKID_ROUTE_RECHECK',
            'SKID_MEET_MATE_REGISTER', 'SKID_COOP_REGION_FENCE', 'SKID_COOP_ASK_MISSING')
NEED_MEET = ('SKID_COOP_IDLE_GAP', 'SKID_MEET_WAYS_ONLY', 'SKID_MEET_TIMEBOX', 'SKID_MEET_REFILL', 'SKID_MEET_WINDOW',
             'SKID_MEET_NEAR', 'SKID_MEET_COPRESENCE', 'SKID_COOP_RELEASE_ON_ARRIVAL', 'SKID_COOP_KEEP_TARGET',
             'SKID_COOP_FREE_LOCAL')
NEED_RELEASE = ('SKID_COOP_GIVEBACK_ZONE', 'SKID_COOP_MEETING_JOIN', 'SKID_COOP_TARGET_SPACING', 'SKID_COOP_HEARD_ONLY',
                'SKID_COOP_CONSUMED_SEEN')


def check_values():
    """What scripts/run_scene.sh refuses before a ROS 1 run, for the variables this launch file reads; the same
    sentences. Raises RuntimeError; returns nothing."""
    def needs(ok, sentence):
        if not ok:
            raise RuntimeError(sentence)

    for name in SWITCHES + NEED_MEET + NEED_RELEASE:
        _on(name)
    _word('SKID_GB_COOP', 'off', ('off', 'on', 'release'))
    meet = _word('SKID_MEET', 'off', ('off', 'periodic', 'opportunistic'))
    at = _word('SKID_MEET_MATE_REGISTER_AT', 'closest', ('closest', 'distance', 'rssi'))
    proximity = _number('SKID_MEET_MATE_PROXIMITY_M', '0', 'a number of metres (0 = off)', low=0.0)
    _number('SKID_MEET_MATE_REGISTER_TIMEOUT_S', '60', 'a number of seconds', low=0.0)
    _number('SKID_MEET_MATE_REGISTER_M', '5', 'a number of metres above 0', above=0.0)
    _number('SKID_MEET_MATE_REGISTER_DBM', '-40', 'a level in dBm (e.g. -40)')
    _number('SKID_MEET_MATE_REGISTER_MAX_WAIT_S', '120', 'a number of seconds above 0', above=0.0)
    _number('SKID_COOP_UNREACHABLE_MARGIN_M', '0.45', 'a number >= 0 (metres)', low=0.0)
    # not checked by the run script (a word there ends the ROS 1 launch file's own conversion): numbers here too
    _number('SKID_MEET_MAX_GAP_S', '360', 'a number of seconds', low=0.0)
    _number('SKID_COOP_AUCTION_MIN_GAP_S', '0', 'a number of seconds', low=0.0)
    _number('SKID_COOP_FREE_EXPLORE_S', '0', 'a number of seconds', low=0.0)
    _number('SKID_DRONE_MAX_AGL', '5.0', 'a number of metres', low=0.0)

    cbba = _on('SKID_COOP_CBBA')
    needs(not _on('SKID_COOP_REGION_FENCE') or _env('SKID_SCENE_FENCE', 'off') == 'on',
          'SKID_COOP_REGION_FENCE=on needs SKID_SCENE_FENCE=on (the same area).')
    needs(not _on('SKID_COOP_IDLE_ROUND') or cbba, 'SKID_COOP_IDLE_ROUND=on needs SKID_COOP_CBBA=on.')
    needs(meet != 'periodic' or (cbba and _env('SKID_GB_COOP', 'off') == 'on'),
          'SKID_MEET=periodic needs SKID_COOP_CBBA=on and SKID_GB_COOP=on.')
    needs(not _on('SKID_COOP_FIRST_AUCTION_WHOLE_TEAM') or cbba,
          'SKID_COOP_FIRST_AUCTION_WHOLE_TEAM=on needs SKID_COOP_CBBA=on.')
    for name in NEED_MEET:
        needs(not _on(name) or meet == 'periodic', '%s=on needs SKID_MEET=periodic.' % name)
    for name in NEED_RELEASE:
        needs(not _on(name) or _on('SKID_COOP_RELEASE_ON_ARRIVAL'), '%s=on needs SKID_COOP_RELEASE_ON_ARRIVAL=on.' % name)
    register = _on('SKID_MEET_MATE_REGISTER')
    needs(not register or proximity > 0, 'SKID_MEET_MATE_REGISTER=on needs SKID_MEET_MATE_PROXIMITY_M > 0 '
          '(it is the proximity meeting that registers).')
    needs(not _on('SKID_MEET_APPROACH') or (meet == 'periodic' and register and at != 'closest'),
          'SKID_MEET_APPROACH=on needs SKID_MEET=periodic, SKID_MEET_MATE_REGISTER=on and '
          'SKID_MEET_MATE_REGISTER_AT=distance or rssi.')
    needs(at == 'closest' or register,
          'SKID_MEET_MATE_REGISTER_AT=%s needs SKID_MEET_MATE_REGISTER=on (it is that meeting\'s request).' % at)
    needs(not _on('SKID_AERIAL_ESCAPE_BY_TIME') or _env('SKID_AERIAL_RIM_ESCAPE', 'off') == 'on',
          'SKID_AERIAL_ESCAPE_BY_TIME=on needs SKID_AERIAL_RIM_ESCAPE=on.')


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
    }
    # set only when on, as in ROS 1 (the node's default otherwise)
    for env, name in (('SKID_COOP_FIRST_AUCTION_WHOLE_TEAM', 'first_auction_whole_team'),
                      ('SKID_MEET_APPROACH', 'meet_approach'), ('SKID_COOP_GIVEBACK_ZONE', 'giveback_zone'),
                      ('SKID_COOP_MEETING_JOIN', 'meeting_join'), ('SKID_COOP_TARGET_SPACING', 'target_spacing'),
                      ('SKID_COOP_HEARD_ONLY', 'heard_only'), ('SKID_COOP_CONSUMED_SEEN', 'consumed_seen'),
                      ('SKID_COOP_NO_MOTION_GIVEBACK', 'no_motion_giveback'), ('SKID_AERIAL_ESCAPE_BY_TIME', 'stuck_word'),
                      ('SKID_COOP_IGNORE_EMPTY_OK', 'ignore_empty_ok'), ('SKID_COOP_LOG_DROPPED', 'log_dropped'),
                      ('SKID_ROUTE_RECHECK', 'no_route_giveback')):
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


def fence_params(fence_file, fence_spawn, index=''):
    """SKID_COOP_REGION_FENCE=on: the scene's outline for the region agreement. In ROS 1 the scene's launch file loads
    fence_area (a list of points: envs/gazebo/ros1/config/scene_fence.yaml, envs/hercules/ros1/config/
    fence_<map>.yaml) and the robot's start pose into coop_node whenever the variable is on. ROS 2 has no scene launch
    file yet, so this one takes the same file as fence_file and the pose as fence_spawn "x y yaw"; without fence_spawn
    the pose is SKID_R<index>_X, _Y, _YAW, which is where the ROS 1 launch file of town and city takes it from.
    With the variable on and no file or no pose the launch is refused: a node without the fence would not be the node
    the profile asks for. A ROS 2 parameter has no nested list: the points go as x0, y0, x1, y1, ..."""
    if not _on('SKID_COOP_REGION_FENCE'):
        return {}
    if not fence_file:
        raise RuntimeError('coop_node.launch.py: SKID_COOP_REGION_FENCE=on needs fence_file:=<the scene\'s file with '
                           'fence_area> (campus: envs/gazebo/ros1/config/scene_fence.yaml, city: '
                           'envs/hercules/ros1/config/fence_city.yaml)')
    import yaml
    with open(fence_file) as f:
        area = yaml.safe_load(f)['fence_area']
    if fence_spawn:
        spawn = [float(v) for v in fence_spawn.split()]
    else:
        names = ['SKID_R%s_%s' % (index, k) for k in ('X', 'Y', 'YAW')]
        if not all(n in os.environ for n in names):
            raise RuntimeError('coop_node.launch.py: SKID_COOP_REGION_FENCE=on needs this robot\'s start pose in the '
                               'fence\'s frame: fence_spawn:="x y yaw", or %s' % ', '.join(names))
        spawn = [float(os.environ[n]) for n in names]
    if len(spawn) != 3:
        raise RuntimeError('coop_node.launch.py: fence_spawn must be "x y yaw", not %r' % fence_spawn)
    # x and y of every point, as the ROS 1 node reads area[i][0] and area[i][1]: a third value (a height) is left out
    if not isinstance(area, list) or len(area) < 3:
        raise RuntimeError('coop_node.launch.py: fence_area needs at least three points and the start pose (%s)' % fence_file)
    flat = []
    for point in area:
        if not isinstance(point, (list, tuple)) or len(point) < 2 or isinstance(point[0], bool) or isinstance(point[1], bool) \
                or not all(isinstance(v, (int, float)) for v in point[:2]):
            raise RuntimeError('coop_node.launch.py: every point of fence_area needs x and y, not %r (%s)' % (point, fence_file))
        flat += [float(point[0]), float(point[1])]
    return {'fence_area': flat,
            'fence_spawn_x': spawn[0], 'fence_spawn_y': spawn[1], 'fence_spawn_yaw': spawn[2]}


def terrain_remap(robot):
    """SKID_COOP_ASK_MISSING=on: the terrain cells go to coop_view, which numbers them for the link."""
    if not _on('SKID_COOP_ASK_MISSING'):
        return []
    return [('/%s/skid/out/coop_terrain' % robot, '/%s/coop/terrain_out' % robot)]


def _node(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    try:
        check_values()  # before anything is started, also when this robot's coop_node is not: as the run script
    except RuntimeError as error:
        raise RuntimeError('coop_node.launch.py: %s' % error)
    start = lc('start')
    if start == 'auto':
        if not (_on('SKID_COOP_CBBA') and _env('SKID_GB_COOP', 'off') == 'on'):
            return []
    elif start != 'true':
        return []
    robot, index = lc('robot'), lc('index')
    platform = lc('platform') or _env('SKID_R%s_PLATFORM' % index, 'scout')
    # not share/skid_hardware/config/coop: the coop files name the walking controller's launch file and the ART patch by
    # paths relative to themselves, and only this copy has them at those places (skid_hardware's CMakeLists.txt)
    config_dir = os.path.join(get_package_share_directory('skid_hardware'), 'exploration', 'ros1',
                              'skid_hardware', 'config', 'coop')
    params = coop_params(robot, index, lc('mates'), platform, lc('log_dir'), config_dir)
    params['use_sim_time'] = lc('use_sim_time') == 'true'
    params.update(fence_params(lc('fence_file'), lc('fence_spawn'), index))
    return [Node(package='skid_coop', executable='coop_node', name='coop_node', namespace=robot, output='screen',
                 parameters=[params], remappings=terrain_remap(robot))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('index', default_value='1'),
        DeclareLaunchArgument('mates', default_value=''),
        DeclareLaunchArgument('log_dir', default_value=''),
        DeclareLaunchArgument('platform', default_value='', description="'' = SKID_R<index>_PLATFORM or scout"),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('fence_file', default_value='',
                              description='needed with SKID_COOP_REGION_FENCE=on: a scene file with fence_area (world frame)'),
        DeclareLaunchArgument('fence_spawn', default_value='',
                              description='"x y yaw" of this robot\'s start in that frame; \'\' = SKID_R<index>_X, _Y, _YAW'),
        DeclareLaunchArgument('start', default_value='auto', description='auto (SKID_COOP_CBBA and SKID_GB_COOP on), true, false'),
        OpaqueFunction(function=_node),
    ])
