# ROS 2 port of skid_keyframe launch/adapter.launch: the same arguments, environment defaults, remappings and
# parameters. ROS 1 "a/b" parameter names are ROS 2 "a.b". Of the platform's navigation configuration, only
# terrainAnalysisExt/terrainUnderVehicle is passed (the one value the adapter reads).
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def _auto(value):
    """roslaunch's $(eval arg(...)) value: true/false as bool, numbers as numbers, else the string."""
    low = value.strip().lower()
    if low in ('true', 'false'):
        return low == 'true'
    for kind in (int, float):
        try:
            return kind(value)
        except ValueError:
            pass
    return value


def launch_bool(name, value):
    """roslaunch's if="$(arg ...)": true and 1 are true, false and 0 are false (any case); anything else is refused,
    as roslaunch refuses it. Not _auto(): there 1 is the number 1, which is not `True`."""
    low = value.strip().lower()
    if low in ('true', '1'):
        return True
    if low in ('false', '0'):
        return False
    raise RuntimeError('adapter.launch.py: %s must be true, false, 1 or 0, not %r' % (name, value))


def _adapter(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robot = arg('robot')
    lidar_type = arg('lidar_type')
    aerial_mode = _auto(arg('aerial_mode'))
    vfov = float(arg('vfov_deg'))
    os1 = lidar_type == 'os1'
    ground = arg('inlier_ground_plane')
    platform = arg('platform')
    dump_dir = arg('keyframe_dump_dir')
    uplink_bits = int(arg('inlierpp_uplink_bits'))
    map_updates = arg('map_updates_topic')

    with open(os.path.join(get_package_share_directory('skid_keyframe'), 'config', 'solid_vlp16.yaml')) as f:
        params = [yaml.safe_load(f)]
    # Optional headroom for an asynchronous selector: descriptors may be
    # evicted from a same-sized scan cache while the solver is working.
    # When unset, retain the existing YAML limits and behavior exactly.
    extra = {}
    if os.environ.get('SKID_COMMERGE_CACHE_KEYFRAMES', ''):
        extra['maximum_cached_keyframes'] = int(os.environ['SKID_COMMERGE_CACHE_KEYFRAMES'])
    if os.environ.get('SKID_COMMERGE_CACHE_MIB', ''):
        extra['maximum_cache_mebibytes'] = int(os.environ['SKID_COMMERGE_CACHE_MIB'])
    extra['robot_id'] = robot
    extra['descriptor'] = arg('descriptor')
    if dump_dir != '':
        extra['keyframe_dump_dir'] = dump_dir
    if uplink_bits >= 0:
        extra['inlierpp_uplink_bits'] = uplink_bits
    if ground != 'ransac':
        extra['inlier.ground_plane'] = ground
        # measured: the drone's height is measured per keyframe (no constant platform height)
        if ground == 'measured':
            extra['inlier.measured_per_keyframe'] = platform == 'drone'
        navigation = os.path.join(get_package_share_directory('skid_hardware'), 'config', 'navigation',
                                  f'{platform}.yaml')
        with open(navigation) as f:
            under = (yaml.safe_load(f) or {}).get('terrainAnalysisExt', {}).get('terrainUnderVehicle')
        if under is not None:
            extra['platform_navigation.terrainAnalysisExt.terrainUnderVehicle'] = float(under)
    # Livox: SOLiD gets the sensor's vertical FOV (Mid-360 is mounted upside down) and 64 elevation bins.
    # Livox: 1 s of non-repetitive scans per keyframe (a single 0.1 s scan is too sparse).
    extra['accumulate_scans'] = 1 if os1 else 10
    extra['num_height'] = int(arg('lasers')) if os1 else 64
    extra['fov_up'] = vfov if os1 else (38.6 if lidar_type == 'avia' else (7.2123 if aerial_mode else 7.22))
    extra['fov_down'] = -vfov if os1 else (-38.6 if lidar_type == 'avia' else (-52.164 if aerial_mode else -55.22))
    # shared_solid (SKID_MATCHER=solid): solid::Config's own geometry on every robot, and SOLiD of the scan thinned to
    # one point per 0.5 m voxel
    if launch_bool('shared_solid', arg('shared_solid')):
        extra.update({'num_height': 32, 'fov_up': 2.0, 'fov_down': -24.8, 'min_range': 3.0, 'max_range': 80.0,
                      'voxel_size': 0.4, 'descriptor_voxel_m': 0.5})
    params.append(extra)

    # SKiD-SLAM++ interface contract (M3_PLAN.md): every adapter topic stays robot-local; nothing on /fleet.
    # Scans are requested and served by this robot's skid_merge only. /<robot>/commergepp/uplink is already the
    # contract name. The fleet descriptor stream has no reader in SKiD-SLAM++; it goes to an unused robot-local name
    # (nothing subscribes, so nothing is serialized). The map-update stream goes to map_updates_topic.
    remappings = [
        ('/fleet/commerge_official/selected_scan_requests', f'/{robot}/skid/scan_req'),
        ('/fleet/commerge_official/selected_scan_responses', f'/{robot}/skid/scan_resp'),
        (f'/{robot}/commerge_transport/adapter/descriptors_out', f'/{robot}/commergepp/descriptors_out'),
        ('/fleet/commerge_official/descriptors', f'/{robot}/official_keyframe_adapter/unused/descriptors'),
        ('/fleet/commerge_official/map_updates', map_updates),
    ]
    # required="true": the launch ends when the adapter exits.
    return [Node(package='skid_keyframe', executable='official_keyframe_adapter', namespace=robot,
                 name='official_keyframe_adapter', output='screen', parameters=params, remappings=remappings,
                 on_exit=Shutdown())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot'),
        # SOLiD elevation bins and FOV follow the robot's LiDAR.
        DeclareLaunchArgument('lidar_type', default_value='os1'),
        DeclareLaunchArgument('aerial_mode', default_value='false'),
        DeclareLaunchArgument('lasers', default_value='64'),
        DeclareLaunchArgument('vfov_deg', default_value='22.5'),
        # solid | inlier: inlier also sends InLiER keypoint tokens with each keyframe.
        DeclareLaunchArgument('descriptor', default_value=EnvironmentVariable('SKID_AFFINITY', default_value='solid')),
        # Keyframe dump for offline replays (SKID_KEYFRAME_DUMP=on); empty = off, no parameter set.
        DeclareLaunchArgument('keyframe_dump_dir', default_value=''),
        # 0-8: also send each keyframe as an InLiER++ PROTOCOL v1 payload with this many residual bits per keypoint
        # coordinate, for the Commerge++ merge server (needs descriptor inlier); -1: off.
        DeclareLaunchArgument('inlierpp_uplink_bits', default_value='-1'),
        # Ground plane InLiER encodes against (skid_keyframe/inlier_ground.hpp): ransac (no parameter set) | level |
        # attitude | guarded | measured. All but ransac take the sensor's height above the ground from the
        # platform's navigation configuration (terrainAnalysisExt/terrainUnderVehicle, package skid_hardware).
        # true or 1 (SKID_MATCHER=solid): solid::Config's own geometry on every robot, so that the descriptors of
        # different LiDARs are made alike; false or 0 (default): the robot's LiDAR sets FOV and bins. Another word
        # is refused, as by roslaunch.
        DeclareLaunchArgument('shared_solid', default_value='false'),
        DeclareLaunchArgument('platform', default_value='scout'),
        DeclareLaunchArgument('inlier_ground_plane', default_value='ransac'),
        # The robot's own map stream (CommergeMapUpdate); skid_robot.launch sets /<robot>/skid/map_updates (read by
        # skid_rerun). Default: an unused robot-local name.
        DeclareLaunchArgument('map_updates_topic', default_value=[
            '/', LaunchConfiguration('robot'), '/official_keyframe_adapter/unused/map_updates']),
        OpaqueFunction(function=_adapter),
    ])
