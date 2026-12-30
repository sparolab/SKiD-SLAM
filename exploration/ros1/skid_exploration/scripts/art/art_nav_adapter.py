#!/usr/bin/env python3
"""ART Planner as the navigation layer of one ground robot (SKID_NAV / SKID_R<n>_NAV = art), one node per robot.

The exploration layer (TARE, GBPlanner 3, CUTE, a team planner) still says where to go on /<robot>/way_point and
the AEDE pathFollower still drives. This node stands where the AEDE localPlanner stands in the default stack:

    /<robot>/way_point  --goal-->  art_planner (~plan service)  --path-->  /<robot>/path_internal  (frame "vehicle")

  - height map: the grid map of height_mapping_node is conditioned (holes filled, the unseen ground under the
    robot filled in, see art_nav_core.condition_map) and passed to art_planner as its only layer "elevation";
  - goal: the waypoint, clipped to the map window; when ART finds no path to it, targets short of it on the line
    from the robot are tried (a waypoint in ground the LiDAR has not seen yet is approached, not refused);
  - planning: one call of ART's plan service per plan_period_s, from the robot's present pose, with a timeout;
  - path: each ART path, from the robot's place on it, cut to path_cut_m, in the body frame, is published once
    on /<robot>/path_internal with the time its planning started as stamp. The path follower, the stop
    arbitration (/<robot>/final_stop), the speed limits and the team supervisor's path test read that topic as
    they read the local planner's;
  - same route: successive ART paths to one goal start in directions some degrees apart (a sampling planner), and
    the path follower stops and turns in place for every direction error above its dirDiffThre. While the first
    keep_ahead_m of a new path stay within keep_corridor_m of the path the follower has, that path is kept: it is
    published again from the robot's present place with the new stamp, and the new path is not;
  - no path (no solution, invalid goal, timeout, no map): a path of one pose is published, on which the follower
    commands no translation, and the state becomes UNREACHABLE after unreachable_s;
  - look_at_goal (a LiDAR that looks forward only): while there is no path and the goal is beside or behind the
    robot, a path of two poses 0.3 m apart towards the goal is published instead: the follower turns the robot
    to the goal and stays (art_nav_core.look_path). robot.launch switches the follower's own turn to the
    waypoint off with SKID_NAV=art (waypointObservationEnabled, alignRearGoal): it holds the robot after every
    waypoint that moved 0.3 m, which the waypoint of TARE and of the GBPlanner bridge does all the time;
  - /<robot>/planner_adapter/status (std_msgs/String, JSON, latched, 2 Hz and at every change of state):
    state IDLE | PLANNING | FOLLOWING | REACHED | UNREACHABLE | HOLD, reason, goal (with goal_id, goal_since,
    frame), stamp, and what the path refers to (art_nav_core.Navigator.status);
  - live obstacles (SKID_ART_LIVE_OBSTACLES, off by default): the scans themselves (/<robot>/registered_scan) are checked
    against the height map. What stands in them on ground the map has as flat and free (a teammate on ground seen many
    times, core.LiveObstacles) is closed for ART, so that ART plans round it; a path with something in the body's way
    over the next live_stop_ahead_m is not followed: the robot stands and ART is asked again (core.way_blocked);
  - look first (SKID_ART_LOOK_FIRST, off by default, only for a LiDAR that looks forward only): the follower gets a path only
    as far as the LiDAR has looked along it since there is a path there. Where it has not, the robot stands, turns its body
    there and looks before it walks on (core.PathView; events look_start, look_end, look_blocked);
  - room to turn (SKID_ART_TURN_ROOM, off by default, needs SKID_ART_LOOK_FIRST): before and during every turn in place that this
    node or the path follower would make (to look along a path, to look at a goal without a path, towards a path that begins
    off the heading) the box of the walking legs is swept over the turn in the measured map. If something stands in it the
    robot turns the other way round, else walks a short piece straight on over measured free ground and tries again, else
    stands, and the goal becomes UNREACHABLE as any goal without a path (core.TurnRoom; events turn_room);
  - keep the way (SKID_ART_KEEP_WAY, off by default, only with live obstacles): in place of "same route" above. A robot that has a way
    leaves it when it is no longer good (something the scans show anywhere on the rest of it, ground that is not what ART was given, the
    robot itself off it, another goal, 10 s old, nearly used up), and a good way only for one on which it arrives sooner (core.KeepWay).
    Each answer's log entry says why. The stop for something in the next metre and a look that has begun come first, as without it;
  - <log_dir>/<robot>_art_nav.jsonl: every planning call and every change of state.

The pose is /<robot>/state_estimation (the LiDAR pose) moved back by sensor_offset_x to the body centre, as the
path follower does it; ART gets its start pose from here, so no TF frame is needed.
"""
import json
import math
import os
import signal
import threading
import xmlrpc.client

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, PoseStamped, Twist
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from nav_msgs.srv import GetPlan
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, Float32MultiArray, Int8, MultiArrayDimension, String
from skid_exploration import art_nav_core as core


class _NoValidGoal(Exception):
    """ART's ~valid_goal found no valid pose: no plan call (SKID_ART_GOAL_FIX)."""


def rpy_of(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def quaternion(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                              math.cos(yaw / 2), math.sin(yaw / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class QuickTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = xmlrpc.client.Transport.make_connection(self, host)
        connection.timeout = 2.0
        return connection


def node_pid(node, caller):
    """Process id of a node of this ROS master on this machine: asked from the node itself (XML-RPC, 2 s), else
    looked up in /proc (a stopped process does not answer). None if there is none."""
    try:
        uri = rosgraph.Master(caller).lookupNode(node)
        return int(xmlrpc.client.ServerProxy(uri, transport=QuickTransport()).getPid(caller)[2])
    except Exception:
        pass
    namespace, name = node.rsplit('/', 1)
    master = os.environ.get('ROS_MASTER_URI', '').rstrip('/')
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as f:
                args = f.read().decode('utf-8', 'replace').split('\0')
            with open('/proc/%s/environ' % entry, 'rb') as f:
                env = dict(v.split('=', 1) for v in f.read().decode('utf-8', 'replace').split('\0') if '=' in v)
        except OSError:
            continue
        if '__name:=' + name in args and env.get('ROS_NAMESPACE', '').rstrip('/') == namespace.rstrip('/') and \
                env.get('ROS_MASTER_URI', '').rstrip('/') == master:
            return int(entry)
    return None


def cloud_xyz(msg):
    """x, y, z of a PointCloud2 (float32 fields), N x 3."""
    offset = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    raw = np.frombuffer(msg.data, np.uint8)[:n * msg.point_step].reshape(n, msg.point_step)
    return np.stack([raw[:, offset[k]:offset[k] + 4].copy().view('<f4')[:, 0] for k in ('x', 'y', 'z')], axis=1)


class Adapter:
    live, live_seen, live_stops = None, False, 0      # SKID_ART_LIVE_OBSTACLES: core.LiveObstacles, or None (off)
    view, looks, looking, turn_side, sent = None, 0, None, 0.0, (None, None, 0.0)   # SKID_ART_LOOK_FIRST: core.PathView, or None
    room, room_was = None, None                       # SKID_ART_TURN_ROOM: core.TurnRoom, or None; what it said last (for the log)
    dir_diff = 0.25                                   # rad; the path follower turns in place above this
    keep_way, measured = None, None                   # SKID_ART_KEEP_WAY: core.KeepWay, or None; the measured cells of the map

    def __init__(self):
        gp = rospy.get_param
        self.robot = gp('~robot')
        self.map_frame = gp('~map_frame', self.robot + '/map')
        self.offset_x = float(gp('~sensor_offset_x', 0.0))
        self.sensor_height = float(gp('~sensor_height_m'))
        self.hole_cells = int(gp('~hole_fill_cells', 2))
        self.footprint = float(gp('~footprint_radius_m', 1.5))
        self.max_slope = math.radians(float(gp('~max_slope_deg', 0.0)))
        self.slope_span = float(gp('~slope_span_m', 0.4))
        self.open_ahead = float(gp('~open_ahead_m', 0.9))
        self.open_side = float(gp('~open_side_m', 0.8))
        self.path_cut = float(gp('~path_cut_m', 4.0))
        self.path_step = float(gp('~path_step_m', 0.1))
        self.normal_radius = float(gp('~start_normal_radius_m', 0.5))
        self.keep_corridor = float(gp('~keep_corridor_m', 0.15))
        self.keep_ahead = float(gp('~keep_ahead_m', 2.0))
        self.keep_max = float(gp('~keep_max_s', 10.0))
        self.look_at_goal = bool(gp('~look_at_goal', False))
        self.look_length = float(gp('~look_path_m', 0.3))
        self.nav = core.Navigator(core.Config(**{key: gp('~' + key) for key in (
            'reach_m', 'goal_change_m', 'goal_jump_m', 'goal_timeout_s', 'plan_period_s', 'call_timeout_s',
            'path_keep_s', 'unreachable_s', 'retry_period_s', 'backoff_step_m', 'min_target_m', 'window_margin_m',
            'known_radius_m', 'probe_every', 'min_fails', 'no_solution_s', 'goal_switch_keep_s', 'look_start_rad',
            'look_stop_rad', 'goal_switch_angle_rad', 'target_max_m', 'no_solution_tries', 'no_solution_step_m',
            'goal_retry_calls', 'stuck_s', 'stuck_move_m', 'stuck_bearing_rad', 'block_ahead_m',
            'block_radius_m', 'block_side_m', 'block_s', 'footprint_roll_deg', 'footprint_climb_deg', 'footprint_check_m',
            'footprint_skip_m',
            'footprint_half_length_m', 'footprint_half_width_m', 'footprint_patch_m', 'footprint_block_m')
            if rospy.has_param('~' + key)}))
        self.lock = threading.RLock()
        self.command = None         # (time, |linear.x|) of the last command to the drive
        # A planning call that has not come back after planner_restart_s: art_planner's process is ended and
        # roslaunch starts it again (respawn), as after a crash. Seen once in Gazebo: the node stopped answering
        # at 259 s of a run and the robot stood to the end. 0: never.
        self.restart_s = float(gp('~planner_restart_s', 12.0))
        self.planner_node = rospy.resolve_name(gp('~planner_node', 'art_planner'))
        self.planner_restarts = 0
        self.stuck_cmd = float(gp('~stuck_cmd_mps', 0.1))
        self.pose = None            # body centre x, y, lidar z, roll, pitch, yaw
        self.pose_stamp = None
        self.grid = None            # conditioned map (core.Grid)
        self.seen = None            # the same without the ground assumed under the robot
        self.grid_stamp = None
        self.map_counts = {}
        self.pending = None         # request waiting for the worker
        self.wake = threading.Event()
        self.last_state = None
        self.last_status = None
        self.last_stop_path = None
        self.last_look = None
        self.planner_failures = 0   # service calls that failed: art_planner is gone or starting again
        self.following = None       # the path the follower has: points (map frame), planned (stamp of its planning)
        self.turned = None          # SKID_ANYMAL_NAV_FIX: the path followed for the previous goal, kept over the stop

        self.log = None
        log_dir = gp('~log_dir', '')
        # logging only: the map round each target ART refuses (core.REFUSED), at most one per refusal_dump_period_s
        # (sim s; 0 = none, the behaviour before), into <log_dir>/art_refusals/
        self.refusal_dir = os.path.join(log_dir, 'art_refusals') if log_dir else ''
        self.refusal_limit = core.RateLimit(float(gp('~refusal_dump_period_s', 0.0)))
        # logging only (SKID_ART_FAILURE_DUMP_S, default 0 = none): at any call without a way, also "no_solution", the
        # whole map ART was given, the measured one and ART's own processed map, into <log_dir>/art_failures/; at most
        # one per period (sim s) and failure_dump_max files. ART publishes its map only while somebody subscribes.
        self.failure_dir = os.path.join(log_dir, 'art_failures') if log_dir else ''
        failure_period = float(gp('~failure_dump_period_s', 0.0))
        self.failure_limit, self.failure_left = core.RateLimit(failure_period), int(gp('~failure_dump_max', 200))
        self.art_map = None
        if failure_period > 0.0 and self.failure_dir:
            os.makedirs(self.failure_dir, exist_ok=True)      # art_planner writes its graph into it too
            rospy.Subscriber('art_planner/map', GridMap, self.on_art_map, queue_size=1, buff_size=1 << 24)
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                self.log = open(os.path.join(log_dir, '%s_art_nav.jsonl' % self.robot), 'a', buffering=1)
            except OSError as error:
                rospy.logerr('art adapter: no log (%s)', error)

        ns = '/' + self.robot
        self.path_pub = rospy.Publisher(ns + '/path_internal', Path, queue_size=5)
        self.status_pub = rospy.Publisher(ns + '/planner_adapter/status', String, queue_size=5, latch=True)
        self.target_pub = rospy.Publisher(ns + '/planner_adapter/target', PointStamped, queue_size=5)
        self.map_path_pub = rospy.Publisher(ns + '/planner_adapter/path', Path, queue_size=2, latch=True)
        self.map_pub = rospy.Publisher('art_planner/elevation_map', GridMap, queue_size=1)
        self.plan_srv = rospy.ServiceProxy('art_planner/plan', GetPlan)
        # SKID_ART_GOAL_FIX (default off = the behaviour before): before each plan, ART's own goal test
        # (~valid_goal, art_planner.patch) on the target; the nearest valid pose within valid_goal_radius_m is
        # planned to, none at all is reported at once (core.NO_VALID_GOAL)
        self.goal_fix = bool(gp('~art_goal_fix', False))
        self.nav.cfg.goal_side_timer = self.goal_fix     # back-off paths do not restart the no-path time (core)
        # SKID_ANYMAL_NAV_FIX (default off = the behaviour before; ANYmal C only): see core.Config.forward_stuck
        self.nav_fix = bool(gp('~anymal_nav_fix', False))
        self.nav.cfg.forward_stuck = self.nav_fix
        if self.nav_fix:
            dir_diff = rospy.get_param('/%s/pathFollower/dirDiffThre' % self.robot, None)
            self.nav.cfg.look_start_rad, self.nav.cfg.look_stop_rad = core.look_band(
                self.nav.cfg.look_start_rad, self.nav.cfg.look_stop_rad,
                None if dir_diff is None else float(dir_diff))
        # SKID_ART_MAP_STALE (default off = the behaviour before): the height map unchanged for map_stale_s while the
        # robot moved (core.MapStaleWatch): no known ground is reported as map_stale; map_stale / map_fresh events
        self.map_watch = core.MapStaleWatch(float(gp('~map_stale_s', 10.0)), float(gp('~map_stale_move_m', 0.5)),
                                            float(gp('~map_stale_turn_rad', 0.5))) \
            if bool(gp('~art_map_stale', False)) else None
        self.map_signature = None
        # SKID_ART_LIVE_OBSTACLES (default off = the behaviour before): see the top of this file
        if bool(gp('~live_obstacles', False)):
            self.live = core.LiveObstacles(**{key: gp('~live_' + key) for key in (
                'height_m', 'top_m', 'flat_m', 'reach_m', 'window_s', 'hold_s', 'still_s', 'object_m',
                'min_points', 'half_length', 'half_width', 'own_half_length', 'own_half_width')
                if rospy.has_param('~live_' + key)})
        self.live_close = float(gp('~live_close_m', 0.4))             # closed round each occupied cell
        self.live_ahead = float(gp('~live_stop_ahead_m', 1.0))
        self.live_block_s = float(gp('~live_block_s', 2.0))           # the place that stopped the robot
        # SKID_ART_LOOK_FIRST (default off = the behaviour before): see the top of this file
        if bool(gp('~look_first', False)) and self.look_at_goal:
            self.view = core.PathView(self.sensor_height, self.offset_x, ahead_m=self.path_cut)
            if self.live is None:
                rospy.logwarn('art adapter: look_first without live_obstacles: the view looks 0.4 m above the ground and '
                              'higher close to the robot; what is lower stops the robot only with live_obstacles')
        self.look_block_s = float(gp('~look_block_s', 20.0))          # a place on a path that could not be looked at
        # SKID_ART_TURN_ROOM (default off = the behaviour before): see the top of this file
        if bool(gp('~turn_room', False)):
            if self.view is None:
                rospy.logerr('art adapter: turn_room needs look_first: not used')
            elif not rospy.has_param('~legs_front_m'):
                rospy.logerr('art adapter: turn_room needs the box of the walking legs (legs_front_m, ...): not used')
            else:
                self.room = core.TurnRoom(float(gp('~legs_front_m')), float(gp('~legs_back_m')), float(gp('~legs_half_width_m')))
                self.dir_diff = float(rospy.get_param('/%s/pathFollower/dirDiffThre' % self.robot, 0.25))
        # SKID_ART_KEEP_WAY (default off = the behaviour before): see the top of this file
        if bool(gp('~keep_way', False)):
            if self.live is None:
                rospy.logerr('art adapter: keep_way needs live_obstacles (what the scans show says whether the way is still '
                             'free): not used')
            else:
                self.keep_way = self.make_keep_way()
        if self.live is not None or self.view is not None:
            rospy.Subscriber(gp('~live_topic', ns + '/registered_scan'), PointCloud2, self.on_scan, queue_size=1,
                             buff_size=1 << 24)
        self.valid_goal_radius = float(gp('~valid_goal_radius_m', 1.5))
        self.valid_srv = rospy.ServiceProxy('art_planner/valid_goal', GetPlan) if self.goal_fix else None
        # SKID_ART_TARE_RESET=on: while the goal is UNREACHABLE, ask the exploration planner for a new waypoint (TARE's
        # own reset_waypoint input), on entering the state and then every tare_reset_period_s. Empty topic: never.
        reset_topic = gp('~tare_reset_topic', '')
        self.reset_pub = rospy.Publisher(reset_topic, Empty, queue_size=1) if reset_topic else None
        self.reset_pacer = core.ResetPacer(float(gp('~tare_reset_period_s', 10.0)))
        self.tare_resets = 0
        # SKID_ART_TARE_BLOCK=on: at the same moments, tell TARE that the region around the goal ART gave up on is
        # out of bounds for this robot (TARE's no-go boundary input), for the rest of the run. Empty topic: never.
        block_topic = gp('~tare_block_topic', '')
        self.block_pub = rospy.Publisher(block_topic, PolygonStamped, queue_size=1, latch=True) if block_topic else None
        self.blocked_goals = core.BlockedGoals(float(gp('~tare_block_radius_m', 1.5)))
        self.block_pacer = core.ResetPacer(float(gp('~tare_reset_period_s', 10.0)))
        rospy.Subscriber(ns + '/state_estimation', Odometry, self.on_odom, queue_size=2, tcp_nodelay=True)
        rospy.Subscriber(ns + '/way_point', PointStamped, self.on_goal, queue_size=5)
        rospy.Subscriber(ns + '/final_stop', Int8, self.on_stop, queue_size=5)
        rospy.Subscriber(gp('~command_topic', ns + '/cmd_vel'), Twist, self.on_command, queue_size=5)
        rospy.Subscriber(gp('~height_map_topic', 'art/height_map'), GridMap, self.on_map, queue_size=1,
                         buff_size=1 << 24)
        self.event('adapter_started', map_frame=self.map_frame, sensor_offset_x=self.offset_x,
                   look_at_goal=self.look_at_goal, look_first=self.view is not None,
                   own_body=None if self.live is None else [self.live.own_half_length, self.live.own_half_width],
                   turn_room=None if self.room is None else [self.room.front, self.room.back, self.room.half_width],
                   keep_way=None if self.keep_way is None else dict(
                       half_length=self.keep_way.half_length, half_width=round(self.keep_way.half_width, 3), **vars(self.keep_way.follower)),
                   keep_corridor_m=self.keep_corridor, keep_ahead_m=self.keep_ahead,
                   tare_reset_topic=reset_topic or None, tare_block_topic=block_topic or None,
                   tare_block_radius_m=self.blocked_goals.radius,
                   config={k: getattr(self.nav.cfg, k) for k in dir(core.Config) if not k.startswith('_')})
        worker = threading.Thread(target=self.work, name='art_plan', daemon=True)
        worker.start()
        rospy.Timer(rospy.Duration(1.0 / float(gp('~rate_hz', 10.0))), self.tick)

    def make_keep_way(self):
        """core.KeepWay with this robot's own values: ART's for the feet, the path follower's for the time a way takes."""
        feet = self.planner_node + '/robot/feet/'
        follower = '/%s/pathFollower/' % self.robot
        return core.KeepWay(
            core.Follower(**{name: float(rospy.get_param(follower + name)) for name in core.Follower.PARAMETERS
                             if rospy.has_param(follower + name)}),
            core.planner_margin(float(rospy.get_param(feet + 'offset/y')), float(rospy.get_param(feet + 'reach/y')), self.live_close),
            keep_s=self.keep_max, goal_jump_m=self.nav.cfg.goal_jump_m, reach_m=self.nav.cfg.reach_m, flat_m=self.live.flat,
            compare_m=self.keep_ahead)

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        roll, pitch, yaw = rpy_of(q)
        x, y = p.x - self.offset_x * math.cos(yaw), p.y - self.offset_x * math.sin(yaw)
        with self.lock:
            self.pose, self.pose_stamp = (x, y, p.z, roll, pitch, yaw), msg.header.stamp

    def on_goal(self, msg):
        if msg.header.frame_id != self.map_frame:
            rospy.logwarn_throttle(10.0, 'art adapter: waypoint in frame "%s", expected "%s"; ignored' %
                                   (msg.header.frame_id, self.map_frame))
            return
        with self.lock:
            new = self.nav.set_goal(rospy.get_time(), (msg.point.x, msg.point.y, msg.point.z),
                                    self.pose[:2] if self.keep_way is not None and self.pose is not None else None)
            goal, goal_id = self.nav.goal, self.nav.goal_id
        if new:
            self.event('goal', goal_id=goal_id, goal=[round(v, 3) for v in goal])

    def on_stop(self, msg):
        with self.lock:
            self.nav.set_stop(msg.data)

    def on_command(self, msg):
        """The command to the drive, after the follower, the speed and stop arbitration and cmd_vel_bridge."""
        self.command = (rospy.Time.now(), abs(msg.linear.x))

    def walking(self, now):
        """False while the drive is told not to translate (stuck rule). True when no command was ever seen."""
        if self.command is None or self.stuck_cmd <= 0.0:
            return True
        return (now - self.command[0]).to_sec() < 1.0 and self.command[1] >= self.stuck_cmd

    def on_scan(self, msg):
        if msg.header.frame_id != self.map_frame:
            rospy.logwarn_throttle(10.0, 'art adapter: scan in frame "%s", expected "%s"; ignored' %
                                   (msg.header.frame_id, self.map_frame))
            return
        points = cloud_xyz(msg)
        with self.lock:
            if self.pose is None:
                return
            x, y, z, yaw = self.pose[0], self.pose[1], self.pose[2], self.pose[5]
            if self.live is not None:
                self.live.add(rospy.get_time(), points, (x, y, yaw))
            if self.view is not None:
                self.view.scan(rospy.get_time(), (x + self.offset_x * math.cos(yaw), y + self.offset_x * math.sin(yaw), z),
                               points, self.grid, self.pose[4])

    def live_block(self, points, pose):
        """Where something the scans show stands in the way of a path (map frame), or None."""
        if self.live is None or pose is None or points is None or len(points) < 2:
            return None
        return core.way_blocked(points, (pose[0], pose[1], pose[5]), self.live.places(), self.live_ahead,
                                self.live.half_length, self.live.half_width)

    def on_map(self, msg):
        try:
            self.convert(msg)
        except Exception as error:
            rospy.logerr_throttle(5.0, 'art adapter: height map: %s' % error)

    def convert(self, msg):
        if 'elevation' not in msg.layers:
            rospy.logwarn_throttle(10.0, 'art adapter: height map without the layer "elevation"')
            return
        if msg.info.header.frame_id != self.map_frame:
            rospy.logwarn_throttle(10.0, 'art adapter: height map in frame "%s", expected "%s"; ignored' %
                                   (msg.info.header.frame_id, self.map_frame))
            return
        layer = msg.data[msg.layers.index('elevation')]
        cols, rows = layer.layout.dim[0].size, layer.layout.dim[1].size
        raw = core.layer_to_array(layer.data, cols, rows, msg.outer_start_index, msg.inner_start_index)
        grid = core.Grid(raw, msg.info.resolution, msg.info.pose.position.x, msg.info.pose.position.y)
        signature = core.map_signature(raw) if self.map_watch is not None else None
        with self.lock:
            pose = self.pose
            self.map_signature = signature
        measured = grid             # before holes and the footprint are filled in
        robot, ground, tilt = None, None, (0.0, 0.0, 0.0)
        if pose is not None:
            robot, ground, tilt = (pose[0], pose[1]), pose[2] - self.sensor_height, pose[3:6]
        z, counts, seen = core.condition_map(grid, robot, ground, tilt, self.hole_cells, self.footprint)
        seen = core.Grid(seen, grid.res, grid.cx, grid.cy)
        grid = core.Grid(z, grid.res, grid.cx, grid.cy)
        out = GridMap()
        out.info = msg.info
        out.info.header.stamp = msg.info.header.stamp if not msg.info.header.stamp.is_zero() else rospy.Time.now()
        layers = [('elevation', z)]
        with self.lock:
            places = self.live.update(rospy.get_time(), measured) if self.live is not None else ()
            blocks = self.closed_places(rospy.get_time())
        if self.live is not None:
            counts['live_closed'] = len(places)
            if bool(len(places)) != self.live_seen:
                self.live_seen = bool(len(places))
                self.event('live_obstacle' if self.live_seen else 'live_clear', cells=len(places),
                           at=[round(float(v), 2) for v in places.mean(axis=0)] if self.live_seen else None)
        # With SKID_ART_LIVE_OBSTACLES the layer is always there, open everywhere when nothing is closed. ART puts a map into the one
        # that still waits for its next call, where a layer that the newer map lacks stays without a value, and that counts as
        # closed: when the last closed cell was given up, the next answer was mostly "no_valid_goal" (18 of 24 times on the campus).
        if self.max_slope > 0.0 or blocks or self.live is not None:
            # ART's own layer for ground a robot cannot walk on (its threshold: planner/traversability_thres)
            passable, counts['closed'] = core.slope_traversability(
                grid, self.max_slope, self.slope_span, None if pose is None else (pose[0], pose[1], pose[5]),
                self.open_ahead, self.open_side, blocks)
            layers.append(('traversability', passable))
        out.layers, out.basic_layers = [name for name, _ in layers], ['elevation']
        for _, values in layers:
            data = Float32MultiArray()
            data.layout.dim = [MultiArrayDimension(label='column_index', size=cols, stride=cols * rows),
                               MultiArrayDimension(label='row_index', size=rows, stride=rows)]
            data.data = core.array_to_layer(values).tolist()
            out.data.append(data)
        out.outer_start_index = out.inner_start_index = 0
        self.map_pub.publish(out)
        with self.lock:
            self.grid, self.seen, self.grid_stamp, self.map_counts = grid, seen, rospy.get_time(), counts
            self.measured = measured

    def closed_places(self, t):
        """The discs (x, y, radius) that are closed for ART now: places where the robot did not get on, and what the scans show."""
        live = self.live.places().tolist() if self.live is not None else []
        return self.nav.open_blocks(t) + [(x, y, self.live_close) for x, y in live]

    def ask_valid_goal(self, x, y, target, ground, heading):
        """ART's ~valid_goal for a target (SKID_ART_GOAL_FIX): ((x, y) or None, 'valid' | 'none' | 'unavailable').
        Unavailable (no service, an error): the plan goes on as before."""
        goal = self.pose_msg(target[0], target[1], ground, 0.0, 0.0, heading, rospy.Time(0))
        try:
            self.valid_srv.wait_for_service(timeout=1.0)
            answer = self.valid_srv(goal, goal, self.valid_goal_radius).plan
        except (rospy.ServiceException, rospy.ROSException):
            return None, 'unavailable'
        if answer.poses:
            p = answer.poses[0].pose.position
            return (p.x, p.y), 'valid'
        return None, 'none' if answer.header.frame_id.startswith('status:') else 'unavailable'

    # ---------------------------------------------------------------- output
    def dump_refusal(self, t, goal_id, target):
        """The map round a refused target (core.refusal_crop) as <log_dir>/art_refusals/<robot>_<t>_g<goal>.npz;
        returns the file name or None. Logging only."""
        with self.lock:
            grid, seen = self.grid, self.seen
        crop = core.refusal_crop(grid, seen, target)
        if crop is None:
            return None
        name = '%s_%.1f_g%d.npz' % (self.robot, t, goal_id)
        try:
            os.makedirs(self.refusal_dir, exist_ok=True)
            np.savez_compressed(os.path.join(self.refusal_dir, name), **crop)
        except OSError:
            return None
        return name

    def on_art_map(self, msg):
        self.art_map = msg

    def dump_failure(self, t, request, target, start, reason):
        """Everything ART had when it found no way (logging only): <log_dir>/art_failures/<robot>_<t>_g<goal>.npz, or None"""
        with self.lock:
            grid, seen = self.grid, self.seen
        if grid is None or self.failure_left <= 0:
            return None
        out = dict(res=np.float32(grid.res), x0=np.float64(grid.x0), y0=np.float64(grid.y0), z=grid.z.astype(np.float16),
                   start=np.array(start, dtype=np.float64), target=np.array(target[:2], dtype=np.float64), reason=np.array(reason))
        if seen is not None and seen.z.shape == grid.z.shape:
            out['seen'] = seen.z.astype(np.float16)
        art = self.art_map
        if art is not None:
            out['art_info'] = np.array([art.info.header.stamp.to_sec(), art.info.pose.position.x, art.info.pose.position.y, art.info.resolution])
            for name, layer in zip(art.layers, art.data):
                values = core.layer_to_array(layer.data, layer.layout.dim[0].size, layer.layout.dim[1].size, art.outer_start_index, art.inner_start_index)
                out['art_' + name] = np.asarray(values).astype(np.float16)
        name = '%s_%.1f_g%d.npz' % (self.robot, t, request['goal_id'])
        try:
            np.savez_compressed(os.path.join(self.failure_dir, name), **out)
        except OSError:
            return None
        self.failure_left -= 1
        return name

    def event(self, name, **fields):
        if self.log is None:
            return
        row = {'event': name, 'robot': self.robot, 'sim_s': round(rospy.get_time(), 3)}
        row.update(fields)
        try:
            self.log.write(json.dumps(row) + '\n')
        except (OSError, ValueError):
            pass

    def publish_path(self, points, stamp):
        out = Path()
        out.header.stamp, out.header.frame_id = stamp, 'vehicle'
        for x, y in points:
            pose = PoseStamped()
            pose.header = out.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            out.poses.append(pose)
        self.path_pub.publish(out)

    def publish_stop(self, now):
        """One pose at the robot: the path follower commands no translation on it."""
        self.publish_path([(0.0, 0.0)], now)
        self.last_stop_path = now
        self.last_look = None
        if self.nav_fix and self.following is not None and self.following.get('goal_id') != self.nav.goal_id:
            self.turned = self.following       # the stop of a goal change (no path yet for the new goal)
        self.following = None
        self.sent = (None, None, 0.0)

    def publish_look(self, bearing, now):
        """Two poses towards the goal: the path follower turns the robot there and stays."""
        self.publish_path(core.look_path(bearing, self.look_length), now)
        self.last_look = now
        self.last_stop_path = None
        self.following = None
        self.sent = (None, None, 0.0)

    def follow_seen(self, act, pose, now):
        """SKID_ART_LOOK_FIRST: hands the follower what act (core.PathView.decide) says: the part of the path that was looked
        at, a turn in place towards the part that was not, or nothing to walk on."""
        what, value = act[0], act[1]
        last, following, t = self.sent
        if what != 'turn':
            self.turn_side = 0.0
        age = now.to_sec() - t
        if what == last and following is self.following and 0.0 <= age < (1.0 if what == 'wait' else 0.5):
            return
        if what == 'walk':
            points, _, _ = core.follower_path(self.following['points'], (pose[0], pose[1], pose[5]), min(self.path_cut, value),
                                              self.path_step)
            if len(points) < 2:
                return
            self.publish_path(points, self.following.get('stamp', self.following['planned']))
        elif what == 'turn':
            aim, self.turn_side = core.look_aim(value, self.turn_side)
            self.publish_path(core.look_path(aim, self.look_length), now)
        elif what == 'side':                     # SKID_ART_TURN_ROOM: a turn to the side that has room
            self.publish_path(core.look_path(value, self.look_length), now)
        elif what == 'ahead':                    # SKID_ART_TURN_ROOM: a short piece straight on
            self.publish_path([(0.0, 0.0), (value, 0.0)], now)
        else:
            self.publish_path([(0.0, 0.0)], now)
        self.sent = (what, self.following, now.to_sec())

    def turn_asked(self, act, pose):
        """The turn in place (rad, signed) that act leads to: the look's own, or the one that the path follower makes when the
        path begins more than its dirDiffThre off the heading; None if the robot walks on or stands."""
        if act[0] == 'turn':
            return act[1]
        if act[0] == 'walk':
            points, _, _ = core.follower_path(self.following['points'], (pose[0], pose[1], pose[5]),
                                              min(self.path_cut, act[1]), self.path_step)
            bearing = core.path_bearing(points) if len(points) >= 2 else None
            if bearing is not None and abs(bearing) > self.dir_diff:
                return bearing
        return None

    def with_room(self, turn, pose, why):
        """SKID_ART_TURN_ROOM: what the robot does for a turn that is asked for: ('side', direction for the follower),
        ('ahead', metres) or ('none', None). Called with the lock held."""
        live = self.live.places() if self.live is not None else ()
        what, side, log = self.room.decide((pose[0], pose[1], pose[5]), turn, self.measured, live)
        if (what, why) != self.room_was:
            if what != 'turn' or self.room_was is not None:
                self.event('turn_room', what=what, why=why, turn_deg=round(math.degrees(turn), 1), side=side,
                           at=[round(pose[0], 2), round(pose[1], 2)], yaw_deg=round(math.degrees(pose[5]), 1), **log)
            self.room_was = (what, why)
        if what in ('turn', 'round'):
            return 'side', core.side_aim(turn, side)
        return ('ahead', self.room.ahead + 0.2) if what == 'ahead' else ('none', None)   # the follower stops 0.2 m before the end

    def keeps_look(self, had, goal_id, t):
        """True while the robot looks along the path it has (had) for this goal: that look is finished first, for at most the
        time a turn may take. ART's next path may lead round the other side, and a robot that follows each of them turns to
        and fro (measured in a closed-loop test: 46 s without a step)."""
        looking = self.looking
        return self.view is not None and looking is not None and had is self.following and \
            had.get('goal_id') == goal_id and 0.0 <= t - looking[0] <= self.view.turn

    def note_look(self, act, pose, t, free, goal_id):
        """The log of the looks: when one begins and ends, and what it was for."""
        stands = act[0] in ('turn', 'wait')
        if stands and self.looking is None:
            self.looks += 1
            self.looking = (t, pose[5])
            self.event('look_start', goal_id=goal_id, looks=self.looks, seen_m=round(free, 2),
                       turn_deg=round(math.degrees(act[1]), 1) if act[0] == 'turn' else 0.0,
                       at=[round(pose[0], 2), round(pose[1], 2)])
        elif not stands and self.looking is not None:
            t0, yaw0 = self.looking
            self.looking = None
            turned = math.atan2(math.sin(pose[5] - yaw0), math.cos(pose[5] - yaw0))
            self.event('look_end', goal_id=goal_id, took_s=round(t - t0, 2), turned_deg=round(math.degrees(turned), 1),
                       seen_m=round(free, 2), then=act[0])

    def tick(self, _event):
        try:
            self.step()
        except Exception as error:   # a timer thread that raises would end the paths silently
            rospy.logerr_throttle(5.0, 'art adapter: %s' % error)

    def step(self):
        now = rospy.Time.now()
        t = now.to_sec()
        with self.lock:
            pose, stamp = self.pose, self.pose_stamp
            fresh = pose is not None and now >= stamp and (now - stamp).to_sec() <= 1.0
            robot = (pose[0], pose[1]) if fresh else None
            grid = self.grid if self.grid_stamp is not None and t - self.grid_stamp <= 2.0 else None
            seen = self.seen
            nav = self.nav
            if nav.check_timeout(t):
                after = t - nav.inflight['t']
                self.event('plan_timeout', goal_id=nav.goal_id, after_s=round(after, 2))
                if 0.0 < self.restart_s <= after and not nav.inflight.get('restart'):
                    nav.inflight['restart'] = True
                    threading.Thread(target=self.restart_planner, args=(round(after, 1),), daemon=True).start()
            stale_event = None
            if self.map_watch is not None:
                stale_event = self.map_watch.update(t, self.map_signature, (pose[0], pose[1], pose[5]) if fresh else None)
                nav.map_stale = self.map_watch.stale
                unchanged_s = self.map_watch.unchanged_s(t)
            request = None
            if robot is not None and self.pending is None:
                if grid is None and nav.goal_fresh(t) and not nav.reached(robot) and nav.inflight is None \
                        and t >= nav.next_plan:
                    nav.next_plan = t + nav.cfg.plan_period_s
                    nav._failed(t, 'no_map')
                else:
                    request = nav.request(t, robot, grid, seen)
            if request is not None:
                request['pose'], request['grid'], request['stamp'] = pose, grid, now
                request['measured'] = self.measured
                self.pending = request
                self.wake.set()
            if nav.watch(t, (pose[0], pose[1], pose[5]) if fresh else None, self.walking(now)):
                self.event('stuck', goal_id=nav.goal_id, at=[round(pose[0], 2), round(pose[1], 2)],
                           closed=[round(v, 2) for v in nav.blocks[-1][:3]], stuck_events=nav.stuck_events)
            blocked = self.live_block(self.following['points'], pose) if fresh and self.following is not None else None
            if blocked is not None:
                self.live_stops += 1
                nav.close_live(t, blocked, self.live_close, self.live_block_s)
                if self.view is not None:     # it turns away now to look along another path: longer than an object is remembered
                    self.live.keep(blocked, 1.5, self.look_block_s)
                nav.drop_path(t, 'obstacle')
                self.event('live_stop', goal_id=nav.goal_id, at=[round(v, 2) for v in blocked],
                           robot_at=[round(pose[0], 2), round(pose[1], 2)], stops=self.live_stops)
            nav.update(t)
            valid = nav.may_follow(t, robot)
            act = None
            if self.view is not None and valid and self.following is not None and nav.stop < 1:
                here = (pose[0], pose[1], pose[5])
                act = self.view.decide(t, here)
                self.note_look(act, pose, t, self.view.seen(t, here)[0], nav.goal_id)
                if act[0] == 'blocked':
                    nav.close_live(t, act[1], self.live_close, self.look_block_s)
                    nav.not_seen(t, here)
                    self.event('look_blocked', goal_id=nav.goal_id, why=act[2], at=[round(v, 2) for v in act[1]],
                               robot_at=[round(pose[0], 2), round(pose[1], 2)])
                    valid = False
            elif self.view is not None:
                held = valid and self.following is not None
                if held:
                    act = ('wait', None)      # neither a step nor a turn
                self.view.pause()
                if self.looking is not None and pose is not None:
                    self.note_look(('held' if held else 'no_path', None), pose, t, 0.0, nav.goal_id)
            look = nav.look_bearing(t, (pose[0], pose[1], pose[5]) if fresh else None) if self.look_at_goal else None
            asked = None
            if self.room is not None and pose is not None:      # SKID_ART_TURN_ROOM
                if valid and act is not None:
                    turn = self.turn_asked(act, pose)
                    if turn is not None:
                        asked = self.with_room(turn, pose, 'look' if act[0] == 'turn' else 'follower')
                        if asked[0] == 'none':
                            nav.no_room(t, (pose[0], pose[1]))
                            self.view.pause()
                            valid = False
                        else:
                            act = asked
                elif not valid and look is not None:
                    asked = self.with_room(look, pose, 'goal')
                if asked is None:
                    self.room.end()
                    self.room_was = None
            status = nav.status(t, robot)
            status['look_first'] = act[0] if act is not None else None
            if valid and act is not None:
                self.follow_seen(act, pose, now)
        if not valid and asked is not None:
            if asked[0] == 'none':
                if self.following is not None or self.last_stop_path is None or (now - self.last_stop_path).to_sec() >= 1.0 \
                        or now < self.last_stop_path:
                    self.publish_stop(now)
            elif self.last_look is None or (now - self.last_look).to_sec() >= 0.5 or now < self.last_look:
                self.publish_path(core.look_path(asked[1], self.look_length) if asked[0] == 'side' else
                                  [(0.0, 0.0), (asked[1], 0.0)], now)
                self.last_look, self.last_stop_path, self.following, self.sent = now, None, None, (None, None, 0.0)
        elif not valid and look is not None:
            if self.last_look is None or (now - self.last_look).to_sec() >= 0.5 or now < self.last_look:
                self.publish_look(look, now)
        elif not valid and (self.following is not None or self.last_stop_path is None or
                            (now - self.last_stop_path).to_sec() >= 1.0 or now < self.last_stop_path):
            self.publish_stop(now)
        if stale_event is not None:
            sig = self.map_signature
            self.event('map_' + stale_event, unchanged_s=round(unchanged_s, 2), measured=sig[0] if sig else None,
                       goal_id=status['goal_id'], state=status['state'], reason=status['reason'])
            rospy.logwarn('art adapter: height map %s (unchanged for %.1f s, %s measured cells)',
                          'stale while the robot moves' if stale_event == 'stale' else 'changes again',
                          unchanged_s, sig[0] if sig else '?')
        if self.map_watch is not None:
            status['map_stale'] = bool(self.map_watch.stale)
        status['robot'], status['goal_frame'] = self.robot, self.map_frame
        status['planner_failures'] = self.planner_failures
        status['planner_restarts'] = self.planner_restarts
        changed = status['state'] != self.last_state
        if changed:
            self.event('state', state=status['state'], reason=status['reason'], previous=self.last_state,
                       goal_id=status['goal_id'], goal=status['goal'], goal_distance_m=status['goal_distance_m'],
                       no_path_s=status['no_path_s'], fails=status['fails'])
            self.last_state = status['state']
        if self.reset_pub is not None and self.reset_pacer.due(status['state'], t):
            self.reset_pub.publish(Empty())
            self.tare_resets += 1
            self.event('tare_reset', goal_id=status['goal_id'], goal=status['goal'], reason=status['reason'],
                       goal_distance_m=status['goal_distance_m'], resets=self.tare_resets)
        if self.block_pub is not None and self.block_pacer.due(status['state'], t) and \
                self.blocked_goals.add(status['goal'], robot):
            message = PolygonStamped()
            message.header.stamp, message.header.frame_id = now, 'map'   # TARE's own frame (the numbers of the goal)
            message.polygon.points = [Point32(x=x, y=y, z=z) for x, y, z in self.blocked_goals.polygon()]
            self.block_pub.publish(message)
            self.event('tare_block', goal_id=status['goal_id'], goal=status['goal'], reason=status['reason'],
                       goal_distance_m=status['goal_distance_m'], radius_m=self.blocked_goals.radius,
                       blocked=len(self.blocked_goals.centres))
        if changed or self.last_status is None or (now - self.last_status).to_sec() >= 0.5 or now < self.last_status:
            self.last_status = now
            self.status_pub.publish(String(data=json.dumps(status)))

    def restart_planner(self, after):
        pid = node_pid(self.planner_node, rospy.get_name())
        try:
            if pid is None:
                raise OSError('no process found')
            os.kill(pid, signal.SIGKILL)
            self.planner_restarts += 1
            rospy.logerr('art adapter: %s (pid %d) has not answered for %.1f s: process ended, roslaunch starts '
                         'it again', self.planner_node, pid, after)
        except OSError as exc:
            rospy.logerr('art adapter: %s has not answered for %.1f s and could not be ended: %s',
                         self.planner_node, after, exc)
        self.event('planner_restart', node=self.planner_node, pid=pid, after_s=after, restarts=self.planner_restarts)

    def hand_over(self, follow, following, stamp, t):
        """A path for the follower (follow: seen from the robot). With SKID_ART_LOOK_FIRST it waits for the next step, which
        publishes the part that was looked at."""
        with self.lock:
            if self.view is None:
                self.publish_path(follow, stamp)
            else:
                self.view.set_path(t, following['points'])
            self.following = following

    # --------------------------------------------------------------- planning
    def work(self):
        while not rospy.is_shutdown():
            self.wake.wait(0.2)
            self.wake.clear()
            with self.lock:
                request = self.pending
            if request is None:
                continue
            try:
                self.plan(request)
            except Exception as error:
                rospy.logerr_throttle(5.0, 'art adapter: planning: %s' % error)
                with self.lock:
                    self.nav.result(rospy.get_time(), request, False, reason='adapter_error')
            with self.lock:
                self.pending = None

    def judge_way(self, request, followed, pose, t):
        """SKID_ART_KEEP_WAY: ART has just answered with a way (nav.plan); the robot has been on another until now (followed, core.Plan).
        Says whether it stays there, and lets it go on if so: returns the fields of the log entry (core.KeepWay.choose), or None for a
        robot without a way, which starts as without the option. Called with the lock held."""
        had = self.following
        if followed is None or had is None or had.get('plan') is not followed:
            return None
        here = (pose[0], pose[1], pose[5])
        if self.keeps_look(had, request['goal_id'], t):
            choice = dict(decision='keep_look')     # it is looking along that way: a way to the other side now would turn it back
        else:
            passable, _ = core.slope_traversability(self.grid, self.max_slope, self.slope_span, blocks=self.closed_places(t))
            # the newest command may have come after t was taken: it says just as well how fast the robot walks
            speed = self.command[1] if self.command is not None and abs(t - self.command[0].to_sec()) < 1.0 else 0.0
            choice = self.keep_way.choose(t, here, speed, self.nav.goal, followed, self.nav.plan, self.live, self.measured, passable)
        if choice['decision'] != 'new':
            self.nav.keep(followed)
            had['goal_id'] = request['goal_id']
            old, _, _ = core.follower_path(had['points'], here, self.path_cut, self.path_step)
            if self.view is not None:               # step publishes what was looked at of it, with the new stamp
                had['stamp'] = request['stamp']
            elif len(old) >= 2:
                self.publish_path(old, request['stamp'])
        return choice

    def pose_msg(self, x, y, z, roll, pitch, yaw, stamp):
        out = PoseStamped()
        out.header.frame_id, out.header.stamp = self.map_frame, stamp
        out.pose.position.x, out.pose.position.y, out.pose.position.z = x, y, z
        q = quaternion(roll, pitch, yaw)
        out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = q
        return out

    def plan(self, request):
        pose, grid, target = request['pose'], request['grid'], request['target']
        x, y, yaw = pose[0], pose[1], pose[5]
        # ART's start is the pose of the feet centre: on the ground of its map, tilted as that ground is.
        ground, roll, pitch = grid.ground_pose(x, y, yaw, self.normal_radius)
        if not math.isfinite(ground):
            ground, roll, pitch = pose[2] - self.sensor_height, pose[3], pose[4]
        heading = math.atan2(target[1] - y, target[0] - x)
        start = self.pose_msg(x, y, ground, roll, pitch, yaw, rospy.Time(0))
        goal = self.pose_msg(target[0], target[1], ground, 0.0, 0.0, heading, rospy.Time(0))
        point = PointStamped()
        point.header.frame_id, point.header.stamp = self.map_frame, request['stamp']
        point.point.x, point.point.y, point.point.z = target[0], target[1], ground
        self.target_pub.publish(point)
        t0 = rospy.get_time()
        ok, reason, points, path = False, 'no_solution', None, None
        valid_check = None
        if self.goal_fix:
            answer, valid_check = self.ask_valid_goal(x, y, target, ground, heading)
            if valid_check == 'valid':
                moved = core.valid_goal_target(target, (x, y), answer)
                if moved is not None and math.hypot(moved[0] - target[0], moved[1] - target[1]) > 1e-3:
                    target = moved
                    heading = math.atan2(target[1] - y, target[0] - x)
                    goal = self.pose_msg(target[0], target[1], ground, 0.0, 0.0, heading, rospy.Time(0))
        try:
            if valid_check == 'none':
                raise _NoValidGoal()
            self.plan_srv.wait_for_service(timeout=1.0)
            answer = self.plan_srv(start, goal, 0.0)
            path = answer.plan
            if len(path.poses) >= 2:
                ok, reason = True, 'ok'
                points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            elif path.header.frame_id.startswith('status:'):
                reason = path.header.frame_id[7:].lower()
            else:
                reason = 'empty_path'
        except rospy.ServiceException:
            reason = 'service_failed'     # art_planner without ~plan_service_report_status, or the node is gone
            self.planner_failures += 1
            rospy.logerr_throttle(5.0, 'art adapter: the plan service failed (art_planner died?); %d such calls' %
                                  self.planner_failures)
        except _NoValidGoal:
            reason = core.NO_VALID_GOAL
        except rospy.ROSException:
            reason = 'no_service'
        now = rospy.Time.now()
        t1 = now.to_sec()
        with self.lock:
            blocked = self.live_block(points, self.pose) if ok else None
            if blocked is not None:      # as if ART had found no way: asked again at once, then for a nearer target
                ok, reason = False, 'no_solution'
                self.nav.close_live(t1, blocked, self.live_close, self.live_block_s)
            followed = self.nav.plan
            accepted = self.nav.result(t1, request, ok, points, reason, t1 - t0)
            answer = self.nav.plan if accepted else None
            pose_now = self.pose
            choice = self.judge_way(request, followed, pose_now, t1) if accepted and self.keep_way is not None else None
        row = dict(goal_id=request['goal_id'], target=[round(v, 3) for v in target],
                   short_of_goal_m=round(request['back'], 2), clipped=request['clipped'], ok=ok, reason=reason,
                   accepted=bool(accepted), call_s=round(t1 - t0, 3), start=[round(x, 3), round(y, 3), round(ground, 3)],
                   path_roll_deg=self.nav.path_roll_deg if ok else None,
                   path_climb_deg=self.nav.path_climb_deg if ok else None,
                   path_ground=dict(self.nav.path_ground) if ok else None,
                   refused=self.nav.reason if ok and not accepted else None,
                   start_tilt_deg=[round(math.degrees(roll), 1), round(math.degrees(pitch), 1)],
                   map=dict(self.map_counts))
        if blocked is not None:
            row['live_blocked'] = [round(v, 2) for v in blocked]
        if valid_check is not None:
            row['valid_goal'] = valid_check
            if valid_check == 'valid' and not ok and reason == 'invalid_goal':
                # ART's goal test passed and its plan then refused the same goal: the two parts of ART disagree
                self.event('adapter_valid_art_refused', goal_id=request['goal_id'], target=[round(v, 3) for v in target],
                           start=[round(x, 3), round(y, 3), round(ground, 3)], heading=round(heading, 3))
        if not ok and reason in core.REFUSED and self.refusal_dir and self.refusal_limit(t1):
            row['refusal_dump'] = self.dump_refusal(t1, request['goal_id'], target)
        if not ok and self.failure_dir and self.failure_limit(t1):
            row['failure_dump'] = self.dump_failure(t1, request, target, (x, y, ground, roll, pitch, yaw), reason)
        if accepted:
            follow, left, off = core.follower_path(points, (pose_now[0], pose_now[1], pose_now[5]),
                                                   self.path_cut, self.path_step)
            bearing = core.path_bearing(follow)
            row.update(poses=len(points), length_m=round(core.path_length(core.polyline(points)), 2),
                       left_m=round(left, 2), off_path_m=round(off, 2), follower_points=len(follow),
                       bearing_deg=round(math.degrees(bearing), 1) if bearing is not None else None)
            decision, had = 'new', self.following
            if self.keep_way is not None:
                row.update(dict(why='no_way') if choice is None else choice)
            if choice is not None:
                decision, had = choice['decision'], None      # decided, and done if the way is kept (judge_way)
            elif had is None and self.nav_fix and self.turned is not None:
                # F2 (SKID_ANYMAL_NAV_FIX): the first path of a new goal is checked against the turn the robot was
                # making for the previous one, as keep_turning does within a goal (9H8WLh 35-80 s: new goals behind
                # the robot on alternating sides turned it left, then right)
                had, self.turned = self.turned, None
            if had is not None and len(follow) >= 2:
                # The path the follower has, seen from here.
                old, _, _ = core.follower_path(had['points'], (pose_now[0], pose_now[1], pose_now[5]),
                                               self.path_cut, self.path_step)
                age = t1 - had['planned'].to_sec()
                if len(old) >= 2 and self.keeps_look(had, request['goal_id'], t1):
                    decision = 'keep_look'        # it is looking along that path: a path the other way now would turn it back
                    had['stamp'] = request['stamp']
                elif len(old) >= 2 and 0.0 <= age <= self.nav.cfg.path_keep_s and \
                        core.opposite_turn(core.path_bearing(old), bearing):
                    decision = 'keep_turning'     # the robot is turning round towards it: nothing is published
                    if self.following is None:    # (F2) after the stop of a goal change: the turn goes on
                        self.hand_over(old, had, request['stamp'], t1)
                elif len(old) >= 2 and self.keep_corridor > 0.0 and 0.0 <= age <= self.keep_max:
                    deviation = core.path_deviation(follow, old, self.keep_ahead)
                    row.update(deviation_m=round(deviation, 2), kept_age_s=round(age, 1))
                    if deviation <= self.keep_corridor:
                        decision = 'keep'         # the same route: the follower goes on along the path it has
                        if self.view is None:
                            self.publish_path(old, request['stamp'])
                        else:                     # step publishes it, with the new stamp
                            had['stamp'] = request['stamp']
                            if self.following is None:    # (F2) after the stop of a goal change
                                self.hand_over(old, had, request['stamp'], t1)
            row['decision'] = decision
            row['published'] = bool(len(follow) >= 2 and decision == 'new')
            if len(follow) >= 2 and decision == 'new':
                self.hand_over(follow, dict(points=points, planned=request['stamp'], goal_id=request['goal_id'], plan=answer),
                               request['stamp'], t1)
                self.last_look = None
                path.header.frame_id = self.map_frame
                self.map_path_pub.publish(path)
        self.event('plan', **row)


if __name__ == '__main__':
    rospy.init_node('art_nav_adapter')
    Adapter()
    rospy.spin()
