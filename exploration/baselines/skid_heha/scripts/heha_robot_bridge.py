#!/usr/bin/env python3
"""Connect one robot of the ROS 1 stack to HEHA.

The robot runs in its own frame <robot>/map (origin where its odometry settled). The team HEHA
(/heha) plans every robot in one frame, so this node needs the transform from <robot>/map to it:
  frame_source=gt: the team frame is the world. The transform comes from Gazebo ground truth, estimated once
      while the robot stands still after its origin is set (knowledge of the start; the robot's odometry
      drifts away from it afterwards and nothing corrects that).
  frame_source=merge (relative poses unknown): the team frame is the map of the server robot (the robot the
      team HEHA runs on, ~server_robot). The transform comes from this robot's own merging node
      (/<robot>/skid/map_merge/state, team_frames.py). Until that state has the server, the robot explores with its
      own HEHA (/heha_solo/<robot>) in <robot>/map. When aligned, the bridge replays the robot's keyframes
      (downsampled scans with their poses) into the team HEHA, so the team map contains what the
      robot saw before, and then drives the robot with the team HEHA. HEHA plans only once every
      robot of its list has a pose, so until then the bridge gives the team HEHA a parking pose for
      this robot in the margin of the team map, outside the environment box (unreachable, no frontier).
      (heha_team_link.py gives the server the same pose while no message of this robot has reached it.)
      premerge=rssi (not connected, run_scene.sh refuses it): before
      the merge the robot has no HEHA of its own, a rendezvous planner drives it and the bridge passes that
      waypoint on. The robot joins the team HEHA as above, with the keyframes of its rendezvous; the
      server robot joins together with the first other HEHA robot that is aligned. From then on
      the bridge sends HEHA's waypoints instead.
The link (heha_link.py): the team HEHA runs on the server robot. A bridge on another robot sends its team-frame
odometry and scans to the link's outbox and reads HEHA's waypoint from the link's delivered topic; the server's own
bridge uses HEHA's topics directly. A waypoint stamped earlier than one already used is dropped (heha_link.Newest):
after an interruption the link delivers what it held, and an older goal must not replace a newer one. Nothing else
is added for an interrupted link: the robot keeps its last waypoint, as with HEHA's own topics when no new one comes.
Start: the robot's LiDAR does not see the ground within ~1.5 m (OS1 +-22.5 deg at 0.74 m), while
HEHA grows its reachable area from the cells the robot stands on; with that gap HEHA finds no frontier
and the robot never moves. For the first scans the bridge adds flat ground points inside seed_radius,
at the robot's floor (sensor z - sensor_height from HEHA's config). After that HEHA runs unchanged.
Start signal (~start_topic, std_msgs/Bool; '' = none, HEHA plans from its first scan): a robot that turns once in place
before the planners start (SKID_ANYMAL_START_LOOK_AROUND) stands for more than 20 s, and HEHA gives a goal up after 15 s
without progress (kNoProgress). So with a topic the planner of the robot's own HEHA gets its odometry
(/heha_solo/<robot>/<robot>/state_estimation_planner) from the first true on, and plans nothing before; the mapping
node gets odometry and scans from the first one on, so the scans of the turn are in the map. The team HEHA is not
held: it plans for the other robots meanwhile (merge: this robot joins it later; the server robot and
frame_source=gt: as without the signal, said in the log).
Teammates (mask_teammates, SKID_HEHA_MASK_TEAMMATES; default on): HEHA's map only
accumulates, so a teammate in a scan stays an obstacle column where it stood, and a robot that later stands there
has no free cell to start from. The bridge drops the points inside a box around every teammate whose pose is known
in the team frame at the scan's time (teammate_mask.py). Where the poses come from (mate_poses):
  link (SKID_HEHA_LINK=relay): the teammates' team-frame odometry delivered by the link (heha_odom_to_<robot>). Every
      bridge sends it to the HEHA robots. A robot HEHA does not plan (the drone) runs this node with role=beacon:
      it only finds its frame and sends its pose, no scans, no waypoints.
  direct (SKID_HEHA_LINK=ideal, HEHA's assumption): frame_source=gt from Gazebo's model states, merge from the
      teammate's odometry topic and its transform in this robot's merge state. No link is involved and no bytes are
      logged for it.
This covers live scans to the team HEHA and the keyframes replayed at the merge (masked with the teammates' poses at
the keyframe's time). Scans to the robot's own HEHA before the merge are not masked: no teammate pose is known in
its frame.
Guidance after the join (premerge=rssi, guide_until_team_joined): unused here.
Out:  team HEHA: <instance>/<robot>/state_estimation, <instance>/<robot>/registered_scan (frame "map") on the server
      robot, the link's outbox on the others; own HEHA before the merge: /heha_solo/<robot>/<robot>/...
In:   HEHA's way_point (the server: <instance>/<robot>/way_point; others: the link) -> /<robot>/way_point_raw_frame_raw
Log:  <log_dir>/<robot>_heha_bridge.jsonl (when ~log_dir is given): planner_started (with ~start_topic); frame (the robot's transform into the
      team frame, when it appears or changes by 5 cm or 0.5 deg); joined; waypoint (wp and the robot's pose, both in the
      robot's own map as in <robot>_gbplanner_waypoints.jsonl, and which HEHA gave it: once a second, or when the
      waypoint moved by 0.2 m)
      (<robot>/map numbers, labelled "map" like the other planners' output, which the frame relay relabels)
"""
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import heha_link  # noqa: E402
import team_frames  # noqa: E402
import teammate_mask  # noqa: E402
import waypoint_owner  # noqa: E402

_TYPES = {PointField.FLOAT32: np.float32, PointField.FLOAT64: np.float64}
TEAM = '/heha'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rotation_of(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def xyz_of(cloud):
    fields = {f.name: f for f in cloud.fields}
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [_TYPES[fields[n].datatype] for n in 'xyz'],
                      'offsets': [fields[n].offset for n in 'xyz'],
                      'itemsize': cloud.point_step})
    raw = np.frombuffer(cloud.data, dtype=dtype, count=cloud.width * cloud.height)
    points = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(np.float32)
    return points[np.isfinite(points).all(axis=1)]


def cloud_of(points, stamp):
    msg = PointCloud2()
    msg.header.stamp, msg.header.frame_id = stamp, 'map'
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate('xyz')]
    msg.is_bigendian, msg.point_step, msg.is_dense = False, 12, True
    msg.row_step = 12 * len(points)
    msg.data = np.ascontiguousarray(points, dtype=np.float32).tobytes()
    return msg


def odometry_of(position, yaw, stamp, child):
    out = Odometry()
    out.header.stamp, out.header.frame_id = stamp, 'map'
    out.child_frame_id = child
    out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = position
    out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return out


def downsample(points, cell):
    keys = np.floor(points / cell).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[first]


class Instance:
    """Topics of one HEHA instance for this robot."""

    def __init__(self, prefix, robot, on_waypoint, odom=None, scan=None, waypoint=None):
        """odom, scan, waypoint: the link's topics for a robot the instance does not run on (heha_link.py)."""
        base = prefix + '/' + robot
        self.odom = rospy.Publisher(odom or base + '/state_estimation', Odometry, queue_size=50)
        self.scan = rospy.Publisher(scan or base + '/registered_scan', PointCloud2, queue_size=10)
        self.planner_odom = None      # the solo instance's planner reads this one (heha.launch, planner_odometry)
        rospy.Subscriber(waypoint or base + '/way_point', PointStamped, on_waypoint, queue_size=5)

    def odometry(self, msg, started):
        """To the mapping node always; to a planner node with an odometry topic of its own once the robot has started."""
        self.odom.publish(msg)
        if self.planner_odom is not None and started:
            self.planner_odom.publish(msg)


class Bridge:
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        self.source = rospy.get_param('~frame_source', 'gt')
        if self.source not in ('gt', 'merge'):
            raise ValueError('frame_source must be gt or merge')
        # member: a robot HEHA plans. beacon: a robot HEHA does not plan (the drone); it only sends its team-frame
        # pose to the HEHA robots, for their teammate mask.
        self.role = rospy.get_param('~role', 'member')
        if self.role not in ('member', 'beacon'):
            raise ValueError('role must be member or beacon')
        self.mate_poses = rospy.get_param('~mate_poses', 'direct')
        if self.mate_poses not in ('link', 'direct'):
            raise ValueError('mate_poses must be link or direct')
        # Sensor origin in the Gazebo model frame (the launch's sensor_offset_x and model_sensor_z).
        self.offset = np.array([rospy.get_param('~sensor_offset_x', 0.0), 0.0,
                                rospy.get_param('~sensor_offset_z', 0.0)])
        self.samples_needed = rospy.get_param('~samples', 20)
        self.seed_radius = rospy.get_param('~seed_radius', 1.6)
        self.seed_scans = rospy.get_param('~seed_scans', 10)
        self.keyframe_step = rospy.get_param('~keyframe_step_m', 1.0)
        self.keyframe_cell = rospy.get_param('~keyframe_cell_m', 0.3)
        self.replay_rate = rospy.get_param('~replay_rate_hz', 20.0)
        self.join_hold = rospy.get_param('~join_hold_s', 3.0)
        # Before the robot is aligned with the server: its own HEHA (heha) or a rendezvous planner (rssi).
        self.premerge = rospy.get_param('~premerge', 'heha') if self.source == 'merge' else 'heha'
        if self.premerge not in ('heha', 'rssi'):
            raise ValueError('premerge must be heha or rssi')
        self.team_robots = heha_link.names(rospy.get_param('~team_robots', ''))
        self.beacons = heha_link.names(rospy.get_param('~beacons', ''))
        self.server = rospy.get_param('~server_robot', self.team_robots[0] if self.team_robots else self.robot)
        heha_link.check(self.team_robots, self.server, self.beacons)
        if self.robot not in (self.team_robots if self.role == 'member' else self.beacons):
            raise ValueError('%s is not in the list of its role (%s)' % (self.robot, self.role))
        self.start_topic = str(rospy.get_param('~start_topic', ''))
        self.started = not self.start_topic
        self.newest_waypoint = heha_link.Newest()
        self.log, self.logged_frame, self.logged_waypoint = None, None, None
        log_dir = rospy.get_param('~log_dir', '')
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self.log = open(os.path.join(log_dir, '%s_heha_bridge.jsonl' % self.robot), 'a', buffering=1)
        # ~sensor_height: the value the launch gives HEHA's nodes for this robot (an ANYmal C under tbai), else the
        # config file's.
        self.ground_below = float(rospy.get_param('~sensor_height', self.sensor_height())) \
            if self.role == 'member' else 0.0
        self.lock = threading.Lock()
        self.position = None  # local sensor position (<robot>/map)
        self.model = None
        self.samples = []
        self.R = None  # <robot>/map -> team frame
        self.t = None
        self.mode = 'wait'  # wait (no frame yet) | solo (before the team) | joining | team
        self.anchor = False
        self.team_from = 0.0
        self.keyframes = []
        self.guide_until_team_joined = bool(rospy.get_param('~guide_until_team_joined', True))
        self.post_join_guidance = None  # the RSSI inlet's /<robot>/rssi_post_join_guidance, None until it says
        self.driver = None  # rendezvous | heha, for the log
        self.mask_teammates = bool(rospy.get_param('~mask_teammates', True)) and self.role == 'member'
        self.mate_bodies = self.teammate_bodies() if self.mask_teammates else {}
        if self.mate_poses == 'link':  # only the robots that send their pose over the link
            senders = heha_link.mate_odometry_inboxes(self.robot, self.team_robots, self.server, self.beacons)
            self.mate_bodies = {r: b for r, b in self.mate_bodies.items() if r in senders}
        self.mate_newest = {r: heha_link.Newest() for r in self.mate_bodies}
        self.mate_history = {r: teammate_mask.PoseHistory(rospy.get_param('~teammate_sample_s', 0.1))
                             for r in self.mate_bodies}
        self.mate_frames = {}  # merge, mate_poses=direct: teammate -> (R, t), team frame <- its <robot>/map
        self.mate_max_dt = rospy.get_param('~teammate_max_dt_s', 0.5)
        self.mask_args = dict(margin=rospy.get_param('~teammate_margin_m', 0.3),
                              top_above_base=rospy.get_param('~teammate_top_above_base_m', 1.0),
                              clearance=rospy.get_param('~teammate_floor_clearance_m', 0.1),
                              below_base_unknown_floor=rospy.get_param('~teammate_below_base_m', 0.5))
        self.masked = [0, 0]  # points masked, points seen (live scans), for the periodic log
        if self.mask_teammates:
            rospy.loginfo('%s: masking teammates %s', self.robot, ', '.join(
                '%s (%.2f x %.2f m, floor %s)' % (r, b.length, b.width, 'unknown' if b.floor_below is None
                                                   else '%.2f m below the sensor' % b.floor_below)
                for r, b in sorted(self.mate_bodies.items())))
            if self.mate_poses == 'link':
                for r, topic in heha_link.mate_odometry_inboxes(self.robot, self.team_robots, self.server,
                                                                self.beacons).items():
                    if r in self.mate_bodies:
                        rospy.Subscriber(topic, Odometry, self.on_mate_team_odom, callback_args=r, queue_size=50)
            elif self.source == 'merge':
                for r in self.mate_bodies:
                    rospy.Subscriber('/' + r + '/state_estimation', Odometry, self.on_mate_odom,
                                     callback_args=r, queue_size=20)
            rospy.Timer(rospy.Duration(60.0), self.log_masked)
        # This robot's team-frame odometry for the others' masks (mate_poses=link): the link's outbox per receiver.
        # A member's odometry to the server is the team instance's own input and is not repeated here.
        send_mask = self.mate_poses == 'link' and bool(rospy.get_param('~mask_teammates', True))
        mates = heha_link.odometry_outboxes(self.robot, self.team_robots, self.server, self.beacons, mask=send_mask)
        self.is_server = self.robot == self.server
        self.anchor = self.is_server
        self.pose_pubs = [rospy.Publisher(topic, Odometry, queue_size=50) for mate, topic in sorted(mates.items())
                          if send_mask and not (self.role == 'member' and mate == self.server)]
        self.team = self.solo = None
        if self.role == 'member':
            link = heha_link.member_topics(self.robot, self.team_robots, self.server)
            self.team = Instance(TEAM, self.robot, self.on_team_waypoint,
                                 odom=None if self.is_server else mates[self.server], scan=link['scan'],
                                 waypoint=link['waypoint'])
            if self.premerge == 'rssi':
                self.waypoint_pub = rospy.Publisher(
                    '/' + self.robot + '/heha_nominal_waypoint', PointStamped, queue_size=5)
                rospy.Subscriber('/' + self.robot + '/gradient_nominal_waypoint', PointStamped,
                                 self.on_rendezvous_waypoint, queue_size=10)
                if self.guide_until_team_joined:
                    rospy.Subscriber('/' + self.robot + '/rssi_post_join_guidance', Bool, self.on_post_join_guidance,
                                     queue_size=1)
            else:
                self.waypoint_pub = rospy.Publisher(
                    '/' + self.robot + '/way_point_raw_frame_raw', PointStamped, queue_size=5)
        if self.source == 'gt':
            rospy.Subscriber('/gazebo/model_states', ModelStates, self.on_models, queue_size=1)
        else:
            if self.role == 'member' and self.premerge == 'heha':
                self.solo = Instance('/heha_solo/' + self.robot, self.robot, self.on_solo_waypoint)
                self.solo.planner_odom = rospy.Publisher(
                    '/heha_solo/%s/%s/state_estimation_planner' % (self.robot, self.robot), Odometry, queue_size=50)
            if self.anchor and self.premerge == 'heha':  # the team frame is the server's map
                self.set_frame(np.eye(3), np.zeros(3))
            elif self.anchor:  # stays with the rendezvous until another HEHA robot is aligned
                self.R, self.t = np.eye(3), np.zeros(3)
                self.mode = 'solo'
            elif self.role == 'beacon':
                self.mode = 'solo'  # no frame yet; sends nothing until it is aligned with the server
            else:
                self.mode = 'solo'
                low = None
                while low is None and not rospy.is_shutdown():  # set when the team mapping_node starts
                    try:
                        low = rospy.get_param(TEAM + '/mapping_node/bounds/min')
                    except KeyError:
                        time.sleep(0.5)
                self.parking = np.array(heha_link.parking(low, self.ground_below), dtype=float)
                rospy.Timer(rospy.Duration(1.0), self.park)
            from skid_msgs.msg import CommergeMapMergeState
            rospy.Subscriber(rospy.get_param('~merge_state_topic', '/%s/skid/map_merge/state' % self.robot),
                             CommergeMapMergeState, self.on_merge_state, queue_size=2)
        if self.role == 'member' and self.start_topic:
            if self.solo is None or self.is_server:
                rospy.logwarn('%s: the team HEHA plans for this robot from the start; the start signal %s does not hold '
                              'it', self.robot, self.start_topic)
            rospy.Subscriber(self.start_topic, Bool, self.on_start, queue_size=1)
        rospy.Subscriber('/' + self.robot + '/state_estimation', Odometry, self.on_odom, queue_size=20)
        if self.role == 'member':
            rospy.Subscriber('/' + self.robot + '/registered_scan', PointCloud2, self.on_scan, queue_size=4,
                             buff_size=2 ** 24)

    def sensor_height(self):
        """sensor_height of this robot in HEHA's config (the file the team mapping_node reads)."""
        path = rospy.get_param(TEAM + '/mapping_node/params_file')
        with open(path) as f:
            config = yaml.safe_load(f)
        return float(config['/**']['ros__parameters'][self.robot]['sensor_height'])

    def teammate_bodies(self):
        """Every other robot of the run (those with navigation parameters /<robot>/localPlanner) and its body."""
        names = sorted({n.split('/')[1] for n in rospy.get_param_names()
                        if n.endswith('/localPlanner/vehicleLength') and n.count('/') == 3})
        path = rospy.get_param(TEAM + '/mapping_node/params_file')
        with open(path) as f:
            heha = yaml.safe_load(f)['/**']['ros__parameters']
        bodies = {}
        for r in names:
            if r == self.robot:
                continue
            # The floor HEHA uses for a robot it plans: the launch's override (tbai) or the config's sensor_height.
            floor = rospy.get_param(TEAM + '/planner_node/' + r + '/sensor_height',
                                    (heha.get(r) or {}).get('sensor_height'))
            bodies[r] = teammate_mask.Body(
                rospy.get_param('/' + r + '/localPlanner/vehicleLength'),
                rospy.get_param('/' + r + '/localPlanner/vehicleWidth'),
                rospy.get_param('/' + r + '/localPlanner/sensorOffsetX', 0.0),
                rospy.get_param('/' + r + '/sensor_above_base', 0.0), floor)
        return bodies

    def on_mate_odom(self, msg, robot):
        p = msg.pose.pose.position
        self.mate_history[robot].add(msg.header.stamp.to_sec(), (p.x, p.y, p.z), yaw_of(msg.pose.pose.orientation))

    def on_mate_team_odom(self, msg, robot):
        """mate_poses=link: a teammate's sensor pose, already in the team frame. One stamped earlier than the newest
        taken is left out (replayed keyframes, a held message after a newer one): the history only grows forward."""
        stamp = msg.header.stamp.to_sec()
        if not self.mate_newest[robot].take(stamp):
            return
        p = msg.pose.pose.position
        self.mate_history[robot].add(stamp, (p.x, p.y, p.z), yaw_of(msg.pose.pose.orientation))

    def teammate_boxes(self, stamp):
        """Boxes of the teammates known in the team frame at time stamp (s)."""
        boxes = []
        for r, body in self.mate_bodies.items():
            pose = self.mate_history[r].nearest(stamp, self.mate_max_dt)
            if pose is None:
                continue
            if self.source == 'merge' and self.mate_poses == 'direct':
                frame = self.mate_frames.get(r)
                if frame is None:
                    continue
                pose = teammate_mask.in_frame(pose, *frame)
            boxes.append(teammate_mask.box_of(pose[0], pose[1], body, **self.mask_args))
        return boxes

    def masked_team(self, points, stamp):
        """Team-frame points without those on teammates; also the number dropped."""
        if not self.mask_teammates:
            return points, 0
        keep = teammate_mask.keep_outside(points, self.teammate_boxes(stamp.to_sec()))
        return points[keep], int(len(points) - keep.sum())

    def log_masked(self, _):
        if self.masked[1]:
            rospy.loginfo('%s: %d of %d scan points to the team HEHA were on teammates and dropped',
                          self.robot, self.masked[0], self.masked[1])

    def set_frame(self, R, t):
        self.R, self.t = R, t
        self.log_frame(R, t)
        if self.mode in ('wait',):
            self.mode = 'team'
            self.team_from = 0.0

    # Frame from ground truth (HEHA-Oracle).
    def on_models(self, msg):
        if self.R is None and self.robot in msg.name:
            self.model = msg.pose[msg.name.index(self.robot)]
        if self.mate_bodies and self.mate_poses == 'direct':
            now = rospy.get_time()
            for r, body in self.mate_bodies.items():
                if r not in msg.name:
                    continue
                m = msg.pose[msg.name.index(r)]
                yaw = yaw_of(m.orientation)
                sensor = (m.position.x + math.cos(yaw) * body.sensor_offset_x,
                          m.position.y + math.sin(yaw) * body.sensor_offset_x,
                          m.position.z + body.sensor_above_base)
                self.mate_history[r].add(now, sensor, yaw)

    def estimate(self, odom):
        if self.model is None:
            return
        m, p = self.model, odom.pose.pose
        model_yaw = yaw_of(m.orientation)
        c, s = math.cos(model_yaw), math.sin(model_yaw)
        sensor = np.array([m.position.x, m.position.y, m.position.z]) + np.array(
            [c * self.offset[0], s * self.offset[0], self.offset[2]])
        yaw = model_yaw - yaw_of(p.orientation)
        self.samples.append((yaw, sensor, np.array([p.position.x, p.position.y, p.position.z])))
        if len(self.samples) < self.samples_needed:
            return
        yaw = math.atan2(sum(math.sin(a) for a, _, _ in self.samples),
                         sum(math.cos(a) for a, _, _ in self.samples))
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        t = np.mean([w - R @ q for _, w, q in self.samples], axis=0)
        spread = max(np.linalg.norm(w - R @ q - t) for _, w, q in self.samples)
        if spread > 0.05:  # still moving or settling: start again
            self.samples = []
            return
        self.set_frame(R, t)
        rospy.loginfo('%s: <robot>/map -> map from ground truth: t=(%.2f, %.2f, %.2f) yaw=%.3f',
                      self.robot, t[0], t[1], t[2], yaw)

    # Frame from the robot's own merging node.
    def on_merge_state(self, msg):
        rows = {r: (rotation_of(T.rotation), np.array([T.translation.x, T.translation.y, T.translation.z]))
                for r, T in zip(msg.aligned_robots, msg.transforms_common_from_local)}
        team = team_frames.in_team_frame(self.robot, self.server, rows)
        with self.lock:
            self.mate_frames = {r: T for r, T in team.items() if r in self.mate_bodies}
        if self.anchor:
            # The server's map is the team frame. With premerge=rssi it joins the team HEHA when
            # the first other HEHA robot is aligned; otherwise it is in the team from the start.
            if self.mode != 'solo' or not any(r != self.robot and r in rows for r in self.team_robots):
                return
            R, t = np.eye(3), np.zeros(3)
        elif not team:
            return
        else:
            R, t = team[self.robot]
        self.log_frame(R, t)
        if self.role == 'beacon':
            with self.lock:
                first = self.R is None
                self.R, self.t, self.mode = R, t, 'team'
            if first:
                rospy.loginfo('%s: aligned with %s (t=(%.2f, %.2f, %.2f)); sending its pose to the HEHA robots',
                              self.robot, self.server, t[0], t[1], t[2])
            return
        with self.lock:
            self.R, self.t = R, t
            if self.mode != 'solo':
                return
            self.mode = 'joining'
            keyframes, self.keyframes = self.keyframes, []
        rospy.loginfo('%s: aligned with the server (t=(%.2f, %.2f, %.2f)); replaying %d keyframes into the '
                      'team HEHA', self.robot, t[0], t[1], t[2], len(keyframes))
        threading.Thread(target=self.join, args=(keyframes,), daemon=True).start()

    def write(self, event, **fields):
        if self.log:
            fields.update(event=event, robot=self.robot, sim_s=round(rospy.get_time(), 3))
            self.log.write(json.dumps(fields) + '\n')

    def log_frame(self, R, t):
        """the robot's transform into the team frame, when it appears or has changed by 5 cm or 0.5 deg"""
        last = self.logged_frame
        if last is None or np.linalg.norm(last[1] - t) > 0.05 or \
                math.acos(max(-1.0, min(1.0, (np.trace(last[0].T @ R) - 1) / 2))) > math.radians(0.5):
            self.logged_frame = (np.array(R), np.array(t))
            self.write('frame', t=[round(float(v), 4) for v in t], R=[[round(float(v), 6) for v in row] for row in R])

    def join(self, keyframes):
        rate = rospy.Rate(self.replay_rate)
        masked = total = 0
        for stamp, position, yaw, points in keyframes:
            if rospy.is_shutdown():
                return
            with self.lock:
                R, t = self.R, self.t
            self.team.odom.publish(odometry_of(R @ position + t, yaw + math.atan2(R[1, 0], R[0, 0]),
                                               stamp, self.robot + '/heha_sensor'))
            team, dropped = self.masked_team(points @ R.T.astype(np.float32) + t.astype(np.float32), stamp)
            masked, total = masked + dropped, total + len(points)
            self.team.scan.publish(cloud_of(team, stamp))
            rate.sleep()
        if self.mask_teammates:
            rospy.loginfo('%s: %d of %d keyframe points were on teammates and dropped', self.robot, masked, total)
        with self.lock:
            self.mode = 'team'
            self.team_from = rospy.get_time() + self.join_hold
        rospy.loginfo('%s: joined the team HEHA', self.robot)
        self.write('joined', replayed_keyframes=len(keyframes))

    def park(self, _):
        if self.mode == 'solo':
            self.team.odom.publish(odometry_of(self.parking, 0.0, rospy.Time.now(),
                                               self.robot + '/heha_sensor'))

    def on_start(self, msg):
        if msg.data and not self.started:
            self.started = True
            self.write('planner_started')

    # Live data.
    def on_odom(self, msg):
        if self.R is None and self.source == 'gt':
            self.estimate(msg)
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        local = np.array([p.x, p.y, p.z])
        yaw = yaw_of(q)
        with self.lock:
            self.position, self.yaw = local, yaw
            mode, R, t = self.mode, self.R, self.t
        if mode == 'team':
            out = odometry_of(R @ local + t, yaw + math.atan2(R[1, 0], R[0, 0]), msg.header.stamp,
                              self.robot + '/heha_sensor')
            if self.team:
                self.team.odom.publish(out)
            for pub in self.pose_pubs:
                pub.publish(out)
        elif mode == 'solo' and self.solo:
            self.solo.odometry(odometry_of(local, yaw, msg.header.stamp, self.robot + '/heha_sensor'), self.started)

    def seed(self, position):
        """Flat ground disc (0.1 m grid) under the robot, in <robot>/map."""
        g = np.arange(-self.seed_radius, self.seed_radius + 1e-6, 0.1, dtype=np.float32)
        x, y = np.meshgrid(g, g)
        keep = x * x + y * y <= self.seed_radius ** 2
        floor = position[2] - self.ground_below
        return np.stack([x[keep] + position[0], y[keep] + position[1],
                         np.full(keep.sum(), floor, np.float32)], axis=1).astype(np.float32)

    def on_scan(self, msg):
        with self.lock:
            mode, R, t, position = self.mode, self.R, self.t, self.position
            yaw = getattr(self, 'yaw', 0.0)
        if mode in ('wait', 'joining') or position is None:
            return
        points = xyz_of(msg)
        seed = None
        if self.seed_scans > 0:
            seed = self.seed(position)
            self.seed_scans -= 1
        if mode == 'team':
            team, dropped = self.masked_team(points @ R.T.astype(np.float32) + t.astype(np.float32),
                                             msg.header.stamp)
            self.masked[0] += dropped
            self.masked[1] += len(points)
            if seed is not None:  # the robot's own floor, not on a teammate
                team = np.concatenate([team, seed @ R.T.astype(np.float32) + t.astype(np.float32)])
            self.team.scan.publish(cloud_of(team, msg.header.stamp))
            return
        if seed is not None:
            points = np.concatenate([points, seed])
        if self.solo:
            self.solo.scan.publish(cloud_of(points, msg.header.stamp))
        with self.lock:
            last = self.keyframes[-1][1] if self.keyframes else None
            if last is None or np.linalg.norm(position - last) >= self.keyframe_step:
                near = points[np.linalg.norm(points - position, axis=1) < 15.0]
                self.keyframes.append((msg.header.stamp, position.copy(), yaw,
                                       downsample(near, self.keyframe_cell)))

    def team_drives(self):
        return self.mode == 'team' and rospy.get_time() >= self.team_from

    def rendezvous_drives(self):
        """premerge=rssi; call with the lock held."""
        rendezvous = waypoint_owner.rendezvous_drives(self.team_drives(), self.guide_until_team_joined,
                                                      self.post_join_guidance)
        driver = 'rendezvous' if rendezvous else 'heha'
        if driver != self.driver:
            if self.driver is not None:
                rospy.loginfo('%s: waypoints from the %s (in the team HEHA: %s, post-join guidance: %s)', self.robot,
                              'rendezvous' if rendezvous else 'team HEHA', self.team_drives(),
                              self.post_join_guidance)
            self.driver = driver
        return rendezvous

    def on_post_join_guidance(self, msg):
        with self.lock:
            self.post_join_guidance = msg.data
            self.rendezvous_drives()
        rospy.loginfo('%s: RSSI inlet: guidance after the join %s', self.robot, 'goes on' if msg.data else 'ended')

    def on_team_waypoint(self, msg):
        with self.lock:
            ok, R, t = self.team_drives(), self.R, self.t
            ok = ok and self.newest_waypoint.take(msg.header.stamp.to_sec())
            if ok and self.premerge == 'rssi':
                ok = not self.rendezvous_drives()
        if ok:
            self.forward(R.T @ (np.array([msg.point.x, msg.point.y, msg.point.z]) - t), 'team')

    def on_solo_waypoint(self, msg):
        if self.mode == 'solo':
            self.forward(np.array([msg.point.x, msg.point.y, msg.point.z]), 'solo')

    def on_rendezvous_waypoint(self, msg):
        """premerge=rssi: the rendezvous drives the robot until the team HEHA does (waypoint_owner.py)."""
        with self.lock:
            ok = self.rendezvous_drives()
        if ok:
            self.waypoint_pub.publish(msg)

    def forward(self, local, source):
        now, last = rospy.get_time(), self.logged_waypoint
        if self.log and (last is None or now - last[0] >= 1.0 or last[2] != source or np.linalg.norm(last[1] - local) > 0.2):
            self.logged_waypoint = (now, np.array(local), source)
            with self.lock:
                position, yaw = self.position, getattr(self, 'yaw', 0.0)
            self.write('waypoint', wp=[round(float(v), 3) for v in local], source=source,
                       pose=None if position is None else [round(float(v), 3) for v in position] + [round(float(yaw), 3)])
        out = PointStamped()
        out.header.stamp = rospy.Time.now()
        # way_point_raw_frame_raw is relabelled by the frame relay; the mux input needs the frame.
        out.header.frame_id = self.robot + '/map' if self.premerge == 'rssi' else 'map'
        out.point.x, out.point.y, out.point.z = local
        self.waypoint_pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('heha_robot_bridge')
    Bridge()
    rospy.spin()
