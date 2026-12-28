#!/usr/bin/env python3
"""Live Rerun visualizer of an exploration run (SKID_RERUN=true), the same script on ROS 1 and on ROS 2 (rospy shim).

Display only: it subscribes, it publishes nothing. Runs with the interpreter of the Rerun environment
(exploration/scripts/setup/setup_rerun.sh). Timeline "sim" = simulated time. The replay viewer's layout
(skid_rerun/layout.py; ~layout columns | tabs):
  Team map      each robot's map in its own local frame at the view origin until one robot's own merge
                (~team_estimate, default robot1: /<robot>/skid/map_merge/state) holds a frame for it, then
                animated into that estimate and re-placed whenever the robot re-optimises its frames; maps of
                placed robots in one group colour; trajectories and robot models
  robotN map    robotN's own map only, in its own frame, followed by a chase camera: trajectory, model, the
                planner's frontiers (no text), planned path and goal, GBPlanner's local and global graphs and
                paths (/<robot>/vis/...); analysis layers hidden at start
  chase column  one chase view per robot: the scene, its traversability (or occupancy), planned path, trail, its
                URDF model posed from TF
  plots row     RSSI, events, event log, speed, distance, real-time factor
No pose graph is drawn (no live source yet). The recording goes to ~recording (default <run folder>/skid.rrd)
and, when ~connect is set, to a live viewer.
"""
import json
import math
import os
import threading
import time

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from grid_map_msgs.msg import GridMap
from skid_msgs.msg import CommergeMapMergeState, CommergeMapUpdate
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

import rerun as rr

from skid_rerun import colors, frames, grids, layout, markers, models
from skid_rerun.layout import ROBOT_LABEL
from skid_rerun.team import MergeState, StateEvents, TeamPlacement
from skid_rerun.tf_tree import TfTree

# Events plot: one lane per kind of event (the legend gives the lane), the point in the colour of the robot
EVENT_ROW = {'guidance_on': 5.0, 'guidance_off': 5.0, 'hold_on': 4.0, 'hold_off': 4.0, 'joined_team': 3.0,
             'post_join_guidance_ended': 2.0, 'merge_accepted': 1.0, 'merge_rejected': 1.0,
             'verified_joint_map': 0.0}
EVENT_MARKER = {'guidance_on': 'Up', 'guidance_off': 'Down', 'hold_on': 'Up', 'hold_off': 'Down',
                'joined_team': 'Diamond', 'post_join_guidance_ended': 'Cross', 'merge_accepted': 'Circle',
                'merge_rejected': 'Cross', 'verified_joint_map': 'Asterisk'}
FLEET_EVENT_COLOR = (236, 236, 236)
# chase camera, (behind, above, looks ahead of) the robot in m (~chase/ground, ~chase/drone): close, the robot fills
# the view; the drone flies a few metres up, so further back and higher to keep the ground in the view
CHASE = {'ground': (5.0, 3.5, 2.0), 'drone': (7.0, 5.0, 2.0)}
MAP_CHASE = (16.0, 20.0, 4.0)  # robot maps: the same camera, further back and higher (behind, above, ahead m)
MAP_MODEL_SCALE = 3.0  # robot models in the Team and robot maps drawn 3x (true size in the chase views)
GOAL_COLOR = (255, 255, 255)


def pose_of(p):
    return (np.array([p.position.x, p.position.y, p.position.z]),
            frames.normalized([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))


def transform_of(t):
    return (np.array([t.translation.x, t.translation.y, t.translation.z]),
            frames.normalized([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]))


def rr_transform(pose):
    return rr.Transform3D(translation=pose[0], quaternion=rr.Quaternion(xyzw=pose[1]))


def stamp(msg_stamp):
    return msg_stamp.to_sec()


class RobotView:
    def __init__(self, robot, platform, traversability):
        self.id = robot
        self.platform = platform
        self.traversability = traversability
        self.color = colors.robot_color(robot)
        self.model = None
        self.tf = TfTree(blocked={robot + '/map'})
        self.local_from_sensor = None  # (stamp, pose) from <robot>/state_estimation
        self.sensor_frame = None
        self.world_samples = []
        self.world_from_local = None
        self.trail = []
        self.distance = 0.0
        self.last_speed_sample = None
        self.speed = 0.0
        self.map_voxels = None
        self.map_chunks = 0
        self.map_color = None
        self.latest = {}  # topic key -> message (processed by the logging thread)
        self.pending_map = []  # map points received since the last map log
        self.world_logged = False
        self.fixed_logged = False
        self.heading = None  # filtered yaw of the chase camera
        self.chase_up = None  # filtered height of the chase camera above the robot
        self.map_heading = None  # filtered yaw of the robot map's camera
        self.planner_logged = {}  # planner layer -> entity paths logged under /<robot>_map
        self.latest_planner = {}  # planner layer -> MarkerArray not logged yet


class Logger:
    def __init__(self):
        rospy.init_node('skid_rerun_logger')
        self.robots = rospy.get_param('~robots', ['robot1', 'robot2', 'robot3'])
        self.run_dir = rospy.get_param('~run_dir', os.environ.get('SKID_SCENE_RUN_ID', ''))
        self.map_voxel = float(rospy.get_param('~map_voxel_m', 0.4))
        self.map_period = float(rospy.get_param('~map_period_s', 2.0))
        self.grid_period = float(rospy.get_param('~traversability_period_s', 1.0))
        self.link_period = float(rospy.get_param('~link_period_s', 0.07))
        self.pose_period = float(rospy.get_param('~pose_period_s', 0.1))
        self.animation = float(rospy.get_param('~merge_animation_s', 1.5))
        self.scene_mesh = rospy.get_param('~scene_mesh', '')
        self.scene_pose = [float(v) for v in rospy.get_param('~scene_pose', [0.0, 0.0, 0.0])]
        self.heights = None  # grids.HeightMap of the scene, once loaded
        self.chase = {kind: [float(v) for v in rospy.get_param('~chase/' + kind, list(value))]
                      for kind, value in CHASE.items()}
        self.scene_cell = float(rospy.get_param('~scene_mesh_cell_m', 0.6))
        # underground scenes: walls up to this height above the floor and no ceiling (0 = the whole mesh)
        self.scene_cut = float(rospy.get_param('~scene_mesh_cut_m', 0.0))
        self.cache_dir = rospy.get_param('~mesh_cache', os.path.expanduser('~/.cache/skid_rerun'))
        # the Team map is placed by this robot's own merge state (its estimate of every robot frame)
        self.team_estimate = rospy.get_param('~team_estimate', 'robot1')
        self.layout = rospy.get_param('~layout', 'columns')
        # topics with %s = robot: the robot's own map stream (the keyframe adapter's local-frame map updates) and
        # its own merge state; GBPlanner's MarkerArrays are <planner_ns>vis/...
        self.map_update_topic = rospy.get_param('~map_update_topic', '/%s/skid/map_updates')
        self.merge_state_topic = rospy.get_param('~merge_state_topic', '/%s/skid/map_merge/state')
        self.planner_ns = rospy.get_param('~planner_ns', '/%s/')
        self.planner_period = float(rospy.get_param('~planner_period_s', 1.0))
        self.planner_segments = int(rospy.get_param('~planner_max_segments', 4000))
        self.map_chase = [float(v) for v in rospy.get_param('~map_chase', list(MAP_CHASE))]
        self.views = {}
        for robot in self.robots:
            platform = rospy.get_param('~platforms/' + robot, 'scout')
            self.views[robot] = RobotView(robot, platform, rospy.get_param('~traversability/' + robot, 'none'))
        if self.team_estimate not in self.robots:
            raise ValueError('~team_estimate %r is not one of ~robots %s' % (self.team_estimate, self.robots))
        self.team = TeamPlacement(self.robots, self.team_estimate, self.animation)
        self.state_events = StateEvents(self.team_estimate)
        self.lock = threading.Lock()
        self.events = []  # (sim s, kind, robot or '', text)
        self.rssi = []  # (sim s, robot, dbm)
        self.merge_states = []  # (robot, msg) not processed yet
        self._flags = {}
        self.inlet_offsets = {}
        self.scan_health = {}  # robot -> last scan-health text logged
        self.last = {}
        self.wall_reference = None
        self.mesh_cache = models.MeshCache(self.cache_dir)
        # the run's automatic stop (run_scene.sh STOP, simulated s after the start; 0 = none): the recording gets an end marker
        # there, and on shutdown otherwise, so a viewer that stops updating shows that the run ended
        self.stop_s = float(rospy.get_param('~stop_s', 0.0))
        self.ended = False
        self.run_start = None
        self.run_id = os.path.basename(self.run_dir.rstrip('/')) or 'skid'
        self._start_recording()
        self._subscribe()
        rospy.on_shutdown(lambda: self._mark_end('shutdown'))

    def start_s(self):
        """The run's start (all robots in, spawner), from which STOP counts; inf until then."""
        if self.run_start is None:
            try:
                self.run_start = rospy.get_param('/skid_exploration/start_s', None)
            except Exception:  # noqa: BLE001 - the master is gone at shutdown
                pass
        return float('inf') if self.run_start is None else float(self.run_start)

    # ------------------------------------------------------------------ recording
    def _start_recording(self):
        recording = rospy.get_param('~recording', os.path.join(self.run_dir, 'skid.rrd') if self.run_dir else '')
        connect = rospy.get_param('~connect', '')
        run_id = self.run_id
        rr.init('skid', recording_id=run_id, spawn=False)
        sinks = []
        if recording:
            sinks.append(rr.FileSink(recording))
        if connect:
            sinks.append(rr.GrpcSink(connect))
        if not sinks:
            raise RuntimeError('~recording and ~connect are both empty: nothing to log to')
        rr.set_sinks(*sinks, default_blueprint=self._blueprint())
        # also the active layout: a viewer keeps the layout it last showed for this application id, which
        # would otherwise win over the default one
        rr.send_blueprint(self._blueprint(), make_active=True, make_default=True)
        rospy.loginfo('Rerun recording: %s%s', recording or '-', ' + live viewer ' + connect if connect else '')
        rr.log('/server', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log('/world', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log('/plots/rssi/hold', rr.SeriesLines(colors=[(200, 200, 200)], widths=[1.0], names=['hold -40 dBm']),
               static=True)
        for robot, view in self.views.items():
            root = '/%s_map' % robot
            rr.log(root, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
            # the robot map's camera, following the robot (no frustum)
            rr.log(root + '/chase', rr.Pinhole(fov_y=0.9, aspect_ratio=1.6, image_plane_distance=0.2,
                                               color=[0, 0, 0, 0], line_width=0.0), static=True)
            rr.log(root + '/frame_axes', rr.Arrows3D(vectors=[[4, 0, 0], [0, 4, 0], [0, 0, 4]],
                                                     colors=[(230, 60, 60), (60, 230, 60), (60, 90, 240)],
                                                     radii=[0.12], labels=['%s/map' % robot, '', '']), static=True)
            # the camera of the chase view (wide: the views of the right column are wide)
            rr.log('/world/%s/local/chase' % robot, rr.Pinhole(fov_y=0.9, aspect_ratio=2.4, image_plane_distance=0.2,
                                                               color=[0, 0, 0, 0], line_width=0.0),  # no frustum
                   static=True)
            name = '%s (%s)' % (robot, ROBOT_LABEL.get(view.platform, view.platform))
            for plot in ('rssi', 'speed', 'distance'):
                rr.log('/plots/%s/%s' % (plot, robot), rr.SeriesLines(colors=[view.color], widths=[1.5],
                                                                      names=[name]), static=True)
        rr.log('/plots/rtf', rr.SeriesLines(colors=[(220, 220, 220)], widths=[1.5], names=['real-time factor']),
               static=True)
        rr.set_time('sim', duration=0.0)
        rr.log('/events', rr.TextLog('RUN STARTED %s' % self.run_id, level='INFO'))
        rr.log('/status', rr.TextDocument('# RUNNING\n\nrun %s%s' % (
            self.run_id, ', automatic stop at sim %g s' % self.stop_s if self.stop_s > 0 else ''),
            media_type=rr.MediaType.MARKDOWN))
        for kind, marker in EVENT_MARKER.items():
            rr.log('/plots/events/' + kind, rr.SeriesPoints(markers=[marker], marker_sizes=[6.0],
                                                            names=['%d %s' % (EVENT_ROW[kind], kind)]),
                   static=True)

    def _blueprint(self):
        platforms = {r: v.platform for r, v in self.views.items()}
        return layout.blueprint(self.robots, platforms, self.layout, self.team_estimate)

    # ------------------------------------------------------------------ subscriptions
    def _subscribe(self):
        for robot, view in self.views.items():
            def keep(key, view=view):
                def callback(msg):
                    with self.lock:
                        view.latest[key] = msg
                return callback
            rospy.Subscriber('/%s/state_estimation' % robot, Odometry, self._odometry, view, queue_size=20)
            rospy.Subscriber('/%s/gbplanner/planned_path' % robot, Path, keep('path'), queue_size=1)
            rospy.Subscriber('/%s/coop/joined' % robot, Bool, self._flag, (robot, 'joined_team', None),
                             queue_size=2)
            rospy.Subscriber('/%s/gradient_only_premerge_active' % robot, Bool, self._flag,
                             (robot, 'guidance_on', 'guidance_off'), queue_size=2)
            rospy.Subscriber('/%s/rf_arrival_hold' % robot, Bool, self._flag, (robot, 'hold_on', 'hold_off'),
                             queue_size=2)
            rospy.Subscriber('/%s/rf_arrival_sample' % robot, String, self._rssi, robot, queue_size=20)
            if view.traversability == 'cute':
                rospy.Subscriber('/%s/gbplanner/travel_map' % robot, GridMap, keep('grid'), queue_size=1,
                                 buff_size=1 << 24)
            elif view.traversability == 'art':
                rospy.Subscriber('/%s/art_planner/map' % robot, GridMap, keep('grid'), queue_size=1,
                                 buff_size=1 << 24)
            elif view.traversability == 'occupancy':
                # the drone's own map (skid_aerial_navigation): occupied voxels and observed ground. Its
                # free_cloud (about 1.7 M points at 7 Hz) is too large to take here.
                rospy.Subscriber('/%s/aerial/occupied_cloud' % robot, PointCloud2, keep('occupancy'),
                                 queue_size=1, buff_size=1 << 24)
                rospy.Subscriber('/%s/aerial/ground_cloud' % robot, PointCloud2, keep('ground'),
                                 queue_size=1, buff_size=1 << 22)
            if view.platform == 'drone':  # the drone's path: aerial navigation, not GBPlanner's topic
                rospy.Subscriber('/%s/aerial/planned_path' % robot, Path, keep('path'), queue_size=1)
            # the robot's own map (its local frame) and its own merge (anchor = this robot)
            rospy.Subscriber(self._topic(self.map_update_topic, robot), CommergeMapUpdate, self._map_update, robot,
                             queue_size=30, buff_size=1 << 24)
            rospy.Subscriber(self._topic(self.merge_state_topic, robot), CommergeMapMergeState, self._merge_state,
                             robot, queue_size=5)
            # GBPlanner's graphs, paths and analysis markers (in <robot>/map)
            for topic, layer in markers.PLANNER_TOPICS.items():
                rospy.Subscriber(self._topic(self.planner_ns, robot) + topic, MarkerArray, keep('planner:' + layer),
                                 queue_size=1, buff_size=1 << 24)
        rospy.Subscriber('/tf', TFMessage, self._tf, False, queue_size=200)
        rospy.Subscriber('/tf_static', TFMessage, self._tf, True, queue_size=50)
        self._gt = rospy.Subscriber('/gazebo/model_states', ModelStates, self._ground_truth, queue_size=1)

    @staticmethod
    def _topic(pattern, robot):
        return pattern % robot if '%s' in pattern else pattern

    def _event(self, t, kind, robot, text):
        with self.lock:
            self.events.append((t, kind, robot, text))

    def _flag(self, msg, spec):
        robot, on, off = spec
        key = (robot, on)
        previous = self._flags.get(key)
        self._flags[key] = msg.data
        if previous == msg.data:
            return
        kind = on if msg.data else off
        if kind is None or (previous is None and not msg.data):
            return
        self._event(rospy.get_time(), kind, robot, '%s %s' % (robot or 'fleet', kind))

    def _rssi(self, msg, robot):
        try:
            sample = json.loads(msg.data)
            dbm = float(sample['rssi_dbm'])
            t = float(sample.get('source_stamp_s', rospy.get_time()))
        except (ValueError, KeyError, TypeError):
            return
        if math.isfinite(dbm):
            with self.lock:
                self.rssi.append((t, robot, dbm))

    def _merge_state(self, msg, robot):
        if msg.anchor_robot and msg.anchor_robot != robot:
            rospy.logwarn_throttle(30.0, '%s: merge state with anchor %s ignored', robot, msg.anchor_robot)
            return
        with self.lock:
            self.merge_states.append((robot, msg))

    def _odometry(self, msg, view):
        with self.lock:
            view.sensor_frame = msg.child_frame_id
            view.local_from_sensor = (stamp(msg.header.stamp), pose_of(msg.pose.pose))

    def _tf(self, msg, static):
        for t in msg.transforms:
            parent, child = t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/')
            robot = parent.split('/', 1)[0]
            view = self.views.get(robot)
            if view is None or not child.startswith(robot + '/'):
                continue
            with self.lock:
                view.tf.set(parent, child, transform_of(t.transform))

    def _ground_truth(self, msg):
        now = rospy.get_time()
        done = True
        for robot, view in self.views.items():
            if view.world_from_local is not None:
                continue
            done = False
            if robot not in msg.name:
                continue
            local_from_root = self._local_from_root(view)
            if local_from_root is None or abs(local_from_root[0] - now) > 0.15:
                continue
            world_from_root = pose_of(msg.pose[msg.name.index(robot)])
            view.world_samples.append(frames.compose(world_from_root, frames.inverse(local_from_root[1])))
            if len(view.world_samples) >= 10:
                samples = view.world_samples
                translation = np.median([s[0] for s in samples], axis=0)
                view.world_from_local = (translation, samples[len(samples) // 2][1])
                rospy.loginfo('%s: local frame in the world at %s', robot, np.round(translation, 2).tolist())
        if done:
            self._gt.unregister()

    def _local_from_root(self, view):
        """(stamp, local_from_root) from the latest odometry and the robot's link tree, or None."""
        if view.local_from_sensor is None or view.model is None:
            return None
        sensor_from_root = view.tf.lookup(view.sensor_frame, view.id + '/' + view.model.root)
        if sensor_from_root is None:
            return None
        t, local_from_sensor = view.local_from_sensor
        return t, frames.compose(local_from_sensor, sensor_from_root)

    def _map_update(self, msg, robot):
        view = self.views[robot]
        if (msg.robot_id and msg.robot_id != robot) or msg.cloud.header.frame_id.lstrip('/') != robot + '/map':
            return
        points = grids.cloud_xyz([(f.name, f.offset, f.datatype) for f in msg.cloud.fields], msg.cloud.point_step,
                                 msg.cloud.data, msg.cloud.width * msg.cloud.height)
        with self.lock:
            view.latest.setdefault('map_points', []).append(points)

    # ------------------------------------------------------------------ models
    def _load_models(self):
        for robot, view in self.views.items():
            if view.model is not None:
                continue
            try:
                text = rospy.get_param('/%s/robot_description' % robot)
            except KeyError:
                continue
            view.model = models.Robot(text)
            for joint in view.model.joints:
                if joint.kind == 'fixed':
                    with self.lock:
                        view.tf.set(robot + '/' + joint.parent, robot + '/' + joint.child, joint.origin)
            self._log_model('/world/%s/local/model' % robot, view)
            # the Team and robot maps: the same model 3x, its joints at their URDF origins (legs move in the chase
            # view only)
            label = '%s %s' % (robot, ROBOT_LABEL.get(view.platform, view.platform))
            for base in ('/server/%s/body/model' % robot, '/%s_map/body/model' % robot):
                rr.log(base, rr.Transform3D(scale=MAP_MODEL_SCALE), static=True)
                self._log_model(base, view)
                for joint in view.model.joints:
                    rr.log(base + '/' + view.model.entity_path(joint.child), rr_transform(joint.origin), static=True)
            # the labels one above the other: at the start all robots stand at the Team map's origin
            height = 2.0 + 3.0 * self.robots.index(robot)
            rr.log('/server/%s/body/label' % robot,
                   rr.Points3D([[0.0, 0.0, height]], radii=[-0.1], colors=[view.color], labels=[label],
                               show_labels=True), static=True)
            rr.log('/%s_map/body/label' % robot,
                   rr.Points3D([[0.0, 0.0, 2.0]], radii=[-0.1], colors=[view.color], labels=[label],
                               show_labels=True), static=True)

    def _log_model(self, base, view):
        """The URDF visuals of a robot under `base` (one entity per link, along the kinematic chain)."""
        robot = view.id
        for k, visual in enumerate(view.model.visuals):
            path = base + '/' + view.model.entity_path(visual.link)
            entity = '%s/visual_%d' % (path.rstrip('/'), k)
            rr.log(entity, rr_transform(visual.origin), static=True)
            color = None
            if visual.color:
                color = [int(255 * c) for c in visual.color[:3]]
            if visual.kind == 'mesh':
                try:
                    source = models.resolve_uri(visual.mesh, self._package_path)
                    glb = self.mesh_cache.glb(source, visual.scale)
                    rr.log(entity, rr.Asset3D(path=glb), static=True)
                except Exception as error:  # a missing mesh leaves that part out, not the run
                    rospy.logwarn('%s: mesh %s not shown: %s', robot, visual.mesh, error)
            elif visual.kind == 'box':
                rr.log(entity, rr.Boxes3D(sizes=[visual.size], colors=[color or view.color],
                                          fill_mode='solid'), static=True)
            elif visual.kind == 'cylinder':
                rr.log(entity, rr.Cylinders3D(radii=[visual.size[0]], lengths=[visual.size[1]],
                                              colors=[color or view.color], fill_mode='solid'), static=True)
            elif visual.kind == 'sphere':
                rr.log(entity, rr.Ellipsoids3D(half_sizes=[[visual.size[0]] * 3], colors=[color or view.color],
                                               fill_mode='solid'), static=True)
        if view.platform == 'drone':
            # the URDF has a 0.5 m box and a rotor guard: a quadrotor drawn around it, visible from the chase view
            arms = [frames.quat_from_rpy(0.0, 0.0, math.pi / 4), frames.quat_from_rpy(0.0, 0.0, -math.pi / 4)]
            rr.log(base + '/quadrotor/arms', rr.Boxes3D(sizes=[[1.5, 0.1, 0.06]] * 2, quaternions=arms,
                                                        colors=[view.color], fill_mode='solid'), static=True)
            rotors = [[x, y, 0.08] for x in (-0.53, 0.53) for y in (-0.53, 0.53)]
            rr.log(base + '/quadrotor/rotors', rr.Cylinders3D(centers=rotors, radii=[0.3] * 4, lengths=[0.03] * 4,
                                                              colors=[(220, 230, 245)], fill_mode='solid'),
                   static=True)

    @staticmethod
    def _package_path(package):
        import rospkg
        return rospkg.RosPack().get_path(package)

    def _load_scene(self):
        if not self.scene_mesh:
            return
        cache = models.MeshCache(self.cache_dir, convert=lambda src, dst, scale: models.scene_mesh(
            src, dst, self.scene_cell, scale, self.scene_cut))
        try:  # the first run converts the scene once (Campus: minutes); later runs read the cache
            glb = cache.glb(self.scene_mesh, extra='scene%g' % self.scene_cell +
                            ('cut%g' % self.scene_cut if self.scene_cut > 0.0 else ''))
        except Exception as error:
            rospy.logwarn('Scene mesh %s not shown: %s', self.scene_mesh, error)
            return
        try:
            import trimesh
            mesh = trimesh.load(glb, force='mesh')
            self.heights = grids.HeightMap(np.asarray(mesh.vertices) + self.scene_pose, cell=1.0)
        except Exception as error:
            rospy.logwarn('No height map of the scene (chase cameras not clamped): %s', error)
        rr.log('/world/terrain', rr.Transform3D(translation=self.scene_pose), static=True)
        rr.log('/world/terrain/mesh', rr.Asset3D(path=glb, albedo_factor=[0.62, 0.62, 0.6, 1.0]), static=True)
        rospy.loginfo('Scene mesh: %s', glb)

    # ------------------------------------------------------------------ logging thread
    def due(self, key, t, period):
        last = self.last.get(key)
        if last is not None and last <= t < last + period:
            return False
        self.last[key] = t
        return True

    def run(self):
        # static data: the first run converts the scene (minutes) while the logging goes on
        threading.Thread(target=self._load_scene, daemon=True).start()
        rate_wall = None
        while not rospy.is_shutdown():
            time.sleep(0.05)
            t = rospy.get_time()
            if t <= 0:
                continue
            rr.set_time('sim', duration=t)
            self._load_models()
            wall = time.time()
            if rate_wall is None:
                rate_wall = (wall, t)
            elif wall - rate_wall[0] >= 5.0:
                rr.log('/plots/rtf', rr.Scalars((t - rate_wall[1]) / (wall - rate_wall[0])))
                rate_wall = (wall, t)
            self._log_merge(t)
            for view in self.views.values():
                self._log_robot(view, t)
            self._log_events_and_rssi()
            self._tail_inlet_logs()
            self._poll_scan_health()
            if self.stop_s > 0 and t >= self.stop_s + self.start_s():
                self._mark_end('STOP=%g s reached' % self.stop_s)

    def _mark_end(self, why):
        # once: a TextLog line and the status panel, at the last simulated time, then flushed to the sinks
        with self.lock:
            if self.ended:
                return
            self.ended = True
        t = rospy.get_time()
        if why == 'shutdown':
            stopped = self.stop_s > 0 and t >= self.stop_s + self.start_s()
            why = 'STOP=%g s reached' % self.stop_s if stopped else 'shut down before any STOP'
        text = 'RUN ENDED at sim %.1f s (%s)' % (t, why)
        try:
            rr.set_time('sim', duration=t)
            rr.log('/events', rr.TextLog(text, level='WARN'))
            rr.log('/status', rr.TextDocument('# ENDED\n\nrun %s\n\n%s' % (self.run_id, text),
                                              media_type=rr.MediaType.MARKDOWN))
            rr.flush()
        except Exception as e:  # noqa: BLE001 - the end marker must not hide the shutdown
            rospy.logwarn('Rerun end marker not logged: %s', e)
        rospy.loginfo('Rerun: %s', text)

    def _log_merge(self, t):
        with self.lock:
            states, self.merge_states = self.merge_states, []
        for robot, msg in states:
            poses = [transform_of(x) for x in msg.transforms_common_from_local]
            state = MergeState.from_lists(robot, msg.aligned_robots[:len(poses)], poses,
                                          msg.rejected_alignment_count, msg.all_configured_robots_aligned)
            for kind, who, text in self.state_events.update(state):
                self._event(t, kind, who, text)
            for moved in self.team.update(t, state):
                self._event(t, 'team_placement', moved, '%s placed by %s' % (moved, self.team_estimate))
        moving = self.team.moving(t)
        if moving or self.due('server_pose', t, 1.0):
            for robot in self.robots:
                rr.log('/server/%s' % robot, rr_transform(self.team.pose(robot, t)))
        map_colors = colors.map_colors(self.robots, lambda r: self.team.placed(r, t))
        for robot, view in self.views.items():
            if map_colors[robot] != view.map_color:
                view.map_color = map_colors[robot]
                for k in range(view.map_chunks):
                    rr.log('/server/%s/map/%d' % (robot, k), rr.Points3D.from_fields(colors=[view.map_color]))

    def _log_robot(self, view, t):
        robot = view.id
        with self.lock:
            latest, view.latest = view.latest, {}
        # maps of the server: new voxels only, one entity per batch
        points = latest.pop('map_points', [])
        view.pending_map.extend(points)
        if view.pending_map and self.due(robot + '/map', t, self.map_period):
            if view.map_voxels is None:
                view.map_voxels = grids.VoxelSet(self.map_voxel)
            fresh = view.map_voxels.new(np.concatenate(view.pending_map))
            view.pending_map = []
            if len(fresh):
                rr.log('/server/%s/map/%d' % (robot, view.map_chunks),
                       rr.Points3D(fresh, radii=[-0.9], colors=[view.map_color or view.color]))  # 0.9 ui points
                rr.log('/%s_map/map/%d' % (robot, view.map_chunks),
                       rr.Points3D(fresh, radii=[-0.9], colors=[view.color]))
                view.map_chunks += 1
        # pose, trail, speed
        pose = self._local_from_root(view)
        if pose is not None and self.due(robot + '/pose', t, self.pose_period):
            stamp_s, local_from_root = pose
            rr.log('/server/%s/body' % robot, rr_transform(local_from_root))
            rr.log('/%s_map/body' % robot, rr_transform(local_from_root))
            rr.log('/world/%s/local/model' % robot, rr_transform(local_from_root))
            # the robot map's camera follows the robot as the chase view does, from further back and higher
            view.map_heading = frames.follow_angle(view.map_heading, frames.yaw_of(local_from_root[1]), 0.08)
            eye, look = frames.chase_camera(local_from_root[0], view.map_heading, *self.map_chase)
            rr.log('/%s_map/chase' % robot, rr.Transform3D(translation=eye, quaternion=look))
            # the chase view's camera: behind and above the robot, turning slowly with it
            view.heading = frames.follow_angle(view.heading, frames.yaw_of(local_from_root[1]), 0.08)
            back, up, ahead = self.chase['drone' if view.platform == 'drone' else 'ground']
            if self.heights is not None and view.world_from_local is not None:
                # above the highest part of the scene near the camera (a roof, a tree), at most 30 m
                eye, _ = frames.chase_camera(local_from_root[0], view.heading, back, up)
                eye_world = frames.apply(view.world_from_local, eye[None])[0]
                clear = self.heights.highest_near(eye_world[0], eye_world[1], 1.0) + 1.5
                up = min(30.0, up + max(0.0, clear - eye_world[2]))
            view.chase_up = up if view.chase_up is None else view.chase_up + 0.3 * (up - view.chase_up)
            eye, look = frames.chase_camera(local_from_root[0], view.heading, back, view.chase_up, ahead)
            rr.log('/world/%s/local/chase' % robot, rr.Transform3D(translation=eye, quaternion=look))
            if view.world_from_local is not None and not view.world_logged:
                rr.log('/world/%s/local' % robot, rr_transform(view.world_from_local), static=True)
                view.world_logged = True
            position = local_from_root[0]
            if not view.trail or np.linalg.norm(position - view.trail[-1]) >= 0.3:
                if view.trail:
                    view.distance += float(np.linalg.norm(position - view.trail[-1]))
                view.trail.append(position.copy())
                strip = np.array(view.trail)
                rr.log('/server/%s/trail' % robot, rr.LineStrips3D([strip], radii=[0.15], colors=[view.color]))
                rr.log('/%s_map/trajectory' % robot, rr.LineStrips3D([strip], radii=[0.15], colors=[view.color]))
                rr.log('/world/%s/local/trail' % robot, rr.LineStrips3D([strip], radii=[0.08],
                                                                        colors=[colors.TRAIL]))
            if self.due(robot + '/speed', t, 0.5):
                if view.last_speed_sample is not None and stamp_s > view.last_speed_sample[0]:
                    dt = stamp_s - view.last_speed_sample[0]
                    view.speed = float(np.linalg.norm(position - view.last_speed_sample[1])) / dt
                    rr.log('/plots/speed/%s' % robot, rr.Scalars(view.speed))
                    rr.log('/plots/distance/%s' % robot, rr.Scalars(view.distance))
                view.last_speed_sample = (stamp_s, position.copy())
        # link poses of the model
        if view.model is not None and self.due(robot + '/links', t, self.link_period):
            with self.lock:
                edges = [(j, view.tf.edges.get((robot + '/' + j.parent, robot + '/' + j.child)))
                         for j in view.model.joints if j.kind != 'fixed']
            base = '/world/%s/local/model' % robot
            for joint, pose in edges:
                origin = pose if pose is not None else joint.origin
                rr.log(base + '/' + view.model.entity_path(joint.child), rr_transform(origin))
            if not view.fixed_logged:
                for joint in view.model.joints:
                    if joint.kind == 'fixed':
                        rr.log(base + '/' + view.model.entity_path(joint.child), rr_transform(joint.origin),
                               static=True)
                view.fixed_logged = True
        # planned path
        if 'path' in latest:
            msg = latest['path']
            if msg.header.frame_id.lstrip('/') == robot + '/map' and msg.poses:
                strip = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
                rr.log('/world/%s/local/planned_path' % robot,
                       rr.LineStrips3D([strip], radii=[0.1], colors=[colors.PLANNED_PATH]))
                rr.log('/%s_map/planner/planned_path' % robot,
                       rr.LineStrips3D([strip], radii=[0.25], colors=[colors.PLANNED_PATH]))
                rr.log('/%s_map/planner/goal' % robot, rr.Points3D(strip[-1:], radii=[0.7], colors=[GOAL_COLOR]))
        # GBPlanner's markers
        planner = {k.split(':', 1)[1]: m for k, m in latest.items() if k.startswith('planner:')}
        for layer, msg in planner.items():
            view.latest_planner[layer] = msg
        if view.latest_planner and self.due(robot + '/planner', t, self.planner_period):
            pending, view.latest_planner = view.latest_planner, {}
            for layer, msg in pending.items():
                self._log_planner(view, layer, msg)
        # traversability
        if 'grid' in latest and self.due(robot + '/grid', t, self.grid_period):
            self._log_grid(view, latest['grid'])
        for key, color in (('occupancy', colors.BLOCKED), ('ground', colors.TRAVERSABLE)):
            if key in latest and self.due(robot + '/' + key, t, 2.0 * self.grid_period):
                msg = latest[key]
                if msg.header.frame_id.lstrip('/') == robot + '/map':
                    pts = grids.cloud_xyz([(f.name, f.offset, f.datatype) for f in msg.fields], msg.point_step,
                                          msg.data, msg.width * msg.height)
                    pts = grids.voxel_downsample(pts, 0.3)
                    rr.log('/world/%s/local/%s' % (robot, key), rr.Points3D(pts, radii=[0.15], colors=[color]))

    def _log_planner(self, view, layer, msg):
        """One GBPlanner MarkerArray in the robot map; what the previous array of the layer drew and this one does
        not is cleared."""
        root = '/%s_map/' % view.id
        own = [m for m in msg.markers if m.action == markers.DELETEALL or
               m.header.frame_id.lstrip('/') in ('', view.id + '/map')]
        routed = markers.route(layer, markers.convert(own, self.planner_segments))
        now = {}
        if routed is not markers.CLEARED:
            for path, g in routed.items():
                if g.strips:
                    now[root + path + '/edges'] = rr.LineStrips3D(g.strips, colors=np.array(g.strip_colors),
                                                                  radii=g.strip_radii)
                if g.points:
                    frontier = path.startswith(markers.FRONTIER_LAYER + '/')
                    now[root + path + '/vertices'] = rr.Points3D(np.array(g.points), colors=np.array(g.point_colors),
                                                                 radii=[0.45] if frontier else g.point_radii)
        for entity in sorted(view.planner_logged.get(layer, set()) - set(now)):
            rr.log(entity, rr.Clear(recursive=False))
        for entity, archetype in now.items():
            rr.log(entity, archetype)
        view.planner_logged[layer] = set(now)

    def _log_grid(self, view, msg):
        info = msg.info
        if info.header.frame_id.lstrip('/') != view.id + '/map' or 'traversability' not in msg.layers or \
                'elevation' not in msg.layers:
            return

        def layer(name):
            d = msg.data[msg.layers.index(name)]
            return grids.layer_matrix(d.data, [dim.size for dim in d.layout.dim])

        start = (msg.outer_start_index, msg.inner_start_index)
        position = (info.pose.position.x, info.pose.position.y)
        xy, values = grids.grid_cells(info.resolution, info.length_x, info.length_y, position, start,
                                      layer('traversability'))
        _, z = grids.grid_cells(info.resolution, info.length_x, info.length_y, position, start, layer('elevation'))
        classes = grids.classify(values, view.traversability)
        keep = (classes >= 0) & np.isfinite(z)
        if view.traversability == 'art' and 'observed' in msg.layers:
            _, observed = grids.grid_cells(info.resolution, info.length_x, info.length_y, position, start,
                                           layer('observed'))
            keep &= observed > 0.5
        points = np.column_stack([xy[keep], z[keep] + 0.04])
        rr.log('/world/%s/local/traversability' % view.id,
               rr.Points3D(points, radii=[info.resolution * 0.55], colors=grids.CLASS_COLORS[classes[keep]]))

    def _log_events_and_rssi(self):
        with self.lock:
            events, self.events = self.events, []
            rssi, self.rssi = self.rssi, []
        for t, robot, dbm in rssi:
            if not self.due(robot + '/rssi', t, 0.5):
                continue
            rr.set_time('sim', duration=t)
            rr.log('/plots/rssi/%s' % robot, rr.Scalars(dbm))
            rr.log('/plots/rssi/hold', rr.Scalars(-40.0))
        for t, kind, robot, text in events:
            rr.set_time('sim', duration=t)
            if kind in EVENT_ROW:
                color = self.views[robot].color if robot in self.views else FLEET_EVENT_COLOR
                rr.log('/plots/events/' + kind, rr.Scalars(EVENT_ROW[kind]), rr.SeriesPoints.from_fields(colors=[color]))
            rr.log('/events', rr.TextLog('[%.1f s] %s' % (t, text), level='INFO'))
        rr.set_time('sim', duration=rospy.get_time())

    def _tail_inlet_logs(self):
        """joined_team and post_join_guidance_ended are written by the RSSI planner inlet to its log only."""
        if not self.run_dir or not self.due('inlet_logs', rospy.get_time(), 1.0):
            return
        for robot in self.robots:
            path = os.path.join(self.run_dir, '%s_rssi_inlet.jsonl' % robot)
            if not os.path.exists(path):
                continue
            with open(path) as stream:
                stream.seek(self.inlet_offsets.get(robot, 0))
                while True:
                    line = stream.readline()
                    if not line.endswith('\n'):
                        break
                    self.inlet_offsets[robot] = stream.tell()
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue
                    if event.get('event') == 'post_join_guidance_ended':
                        self._event(float(event.get('sim_s', rospy.get_time())), 'post_join_guidance_ended',
                                    robot, '%s post-join guidance ended' % robot)


    def _poll_scan_health(self):
        """The merge node's scan health (<run_dir>/skid_merge/scan_health_<robot>.json): a line on each change,
        WARN and a status line when every scan the guided checks asked for came back without points."""
        if not self.run_dir or not self.due('scan_health', rospy.get_time(), 5.0):
            return
        for robot in self.robots:
            path = os.path.join(self.run_dir, 'skid_merge', 'scan_health_%s.json' % robot)
            try:
                with open(path) as stream:
                    health = json.load(stream)
            except (OSError, ValueError):
                continue
            text = scan_health_text(health)
            if self.scan_health.get(robot) == text:
                continue
            self.scan_health[robot] = text
            t = rospy.get_time()
            rr.set_time('sim', duration=t)
            alarm = bool(health.get('alarm'))
            rr.log('/events', rr.TextLog('[%.1f s] %s%s' % (t, 'SCAN HEALTH ALARM ' if alarm else '', text),
                                         level='WARN' if alarm else 'INFO'))
            if alarm:
                rr.log('/status', rr.TextDocument('# SCAN HEALTH ALARM\n\n%s: no scan came with points\n\n%s'
                                                  % (robot, text), media_type=rr.MediaType.MARKDOWN))


def scan_health_text(health):
    """One line: per owner asked / with points / unavailable / timed out / points, per pair guided checks."""
    parts = []
    for owner, o in sorted(health.get('owners', {}).items()):
        parts.append('%s scans %d asked %d with points %d unavailable %d timeout %d pts' % (
            owner, o.get('asked', 0), o.get('with_points', 0), o.get('unavailable', 0), o.get('timeouts', 0),
            o.get('points', 0)))
    for pair, g in sorted(health.get('guided', {}).items()):
        parts.append('guided %s %d/%d with points' % (pair, g.get('with_points', 0), g.get('checks', 0)))
    return '%s scan health: %s' % (health.get('robot', '?'), '; '.join(parts) or 'nothing asked')


if __name__ == '__main__':
    Logger().run()
