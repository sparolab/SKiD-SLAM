#!/usr/bin/env python3
"""Live Rerun visualizer of a Hexplore run (HEX_RERUN=true), the same script on ROS 1 and on ROS 2 (rospy shim).

Display only: it subscribes, it publishes nothing. Runs with the interpreter of the Rerun environment
(ros1/tools/setup/setup_rerun.sh). Timeline "sim" = simulated time. Layout (README.md):
  left, large   the server's map view: each robot's map in its own local frame until the merge server aligns it,
                then animated into the aligned pose; the maps of aligned robots in one group colour
  right column  one chase view per robot: Campus terrain, its traversability (or occupancy), planned path, trail,
                its URDF model posed from TF
  bottom        RSSI, events, speed, distance, real-time factor
The recording goes to ~recording (default <run folder>/hexplore.rrd) and, when ~connect is set, to a live viewer.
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
from hexplore_merge.msg import CommergeMapMergeState, CommergeMapUpdate, CommergeRegistrationResult
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

import rerun as rr
import rerun.blueprint as rrb

from hexplore_rerun import colors, frames, grids, models
from hexplore_rerun.tf_tree import TfTree

ROBOT_LABEL = {'scout': 'Scout', 'husky': 'Husky', 'go1': 'Go1', 'anymal_c': 'ANYmal C', 'drone': 'Drone'}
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


class Logger:
    def __init__(self):
        rospy.init_node('hexplore_rerun_logger')
        self.robots = rospy.get_param('~robots', ['robot1', 'robot2', 'robot3'])
        self.run_dir = rospy.get_param('~run_dir', os.environ.get('HEX_SCENE_RUN_ID', ''))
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
        self.cache_dir = rospy.get_param('~mesh_cache', os.path.expanduser('~/.cache/hexplore_rerun'))
        self.views = {}
        for robot in self.robots:
            platform = rospy.get_param('~platforms/' + robot, 'scout')
            self.views[robot] = RobotView(robot, platform, rospy.get_param('~traversability/' + robot, 'none'))
        self.animator = frames.MergeAnimator(self.robots, self.animation)
        self.lock = threading.Lock()
        self.events = []  # (sim s, kind, robot or '', text)
        self.rssi = []  # (sim s, robot, dbm)
        self.merge_state = None
        self._flags = {}
        self.inlet_offsets = {}
        self.last = {}
        self.wall_reference = None
        self.mesh_cache = models.MeshCache(self.cache_dir)
        self._start_recording()
        self._subscribe()

    # ------------------------------------------------------------------ recording
    def _start_recording(self):
        recording = rospy.get_param('~recording', os.path.join(self.run_dir, 'hexplore.rrd') if self.run_dir else '')
        connect = rospy.get_param('~connect', '')
        run_id = os.path.basename(self.run_dir.rstrip('/')) or 'hexplore'
        rr.init('hexplore', recording_id=run_id, spawn=False)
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
        for kind, marker in EVENT_MARKER.items():
            rr.log('/plots/events/' + kind, rr.SeriesPoints(markers=[marker], marker_sizes=[6.0],
                                                            names=['%d %s' % (EVENT_ROW[kind], kind)]),
                   static=True)

    def _blueprint(self):
        chase = []
        for robot in self.robots:
            view = self.views[robot]
            # the view looks through /world/<robot>/local/chase (a pinhole camera that follows the robot)
            controls = rrb.EyeControls3D(kind=rrb.Eye3DKind.FirstPerson,
                                         tracking_entity='/world/%s/local/chase' % robot)
            chase.append(rrb.Spatial3DView(
                origin='/world', name='%s (%s): chase view' % (robot, ROBOT_LABEL.get(view.platform, view.platform)),
                contents=['+ /world/terrain/**', '+ /world/%s/**' % robot],
                background=[22, 24, 28], line_grid=rrb.LineGrid3D(visible=False), eye_controls=controls))
        server = rrb.Spatial3DView(origin='/server', name='Server map (each robot in its own frame until merged)',
                                   background=[18, 19, 22], line_grid=rrb.LineGrid3D(visible=True, spacing=10.0,
                                                                                     color=[60, 60, 66, 255]),
                                   eye_controls=rrb.EyeControls3D(kind=rrb.Eye3DKind.Orbital,
                                                                  position=[-45.0, -55.0, 55.0],
                                                                  look_target=[0.0, 0.0, 0.0], eye_up=[0, 0, 1]))
        plots = rrb.Horizontal(
            rrb.TimeSeriesView(origin='/plots/rssi', name='RSSI (dBm)'),
            rrb.TimeSeriesView(origin='/plots/events', name='Events (lane per kind, colour per robot)',
                               axis_y=rrb.ScalarAxis(range=(-0.5, 5.5), zoom_lock=True)),
            rrb.TextLogView(origin='/events', name='Event log'),
            rrb.TimeSeriesView(origin='/plots/speed', name='Speed (m/s)'),
            rrb.TimeSeriesView(origin='/plots/distance', name='Distance (m)'),
            rrb.TimeSeriesView(origin='/plots/rtf', name='Real-time factor'))
        return rrb.Blueprint(
            rrb.Vertical(rrb.Horizontal(server, rrb.Vertical(*chase), column_shares=[2, 1]), plots,
                         row_shares=[3, 1]),
            rrb.TimePanel(timeline='sim', state='collapsed'),
            collapse_panels=True)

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
                # the drone's own map (hexplore_aerial_navigation): occupied voxels and observed ground. Its
                # free_cloud (about 1.7 M points at 7 Hz) is too large to take here.
                rospy.Subscriber('/%s/aerial/occupied_cloud' % robot, PointCloud2, keep('occupancy'),
                                 queue_size=1, buff_size=1 << 24)
                rospy.Subscriber('/%s/aerial/ground_cloud' % robot, PointCloud2, keep('ground'),
                                 queue_size=1, buff_size=1 << 22)
            if view.platform == 'drone':  # the drone's path: aerial navigation, not GBPlanner's topic
                rospy.Subscriber('/%s/aerial/planned_path' % robot, Path, keep('path'), queue_size=1)
        rospy.Subscriber('/tf', TFMessage, self._tf, False, queue_size=200)
        rospy.Subscriber('/tf_static', TFMessage, self._tf, True, queue_size=50)
        self._gt = rospy.Subscriber('/gazebo/model_states', ModelStates, self._ground_truth, queue_size=1)
        rospy.Subscriber('/fleet/commerge_official/map_updates', CommergeMapUpdate, self._map_update,
                         queue_size=30, buff_size=1 << 24)
        rospy.Subscriber('/fleet/map_merge/state', CommergeMapMergeState, self._merge_state, queue_size=5)
        rospy.Subscriber('/fleet/commerge_transport/server/registration_results', CommergeRegistrationResult,
                         self._registration, queue_size=20)
        rospy.Subscriber('/fleet/map_merge/registration_locked', Bool, self._flag,
                         ('', 'verified_joint_map', None), queue_size=2)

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

    def _registration(self, msg):
        kind = 'merge_accepted' if msg.accepted else 'merge_rejected'
        text = '%s <- %s %s%s' % (msg.target_robot_id, msg.source_robot_id, 'accepted' if msg.accepted else
                                  'rejected', '' if msg.accepted else ' (%s)' % msg.failure_reason)
        self._event(stamp(msg.header.stamp) or rospy.get_time(), kind, msg.source_robot_id, text)

    def _merge_state(self, msg):
        with self.lock:
            self.merge_state = msg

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

    def _map_update(self, msg):
        view = self.views.get(msg.robot_id)
        if view is None or msg.cloud.header.frame_id != msg.robot_id + '/map':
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
            base = '/world/%s/local/model' % robot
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
            # marker of the robot in the server view
            label = '%s %s' % (robot, ROBOT_LABEL.get(view.platform, view.platform))
            rr.log('/server/%s/body/marker' % robot,
                   rr.Boxes3D(sizes=[[1.0, 0.7, 0.5]], colors=[view.color], fill_mode='solid'), static=True)
            # the labels one above the other: at the start all robots stand at the view origin
            height = 2.0 + 3.0 * self.robots.index(robot)
            rr.log('/server/%s/body/label' % robot,
                   rr.Points3D([[0.0, 0.0, height]], radii=[-0.1], colors=[view.color], labels=[label],
                               show_labels=True), static=True)

    @staticmethod
    def _package_path(package):
        import rospkg
        return rospkg.RosPack().get_path(package)

    def _load_scene(self):
        if not self.scene_mesh:
            return
        cache = models.MeshCache(self.cache_dir, convert=lambda src, dst, scale: models.scene_mesh(
            src, dst, self.scene_cell, scale))
        try:  # the first run converts the scene once (Campus: minutes); later runs read the cache
            glb = cache.glb(self.scene_mesh, extra='scene%g' % self.scene_cell)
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

    def _log_merge(self, t):
        with self.lock:
            state, self.merge_state = self.merge_state, None
        if state is not None:
            aligned = {}
            for i, robot in enumerate(state.aligned_robots):
                if i < len(state.transforms_common_from_local):
                    aligned[robot] = transform_of(state.transforms_common_from_local[i])
            for robot in self.animator.update(t, state.anchor_robot, aligned):
                self._event(t, 'merge_animation', robot, '%s moves to its aligned pose' % robot)
        moving = any(self.animator.moving(r, t) for r in self.robots)
        if moving or self.due('server_pose', t, 1.0):
            for robot in self.robots:
                rr.log('/server/%s' % robot, rr_transform(self.animator.pose(robot, t)))
        map_colors = colors.map_colors(self.robots, lambda r: self.animator.aligned(r, t))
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
                view.map_chunks += 1
        # pose, trail, speed
        pose = self._local_from_root(view)
        if pose is not None and self.due(robot + '/pose', t, self.pose_period):
            stamp_s, local_from_root = pose
            rr.log('/server/%s/body' % robot, rr_transform(local_from_root))
            rr.log('/world/%s/local/model' % robot, rr_transform(local_from_root))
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
                rr.log('/server/%s/trail' % robot, rr.LineStrips3D([strip], radii=[0.06], colors=[view.color]))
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


if __name__ == '__main__':
    Logger().run()
