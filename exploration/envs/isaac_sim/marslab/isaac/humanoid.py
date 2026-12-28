"""Unitree H1 walking on /<namespace>/cmd_vel in a MarsLab world, with a rover's topics.

Walking: NVIDIA's Isaac Lab policy Isaac-Velocity-Rough-H1-v0 (rsl_rl), 50 Hz on 200 Hz physics.
  observation (256) = base velocity (3), base angular velocity (3), projected gravity (3), command vx vy wz (3),
                      joint position - default (19), joint velocity (19), last action (19), height scan (187)
  height scan       = torso z - ground z - 0.5 on a 1.6 x 1.0 m grid under the torso (terrain and rocks only)
  action            = (joint position target - default) / 0.5
The base velocity and the height scan come from the simulator, not from the sensors below.
The policy alone walks at about half the commanded speed in Mars gravity and drifts in yaw, so cmd_vel goes through a
slow speed integrator and a heading reference (class Command).

Topics (sensors are rigid on `body_link`, the torso_link, which turns against the pelvis at the waist):
  /<ns>/imu            Isaac IMU sensor at every physics step (200 Hz), with gravity, noise free like the rovers';
                       imu_noisy adds the configured noise
  /<ns>/lidar/points   RTX lidar: x y z time (float32; time = seconds after the header stamp, the scan's start). A
                       walking robot moves during a scan, so the points carry their firing time and FAST-LIO deskews
  /<ns>/GT_Trajectory  ground truth of the IMU frame (the robot's body frame: FAST-LIO estimates this pose)
  /<ns>/joint_states
"""
from __future__ import annotations

import json
import logging
import math
import os
import re
import sys
import time
from collections import deque

import numpy as np
from raw_lidar import RawLidar, Thin

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../../../sharp/humanoid/stand_mode'))

LOG = logging.getLogger('marslab.humanoid')
TERRAIN = '/World/Terrain'
PHYSICS_HZ, DECIMATION = 200, 4      # as trained: 5 ms steps, one policy step per 4
ACTION_SCALE = 0.5
FALL_HEIGHT, FALL_TILT = 0.5, 45.0   # m of the pelvis above the ground, deg
# Isaac Lab H1_MINIMAL_CFG: joint, default position, kp, kd, effort limit
JOINTS = (
    (r'.*_hip_yaw', 0.0, 150, 5, 300), (r'.*_hip_roll', 0.0, 150, 5, 300), (r'.*_hip_pitch', -0.28, 200, 5, 300),
    (r'.*_knee', 0.79, 200, 5, 300), (r'torso', 0.0, 200, 5, 300), (r'.*_ankle', -0.52, 20, 4, 100),
    (r'.*_shoulder_pitch', 0.28, 40, 10, 300), (r'.*_shoulder_(roll|yaw)', 0.0, 40, 10, 300),
    (r'.*_elbow', 0.52, 40, 10, 300))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def flat(a):
    return np.asarray(a, float).reshape(-1)


def rotation(q_wxyz):
    w, x, y, z = q_wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def scan_grid():
    """Isaac Lab GridPattern, ordering xy: x (forward) runs fastest."""
    X, Y = np.meshgrid(np.linspace(-0.8, 0.8, 17), np.linspace(-0.5, 0.5, 11), indexing='xy')
    return np.stack([X.ravel(), Y.ravel()], 1)


def load_policy(path):
    import torch
    torch.set_num_threads(1)
    state = torch.load(path, map_location='cpu', weights_only=True)['model_state_dict']
    layers = []
    for i, (a, b) in enumerate(((256, 512), (512, 256), (256, 128), (128, 19))):
        layers += ([torch.nn.ELU()] if i else []) + [torch.nn.Linear(a, b)]
    net = torch.nn.Sequential(*layers)
    net.load_state_dict({k[len('actor.'):]: v for k, v in state.items() if k.startswith('actor.')})
    net.eval()

    def act(obs):
        with torch.no_grad():
            return net(torch.from_numpy(obs.astype(np.float32))[None]).numpy()[0].astype(np.float64)
    return act


class Command:
    """cmd_vel -> policy command. The speed error is integrated (in Mars gravity the policy undershoots, and after a walk
    it steps backwards at 0.15 m/s on a zero command) and the yaw follows a heading reference that turns at the
    commanded rate."""

    def __init__(self, v_max=0.5, w_max=0.5, v_gain=0.4, v_trim_max=0.5, yaw_gain=1.0, timeout=0.5):
        self.v_max, self.w_max, self.v_gain, self.v_trim_max = v_max, w_max, v_gain, v_trim_max
        self.yaw_gain, self.timeout = yaw_gain, timeout
        self.trim, self.speed, self.heading = 0.0, 0.0, None

    def step(self, v, w, speed, yaw, dt):
        """Commanded v, w (already zero after a timeout), measured forward speed and yaw -> policy (vx, wz)."""
        v, w = min(max(v, 0.0), self.v_max), min(max(w, -self.w_max), self.w_max)   # never trained to walk backwards
        self.speed += (speed - self.speed) * min(1.0, dt / 1.0)                     # over about two steps
        self.trim = min(max(self.trim + self.v_gain * (v - self.speed) * dt, 0.0), self.v_trim_max)
        if self.heading is None:
            self.heading = yaw
        self.heading = wrap(self.heading + w * dt)
        err = wrap(self.heading - yaw)
        if abs(err) > 0.4:                    # do not wind up when the robot cannot follow
            err = math.copysign(0.4, err)
            self.heading = wrap(yaw + err)
        if v <= 0.02 and abs(w) < 0.02 and abs(err) < 0.1 and self.trim < 0.05:
            return 0.0, 0.0                   # stand
        return v + self.trim, min(max(w + self.yaw_gain * err, -1.0), 1.0)


class Humanoid:
    """One H1. spawn() before world.reset(), start() right after it, connect(), then in every loop turn spin() before
    and publish() after world.step()."""

    def __init__(self, member, policy_path):
        self.ns, self.model = member['namespace'], member['model']
        self.xy, self.yaw = member['xy'], math.radians(member['yaw_deg'])
        self.path = '/World/Humanoid_' + self.ns
        self.act = load_policy(policy_path)
        self.command = Command(**self.model.get('command', {}))
        self.grid = scan_grid()
        self.stand, self.standing, self.feet = None, False, None      # model: stand_mode: true -> ../../../../sharp/humanoid/stand_mode
        self.n, self.last_action, self.policy_cmd = 0, np.zeros(19), (0.0, 0.0)
        self.fallen, self.height, self.tilt, self.no_ground = False, float('nan'), 0.0, 0
        self.imu_queue, self.imu_stamp = deque(maxlen=PHYSICS_HZ), -1.0
        self.twist, self.sequence, self.t_cmd = {'v': 0.0, 'w': 0.0}, 0, None
        self.rng = np.random.default_rng([self.model.get('seed', 42), *map(ord, self.ns)])
        self.status = None

    # ---------------- before world.reset()
    def spawn(self, stage, origin, world_scene_path, gravity):
        """origin: (x, y) of the scene's spawn point; the member's xy is the offset from it."""
        import omni.kit.app
        from isaacsim.core.utils.stage import add_reference_to_stage, is_stage_loading
        from isaacsim.storage.native import get_assets_root_path
        from marslab.config.schema.rover_sensors import IMUConfig
        from marslab.robots.rover import apply_spawn_pose
        from marslab.runtime.articulation_setup import create_rover_articulation
        from marslab.runtime.assembly import _sample_dem_surface_z_at
        from marslab.sensors.imu_spawner import spawn_imu
        from marslab.sim.physics_scene import normalize_reference_physics
        from marslab.sim.spawn_clearance import resolve_spawn_clearance
        from pxr import UsdGeom

        root = get_assets_root_path()
        if not root:
            raise RuntimeError('No Isaac Sim asset root (network?): cannot load ' + self.model['usd'])
        add_reference_to_stage(usd_path=root + self.model['usd'], prim_path=self.path)
        while is_stage_loading():
            omni.kit.app.get_app().update()
        x, y = origin[0] + self.xy[0], origin[1] + self.xy[1]
        # The model's pelvis is above its own origin: place the pelvis, not the origin, at spawn_height.
        pelvis = UsdGeom.XformCache().ComputeRelativeTransform(
            stage.GetPrimAtPath(self.path + '/pelvis'), stage.GetPrimAtPath(self.path))[0].ExtractTranslation()
        z = _sample_dem_surface_z_at(stage, TERRAIN, x, y) + self.model['spawn_height'] - pelvis[2]
        apply_spawn_pose(stage, self.path, (x, y, z), (0.0, 0.0, self.yaw))
        normalize_reference_physics(stage, self.path, world_scene_path, gravity)
        xyz = resolve_spawn_clearance(stage, TERRAIN, self.path, (x, y, z), 0.02)
        apply_spawn_pose(stage, self.path, xyz, (0.0, 0.0, self.yaw))
        if self.model.get('stand_mode'):
            from stand_mode import StandMode
            self.stand = StandMode(gravity)
        self._physics_properties(stage)
        body = f'{self.path}/{self.model["body_link"]}'
        if not stage.GetPrimAtPath(body).IsValid():
            raise RuntimeError(f'No {body} in the H1 model')
        self.imu_xyz = np.array(self.model['imu']['local_translation'], float)
        self.imu = spawn_imu(stage, IMUConfig.model_validate_json(json.dumps(
            {'local_orientation_rpy_deg': [0.0, 0.0, 0.0], **self.model['imu']})), body, gravity)
        self._spawn_lidar(stage, body)
        self.view = create_rover_articulation(prim_path=self.path)
        LOG.info('%s: H1 at (%.2f, %.2f, %.2f), yaw %.0f deg', self.ns, *xyz, math.degrees(self.yaw))

    def _physics_properties(self, stage):
        """As in training: 4/4 solver iterations, no self collision, friction 0.8 / 0.6 multiplied with the ground's."""
        from pxr import PhysxSchema, Sdf, Usd, UsdPhysics, UsdShade
        for p in Usd.PrimRange(stage.GetPrimAtPath(self.path)):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                a = PhysxSchema.PhysxArticulationAPI.Apply(p)
                a.CreateSolverPositionIterationCountAttr(4)
                a.CreateSolverVelocityIterationCountAttr(4)
                a.CreateEnabledSelfCollisionsAttr(False)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateMaxDepenetrationVelocityAttr(1.0)
        mat = UsdShade.Material.Define(stage, Sdf.Path(self.path + '_material'))
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(0.8)
        api.CreateDynamicFrictionAttr(0.6)
        api.CreateRestitutionAttr(0.0)
        px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
        px.CreateFrictionCombineModeAttr('multiply')
        px.CreateRestitutionCombineModeAttr('multiply')
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(self.path)).Bind(
            mat, UsdShade.Tokens.weakerThanDescendants, 'physics')

    def _spawn_lidar(self, stage, body):
        from isaacsim.sensors.rtx import LidarRtx
        from marslab.config.schema.rover_sensors import Lidar3DConfig
        from marslab.sensors.lidar_runtime import apply_range_and_scan_overrides, resolve_omnilidar_prim

        model = dict(self.model['lidar'])
        low, high = model.pop('elevation_deg')
        keep = model.pop('keep_every', None)    # [rings, columns]
        cfg = Lidar3DConfig.model_validate_json(json.dumps(
            {'local_orientation_rpy_deg': [0.0, 0.0, 0.0], 'profile_json_path': None, 'usd_profile': None,
             'vertical_fov_deg': high - low, **model}))
        path = body + '/lidar_3d'
        self.lidar = LidarRtx(prim_path=path, name='lidar_' + self.ns, config_file_name=cfg.profile_name,
                              translation=np.asarray(cfg.local_translation, np.float32),
                              orientation=np.array([1, 0, 0, 0], np.float32), variant=cfg.variant)
        prim = resolve_omnilidar_prim(stage, path)
        apply_range_and_scan_overrides(prim, cfg)
        # Spread the profile's emitters over elevation_deg.
        states = [a for a in prim.GetAttributes() if a.Get() is not None and
                  re.fullmatch(r'omni:sensor:Core:emitterState:.*:elevationDeg', a.GetName())]
        old = np.concatenate([flat(a.Get()) for a in states])
        for a in states:
            values = low + (flat(a.Get()) - old.min()) * (high - low) / (old.max() - old.min())
            if not a.Set(values.tolist()):
                raise RuntimeError(f'lidar elevation write failed: {a.GetName()}')
        self.thin = None
        if keep:
            columns = int(re.search(r'(\d+)res$', cfg.variant)[1])
            self.thin = Thin(np.concatenate([flat(a.Get()) for a in states]), columns, cfg.rotation_rate_hz, *keep)
        self.lidar.initialize()
        self.lidar.attach_annotator('GenericModelOutput')
        self.lidar_hz = cfg.rotation_rate_hz

    # ---------------- after world.reset()
    def start(self, world):
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
        from omni.physx import get_physx_scene_query_interface

        self.query = get_physx_scene_query_interface()
        self.view.initialize()
        self.names = list(self.view.dof_names)
        if len(self.names) != 19:
            raise RuntimeError(f'expected the 19 joints of H1, got {self.names}')
        if self.stand:
            from stand_mode import JOINTS as ORDER
            if self.names != ORDER:
                raise RuntimeError(f'the stand mode needs the joints in the order {ORDER}, got {self.names}')
        rows = np.array([next(r for r in JOINTS if re.fullmatch(r[0], n))[1:] for n in self.names], np.float32)
        self.default = rows[:, 0].astype(float)
        self.view.set_gains(kps=rows[None, :, 1], kds=rows[None, :, 2])
        self.view.set_max_efforts(rows[None, :, 3])
        self.view.set_joint_positions(rows[None, :, 0])
        self.view.set_joint_velocities(np.zeros((1, 19), np.float32))
        self.view.set_joint_position_targets(rows[None, :, 0])
        self.body = list(self.view.body_names).index(self.model['body_link'])
        self.feet = [list(self.view.body_names).index(n) for n in ('left_ankle_link', 'right_ankle_link')]
        world.add_physics_callback('humanoid_' + self.ns, self._before_physics)
        self._post = SimulationManager.register_callback(self._after_physics, IsaacEvents.POST_PHYSICS_STEP)

    def link_pose(self):
        """World position, rotation and quaternion (wxyz) of body_link."""
        tf = np.asarray(self.view._physics_view.get_link_transforms(), float).reshape(-1, 7)[self.body]   # xyz, xyzw
        q = tf[[6, 3, 4, 5]]
        return tf[:3], rotation(q), q

    def ground_below(self, xy, z_top):
        """Terrain (or rock) height at each xy. Rays start above the robot and look through it."""
        import carb
        out = np.full(len(xy), np.nan)
        down = carb.Float3(0.0, 0.0, -1.0)
        for i, (x, y) in enumerate(xy):
            start = carb.Float3(float(x), float(y), z_top)
            hit = self.query.raycast_closest(start, down, 100.0)
            if not hit['hit']:
                continue
            if str(hit['collision']).startswith(TERRAIN):
                out[i] = z_top - hit['distance']
                continue
            found = []

            def report(h, found=found):
                if str(h.collision).startswith(TERRAIN):
                    found.append(h.distance)
                return True
            self.query.raycast_all(start, down, 100.0, report)
            if found:
                out[i] = z_top - min(found)
        return out

    def _before_physics(self, _dt):
        if self.n % DECIMATION == 0:
            self._policy_step(DECIMATION / PHYSICS_HZ)
        self.n += 1

    def _policy_step(self, dt):
        p, q = self.view.get_world_poses()
        R, v, w = rotation(flat(q)), flat(self.view.get_linear_velocities()), flat(self.view.get_angular_velocities())
        t_body, R_body, _ = self.link_pose()
        c, s = math.cos(yaw_of(R_body)), math.sin(yaw_of(R_body))
        ground = self.ground_below(self.grid @ np.array([[c, s], [-s, c]]) + t_body[:2], float(t_body[2]) + 20.0)
        bad = ~np.isfinite(ground)
        self.no_ground += int(bad.sum())
        ground[bad] = t_body[2] - 1.0
        yaw, q_, qd = yaw_of(R), flat(self.view.get_joint_positions()), flat(self.view.get_joint_velocities())
        self.height = float(flat(p)[2] - np.median(ground))
        raw = self._cmd_vel()
        if self.stand:
            # What the ankles carry; the names are in the policy's order (checked in start()).
            load = np.linalg.norm(np.asarray(self.view._physics_view.get_link_incoming_joint_force(), float).reshape(-1, 6)[self.feet, :3], axis=1)
            mode, target = self.stand.step(dt, *raw, flat(q), R.T @ w, q_, qd, load)
            if mode != 1 and self.standing:
                LOG.info('%s: stand mode off at %.2f sim s, ways out so far %d', self.ns, self._now(), self.stand.info()[1])
            if mode == 1 and not self.standing:
                LOG.info('%s: stand mode on at %.2f sim s', self.ns, self._now())
            self.standing = mode == 1
            if mode == 2:
                self.command = Command(**self.model.get('command', {}))
            if mode == 1:
                self.last_action = np.clip((target - self.default) / ACTION_SCALE, -5.0, 5.0)
                self.view.set_joint_position_targets(target[None].astype(np.float32))
                self._check_fall(R)
                return
        self.policy_cmd = vx, wz = self.command.step(*raw, v[0] * math.cos(yaw) + v[1] * math.sin(yaw),
                                                     yaw, dt)
        obs = np.concatenate([R.T @ v, R.T @ w, R.T @ [0.0, 0.0, -1.0], [vx, 0.0, wz],
                              q_ - self.default, qd, self.last_action,
                              np.clip(t_body[2] - ground - 0.5, -1.0, 1.0)])
        self.last_action = self.act(obs)
        self.view.set_joint_position_targets((self.default + ACTION_SCALE * self.last_action)[None].astype(np.float32))
        self._check_fall(R)

    def _check_fall(self, R):
        self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        if not self.fallen and (self.height < FALL_HEIGHT or self.tilt > FALL_TILT):
            self.fallen = True
            LOG.error('%s: FALL at %.2f sim s: height %.2f m, tilt %.0f deg', self.ns, self._now(), self.height, self.tilt)

    @staticmethod
    def _now():
        from isaacsim.core.simulation_manager import SimulationManager
        return SimulationManager.get_simulation_time()

    def _cmd_vel(self):
        """The latest cmd_vel, zero when it is older than the timeout in sim time (as MarsLab's rovers)."""
        now = self._now()
        if self.twist.get('sequence', 0) != self.sequence:
            self.sequence, self.t_cmd = self.twist['sequence'], now
        if self.t_cmd is None or now - self.t_cmd >= self.command.timeout:
            return 0.0, 0.0
        return self.twist['v'], self.twist['w']

    def _after_physics(self, _dt):
        """Every physics step: queue the IMU sample (published after the render step)."""
        from isaacsim.sensors.physics import _sensor
        r = _sensor.acquire_imu_sensor_interface().get_sensor_reading(self.imu.imu_prim_path, use_latest_data=True,
                                                                      read_gravity=True)
        if r.is_valid and r.time > self.imu_stamp:
            self.imu_stamp = float(r.time)
            self.imu_queue.append((float(r.time), (r.lin_acc_x, r.lin_acc_y, r.lin_acc_z),
                                   (r.ang_vel_x, r.ang_vel_y, r.ang_vel_z), tuple(r.orientation)))

    # ---------------- ROS 2
    def connect(self, publish_clock):
        """rclpy node with the rovers' topic names (rclpy is initialised by the caller)."""
        import rclpy
        from marslab.ros2_bridge.cmd_vel_subscriber import create_cmd_vel_subscriber
        from marslab.ros2_bridge.odometry_publisher import create_ground_truth_pose_publisher
        from rclpy.executors import SingleThreadedExecutor
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, JointState

        node = self.node = rclpy.create_node(self.ns.replace('/', '_') + '_humanoid', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        topic = lambda t: f'/{self.ns}/{t}'
        self.cmd_sub = create_cmd_vel_subscriber(node, topic('cmd_vel'), self.twist, queue_size=10)
        self.gt = create_ground_truth_pose_publisher(node, topic('GT_Trajectory'), queue_size=10)
        self.pub_imu, self.pub_noisy = (node.create_publisher(Imu, topic(t), 400) for t in ('imu', 'imu_noisy'))
        self.scans = RawLidar(node, topic('lidar/points'), self.lidar, self.lidar_hz, self.ns, self.thin)
        self.pub_joints = node.create_publisher(JointState, topic('joint_states'), 10)
        self.pub_clock = node.create_publisher(Clock, '/clock', 10) if publish_clock else None
        self.imu_queue.clear()

    def spin(self):
        self.executor.spin_once(timeout_sec=0.0)

    def publish(self, stamp_ns):
        """State after a completed world step; stamp_ns: its simulation time."""
        from marslab.ros2_bridge.odometry_publisher import publish_ground_truth_pose
        from marslab.ros2_bridge.timestamp import ros_stamp_from_ns
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState

        stamp = ros_stamp_from_ns(stamp_ns)
        if self.pub_clock is not None:
            self.pub_clock.publish(Clock(clock=stamp))
        while self.imu_queue:
            self._publish_imu(*self.imu_queue.popleft())
        t, R, q = self.link_pose()
        vel = np.asarray(self.view._physics_view.get_link_velocities(), float).reshape(-1, 6)[self.body]
        publish_ground_truth_pose(self.gt, t + R @ self.imu_xyz, q, vel[:3] + np.cross(vel[3:], R @ self.imu_xyz),
                                  vel[3:], stamp_ns=stamp_ns)
        joints = JointState(name=self.names)
        joints.header.stamp = stamp
        joints.position = flat(self.view.get_joint_positions()).tolist()
        joints.velocity = flat(self.view.get_joint_velocities()).tolist()
        self.pub_joints.publish(joints)
        self.scans.publish()
        self._log_status(stamp_ns * 1e-9)

    def _publish_imu(self, t, acc, gyro, q_xyzw):
        from marslab.ros2_bridge.timestamp import ros_stamp_from_ns
        from sensor_msgs.msg import Imu

        cfg = self.model['imu']
        for pub, s_acc, s_gyro in ((self.pub_imu, 0.0, 0.0), (self.pub_noisy, cfg['sigma_lin_acc'], cfg['sigma_ang_vel'])):
            m = Imu()
            m.header.stamp, m.header.frame_id = ros_stamp_from_ns(int(round(t * 1e9))), 'imu_link'
            a = np.array(acc) + s_acc * self.rng.standard_normal(3)
            g = np.array(gyro) + s_gyro * self.rng.standard_normal(3)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a)
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g)
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = map(float, q_xyzw)
            pub.publish(m)

    def _log_status(self, t):
        """One line per 10 sim s: position, height and tilt, commanded and real motion, real-time factor."""
        p = flat(self.view.get_world_poses()[0])
        if self.status is None:
            self.status = (t, time.time(), p)
        t0, wall, p0 = self.status
        if t - t0 >= 10.0:
            LOG.info('%s: t %.0f s, at (%.2f, %.2f, %.2f), %.2f m above ground, tilt %.0f deg, moved %.2f m in 10 s, '
                     'cmd_vel %.2f %.2f -> policy %.2f %.2f, rtf %.2f, %d lidar scans, %d rays without ground%s',
                     self.ns, t, *p, self.height, self.tilt, np.linalg.norm(p[:2] - p0[:2]), self.twist['v'],
                     self.twist['w'], *self.policy_cmd, (t - t0) / max(time.time() - wall, 1e-6), self.scans.sent,
                     self.no_ground, ', FALLEN' if self.fallen else '')
            if not self.scans.sent:
                LOG.error('%s: no lidar scan so far', self.ns)
            self.status = (t, time.time(), p)
