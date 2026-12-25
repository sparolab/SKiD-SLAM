"""Isaac Lab environment for fine-tuning the H1 walking policy: Isaac-Velocity-Rough-H1-v0 (Isaac Lab v2.3.2) with the same
observations, joint order, gains and action scale, and changed where the released policy fell in our tests (going from
walking to a turn on the spot and back, on Mars and on Earth):

  gravity    per robot: 40 % 3.72, 40 % 9.81, 20 % in between (m/s^2)
  commands   stand, turn on the spot, straight, arc; a new one every 1.5-6 s without a ramp
  terrain    slopes to 14 deg, rough ground, low blocks and steps (no curriculum)
  pushes, friction and torso mass are varied; standing still and exact speed are rewarded"""
import math

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
import isaaclab.terrains as terrain_gen
import torch
from isaaclab.envs.mdp.actions import JointPositionActionCfg
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction
from isaaclab.envs.mdp.commands import UniformVelocityCommand, UniformVelocityCommandCfg
from isaaclab.managers import EventTermCfg, RewardTermCfg, SceneEntityCfg, TerminationTermCfg
from isaaclab.terrains import TerrainGeneratorCfg
from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity import mdp as vmdp
from isaaclab_tasks.manager_based.locomotion.velocity.config.h1.agents.rsl_rl_ppo_cfg import H1RoughPPORunnerCfg
from isaaclab_tasks.manager_based.locomotion.velocity.config.h1.rough_env_cfg import H1RoughEnvCfg

EARTH, MARS = 9.81, 3.72


class JointPositionWithGravity(JointPositionAction):
    """Joint targets, plus an upward force of mass x (9.81 - g) on every body: robots with different gravity in one
    simulation (the scene's gravity is one number). Set at every physics step, because Isaac Lab converts a world-frame
    force to the body's frame when it is set, so a permanent one would turn with the body."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        u = torch.rand(self.num_envs, device=self.device)
        between = MARS + (EARTH - MARS) * torch.rand(self.num_envs, device=self.device)
        self.gravity = torch.where(u < cfg.mars, MARS, torch.where(u < cfg.mars + cfg.earth, EARTH, between))
        if cfg.gravity is not None:
            self.gravity[:] = cfg.gravity
        env.robot_gravity, self.lift = self.gravity, None

    def apply_actions(self):
        super().apply_actions()
        if self.lift is None:                # the masses are final here: they are varied once, at startup
            mass = self._asset.root_physx_view.get_masses().to(self.device)
            self.lift = torch.zeros(*mass.shape, 3, device=self.device)
            self.lift[..., 2] = mass * (EARTH - self.gravity)[:, None]
        self._asset.instantaneous_wrench_composer.set_forces_and_torques(forces=self.lift, is_global=True)


@configclass
class JointPositionWithGravityCfg(JointPositionActionCfg):
    class_type: type = JointPositionWithGravity
    gravity: float | None = None             # one value for all robots (tests)
    mars: float = 0.4                        # shares of the robots; the rest in between
    earth: float = 0.4


class WalkTurnStand(UniformVelocityCommand):
    """Commands as the exploration stack gives them, changed abruptly."""

    def _resample_command(self, env_ids):
        n, d, c = len(env_ids), self.device, self.vel_command_b
        mode = torch.rand(n, device=d)
        v = 0.1 + 0.7 * torch.rand(n, device=d)
        w = (0.1 + 0.9 * torch.rand(n, device=d)) * torch.sign(torch.rand(n, device=d) - 0.5)
        stand, turn, straight = mode < 0.2, (mode >= 0.2) & (mode < 0.45), (mode >= 0.45) & (mode < 0.75)
        creep = 0.3 * torch.rand(n, device=d) * (torch.rand(n, device=d) < 0.5)   # the speed trim of our command handling
        v = torch.where(turn, creep, v)
        c[env_ids, 0] = torch.where(stand, 0.0, v)
        c[env_ids, 1] = 0.0
        c[env_ids, 2] = torch.where(stand | straight, 0.0, w)
        self.is_standing_env[env_ids] = False


@configclass
class WalkTurnStandCfg(UniformVelocityCommandCfg):
    class_type: type = WalkTurnStand


def _moving(env, command_name):
    term = env.command_manager.get_term(command_name)
    return torch.norm(getattr(term, 'user', term.command), dim=1) > 0.05


def feet_air_time(env, command_name, threshold, sensor_cfg):
    """Isaac Lab's feet_air_time_positive_biped, also for turns on the spot (there: only with a forward command)."""
    s = env.scene.sensors[sensor_cfg.name].data
    air, contact = s.current_air_time[:, sensor_cfg.body_ids], s.current_contact_time[:, sensor_cfg.body_ids]
    on = contact > 0.0
    time = torch.where((on.int().sum(1) == 1)[:, None], torch.where(on, contact, air), 0.0).min(1)[0]
    return time.clamp(max=threshold) * _moving(env, command_name)


def stand_still(env, command_name, asset_cfg=SceneEntityCfg('robot')):
    """Joint speed and distance from the default pose while told to stand."""
    a = env.scene[asset_cfg.name].data
    move = a.joint_vel.abs().mean(1) + (a.joint_pos - a.default_joint_pos).abs().mean(1)
    return move * ~_moving(env, command_name)


def _clip(x, lo, hi):
    return torch.minimum(torch.maximum(x, torch.as_tensor(lo, device=x.device)), torch.as_tensor(hi, device=x.device))


class HandledCommand(UniformVelocityCommand):
    """Variant 2: `user` is the commanded v, w; the policy gets it through the command handling it will run with, closed
    over its own motion: 40 % of the robots ours (humanoid.py, Command), 35 % MARE's (MareHumanoids.cpp), 25 % none."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n, d = self.num_envs, self.device
        u = torch.rand(n, device=d)
        self.kind = torch.where(u < 0.4, 0, torch.where(u < 0.75, 1, 2))
        self.user = torch.zeros(n, 3, device=d)
        self.trim, self.speed, self.heading = (torch.zeros(n, device=d) for _ in range(3))
        self.ramp = torch.zeros(n, 2, device=d)
        self.fresh = torch.ones(n, dtype=torch.bool, device=d)

    def reset(self, env_ids=None):
        self.fresh[slice(None) if env_ids is None else env_ids] = True
        return super().reset(env_ids)

    def _resample_command(self, env_ids):
        n, d = len(env_ids), self.device
        mode = torch.rand(n, device=d)
        v = 0.15 + 0.35 * torch.rand(n, device=d) + (torch.rand(n, device=d) < 0.2) * 0.3
        w = (0.2 + 0.4 * torch.rand(n, device=d)) * torch.sign(torch.rand(n, device=d) - 0.5)
        stand, turn, straight = mode < 0.2, (mode >= 0.2) & (mode < 0.55), (mode >= 0.55) & (mode < 0.8)
        self.user[env_ids, 0] = torch.where(stand | turn, 0.0, v)
        self.user[env_ids, 2] = torch.where(stand | straight, 0.0, w)
        self.is_standing_env[env_ids] = False

    def _update_command(self):
        dt, data = self._env.step_dt, self.robot.data
        yaw, pi = data.heading_w, math.pi
        wrap = lambda a: torch.remainder(a + pi, 2 * pi) - pi
        fwd = torch.stack([torch.cos(yaw), torch.sin(yaw)], 1)
        vw, v, w = (data.root_lin_vel_w[:, :2] * fwd).sum(1), self.user[:, 0], self.user[:, 2]
        ours, mare = self.kind == 0, self.kind == 1
        f = self.fresh
        self.trim = torch.where(f, torch.where(mare, 0.1, 0.0), self.trim)
        self.speed, self.heading = torch.where(f, 0.0, self.speed), torch.where(f, yaw, self.heading)
        self.ramp[f] = 0.0
        self.fresh[:] = False
        # ours: speed error integrated over a 1 s mean, heading reference 0.4 rad ahead at most
        self.speed = self.speed + (vw - self.speed) * dt
        t0 = _clip(self.trim + 0.4 * (v - self.speed) * dt, 0.0, 0.5)
        # MARE's: ramps, heading gain 1.5, speed error integrated in -0.2 .. 0.3
        r = self.ramp + _clip(torch.stack([v, w], 1) - self.ramp, torch.tensor([-0.3 * dt, -0.5 * dt], device=v.device),
                              torch.tensor([0.3 * dt, 0.5 * dt], device=v.device))
        self.ramp = r
        t1 = _clip(self.trim + 0.3 * (r[:, 0] - data.root_lin_vel_b[:, 0]) * dt, -0.2, 0.3)
        self.trim = torch.where(ours, t0, torch.where(mare, t1, 0.0))
        lim = torch.where(ours, 0.4, 1.0)
        err = _clip(wrap(self.heading + torch.where(mare, r[:, 1], w) * dt - yaw), -lim, lim)
        self.heading = wrap(yaw + err)
        still = (v <= 0.02) & (w.abs() < 0.02) & (err.abs() < 0.1) & (self.trim < 0.05)
        cx = torch.where(ours, torch.where(still, 0.0, v + self.trim), torch.where(mare, _clip(r[:, 0] + self.trim, -0.3, 1.0), v))
        cw = torch.where(ours, torch.where(still, 0.0, _clip(w + err, -1.0, 1.0)), torch.where(mare, _clip(r[:, 1] + 1.5 * err, -1.0, 1.0), w))
        self.vel_command_b[:, 0], self.vel_command_b[:, 1], self.vel_command_b[:, 2] = cx, 0.0, cw


@configclass
class HandledCommandCfg(UniformVelocityCommandCfg):
    class_type: type = HandledCommand


def _user(env):
    return env.command_manager.get_term('base_velocity').user


def user_lin(env, std):
    """Speed against the commanded one, not against what the handling makes of it."""
    a = env.scene['robot'].data
    yaw = a.heading_w
    fwd = a.root_lin_vel_w[:, 0] * torch.cos(yaw) + a.root_lin_vel_w[:, 1] * torch.sin(yaw)
    side = -a.root_lin_vel_w[:, 0] * torch.sin(yaw) + a.root_lin_vel_w[:, 1] * torch.cos(yaw)
    return torch.exp(-((_user(env)[:, 0] - fwd) ** 2 + side ** 2) / std ** 2)


def user_ang(env, std):
    return torch.exp(-(_user(env)[:, 2] - env.scene['robot'].data.root_ang_vel_w[:, 2]) ** 2 / std ** 2)


TERRAIN = TerrainGeneratorCfg(
    size=(8.0, 8.0), border_width=20.0, num_rows=10, num_cols=20, horizontal_scale=0.1, vertical_scale=0.005,
    slope_threshold=0.75, use_cache=False, curriculum=False, sub_terrains={
        'slope': terrain_gen.HfPyramidSlopedTerrainCfg(proportion=0.2, slope_range=(0.0, 0.25), platform_width=1.0, border_width=0.25),
        'slope_inv': terrain_gen.HfInvertedPyramidSlopedTerrainCfg(proportion=0.2, slope_range=(0.0, 0.25), platform_width=1.0, border_width=0.25),
        'rough': terrain_gen.HfRandomUniformTerrainCfg(proportion=0.2, noise_range=(0.0, 0.08), noise_step=0.01, border_width=0.25),
        'waves': terrain_gen.HfWaveTerrainCfg(proportion=0.15, amplitude_range=(0.05, 0.25), num_waves=2, border_width=0.25),
        'blocks': terrain_gen.MeshRandomGridTerrainCfg(proportion=0.15, grid_width=0.45, grid_height_range=(0.02, 0.12), platform_width=1.0),
        'stairs': terrain_gen.MeshPyramidStairsTerrainCfg(proportion=0.1, step_height_range=(0.05, 0.15), step_width=0.3, platform_width=2.0, border_width=1.0),
    })


@configclass
class H1FinetuneEnvCfg(H1RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.sim.gravity = (0.0, 0.0, -EARTH)
        self.actions.joint_pos = JointPositionWithGravityCfg(asset_name='robot', joint_names=['.*'], scale=0.5, use_default_offset=True)
        self.commands.base_velocity = WalkTurnStandCfg(
            asset_name='robot', resampling_time_range=(1.5, 6.0), rel_standing_envs=0.0, rel_heading_envs=0.0,
            heading_command=False, debug_vis=False,
            ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=(0.0, 0.8), lin_vel_y=(0.0, 0.0), ang_vel_z=(-1.0, 1.0)))
        self.scene.terrain.terrain_generator = TERRAIN
        self.scene.terrain.max_init_terrain_level = None
        self.curriculum.terrain_levels = None

        ev, robot = self.events, lambda body: SceneEntityCfg('robot', body_names=body)
        ev.base_external_force_torque = None          # zero in the original; the action term owns the wrench
        ev.physics_material.params.update(static_friction_range=(0.6, 1.0), dynamic_friction_range=(0.4, 0.8), make_consistent=True)
        ev.add_base_mass = EventTermCfg(func=mdp.randomize_rigid_body_mass, mode='startup', params={
            'asset_cfg': robot('torso_link'), 'mass_distribution_params': (-2.0, 4.0), 'operation': 'add'})
        ev.push_robot = EventTermCfg(func=mdp.push_by_setting_velocity, mode='interval', interval_range_s=(5.0, 10.0), params={
            'velocity_range': {'x': (-0.4, 0.4), 'y': (-0.4, 0.4), 'yaw': (-0.4, 0.4)}})

        rw, cmd = self.rewards, 'base_velocity'
        rw.feet_air_time.func = feet_air_time
        rw.lin_vel_exact = RewardTermCfg(func=vmdp.track_lin_vel_xy_yaw_frame_exp, weight=0.5, params={'command_name': cmd, 'std': 0.2})
        rw.ang_vel_exact = RewardTermCfg(func=vmdp.track_ang_vel_z_world_exp, weight=0.5, params={'command_name': cmd, 'std': 0.25})
        rw.stand_still = RewardTermCfg(func=stand_still, weight=-0.5, params={'command_name': cmd})
        self.terminations.tilt = TerminationTermCfg(func=mdp.bad_orientation, params={'limit_angle': math.radians(50.0)})


@configclass
class H1FinetuneEnvCfg2(H1FinetuneEnvCfg):
    """Variant 2 (backup): the command handling in the loop, more turns and changes, more robots on Mars, falls cost more,
    the commanded speed counts more."""

    def __post_init__(self):
        super().__post_init__()
        self.actions.joint_pos.mars, self.actions.joint_pos.earth = 0.6, 0.3
        self.commands.base_velocity = HandledCommandCfg(
            asset_name='robot', resampling_time_range=(1.0, 4.0), rel_standing_envs=0.0, rel_heading_envs=0.0,
            heading_command=False, debug_vis=False,
            ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=(0.0, 0.8), lin_vel_y=(0.0, 0.0), ang_vel_z=(-1.0, 1.0)))
        rw = self.rewards
        rw.termination_penalty.weight = -1000.0
        rw.track_lin_vel_xy_exp = RewardTermCfg(func=user_lin, weight=1.0, params={'std': 0.5})
        rw.track_ang_vel_z_exp = RewardTermCfg(func=user_ang, weight=1.0, params={'std': 0.5})
        rw.lin_vel_exact = RewardTermCfg(func=user_lin, weight=1.0, params={'std': 0.15})
        rw.ang_vel_exact = RewardTermCfg(func=user_ang, weight=0.5, params={'std': 0.25})


@configclass
class H1FinetunePPOCfg(H1RoughPPORunnerCfg):
    def __post_init__(self):
        self.experiment_name = 'h1_finetune'
        self.obs_groups = {'policy': ['policy'], 'critic': ['policy']}
        self.max_iterations = 1500
        self.save_interval = 100
        self.algorithm.learning_rate = 1.0e-4         # the released optimiser ended at 1.1e-4
        self.algorithm.desired_kl = 0.008
        self.algorithm.entropy_coef = 0.005
