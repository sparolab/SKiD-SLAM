#!/usr/bin/env python3
"""MarsLab with humanoids in the fleet: marslab/main.py's sequence with the humanoids (humanoid.py) added next to the
rovers, or alone. scripts/run.sh uses it when a robot of the fleet is a humanoid; other fleets run marslab/main.py.

  marslab/isaac_python.sh .../isaac/fleet_main.py --config configs/skidsharp_run.yaml --fleet configs/skidsharp_fleet.yaml
  --config  MarsLab config: scene, atmosphere, rendering, and the rover if member 1 is one
  --fleet   members (scripts/make_run_config.py)

MarsLab itself is not changed for this: rovers go through its own functions (as patched by multi_rover.patch).
Time steps: physics at 200 Hz (the walking policy's), rendering, rover control, ground truth and /clock at 50 Hz
(MarsLab alone: all at 60 Hz). The rovers' ramps use the 50 Hz step; their IMU is read at every physics step, so its
100 Hz samples are all published."""
from __future__ import annotations

import argparse
import dataclasses
import hashlib
import logging
import os
import sys
from collections import deque

os.environ.setdefault('OMP_NUM_THREADS', '1')   # the policy network is small; torch's thread pool took 5 cores

import yaml  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import raw_lidar  # noqa: E402
from humanoid import DECIMATION, PHYSICS_HZ, Humanoid  # noqa: E402

from marslab.runtime import assembly, main_loop  # noqa: E402
from marslab.runtime.atmosphere_boot import prepare_atmosphere  # noqa: E402
from marslab.runtime.fleet import extra_rover_configs  # noqa: E402
from marslab.runtime.lifecycle import CleanupResources, cleanup_phase  # noqa: E402
from marslab.runtime.loop_context import build_loop_context  # noqa: E402
from marslab.runtime.post_reset import assemble_post_reset  # noqa: E402
from marslab.runtime.prepare import prepare_config  # noqa: E402
from marslab.sim.boot import boot_simulation_app  # noqa: E402
from marslab.sim.world_setup import create_world  # noqa: E402

LOG = logging.getLogger('marslab.fleet')
POLICIES = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..', 'sharp', 'humanoid', 'policies')


def policy_path(model):
    """The walking policy of a robot file (model.policy, default h1_rough.pt), checked against model.policy_sha256."""
    path = os.path.normpath(os.path.join(POLICIES, model.get('policy', 'h1_rough.pt')))
    if not os.path.isfile(path):
        raise SystemExit(f'No walking policy at {path}: run scripts/setup.sh')
    with open(path, 'rb') as f:
        found = hashlib.sha256(f.read()).hexdigest()
    if model.get('policy_sha256', found) != found:
        raise SystemExit(f'{path} is not the policy of the robot file (sha256 {found})')
    LOG.info('walking policy %s, sha256 %s', path, found)
    return path


def rover_config(member):
    """A rover member's RoverConfig: its config's rover, moved by the config's one extra_rovers entry if it has one."""
    config = prepare_config(member['config'])
    return (extra_rover_configs(config) or [config.rover])[0]


def assemble_scene(world, stage, config, atmosphere):
    """The scene part of MarsLab's assemble_pre_reset: terrain, physics ownership, light, sky."""
    from marslab.rendering.atmosphere_fog import configure_atmosphere_fog
    from marslab.rendering.render_settings import set_render_mode
    from marslab.rendering.sky_renderer import configure_sky_dome
    from marslab.rendering.sun_renderer import configure_sun_light
    from marslab.sim.physics_scene import normalize_reference_physics
    from marslab.sim.point_instancer import normalize_external_prototypes

    terrain, scene_path = assembly._TERRAIN_PRIM_PATH, world.get_physics_context().prim_path
    assembly._reference_user_usda(stage, str(config.scene.usdz_path))
    normalize_reference_physics(stage, terrain, scene_path, atmosphere.gravity)
    normalize_external_prototypes(stage, terrain)
    set_render_mode(config.rendering)
    if config.runtime.atmosphere_enabled:
        configure_sun_light(stage, atmosphere.sun_pos, atmosphere.direct_intensity, config.rendering)
        configure_sky_dome(stage, atmosphere.sky_params, atmosphere.diffuse_fraction, config.rendering)
        configure_atmosphere_fog(stage, atmosphere.tau, config.rendering)
    else:
        assembly._add_fallback_light_if_missing(stage)
    return scene_path


def spawn_origin(stage, spawn):
    """(x, y) of the scene's spawn point, as MarsLab resolves it for its rover."""
    if spawn.mode == 'absolute':
        return tuple(map(float, spawn.xy))
    x, y, _ = assembly._sample_dem_elevation(stage, assembly._TERRAIN_PRIM_PATH)
    return (x + spawn.xy[0], y + spawn.xy[1]) if spawn.mode == 'dem_relative' else (x, y)


class RoverImu:
    """Reads a rover's IMU at every physics step; MarsLab's publisher then sends all samples after the render step."""

    def __init__(self, ctx):
        from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
        self.ctx, self.read, self.queue, self.last = ctx, ctx.read_imu_sample, deque(maxlen=PHYSICS_HZ), -1
        ctx.read_imu_sample = lambda: self.queue.popleft() if self.queue else None
        self.callback = SimulationManager.register_callback(self.after_physics, IsaacEvents.POST_PHYSICS_STEP)

    def after_physics(self, _dt):
        sample = self.read()
        if sample is not None and sample.stamp_ns > self.last:
            self.last = sample.stamp_ns
            self.queue.append(sample)

    def publish(self, stamp_ns):
        while self.queue and self.ctx.publish_raw_imu is not None:
            main_loop._publish_imu_sample(self.ctx, stamp_ns)


def run(app, world, rovers, humanoids, capture=None):
    import omni.timeline
    from isaacsim.core.simulation_manager import SimulationManager

    timeline = omni.timeline.get_timeline_interface()
    imus = [RoverImu(r) for r in rovers]
    pending = 0
    while app.is_running():
        if capture:
            capture()
        for r in rovers:
            r.spin_once()
        for h in humanoids:
            h.spin()
        if timeline.is_stopped():
            LOG.error('The simulation was stopped: ending (Stop / Play is not supported with humanoids)')
            return 1
        if not timeline.is_playing():
            app.update()
            continue
        steps, before = SimulationManager.get_num_physics_steps(), SimulationManager.get_simulation_time()
        for r in rovers:
            main_loop._apply_rover_command(r, before)
        world.step(render=True)
        steps = SimulationManager.get_num_physics_steps() - steps
        if steps <= 0:
            continue
        now = SimulationManager.get_simulation_time()
        stamp_ns = int(now * 1_000_000_000)
        for r, imu in zip(rovers, imus):
            imu.publish(stamp_ns)
            main_loop._publish_rover_step(r, stamp_ns, steps)
        for h in humanoids:
            h.publish(stamp_ns)
        if rovers:   # sun and sky; without a rover they stay as they are at the start
            pending += 1
            if pending >= rovers[0].atmosphere.update_interval:
                main_loop._update_atmosphere(rovers[0], advance_seconds=pending * DECIMATION / PHYSICS_HZ)
                pending = 0
    return 0


def main():
    ap = argparse.ArgumentParser(allow_abbrev=False)
    ap.add_argument('--config', required=True)
    ap.add_argument('--fleet', required=True)
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format='[%(name)s] %(levelname)s: %(message)s')

    raw_lidar.install(os.environ.get('LIDAR_SOURCE', 'buffer'))
    config = prepare_config(args.config)
    with open(args.fleet) as f:
        members = yaml.safe_load(f)['members']
    rover_cfgs = [rover_config(m) for m in members if m['kind'] == 'rover']
    humanoids = [Humanoid(m, policy_path(m['model'])) for m in members if m['kind'] == 'humanoid']
    dt = DECIMATION / PHYSICS_HZ
    atmosphere = dataclasses.replace(prepare_atmosphere(config), physics_dt=dt)   # the step of the loop below
    app = boot_simulation_app(config.runtime)
    resources = CleanupResources(simulation_app=app)
    status = 1
    try:
        world, stage = create_world(physics_dt=1.0 / PHYSICS_HZ, gravity=config.mars_env.gravity)
        world.set_simulation_dt(physics_dt=1.0 / PHYSICS_HZ, rendering_dt=dt)
        scene_path = assemble_scene(world, stage, config, atmosphere)
        origin = spawn_origin(stage, config.rover.spawn)
        parts = [assembly._assemble_rover(stage=stage, rover=r, world_scene_path=scene_path, atmosphere_init=atmosphere,
                                          ros2_enabled=True, publish_clock=i == 0) for i, r in enumerate(rover_cfgs)]
        for h in humanoids:
            h.spawn(stage, origin, scene_path, atmosphere.gravity)
        world.reset()
        for h in humanoids:   # from here on they balance
            h.start(world)
        rovers = []
        if parts:
            pre = dataclasses.replace(parts[0], extras=tuple(parts[1:]))
            post = assemble_post_reset(
                world=world, simulation_app=app, pre_reset=pre, rover=rover_cfgs[0], atmosphere_init=atmosphere,
                headless=config.runtime.headless, atmosphere_enabled=config.runtime.atmosphere_enabled,
                ros2_enabled=True, wheel_odom_publish_tf=config.wheel_odom.publish_tf, cleanup_resources=resources,
                extra_rovers=rover_cfgs[1:])
            first = build_loop_context(
                simulation_app=app, world=world, stage=stage, config=config, atmosphere_init=atmosphere, pre_reset=pre,
                post_reset=post, extra_rovers=rover_cfgs[1:], rover=rover_cfgs[0])
            rovers = [first, *first.fleet]
        else:
            import rclpy
            rclpy.init(args=None)
            resources.rclpy_shutdown = rclpy.try_shutdown
            for _ in range(10):
                world.step(render=True)
        for i, h in enumerate(humanoids):
            h.connect(publish_clock=not rovers and i == 0)
        if os.environ.get('MARSLAB_TOPCAM'):
            from marslab.main import _top_camera
            _top_camera(os.environ['MARSLAB_TOPCAM'])
        LOG.info('Fleet ready: %s (physics %d Hz, loop %.0f Hz)', ', '.join(m['namespace'] for m in members),
                 PHYSICS_HZ, 1 / dt)
        capture = None
        if os.environ.get('CAPTURE') == '1':   # scripts/capture.sh
            from capture import Capture
            capture = Capture(app, stage, humanoids)
        status = run(app, world, rovers, humanoids, capture)
    except KeyboardInterrupt:
        status = 0
    except Exception:
        LOG.exception('The simulation failed.')
    finally:
        for h in humanoids:
            if hasattr(h, 'node'):
                h.node.destroy_node()
        cleanup_phase(resources, exit_status=status)
    return status


if __name__ == '__main__':
    raise SystemExit(main())
