#!/usr/bin/env python3
"""Fine-tunes the H1 policy (h1_env.py) from the released checkpoint: actor, critic and optimiser state.
  python train.py --out DIR --resume policies/h1_rough.pt [--seed 101] [--iterations 1500] [--num_envs 4096]
  python train.py --variant 2 ...        the backup variant (H1FinetuneEnvCfg2)
  python train.py --check                free-fall check of the per-robot gravity, then ends (run it first)
Runs with Isaac Sim's Python; needs Isaac Lab v2.3.2 and rsl-rl-lib 3.1.2 (scripts/h1_finetune.sh)."""
import argparse
import os
import sys

from isaaclab.app import AppLauncher

ap = argparse.ArgumentParser()
ap.add_argument('--out')
ap.add_argument('--resume')
ap.add_argument('--seed', type=int, default=101)
ap.add_argument('--iterations', type=int, default=1500)
ap.add_argument('--num_envs', type=int, default=4096)
ap.add_argument('--check', action='store_true')
ap.add_argument('--variant', type=int, default=1, choices=(1, 2))
AppLauncher.add_app_launcher_args(ap)
args = ap.parse_args()
args.headless = True
app = AppLauncher(args).app

import torch  # noqa: E402
from isaaclab.envs import ManagerBasedRLEnv  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from h1_env import EARTH, H1FinetuneEnvCfg, H1FinetuneEnvCfg2, H1FinetunePPOCfg  # noqa: E402


def check():
    """Robots dropped from 3 m, half of them tilted: the centre of mass must fall with the robot's own gravity, without
    turning. Also checks the joint order the policy was trained with."""
    cfg = H1FinetuneEnvCfg()
    cfg.scene.num_envs, cfg.seed = 256, 1
    cfg.events.push_robot = cfg.terminations.tilt = cfg.terminations.base_contact = None
    env = ManagerBasedRLEnv(cfg)
    env.reset()
    robot, g = env.scene['robot'], env.robot_gravity
    state = robot.data.default_root_state.clone()
    state[:, :3] += env.scene.env_origins + torch.tensor([0.0, 0.0, 3.0], device=env.device)
    tilt = torch.arange(256, device=env.device) % 2 == 1
    state[tilt, 3:7] = torch.tensor([0.7071, 0.7071, 0.0, 0.0], device=env.device)
    robot.write_root_state_to_sim(state)
    robot.write_joint_state_to_sim(robot.data.default_joint_pos, torch.zeros_like(robot.data.default_joint_vel))
    mass = robot.root_physx_view.get_masses().to(env.device)
    com_v = lambda: (robot.data.body_com_lin_vel_w * mass[..., None]).sum(1) / mass.sum(1)[:, None]
    zero = torch.zeros(256, 19, device=env.device)
    v0, steps = com_v().clone(), 10
    for _ in range(steps):
        env.step(zero)
    a = (com_v() - v0) / (steps * env.step_dt)
    spin = robot.data.root_ang_vel_w.norm(dim=1)
    err = (a[:, 2] + g).abs() / g
    ok = bool(err.max() < 0.01 and a[:, :2].abs().max() < 0.05 and spin.max() < 0.1)
    for name, m in (('3.72', g < 3.73), ('9.81', g > 9.80), ('between', (g >= 3.73) & (g <= 9.80))):
        print(f'CHECK gravity {name}: {int(m.sum())} robots, measured {-a[m, 2].mean():.3f}, largest error {100 * err[m].max():.2f} %, '
              f'spin {spin[m].max():.3f} rad/s', flush=True)
    want = ['left_hip_yaw', 'right_hip_yaw', 'torso', 'left_hip_roll', 'right_hip_roll', 'left_shoulder_pitch', 'right_shoulder_pitch',
            'left_hip_pitch', 'right_hip_pitch', 'left_shoulder_roll', 'right_shoulder_roll', 'left_knee', 'right_knee',
            'left_shoulder_yaw', 'right_shoulder_yaw', 'left_ankle', 'right_ankle', 'left_elbow', 'right_elbow']
    order = list(robot.joint_names) == want
    obs = env.observation_manager.compute()['policy'].shape[1]
    print(f'CHECK joint order {order}, observations {obs} (256), RESULT {"PASS" if ok and order and obs == 256 else "FAIL"}', flush=True)
    env.close()


def train():
    cfg, agent = (H1FinetuneEnvCfg2 if args.variant == 2 else H1FinetuneEnvCfg)(), H1FinetunePPOCfg()
    cfg.scene.num_envs = args.num_envs
    cfg.seed = agent.seed = args.seed
    agent.max_iterations = args.iterations
    env = RslRlVecEnvWrapper(ManagerBasedRLEnv(cfg), clip_actions=agent.clip_actions)
    os.makedirs(args.out, exist_ok=True)
    runner = OnPolicyRunner(env, agent.to_dict(), log_dir=args.out, device=agent.device)
    runner.load(args.resume)
    runner.current_learning_iteration = 0
    g = env.unwrapped.robot_gravity
    print(f'TRAIN {args.num_envs} robots, gravity 3.72: {int((g < 3.73).sum())}, 9.81: {int((g > 9.80).sum())} (scene {EARTH}), seed {args.seed}', flush=True)
    runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=True)
    env.close()


check() if args.check else train()
app.close()
