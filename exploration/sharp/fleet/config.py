#!/usr/bin/env python3
"""Run and robot configuration, the same for every environment.

Every environment folder has
  config/run.yaml             run options (scene, robot, fleet, planner, odometry, skid, ...): the defaults
  config/robots/<robot>.yaml  what depends on the robot: shared-node parameters (`nodes:`) and overrides of the
                              component settings (`config:`, keyed by their path under config/)

Run options, last one wins: config/run.yaml < the file in $CONFIG < environment variables (upper case: FLEET=3).
Component settings: the file under config/ < scene overrides (MarsLab) < the robot's `config:` entry for that file.

Shell (the scripts):  eval "$(python3 sharp/fleet/config.py shell <env dir>)"   -> export SCENE=... ROBOT=... FLEET=...
                        and the robot's `model:` / `eval:` entries as ROBOT_MODEL_<KEY>, ROBOT_EVAL_<KEY>
                      python3 sharp/fleet/config.py dump <env dir> OUT.yaml      -> the run options + the robot file, as used
                      python3 sharp/fleet/config.py file <env dir> <robot> <rel> -> path of config/<rel> with the robot's
                        overrides (for settings passed to a launch file as a path, e.g. SKiD-SLAM's)
Launch files:         from config import Robot; R = Robot(env_dir, name)
                      R.node('follower', {'cmd_topic': ...})   shared-node parameters: robot's nodes.follower + extras
                      R.file('fastlio/fast_lio_gazebo.yaml')   path of the settings with the robot's overrides merged
"""
import os
import shlex
import sys
import tempfile

import yaml


def deep_merge(base, over):
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            out[k] = deep_merge(base[k], v) if k in base else v
        return out
    return over


def _load(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def run_options(env_dir, environ=os.environ):
    """config/run.yaml, then $CONFIG (relative to the environment folder or absolute), then environment variables."""
    opts = _load(os.path.join(env_dir, 'config', 'run.yaml'))
    extra = environ.get('CONFIG')
    if extra:
        path = extra if os.path.isabs(extra) else os.path.join(env_dir, extra)
        if not os.path.exists(path) and os.path.exists(extra):
            path = extra
        for k, v in _load(path).items():
            if k not in opts:
                raise SystemExit(f'{path}: unknown option {k!r} (options: {", ".join(opts)})')
            opts[k] = v
    for k in opts:
        if k.upper() in environ and environ[k.upper()] != '':
            opts[k] = environ[k.upper()]
    robot = str(opts.get('robot', ''))
    if robot and not os.path.exists(os.path.join(env_dir, 'config', 'robots', robot + '.yaml')):
        have = sorted(f[:-5] for f in os.listdir(os.path.join(env_dir, 'config', 'robots')) if f.endswith('.yaml'))
        raise SystemExit(f'unknown robot {robot!r} (config/robots/: {", ".join(have)})')
    return opts


def fleet_robots(env_dir, opts):
    """Robot of every fleet member: `fleet_robots` ("perseverance,h1,h1", robot 1 first), or `robot` x `fleet`."""
    names = [r.strip() for r in str(opts.get('fleet_robots') or '').split(',') if r.strip()]
    if not names:
        return [str(opts['robot'])] * int(opts['fleet'])
    for r in names:
        Robot(env_dir, r)   # raises for an unknown robot
    return names


def _shell_value(v):
    if isinstance(v, bool):
        return '1' if v else '0'
    if isinstance(v, (list, tuple)):
        return ' '.join(str(x) for x in v)
    return str(v)


class Robot:
    def __init__(self, env_dir, name):
        self.env_dir = env_dir
        self.name = name
        self.path = os.path.join(env_dir, 'config', 'robots', name + '.yaml')
        if not os.path.exists(self.path):
            raise RuntimeError(f'unknown robot {name!r}: no {self.path}')
        self.data = _load(self.path)
        if 'base' in self.data:   # a variant: `base: <robot>` + what differs
            self.data = deep_merge(Robot(env_dir, self.data.pop('base')).data, self.data)

    def get(self, key, default=None):
        return self.data.get(key, default)

    def node(self, name, extra=None):
        """Parameters of a shared node (sharp/fleet/nodes/<name>.py) for this robot, plus `extra` (topics etc.)."""
        p = dict(self.data.get('nodes', {}).get(name, {}) or {})
        p.update(extra or {})
        return p

    def file(self, rel, *layers):
        """config/<rel> with the override dicts in `layers` (e.g. a scene's) and then the robot's merged over it.
        ROS 2 parameter files get the overrides under every node's ros__parameters; other YAML files at the top."""
        base_path = os.path.join(self.env_dir, 'config', rel)
        overs = [o for o in list(layers) + [self.data.get('config', {}).get(rel)] if o]
        if not overs:
            return base_path
        base = _load(base_path)
        ros_nodes = [k for k, v in base.items() if isinstance(v, dict) and 'ros__parameters' in v]
        for o in overs:
            if ros_nodes:
                for k in ros_nodes:
                    base[k]['ros__parameters'] = deep_merge(base[k]['ros__parameters'], o)
            else:
                base = deep_merge(base, o)
        out_dir = os.path.join(tempfile.gettempdir(), 'skidsharp_config')
        os.makedirs(out_dir, exist_ok=True)
        out = os.path.join(out_dir, f'{os.path.basename(self.env_dir)}_{self.name}_{rel.replace("/", "_")}')
        with open(out, 'w') as f:
            yaml.safe_dump(base, f, sort_keys=False)
        return out


def main(argv):
    if len(argv) < 3 or argv[1] not in ('shell', 'dump', 'file'):
        raise SystemExit(__doc__)
    env_dir = os.path.abspath(argv[2])
    if argv[1] == 'file':
        print(Robot(env_dir, argv[3]).file(argv[4]))
        return
    opts = run_options(env_dir)
    members = fleet_robots(env_dir, opts)
    if 'fleet_robots' in opts:   # a list sets the fleet size and the first robot
        opts.update(fleet=len(members), robot=members[0], fleet_robots=','.join(members))
    if argv[1] == 'shell':
        for k, v in opts.items():
            print(f'export {k.upper()}={shlex.quote(_shell_value(v))}')
        robot = Robot(env_dir, str(opts['robot']))
        for section in ('model', 'eval'):
            for k, v in (robot.get(section) or {}).items():
                if isinstance(v, dict):   # nested entries (e.g. profile_overrides) are read by the scripts from the file
                    continue
                print(f'export ROBOT_{section.upper()}_{k.upper()}={shlex.quote(_shell_value(v))}')
    else:
        out = {'run': opts, 'robot': Robot(env_dir, str(opts['robot'])).data}
        if len(set(members)) > 1:
            out['robots'] = {r: Robot(env_dir, r).data for r in dict.fromkeys(members)}
        with open(argv[3], 'w') as f:
            yaml.safe_dump(out, f, sort_keys=False)


if __name__ == '__main__':
    main(sys.argv)
