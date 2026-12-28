#!/usr/bin/env python3
"""What roslaunch would start for a scene, written as sorted JSON: one file per run profile, to compare two versions of
the launch files (a cut into includes, a moved block) without a simulator.

    python3 resolve_dump.py <output folder> [profile ...]      # default: campus mine indoor tunnel campus_basic town city
    diff -r <folder before> <folder after>                     # empty: the same parameters and nodes

Per profile: the settings of exploration/configs/<profile>.env (scripts/run/load_profile.sh), then the part of
scripts/run_scene.sh between its "scene environment" marks, as envs/hercules/ros1/settings.sh uses it (for town and city
that file's hercules_settings itself, with the map's start poses); then the scene's launch file through roslaunch's own
loader with the arguments the run scripts give. Written: every parameter with its value, and per node its namespace,
name, package, type, args, remappings, environment, required, respawn, respawn_delay, launch_prefix, machine, output, cwd,
and the order of the nodes.
Needs roslaunch and every package the launch files name on ROS_PACKAGE_PATH; nothing is started (a `command=` parameter,
such as a robot description, is evaluated, as roslaunch does). Not the same as a run: values that run_scene.sh works
out after the marked part (ports, the run folder) are fixed names here.
"""
import json
import os
import subprocess
import sys

import roslaunch.config
import roslaunch.xmlloader

HERE = os.path.dirname(os.path.realpath(__file__))
EXPLORATION = os.path.realpath(os.path.join(HERE, '..', '..', '..', '..'))
HERC = os.path.join(EXPLORATION, 'envs', 'hercules', 'ros1')
PROFILES = ('campus', 'mine', 'indoor', 'tunnel', 'campus_basic', 'town', 'city')
LOG = '/tmp/resolve_dump/log'

# the marked part of run_scene.sh without the case that picks the Gazebo world and looks for its mesh
GAZEBO = r'''
set -u; cd "$ROOT"; source scripts/run/load_profile.sh; load_profile "configs/$1.env" >&2 || exit 2
block=$(python3 - scripts/run_scene.sh <<'PY'
import re, sys
s = open(sys.argv[1]).read()
a, b = s.index('# >>> scene environment'), s.index('# <<< scene environment')
s, n = re.subn(r'case "\$SKID_SCENE" in\n  mine\)\n.*?\nesac\n', '', s[a:b], count=1, flags=re.S)
assert n == 1 and 'SCENE_LAUNCH' not in s
print(s)
PY
) || exit 2
eval "$block" >&2 || exit 2
env -0
'''
HERCULES = r'''
set -u; cd "$ROOT"; source scripts/run/load_profile.sh; load_profile "configs/$1.env" >&2 || exit 2
export HERCULES_MAP=$HERCULES_SCENE_MAP
source envs/hercules/ros1/settings.sh; hercules_settings >&2 || exit 2
set -a; eval "$(python3 envs/hercules/ros1/checks/map_facts.py "envs/hercules/ros1/maps/$HERCULES_MAP.json" "envs/hercules/ros1/config/rf_$HERCULES_MAP.yaml")" || exit 2; set +a
env -0
'''


def settings(profile, script):
    out = subprocess.run(['bash', '-c', script, 'settings', profile], stdout=subprocess.PIPE, check=True,
                         env=dict(os.environ, ROOT=EXPLORATION)).stdout.decode()
    return dict(line.split('=', 1) for line in out.split('\0') if '=' in line)


def resolve(profile):
    base = dict(os.environ)
    is_hercules = 'SKID_SIMULATOR=hercules' in open(os.path.join(EXPLORATION, 'configs', profile + '.env')).read().split('\n')
    env = settings(profile, HERCULES if is_hercules else GAZEBO)
    os.environ.clear()
    os.environ.update(env)
    try:
        if is_hercules:
            name = env['HERCULES_MAP']
            launch = os.path.join(HERC, 'launch', 'hercules_three.launch')
            argv = ['log_dir:=' + LOG, 'task_time_limit_s:=10000', 'task_distance_limit_m:=10000',
                    'map:=' + os.path.join(HERC, 'maps', name + '.json'), 'fence:=' + os.path.join(HERC, 'config', 'fence_%s.yaml' % name),
                    'rf_config:=' + os.path.join(HERC, 'config', 'rf_%s.yaml' % name), 'scenario:=' + env['SKID_SCENE'], 'goal_test:=false']
        else:
            launch = os.path.join(EXPLORATION, 'envs', 'gazebo', 'ros1', 'launch', env['SKID_SCENE'] + '_three.launch')
            argv = ['log_dir:=' + LOG, 'task_time_limit_s:=180', 'task_distance_limit_m:=150', 'gazebo_gui:=false',
                    'single_rviz:=false', 'gazebo_seed:=%d' % int(env.get('SKID_GAZEBO_SEED', '103'), 10)]
        config = roslaunch.config.ROSLaunchConfig()
        roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(launch, config, verbose=False, argv=argv)
        if config.config_errors:
            raise RuntimeError('%s: %s' % (profile, config.config_errors))
    finally:
        os.environ.clear()
        os.environ.update(base)
    nodes = [dict(namespace=n.namespace, name=n.name, package=n.package, type=n.type, args=n.args,
                  remap_args=[list(r) for r in n.remap_args], env_args=[list(e) for e in n.env_args], required=n.required,
                  respawn=n.respawn, respawn_delay=n.respawn_delay, launch_prefix=n.launch_prefix, output=n.output, cwd=n.cwd,
                  machine=n.machine_name) for n in config.nodes + config.tests]
    return {'launch': os.path.relpath(launch, EXPLORATION), 'argv': argv,
            'settings': {k: v for k, v in sorted(env.items()) if k.startswith(('SKID_', 'HERCULES_'))},
            'params': {k: v.value for k, v in config.params.items()},
            'clear_params': sorted(config.clear_params),
            'executables': [[e.command, list(e.args), e.phase] for e in config.executables],
            'node_order': [n['namespace'] + (n['name'] or '') for n in nodes],   # the order the launch files name them in
            'nodes': sorted(nodes, key=lambda n: (n['namespace'], n['name'] or '', n['package'], n['type']))}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out, profiles = sys.argv[1], sys.argv[2:] or PROFILES
    os.makedirs(out, exist_ok=True)
    for profile in profiles:
        result = resolve(profile)
        with open(os.path.join(out, profile + '.json'), 'w') as f:
            json.dump(result, f, indent=1, sort_keys=True, default=repr)
            f.write('\n')
        print('%s: %d parameters, %d nodes' % (profile, len(result['params']), len(result['nodes'])))


if __name__ == '__main__':
    main()
