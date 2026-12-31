#!/usr/bin/env python3
"""The non-mapping modes of `roslaunch skid_slam run.launch mode:=...` (a required node of that launch).

  run_mode.py invalid <mode>      print one line naming the valid modes, exit 2
  run_mode.py exploration ...     SKiD-SLAM++ exploration on the caller's ROS master: checks, then
                                  exploration/scripts/run/run_profile.sh -> run_scene.sh in its own session; SIGINT /
                                  SIGTERM / SIGHUP are forwarded to it and its cleanup is awaited.

Standard library only (no rospy, no exploration package): a mapping-only build of skid_slam needs nothing else.
The exploration stack itself (its catkin workspace, KISS-IMU, tbai) is looked for at run time,
and a missing part is reported in one line with its setup command.
"""
import argparse
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.parse
import xmlrpc.client

MODES = ('mapping', 'exploration')
HERCULES_SCENES = ('town', 'city')   # run in the HERCULES simulator
SCENES = ('campus', 'mine', 'indoor', 'tunnel') + HERCULES_SCENES   # config:=<scene>
TAG = 'skid_slam run.launch'
# exploration:=<method>: the planner of the ground robots. A method other than skidpp is a baseline (exploration/baselines/);
# its settings are the profile exploration/configs/<scene>_<suffix>.env, or the scene's own profile under the overlay
# exploration/baselines/methods/<suffix>.env; its packages must be in the built workspace.
METHODS = {'skidpp': ('', ()), 'mtare': ('mtare', ('skid_tare', 'skid_mtare')),
           'mui_tare': ('muitare', ('skid_tare', 'skid_muitare')), 'mgg': ('mgg', ('skid_mgg',)),
           'heha': ('heha', ('skid_heha',))}


def last_word(line):
    """Print `line` once more after the roslaunch that started this node has finished.

    roslaunch prints its own shutdown lines after a required node exits, which pushes the reason out of sight.
    A detached child waits for roslaunch (this process's parent) to end, at most 60 s, then writes the line to
    the same terminal, so the reason is the last thing on the screen. Not under roslaunch: nothing to do.
    """
    launcher = os.getppid()
    try:
        with open('/proc/%d/cmdline' % launcher, 'rb') as f:
            if b'roslaunch' not in f.read():
                return
    except OSError:
        return
    if os.fork():
        return
    try:
        os.setsid()
        for _ in range(600):
            try:
                os.kill(launcher, 0)
            except OSError:
                break
            time.sleep(0.1)
        time.sleep(0.2)
        sys.stderr.write('\n%s\n' % line)
        sys.stderr.flush()
    finally:
        os._exit(0)


def fail(message, code=2):
    line = '%s: %s' % (TAG, message)
    print(line, file=sys.stderr, flush=True)
    last_word(line)
    sys.exit(code)


def note(message):
    print('%s: %s' % (TAG, message), flush=True)


def exploration_dir(given):
    """exploration/ of the repository this file belongs to (the package is ros1/, linked into the workspace)."""
    path = given or os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))),
                                 'exploration')
    if not os.path.isfile(os.path.join(path, 'scripts', 'run', 'run_profile.sh')):
        fail('mode:=exploration: no exploration stack at %s (branch without exploration/, or an installed copy of '
             'skid_slam). Use the SKiD-SLAM repository on its exploration branch, or pass '
             'exploration_dir:=<repository>/exploration' % path)
    return path


def master_port():
    uri = os.environ.get('ROS_MASTER_URI', '')
    try:
        port = urllib.parse.urlparse(uri).port
    except ValueError:
        port = None
    if not port:
        fail('mode:=exploration: no port in ROS_MASTER_URI=%r' % uri)
    # run_scene.sh talks to 127.0.0.1: the master must be the one on this machine, on that port.
    try:
        transport = xmlrpc.client.Transport()
        with xmlrpc.client.ServerProxy(uri, transport=transport) as there, \
                xmlrpc.client.ServerProxy('http://127.0.0.1:%d' % port) as here:
            if there.getPid('/skid_run_mode')[2] != here.getPid('/skid_run_mode')[2]:
                raise OSError('another master answers on 127.0.0.1:%d' % port)
    except (OSError, xmlrpc.client.Error, IndexError) as exc:
        fail('mode:=exploration: the ROS master (%s) must run on this machine and answer on 127.0.0.1:%d (%s). '
             'Exploration runs on one machine, inside the skid-slam:exploration image.' % (uri, port, exc))
    return port


def pair_status(root, method, scene):
    """(status, reason) of a method in a scene from baselines/scenes.txt; ('', '') = no line: never checked."""
    path = os.path.join(root, 'baselines', 'scenes.txt')
    if os.path.isfile(path):
        with open(path) as f:
            for line in f:
                words = line.split(None, 3)
                if len(words) >= 3 and not line.startswith('#') and words[0] == method and words[1] == scene:
                    return words[2], (words[3].strip() if len(words) > 3 else '')
    return '', ''


def method_profile(config, method, root, built=None):
    """What exploration:=<method> selects for config:=<config>: (run profile, method overlay, warning). Names only, no
    value. skidpp (and no method at all) is the scene's own profile. A baseline is the profile <scene>_<suffix>.env where
    there is one (campus), else the scene's own profile read under the method's overlay baselines/methods/<suffix>.env;
    baselines/scenes.txt says which pairs are refused and which have been run. `built(package)` says whether a package
    is in the workspace."""
    if not method:
        return config, '', ''
    if method not in METHODS:
        fail('mode:=exploration: no exploration:=%s. Methods: %s (skidpp is this stack\'s own and the default)'
             % (method, ', '.join(METHODS)))
    suffix, packages = METHODS[method]
    configs = os.path.join(root, 'configs')
    named = [m for m, (s, _) in METHODS.items() if s and config.endswith('_' + s)]
    if named and named[0] != method:   # config:=campus_mtare names its method already
        fail('mode:=exploration: config:=%s is the profile of exploration:=%s, not of exploration:=%s. Give the '
             'scene (config:=%s) and the method, or the profile alone.'
             % (config, named[0], method, config[:-len(METHODS[named[0]][0]) - 1]))
    if not suffix:
        return config, '', ''
    scene = config[:-len(suffix) - 1] if named else config
    status, reason = pair_status(root, method, scene)
    if status == 'refused':
        fail('mode:=exploration: exploration:=%s does not run in config:=%s: %s (exploration/baselines/scenes.txt).'
             % (method, scene, reason))
    own = scene + '_' + suffix
    overlay = ''
    if not os.path.isfile(os.path.join(configs, own + '.env')):
        if scene not in SCENES or not os.path.isfile(os.path.join(configs, scene + '.env')):
            fail('mode:=exploration: exploration:=%s needs a scene, and config:=%s is not one. Scenes: %s'
                 % (method, config, ', '.join(SCENES)))
        if not os.path.isfile(os.path.join(root, 'baselines', 'methods', suffix + '.env')):
            fail('mode:=exploration: exploration:=%s has no overlay %s' % (method, os.path.join(root, 'baselines', 'methods', suffix + '.env')))
        own, overlay = scene, suffix
    missing = [p for p in packages if built is not None and not built(p)]
    if missing:
        fail('mode:=exploration: exploration:=%s needs %s in the built workspace, and %s not there. Once, with the '
             'workspace as SKIDPP_WS: bash exploration/baselines/setup_baselines.sh %s, then build it '
             '(exploration/baselines/README.md).'
             % (method, ' and '.join(packages), ' and '.join(missing) + (' is' if len(missing) == 1 else ' are'),
                suffix))
    warning = ''
    if status == 'earlier':
        warning = ('exploration:=%s in config:=%s has run on an earlier version of the environment, not yet on this one (%s)'
                   % (method, scene, reason))
    elif status != 'run':
        warning = ('exploration:=%s has not yet been run in config:=%s: no start of this pair has been checked. Its '
                   'settings are the scene\'s own profile under exploration/baselines/methods/%s.env' % (method, scene, suffix))
    return own, overlay, warning


def package_built(package):
    """Whether a catkin package is in the workspace the run uses (SKID_WS, as run_scene.sh) or on this shell's path."""
    ws = os.environ.get('SKID_WS') or '/skidpp_ws'
    if os.path.isdir(os.path.join(ws, 'devel', 'share', package)) or os.path.isdir(os.path.join(ws, 'devel', '.private', package)):
        return True
    try:
        return subprocess.call(['rospack', 'find', package], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0
    except OSError:
        return False


def profile_values(path):
    """NAME=VALUE and NAME?=VALUE lines of a run profile; the environment wins over ?= (as scripts/run/load_profile.sh)."""
    values = {}
    with open(path) as lines:
        for line in lines:
            name, given, value = line.rstrip('\n').partition('=')
            if given and not name.startswith('#'):
                soft = name.endswith('?')
                name = name.rstrip('?')
                values[name] = os.environ.get(name) or value if soft else value
    return values


def hercules_simulator_answers(port):
    try:
        socket.create_connection(('127.0.0.1', port), timeout=2).close()
        return True
    except OSError:
        return False


def hercules_command(args, root, values, env, overlay=''):
    """The run of a profile with SKID_SIMULATOR=hercules: its simulator runs outside this container, in an image of its
    own, and is started on the host (./skid run <scene>). Here the stack only connects to it."""
    port = int(os.environ.get('HERCULES_PORT') or 41451)
    if not hercules_simulator_answers(port):
        fail('mode:=exploration config:=%s: no HERCULES simulator answers on 127.0.0.1:%d. It runs in an image of its own. '
             'On the host, this one command starts it and the stack: ./skid run %s' % (args.config, port, args.config))
    if args.seed and not os.environ.get('HERCULES_STARTED_BY_HOST'):
        fail('mode:=exploration config:=%s: seed:= belongs to the simulator, which runs already. Give it on the host: '
             './skid run %s --seed %s' % (args.config, args.config, args.seed))
    home = os.path.join(root, 'envs', 'hercules', 'ros1')
    env['MAP'] = os.path.join(home, 'maps', values['HERCULES_SCENE_MAP'] + '.json')
    env['STOP'] = args.stop or values['SKID_STOP_S']
    env['HERCULES_DRONE_REGISTRATION_FULL_VIEW'] = values['HERCULES_DRONE_REGISTRATION_FULL_VIEW']
    env.pop('HERCULES_METHOD', None)   # a baseline comes with exploration:=<method> only
    if overlay:
        env['HERCULES_METHOD'] = overlay
    return ['bash', os.path.join(home, 'run_hercules.sh')], env['STOP']


def exploration(args):
    root = exploration_dir(args.exploration_dir)
    if args.rerun and args.rerun.lower() not in ('true', 'false', '1', '0'):
        fail('mode:=exploration: rerun:=%s must be true or false' % args.rerun)
    for name, value in (('stop', args.stop), ('seed', args.seed)):
        if value and not value.isdigit():
            fail('mode:=exploration: %s:=%s must be a non-negative integer (simulation seconds / Gazebo seed)'
                 % (name, value))
    configs = os.path.join(root, 'configs')

    if args.config == 'campus_flow':
        note('config:=campus_flow is now called campus')
        args.config = 'campus'

    # exploration:=<method> only selects a profile; from here on the run is the one of config:=<that profile>.
    selected, overlay, warning = method_profile(args.config, args.exploration, root, package_built)
    if selected != args.config or overlay:
        note('exploration:=%s with config:=%s is the run profile %s%s' % (args.exploration, args.config, selected, ' under the method overlay baselines/methods/%s.env' % overlay if overlay else ''))
        args.config = selected
    if warning:
        note('WARNING: ' + warning)

    def is_profile(path):  # a run profile names its scene; flow.env and skidpp.env are what the profiles are built on
        with open(path) as f:
            lines = f.read().split('\n')
        return any(line.startswith('PROFILE_BASE=') for line in lines) or (
            any(line.startswith('SKID_CONFIG=') for line in lines)
            and any(line.startswith(('SKID_SCENE=', 'SKID_SIMULATOR=')) for line in lines))

    profile = os.path.join(configs, args.config + '.env')
    if not os.path.isfile(profile) or not is_profile(profile):
        known = sorted(f[:-4] for f in os.listdir(configs) if f.endswith('.env') and is_profile(os.path.join(configs, f)))
        fail('mode:=exploration: no scene config:=%s%s. Scenes: %s. Run profiles in %s: %s'
             % (args.config, ' (%s.env is what the profiles are built on)' % args.config if os.path.isfile(profile) else '',
                ', '.join(SCENES), configs, ' '.join(known) or 'none'))
    if args.rviz.lower() in ('true', '1'):
        note('rviz:=true is not available in mode:=exploration: the run is headless by design '
             'and the repository has no RViz layout for the exploration fleet yet. The run '
             'continues without RViz; its viewer is Rerun (rerun:=true records <run directory>/skid.rrd). It uses this ROS master (%s), so RViz, rostopic or Rerun started by you '
             'after /use_sim_time appears see every topic.' % os.environ.get('ROS_MASTER_URI', ''))
    port = master_port()
    guard = os.path.join(root, 'scripts', 'run', 'scene_runs', 'runtime_guard.py')
    allow = [args.node_name] if args.node_name else []
    # Fresh master: only what the caller's roslaunch set. Leftovers of an earlier run are refused here, before
    # anything is started (run_scene.sh repeats the check).
    if subprocess.call([sys.executable, guard, 'fresh-master', 'http://127.0.0.1:%d' % port] + allow) != 0:
        sys.exit(2)

    env = dict(os.environ)
    env['SKID_MASTER_PORT'] = str(port)
    if allow:
        env['SKID_MASTER_ALLOW'] = ' '.join(allow)
    if args.output:
        env['SKID_OUTPUTS'] = args.output
    # rerun:=true|false: the Rerun recording of the run (the profile's SKID_RERUN?= default when not given).
    if args.rerun:
        env['SKID_RERUN'] = 'true' if args.rerun.lower() in ('true', '1') else 'false'
    # roslaunch's per-node variables must not leak into the run's own roslaunch.
    for name in ('ROS_NAMESPACE', 'ROS_LOG_FILENAME'):
        env.pop(name, None)
    values = profile_values(profile)   # stop:= and seed:= win over the scene's SKID_STOP_S and SKID_SEED
    if values.get('SKID_SIMULATOR') == 'hercules':
        command, stop = hercules_command(args, root, values, env, overlay)
    else:
        stop = args.stop or values.get('SKID_STOP_S') or '1000'
        args.seed = args.seed or values.get('SKID_SEED', '')
        command = ['bash', os.path.join(root, 'scripts', 'run', 'run_profile.sh'), args.config, stop, args.seed, args.config]
        if overlay:   # the run's name says both; the profile is the scene's, read under the overlay
            command = command[:2] + [args.config + '_' + overlay, stop, args.seed, args.config, overlay]
    note('exploration: profile %s, stop %s s, seed %s, rerun %s, outputs %s, ROS master port %d (shared with this '
         'roslaunch)' % (args.config, stop, args.seed or ("of the running simulator" if values.get('SKID_SIMULATOR') == 'hercules' else 'default'), env.get('SKID_RERUN', 'profile default'),
                         env.get('SKID_OUTPUTS', '/skidpp_outputs'), port))

    # Own session: the run is stopped by its own cleanup (run_scene.sh's EXIT trap, which stops exactly the
    # processes carrying its SKID_SCENE_RUN_ID), never by the terminal's or roslaunch's signals directly.
    child = subprocess.Popen(command, env=env, stdin=subprocess.DEVNULL, start_new_session=True)
    forwarded = []

    def forward(signum, _frame):
        # Once is enough: run_scene.sh ignores further signals while it cleans up. Only run_scene.sh itself is
        # signalled (run_profile.sh exec's it, so it is this child): its trap runs when its current `sleep 5` ends,
        # and its cleanup stops the run's processes. Its process group is left alone: the group also holds the
        # shared headless X server (Xvfb :98), which other runs in the same container may be using.
        if forwarded:
            return
        forwarded.append(signum)
        note('%s: stopping the exploration run and waiting for its cleanup (up to ~45 s)'
             % signal.Signals(signum).name)
        try:
            os.kill(child.pid, signum)
        except ProcessLookupError:
            pass

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, forward)
    code = child.wait()
    if code < 0:
        code = 128 - code
    note('exploration run ended (exit code %d)' % code)
    if code not in (0, 129, 130, 143):
        last_word('%s: the exploration run did not finish (exit code %d): the reason is the last line above that '
                  'starts with "run_profile:" or comes from run_scene.sh' % (TAG, code))
    return code


def main():
    # roslaunch appends __name:=... and __log:=...
    node_name = ''
    argv = []
    for arg in sys.argv[1:]:
        if arg.startswith('__name:='):
            ns = os.environ.get('ROS_NAMESPACE', '/').rstrip('/')
            node_name = ns + '/' + arg[len('__name:='):]
        elif not arg.startswith('__'):
            argv.append(arg)
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    invalid = commands.add_parser('invalid')
    invalid.add_argument('mode', nargs='?', default='')
    run = commands.add_parser('exploration')
    run.add_argument('--config', default='campus')
    run.add_argument('--exploration', default='')
    run.add_argument('--stop', default='')
    run.add_argument('--seed', default='')
    run.add_argument('--output', default='')
    run.add_argument('--rviz', default='false')
    run.add_argument('--rerun', default='')
    run.add_argument('--exploration-dir', default='')
    args = parser.parse_args(argv)
    args.node_name = node_name
    if args.command == 'invalid':
        fail("unknown mode:=%s (use mode:=%s)" % (args.mode, ' or mode:='.join(MODES)))
    return exploration(args)


if __name__ == '__main__':
    sys.exit(main())
