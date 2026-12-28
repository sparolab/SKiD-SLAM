"""SKID_AERIAL_ESCAPE_BY_TIME and SKID_AERIAL_COMMAND_LOG: off by default (then no parameter and no node), on only for the value on, refused without the
rim escape; the bridge's lines while the drone is stuck; the times printed at the end of a run; the lines of the command log. No ROS master.

    python3 -m pytest -p no:cacheprovider test_drone_escape_by_time.py   (in this folder)
"""
import json
import os
import subprocess
import sys
import types
import xml.etree.ElementTree as ET

import pytest
from roslaunch.substitution_args import resolve_args

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
ROS1 = os.path.join(HERE, '..', '..', '..')
SCRIPTS = os.path.join(ROS1, '..', 'scripts')
INCLUDE = os.path.join(HERE, '..', '..', 'launch', 'include')
SWITCH, LOG = 'SKID_AERIAL_ESCAPE_BY_TIME', 'SKID_AERIAL_COMMAND_LOG'
sys.path[:0] = [os.path.join(HERE, '..', '..', 'scripts', 'planner'), os.path.join(SCRIPTS, 'run', 'scene_runs'), os.path.join(ROS1, 'aerial', 'skid_aerial_control', 'scripts')]
import aerial_command_log  # noqa: E402
import stuck_times  # noqa: E402


def used(element, **env):
    saved = dict(os.environ)
    try:
        for k in (SWITCH, LOG):
            os.environ.pop(k, None)
        os.environ.update(env)
        return str(resolve_args(element.get('if'), context={'arg': {'log_dir': '/run', 'robot': 'robot3'}})).lower() == 'true'
    finally:
        os.environ.clear()
        os.environ.update(saved)


@pytest.mark.parametrize('path,tag,name,env', [
    (os.path.join(ROS1, 'aerial/skid_aerial_navigation/launch/navigation.launch'), 'param', 'escape_by_time_enabled', SWITCH),
    (os.path.join(INCLUDE, 'skid_robot.launch'), 'param', 'stuck_word', SWITCH),
    (os.path.join(INCLUDE, 'gbplanner_aerial.launch'), 'param', 'stuck_lines', SWITCH),
    (os.path.join(ROS1, 'aerial/skid_aerial_control/launch/tracker.launch'), 'node', 'aerial_command_log', LOG)])
def test_nothing_is_set_or_started_unless_the_switch_is_on(path, tag, name, env):
    element, = [e for e in ET.parse(path).getroot().iter(tag) if e.get('name') == name]
    assert not used(element) and not used(element, **{env: 'off'}) and used(element, **{env: 'on'})
    assert not used(element, **{LOG if env == SWITCH else SWITCH: 'on'})


@pytest.mark.parametrize('env,code,want', [
    ({}, 0, 'off off'), ({SWITCH: 'on', 'SKID_AERIAL_RIM_ESCAPE': 'on'}, 0, 'on off'), ({LOG: 'on'}, 0, 'off on'),
    ({SWITCH: 'on'}, 2, ''), ({SWITCH: 'on', 'SKID_AERIAL_RIM_ESCAPE': 'off'}, 2, ''), ({SWITCH: 'yes'}, 2, ''), ({LOG: '1'}, 2, '')])
def test_run_scene_checks_the_values(env, code, want):
    text = open(os.path.join(SCRIPTS, 'run_scene.sh')).read()
    a = text.index('case "${%s:=off}"' % SWITCH)
    b = text.index('esac', text.index('case "${%s:=off}"' % LOG)) + 4
    p = subprocess.run(['bash', '-c', text[a:b] + '\nprintenv %s %s | xargs' % (SWITCH, LOG)], env=dict(env, PATH=os.environ['PATH']), stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True)
    assert (p.returncode, p.stdout.strip()) == (code, want), p.stderr


def test_early_braking_is_refused_in_gazebo_and_unknown_to_its_drone():
    """SKID_AERIAL_EARLY_BRAKING belongs to the HERCULES simulator: run_scene.sh stops with it, and nothing the Gazebo drone runs reads it."""
    text = open(os.path.join(SCRIPTS, 'run_scene.sh')).read()
    a = text.index('case "${SKID_AERIAL_EARLY_BRAKING:=off}"')
    check = text[a:text.index('esac', a) + 4]
    end = text.index('# <<< scene environment\n')
    refusal = text[end:].split('\n')[1]                          # after the part that the HERCULES settings use too
    for value, both, block in (('off', 0, 0), ('on', 2, 0), ('maybe', 2, 2)):
        codes = [subprocess.run(['bash', '-c', c], env={'SKID_AERIAL_EARLY_BRAKING': value, 'PATH': os.environ['PATH']}, stderr=subprocess.DEVNULL).returncode
                 for c in (check + '\n' + refusal, check)]
        assert codes == [both, block], value
    for folder in (ROS1, os.path.join(ROS1, '..', 'envs', 'gazebo')):
        for root, _, names in os.walk(folder):
            for name in names:
                path = os.path.join(root, name)
                if name.endswith(('.py', '.cpp', '.h', '.launch', '.yaml', '.sh', '.env')) and not os.path.samefile(path, __file__):
                    assert 'EARLY_BRAKING' not in open(path, errors='replace').read(), path


def test_the_bridge_writes_a_line_every_five_seconds_while_stuck(monkeypatch):
    rospy = pytest.importorskip('rospy')
    pytest.importorskip('skid_aerial_navigation.msg')
    import gbplanner_aerial_bridge as bridge
    b, lines, now = bridge.AerialBridge.__new__(bridge.AerialBridge), [], [100.]
    b.event = lambda name, **f: lines.append((now[0], name, f))
    b.lock, b.min_agl = types.SimpleNamespace(__enter__=None), .8
    b.lock = __import__('threading').Lock()
    b.pose = b.pose_stamp = b.first_odom = None   # no odometry: the rest of the step does nothing, the line comes all the same
    b.path, b.cum, b.idx, b.path_seq = [], [], 0, 0
    b.status = types.SimpleNamespace(body_state=2, state='HOLD', reason='tracking_error_replan', ground_known=True, agl=2.7,
                                     body_position=types.SimpleNamespace(x=151.91, y=93.08, z=2.87))
    b.stuck, b.stuck_logged = False, None
    monkeypatch.setattr(rospy, 'Time', types.SimpleNamespace(now=lambda: rospy.rostime.Time.from_sec(now[0])))

    def go(seconds):
        for _ in range(int(seconds * 5)):
            now[0] += .2
            b.step()
    go(20)
    assert not lines
    b.on_stuck(types.SimpleNamespace(data=True))
    go(300)
    gaps = [q[0] - p[0] for p, q in zip(lines, lines[1:])]
    assert lines[0][0] < 120.5 and max(gaps) < 5.3 and 57 <= len(lines) <= 61
    assert {n for _, n, _ in lines} == {'start_blocked_body_state'} and all(f['stuck'] and f['body'] == [151.91, 93.08, 2.87] for _, _, f in lines)
    n = len(lines)
    b.on_stuck(types.SimpleNamespace(data=False))
    go(30)
    assert len(lines) == n


def events(folder, rows, end=1500):
    with open(str(folder) + '/robot3_aerial_events.jsonl', 'w') as f:
        f.writelines(json.dumps(dict(stamp=t, event=e, reason=r, goal_id=0, map_revision=1)) + '\n' for t, e, r in rows)
    with open(str(folder) + '/exit_reason.txt', 'w') as f:
        f.write('reason=STOP=%d s after the start\nlast_sim_time_s=%d\n' % (end, end))
    return stuck_times.report(str(folder))


WHY = 'body=151.91   93.08 2.87179;depth=0.165;attempts=10;last_reason=blocked_voxel_too_deep_in_body'


def test_the_end_of_the_run_names_every_time(tmp_path):
    assert events(tmp_path, [(5, 'goal_received', '')]) == []                          # switch off: nothing is said
    assert events(tmp_path, [(5, 'escape_by_time_on', '')]) == ['robot3: stuck 0 times, 0 s in all']
    out = events(tmp_path, [(5, 'escape_by_time_on', ''), (100, 'stuck', WHY), (130, 'stuck_end', 'duration=30'), (473, 'stuck', WHY)])
    assert out[0].startswith('THE RUN ENDED WHILE THE DRONE WAS STUCK, since 473 s, for 1027 s: robot3 at (151.91 93.08 2.87179), blocked 0.165 m deep')
    assert out[1].startswith('stuck from 100 to 130 s (30 s): robot3 at') and out[2] == 'robot3: stuck 2 times, 1057 s in all'


def test_the_command_log_keeps_what_was_sent():
    v = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)
    header = types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda: 12.34))
    point = types.SimpleNamespace(transforms=[types.SimpleNamespace(translation=v(1, 2, 3), rotation=types.SimpleNamespace(x=0, y=0, z=1, w=0))],
                                  velocities=[types.SimpleNamespace(linear=v(.6, 0, 0))], accelerations=[types.SimpleNamespace(linear=v(-.5, 0, 0))])
    s = json.loads(aerial_command_log.setpoint_row(types.SimpleNamespace(header=header, points=[point])))
    assert s['t'] == 12.34 and s['k'] == 'setpoint' and s['p'] == [1, 2, 3] and s['v'] == [.6, 0, 0] and s['a'] == [-.5, 0, 0] and abs(s['yaw'] - 3.14159) < 1e-4
    c = json.loads(aerial_command_log.command_row(types.SimpleNamespace(header=header, velocity=v(.1, .2, .3), acceleration=v(0, 0, 0), yaw_rate=.6)))
    assert c == dict(t=12.34, k='command', v=[.1, .2, .3], a=[0, 0, 0], yaw_rate=.6)
