"""SKID_DRONE_NEARBY_GROUND: off by default (then the flight layer gets no parameter and works as before), on only for the value on, and given
in one place: the bridge and the arrival level follow what the flight layer says. SKID_AERIAL_BELOW_BAND_MAX_DEFICIT: empty unless set, so that the
flight layer can choose the longest climb by its lower limit; a value given for a run wins. No ROS master.

    python3 -m pytest -p no:cacheprovider test_drone_nearby_ground_switch.py   (in this folder)
"""
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from launch_eval import elements  # noqa: E402

ROS1 = os.path.join(HERE, '..', '..', '..')
NAVIGATION = os.path.join(ROS1, 'aerial', 'skid_aerial_navigation', 'launch', 'navigation.launch')
SCRIPTS = os.path.join(ROS1, '..', 'scripts')
SWITCH, CLIMB = 'SKID_DRONE_NEARBY_GROUND', 'SKID_AERIAL_BELOW_BAND_MAX_DEFICIT'


def flight_layer(**env):
    """name -> value of the parameters that navigation.launch sets on the flight layer in this environment."""
    return {a['name']: a['value'] for where, a in elements(NAVIGATION, {'robot': 'robot3', 'log_dir': '/run'}, env) if '/param[' in where}


def run_scene(**env):
    """The drone's block of run_scene.sh alone: its exit code and what it exports of the two options."""
    text = open(os.path.join(SCRIPTS, 'run_scene.sh')).read()
    block = text[text.index('case "${SKID_DRONE_GROUND_CAP:=off}"'):text.index('export %s\n' % CLIMB)] + 'export %s\n' % CLIMB
    p = subprocess.run(['bash', '-c', block + 'printenv %s; printenv %s' % (SWITCH, CLIMB)], env=dict(env, PATH=os.environ['PATH']),
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    return p.returncode, (p.stdout.splitlines() if not p.returncode else p.stderr)


def test_the_flight_layer_gets_the_switch_only_when_it_is_on():
    assert 'nearby_ground' not in flight_layer()
    assert 'nearby_ground' not in flight_layer(**{SWITCH: 'off'})
    assert flight_layer(**{SWITCH: 'on'})['nearby_ground'] == 'true'
    for other in ('SKID_DRONE_GROUND_CAP_STALE', 'SKID_AERIAL_BELOW_BAND_CLIMB', 'SKID_AERIAL_INFLIGHT_HEIGHT'):
        assert 'nearby_ground' not in flight_layer(**{other: 'on'})
    off, on = flight_layer(), flight_layer(**{SWITCH: 'on'})
    assert {k: v for k, v in on.items() if k != 'nearby_ground'} == off      # nothing else changes with it


def test_the_longest_climb_is_set_only_when_a_run_asks_for_one():
    assert 'below_band_climb_maximum_deficit' not in flight_layer()
    assert 'below_band_climb_maximum_deficit' not in flight_layer(**{CLIMB: ''})      # as run_scene.sh exports it
    for switch in ('off', 'on'):
        assert float(flight_layer(**{CLIMB: '0.4', SWITCH: switch})['below_band_climb_maximum_deficit']) == 0.4


@pytest.mark.parametrize('env,code,want', [
    ({}, 0, ['off', '']), ({SWITCH: 'off'}, 0, ['off', '']), ({SWITCH: 'on'}, 0, ['on', '']), ({SWITCH: 'on', CLIMB: '1.2'}, 0, ['on', '1.2']),
    ({CLIMB: '.6'}, 0, ['off', '.6']), ({SWITCH: 'yes'}, 2, SWITCH), ({SWITCH: '1'}, 2, SWITCH), ({CLIMB: '60cm'}, 2, CLIMB), ({CLIMB: '-1'}, 2, CLIMB)])
def test_run_scene_checks_both_values(env, code, want):
    got = run_scene(**env)
    assert got[0] == code and (got[1] == want if not code else want in got[1])


def test_the_switch_is_documented_and_known():
    assert re.search(r'^# %s=on\|off' % SWITCH, open(os.path.join(SCRIPTS, 'run_scene.sh')).read(), re.M)
    assert SWITCH in open(os.path.join(SCRIPTS, '..', 'configs', 'known_options.txt')).read().split()
    guide = open(os.path.join(SCRIPTS, '..', 'docs', 'GUIDE_config.md')).read()
    assert re.search(r'^\| `%s` ' % SWITCH, guide, re.M)


def test_it_is_given_in_one_place():
    """The heights of the bridge, the arrival level and the planner come from the flight layer's messages: a second switch could differ from it."""
    for folder in ('skid_exploration', 'skid_rendezvous', os.path.join('aerial', 'skid_aerial_control')):
        for root, _, names in os.walk(os.path.join(ROS1, folder)):
            for name in names:
                path = os.path.join(root, name)
                if name.endswith('.launch'):
                    assert not [e for e in ET.parse(path).getroot().iter() for v in e.attrib.values() if SWITCH in v], path
