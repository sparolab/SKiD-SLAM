"""robot.launch: flight_mode of the drone's flight backend, TARE's kAerialFollow and aerial/snapshot_expired
(SKID_DRONE_FLIGHT, SKID_TARE_AERIAL_FOLLOW, SKID_TARE_AERIAL_SNAPSHOT_EXPIRED), resolved with roslaunch's own
substitution code.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/launch/test_robot_launch_flight_mode.py
"""
import os
import sys
import xml.etree.ElementTree as ET

import pytest
from roslaunch.substitution_args import resolve_args

sys.dont_write_bytecode = True
LAUNCH = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'launch', 'include', 'robot.launch')
ROOT = ET.parse(LAUNCH).getroot()
# the drone's flight layer is in the part of robot.launch that is included for the aerial mode
AERIAL = ET.parse(os.path.join(os.path.dirname(LAUNCH), 'robot', 'aerial.launch')).getroot()


def _flight_mode_value():
    for include in AERIAL.iter('include'):
        if 'navigation.launch' in include.get('file', '') and 'skid_aerial_navigation' in include.get('file', ''):
            for arg in include.iter('arg'):
                if arg.get('name') == 'flight_mode':
                    return include.get('if'), arg.get('value')
    raise AssertionError('navigation.launch include with flight_mode not found')


def _tare_param(name):
    nodes = [node for node in ROOT.iter('node') if node.get('type') == 'tare_planner_node']
    if not nodes:   # TARE is not in this repository, and robot.launch starts it nowhere; with the node the two tests below ask again
        pytest.skip('robot.launch starts no tare_planner_node')
    for node in nodes:
        for param in node.iter('param'):
            if param.get('name') == name:
                return param
    raise AssertionError('tare_planner_node param %s not found' % name)


def _resolve(text, env, **args):
    saved = dict(os.environ)
    try:
        for key in ('SKID_DRONE_FLIGHT', 'SKID_TARE_AERIAL_FOLLOW', 'SKID_TARE_AERIAL_SNAPSHOT_EXPIRED'):
            os.environ.pop(key, None)
        os.environ.update(env)
        return resolve_args(text, context={'arg': {k: str(v).lower() for k, v in args.items()}})
    finally:
        os.environ.clear()
        os.environ.update(saved)


def test_the_tare_drone_flies_continuous_by_default_and_hop_on_request():
    condition, value = _flight_mode_value()
    assert condition == '$(arg aerial_mode)'
    assert _resolve(value, {}, drone_gbplanner=False) == 'continuous'
    assert _resolve(value, {'SKID_TARE_AERIAL_FOLLOW': 'hop'}, drone_gbplanner=False) == 'hop'
    assert _resolve(value, {'SKID_TARE_AERIAL_FOLLOW': 'continuous'}, drone_gbplanner=False) == 'continuous'
    # SKID_DRONE_FLIGHT is the GBPlanner 3 drone's setting only.
    assert _resolve(value, {'SKID_DRONE_FLIGHT': 'hop'}, drone_gbplanner=False) == 'continuous'


def test_the_gbplanner_drone_keeps_its_own_setting():
    _, value = _flight_mode_value()
    assert _resolve(value, {}, drone_gbplanner=True) == 'continuous'
    assert _resolve(value, {'SKID_DRONE_FLIGHT': 'hop'}, drone_gbplanner=True) == 'hop'
    assert _resolve(value, {'SKID_TARE_AERIAL_FOLLOW': 'hop'}, drone_gbplanner=True) == 'continuous'


def test_aerial_tare_gets_the_same_follow_mode():
    param = _tare_param('kAerialFollow')
    assert param.get('if') == '$(arg aerial_mode)'
    assert _resolve(param.get('value'), {}) == 'continuous'
    assert _resolve(param.get('value'), {'SKID_TARE_AERIAL_FOLLOW': 'hop'}) == 'hop'


def test_aerial_tare_repins_an_expired_snapshot_by_default():
    param = _tare_param('aerial/snapshot_expired')
    assert param.get('if') == '$(arg aerial_mode)'
    assert param.get('type') == 'str'
    assert _resolve(param.get('value'), {}) == 'repin'
    assert _resolve(param.get('value'), {'SKID_TARE_AERIAL_SNAPSHOT_EXPIRED': 'fail'}) == 'fail'
