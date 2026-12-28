"""The three drone switches for a body below the height band (a recorded run): each is off by default and on only
for the value on, resolved with roslaunch's own substitution code, and run_scene.sh / the run profile configs/campus.env know them.

    python3 -m pytest -p no:cacheprovider test_drone_below_band_switches.py   (in this folder)
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

import pytest
from roslaunch.substitution_args import resolve_args

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
ROS1 = os.path.join(HERE, '..', '..', '..')
NAVIGATION = os.path.join(ROS1, 'aerial', 'skid_aerial_navigation', 'launch', 'navigation.launch')
BRIDGE = os.path.join(HERE, '..', '..', 'launch', 'include', 'gbplanner_aerial.launch')
SCRIPTS = os.path.join(ROS1, '..', 'scripts')
SWITCHES = [(NAVIGATION, 'below_band_climb_enabled', 'SKID_AERIAL_BELOW_BAND_CLIMB'),
            (NAVIGATION, 'inflight_height_check_enabled', 'SKID_AERIAL_INFLIGHT_HEIGHT'),
            (BRIDGE, 'ground_cap_stale', 'SKID_DRONE_GROUND_CAP_STALE')]


def _param(path, name):
    for param in ET.parse(path).getroot().iter('param'):
        if param.get('name') == name:
            return param.get('value')
    raise AssertionError('%s: param %s not found' % (path, name))


def _resolve(text, env):
    saved = dict(os.environ)
    try:
        for _, _, key in SWITCHES:
            os.environ.pop(key, None)
        os.environ.pop('SKID_AERIAL_BELOW_BAND_MAX_DEFICIT', None)
        os.environ.update(env)
        return resolve_args(text)
    finally:
        os.environ.clear()
        os.environ.update(saved)


@pytest.mark.parametrize('path,name,env', SWITCHES)
def test_each_switch_is_off_by_default_and_on_only_for_on(path, name, env):
    value = _param(path, name)
    assert _resolve(value, {}) in (False, 'False')
    assert _resolve(value, {env: 'off'}) in (False, 'False')
    assert _resolve(value, {env: 'on'}) in (True, 'True')
    for other in (e for _, _, e in SWITCHES if e != env):                    # separate switches
        assert _resolve(value, {other: 'on'}) in (False, 'False')


def test_the_permitted_deficit_is_0_6_m_unless_set():
    value = _param(NAVIGATION, 'below_band_climb_maximum_deficit')
    assert float(_resolve(value, {})) == 0.6
    assert float(_resolve(value, {'SKID_AERIAL_BELOW_BAND_MAX_DEFICIT': '0.4'})) == 0.4


@pytest.mark.parametrize('env', [e for _, _, e in SWITCHES])
def test_the_run_scripts_know_each_switch(env):
    scene = open(os.path.join(SCRIPTS, 'run_scene.sh')).read()
    assert re.search(r'^# %s=on\|off' % env, scene, re.M)                    # documented
    assert re.search(r'^for v in [A-Z_ ]*\b%s\b[A-Z_ ]*; do$' % env, scene, re.M)   # validated on|off, exported
    # run_profile.sh takes its settings from the run profile: default off there, the caller's value wins (?=)
    profile = open(os.path.join(SCRIPTS, '..', 'configs', 'campus_basic.env')).read()
    assert re.search(r'^%s\?=off$' % env, profile, re.M)
