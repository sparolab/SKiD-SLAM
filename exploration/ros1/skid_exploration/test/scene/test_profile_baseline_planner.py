"""A baseline planner as a ground robot's planner (SKID_R<n>_PLANNER=mgg|heha, exploration/baselines/), without ROS: the name
is taken from a fixed list, only for the platforms the baseline has a configuration for, and a run of our own planners
resolves to the same settings as before.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/test_profile_baseline_planner.py
"""
import importlib.util
import os
import sys

import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.realpath(__file__))
_spec = importlib.util.spec_from_file_location('load_scene_profile', os.path.join(HERE, '..', '..', 'scripts', 'load_scene_profile.py'))
P = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(P)

# what configs/skidpp.env gives a run
OURS = {'SKID_R1_PLANNER': 'cute', 'SKID_R2_PLANNER': 'gbplanner', 'SKID_R2_NAV': 'art', 'SKID_R3_PLANNER': 'gbplanner',
        'SKID_DRONE_MODE': 'aerial', 'SKID_R1_LIO_BACKEND': 'fastlio', 'SKID_R2_LIO_BACKEND': 'bievr',
        'SKID_R3_LIO_BACKEND': 'kissimu'}


def test_mgg_on_the_ground_robots():
    profile = P.load_profile('campus', dict(OURS, SKID_R1_PLANNER='mgg', SKID_R2_PLANNER='mgg'))
    assert [profile['SKID_R%d_PLANNER' % n] for n in (1, 2, 3)] == ['mgg', 'mgg', 'gbplanner']


def test_only_the_planner_lines_differ_from_our_run():
    ours = P.load_profile('campus', dict(OURS))
    mgg = P.load_profile('campus', dict(OURS, SKID_R1_PLANNER='mgg', SKID_R2_PLANNER='mgg'))
    assert {k for k in set(ours) | set(mgg) if ours.get(k) != mgg.get(k)} == {'SKID_R1_PLANNER', 'SKID_R2_PLANNER'}


def test_heha_on_the_ground_robots():
    ours = P.load_profile('campus', dict(OURS))
    heha = P.load_profile('campus', dict(OURS, SKID_R1_PLANNER='heha', SKID_R2_PLANNER='heha'))
    assert [heha['SKID_R%d_PLANNER' % n] for n in (1, 2, 3)] == ['heha', 'heha', 'gbplanner']
    assert {k for k in set(ours) | set(heha) if ours.get(k) != heha.get(k)} == {'SKID_R1_PLANNER', 'SKID_R2_PLANNER'}


def test_tare_on_the_ground_robots_by_their_own_variable():
    ours = P.load_profile('campus', dict(OURS))
    tare = P.load_profile('campus', dict(OURS, SKID_R1_PLANNER='tare', SKID_R2_PLANNER='tare'))
    assert [tare['SKID_R%d_PLANNER' % n] for n in (1, 2, 3)] == ['tare', 'tare', 'gbplanner']
    assert {k for k in set(ours) | set(tare) if ours.get(k) != tare.get(k)} == {'SKID_R1_PLANNER', 'SKID_R2_PLANNER'}


def test_an_unset_planner_is_not_the_tare_baseline():
    unset = {k: v for k, v in OURS.items() if k != 'SKID_R1_PLANNER'}
    for extra in ({}, {'SKID_PLANNER': 'tare'}):
        with pytest.raises(ValueError, match='no exploration planner'):
            P.load_profile('campus', dict(unset, **extra))


def test_a_drone_does_not_take_tare():
    with pytest.raises(ValueError, match='drone'):
        P.load_profile('campus', dict(OURS, SKID_R3_PLANNER='tare'))


def test_a_drone_does_not_take_a_baseline():
    for name in ('mgg', 'heha'):
        with pytest.raises(ValueError, match='drone'):
            P.load_profile('campus', dict(OURS, SKID_R3_PLANNER=name))


def test_an_unknown_name_is_refused_as_before():
    for name in ('mggplanner', 'HEHA', 'heha2', 'MGG', ''):
        with pytest.raises(ValueError, match='expected one of'):
            P.load_profile('campus', dict(OURS, SKID_R1_PLANNER=name))
