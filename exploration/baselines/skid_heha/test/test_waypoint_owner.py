"""Waypoint owner of heha_robot_bridge with premerge=rssi (scripts/waypoint_owner.py); no ROS needed.

    python3 -m pytest -p no:cacheprovider exploration/baselines/skid_heha/test/test_waypoint_owner.py
"""
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import waypoint_owner as wo  # noqa: E402


def test_before_the_team_drives_the_rendezvous_drives():
    for guide in (True, False):
        for guidance in (None, True, False):
            assert wo.rendezvous_drives(False, guide, guidance)


def test_guidance_after_the_join_keeps_the_rendezvous():
    # seen in a run: robot1 joined with guidance_continues true while the drone waited at the anchor
    assert wo.rendezvous_drives(True, True, True)


def test_guidance_ended_or_absent_gives_heha():
    assert not wo.rendezvous_drives(True, True, False)   # team joined, or the hold level reached
    assert not wo.rendezvous_drives(True, True, None)    # no inlet, or it has not seen the join yet


def test_off_is_the_behaviour_before():
    for guidance in (None, True, False):
        assert not wo.rendezvous_drives(True, False, guidance)
