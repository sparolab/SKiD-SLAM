"""coop_assign_restart.py (SKID_COOP_AGREED_REGION): one planner restart per new coop assignment. ROS-free."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from coop_assign_restart import CoopAssignRestart  # noqa: E402


def test_new_key_restarts_once():
    r = CoopAssignRestart()
    assert not r.due(0.0)
    r.assigned('robot3:4:5')
    assert r.due(266.4)
    assert not r.due(266.5)
    r.assigned('robot3:4:5')            # the same key again (latched topic re-sent): nothing
    assert not r.due(300.0)


def test_rounds_in_quick_succession_cost_one_restart_and_the_last_key_wins():
    # 4eTueu robot1, 341-355 s: robot1:5:3 (342.2), robot3:7:0 (347.6), robot3:8:0 (348.6), robot1:9:0 (349.6)
    r = CoopAssignRestart(min_gap_s=5.0)
    fired = []
    for t, key in ((342.2, 'robot1:5:3'), (347.6, 'robot3:7:0'), (348.6, 'robot3:8:0'), (349.6, 'robot1:9:0')):
        r.assigned(key)
        if r.due(t):
            fired.append((t, r.last_key))
    assert fired == [(342.2, 'robot1:5:3'), (347.6, 'robot3:7:0')]
    assert r.pending                    # robot1:9:0 waits for the gap
    assert not r.due(352.0)
    assert r.due(352.6) and r.last_key == 'robot1:9:0'


def test_blocked_restart_stays_pending():
    r = CoopAssignRestart()
    r.assigned('k')
    assert not r.due(10.0, blocked=True)   # a hold, a retreat or a merge verification owns the robot
    assert r.due(11.0)


def test_empty_key_never_restarts():
    r = CoopAssignRestart()
    r.assigned('')
    assert not r.due(1.0)
