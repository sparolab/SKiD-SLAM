"""map_dump's release trigger (skid_coop.release_trigger)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'python'))
from skid_coop.release_trigger import ReleaseTrigger  # noqa: E402


def test_hold_release_as_before():
    t = ReleaseTrigger()
    assert not t.feed('hold', False, 1.0)      # latched false at start: not a release
    assert not t.feed('hold', True, 100.0)
    assert t.feed('hold', False, 150.0)
    assert (t.release_s, t.cause) == (150.0, 'hold')


def test_whole_team_release_without_a_hold():
    # 0V4GS3 robot2: never held; post-join guidance from the join (274.5 s) to the whole-team release (316.6 s)
    t = ReleaseTrigger()
    assert not t.feed('hold', False, 0.0)
    assert not t.feed('post_join_guidance', False, 0.0)
    assert not t.feed('post_join_guidance', True, 274.5)
    assert t.feed('post_join_guidance', False, 316.6)
    assert (t.release_s, t.cause) == (316.6, 'post_join_guidance')


def test_first_edge_only():
    t = ReleaseTrigger()
    t.feed('hold', True, 100.0)
    assert t.feed('hold', False, 120.0)
    t.feed('post_join_guidance', True, 130.0)
    assert not t.feed('post_join_guidance', False, 160.0)
    assert not t.feed('hold', True, 170.0) and not t.feed('hold', False, 180.0)
    assert t.release_s == 120.0
