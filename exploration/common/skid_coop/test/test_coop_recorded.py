"""CoopView per robot against a recorded run whose joins were made by one central relay (recorded.py).

Inputs replayed, for each robot on its own:
  - its own merge: the per-robot frames of the offline replay (graph_<robot>.jsonl), i.e. /<robot>/skid/map_merge/state;
  - the teammates' coop/known announcements of the run (coop_known_<mate>.bin) over an ideal link, at their stamps;
  - a tick every 0.5 s, the period of coop_view's timer.
Checked against the run:
  - joined: at most one tick (0.5 s) away from the central join (235.5 s);
  - mate_frame: the transform the central relay would have sent at its join (from coop_team.jsonl);
  - team_known: the planner's counter team_cells (coop_status_<robot>.jsonl), recomputed with a stand-in of the
    planner's Team (unique cells per joined teammate's lattice) from what CoopView published.
Not recorded in the run: the coop/self poses (rule 2); see test_coop_logic.py for that rule on synthetic data.

  python3 -m pytest exploration/common/skid_coop/test
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path[:0] = [os.path.join(os.path.dirname(__file__), '..', 'python'), os.path.dirname(__file__)]
import recorded as R  # noqa: E402
from skid_coop import coop_logic as C  # noqa: E402

pytestmark = pytest.mark.skipif(not R.available(), reason='recorded runs not found (SKID_CENTRAL_COOP_RUN / SKIDPP_REPLAY_RUN)')

TICK = 0.5


def replay(me):
    """Replay one robot's CoopView; returns (view, outputs with time, [(status row, team_cells now, before)])."""
    mates = [r for r in R.ROBOTS if r != me]
    view = C.CoopView(me, mates)
    planner = R.PlannerStandIn('%s/map' % me)
    events = [(t, 0, 'merge', (names, Ts)) for t, names, Ts in R.merge_states(me)]
    for m in mates:
        events += [(s, 1, 'known', (m, p)) for s, p in R.known_announcements(m)]
    end = max(e[0] for e in events) + 5.0
    events += [(k * TICK, 2, 'tick', None) for k in range(int(end / TICK) + 1)]
    events.sort(key=lambda e: (e[0], e[1]))
    status = R.central_status(me)
    history = []         # (t, team_cells after the event)
    rows, i = [], 0
    outputs = []
    for t, _, kind, data in events:
        while i < len(status) and status[i][0] <= t:   # the planner's status at s: what arrived before s
            rows.append((status[i], planner.known_cells()))
            i += 1
        if kind == 'merge':
            out = view.on_merge(*data)
        elif kind == 'known':
            out = view.on_mate_known(data[0], data[1], '%s/map' % data[0], t)
        else:
            out = view.tick(t)
        for o in out:
            outputs.append((t, o))
            if isinstance(o, C.MateFrame):
                planner.mate_frame(o.mate_frame, o.T)
            elif isinstance(o, C.TeamKnown):
                planner.team_known_fast(o.frame, o.points)
        history.append((t, planner.known_cells()))
    return view, outputs, rows, history


@pytest.fixture(scope='module')
def runs():
    return {r: replay(r) for r in R.ROBOTS}


@pytest.fixture(scope='module')
def central():
    joined = {e['robot']: e for e in R.central_events() if e['event'] == 'joined'}
    assert set(joined) == set(R.ROBOTS)
    return joined


def test_joined_time(runs, central):
    for r in R.ROBOTS:
        view, outputs, _, _ = runs[r]
        latched = [t for t, o in outputs if isinstance(o, C.Joined) and o.value]
        assert len(latched) == 1, r                                  # latched once, one-way
        assert abs(latched[0] - central[r]['stamp_s']) <= TICK + 0.01, (r, latched[0], central[r]['stamp_s'])
        mates = {o.mate: t for t, o in outputs if isinstance(o, C.MateJoined) and o.value}
        assert sorted(mates) == sorted(m for m in R.ROBOTS if m != r)
        for m, t in mates.items():
            assert abs(t - central[r]['stamp_s']) <= TICK + 0.01, (r, m, t)


def rotation_deg(R3):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R3) - 1.0) / 2.0))))


def test_mate_frame_matches_central(runs, central):
    for r in R.ROBOTS:
        _, outputs, _, _ = runs[r]
        first = {}
        for t, o in outputs:
            if isinstance(o, C.MateFrame):
                assert o.own_frame == '%s/map' % r and o.mate_frame == '%s/map' % o.mate
                first.setdefault(o.mate, o.T)
        for m, T in first.items():
            # the central relay sent robot r: frame of m <- frame of r = common_m^-1 common_r
            ref = np.linalg.inv(np.array(central[m]['common_from_own'])) @ np.array(central[r]['common_from_own'])
            dt = np.linalg.norm(T[:3, 3] - ref[:3, 3])
            dr = rotation_deg(T[:3, :3].T @ ref[:3, :3])
            assert dt < 0.05 and dr < 0.1, (r, m, dt, dr)


def test_team_known_matches_planner_counter(runs):
    for r in R.ROBOTS:
        _, _, rows, history = runs[r]
        times = np.array([t for t, _ in history])
        counts = np.array([n for _, n in history])

        def count_before(s):   # team_cells from what arrived strictly before s
            k = np.searchsorted(times, s, side='left')
            return int(counts[k - 1]) if k > 0 else 0

        exact = 0
        for (stamp, joined, cells), now in rows:
            if stamp < 234.0:
                assert cells == 0 and now == 0, (r, stamp, cells, now)
            # never more than CoopView gave; behind by at most the run's delivery lag (ground robots <= 0.1 s,
            # the drone's planner <= 2.5 s)
            assert count_before(stamp - 3.0) <= cells <= now, (r, stamp, cells, now)
            exact += cells == now
            if stamp % 2.0 == 0.0 and r != 'robot3':   # on the 2 s grid of the ground robots: no race
                assert cells == now, (r, stamp, cells, now)
        assert exact >= (0.8 if r == 'robot3' else 0.99) * len(rows), (r, exact, len(rows))
        assert rows[-1][0][2] == rows[-1][1], r      # the end of the run: the same cells
