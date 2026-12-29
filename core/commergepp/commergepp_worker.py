#!/usr/bin/env python3
# From the lab's earlier multi-robot exploration code (Commerge++ merge server, commergepp_worker.py).
# In SKiD-SLAM++ one instance runs per robot (core/tools/replay), fed only with what that robot holds or received.
"""commergepp_worker.py CONFIG.yaml ROBOT_ID [ROBOT_ID ...]

Commerge++'s InLiER merge server (sparolab/Commerge, branch commergepp: commergepp.inlier.Server, an
commergepp.OnlineMerger) as a process of its own, for commergepp_merge_server.py.  It needs Python >= 3.9 with
commergepp[highs], inlier >= 1.2.1, gtsam and SciPy >= 1.9, which ROS 1 Noetic's Python 3.8 cannot hold: the ROS
node runs on the system interpreter and starts this file with the interpreter of that environment.  No ROS here.

The server is used as it is: every payload goes to Server.receive() and Server.step(); nothing of its selection,
registration or join rule is changed.  The subclass below only notes each registration's submap sizes, and the
clique solver is wrapped for one case: at its time limit with no clique at all (the branch then drops the region,
and whether that happens depends on the machine's load) the region gets a deterministic greedy clique instead; every
solve that ends at the limit is reported (mewc_limit).  Each join also says how far its members' own transforms are
from the joined one (member_offsets, members_far): the branch's PCM gate is wide.

One rule is put in front of the branch's (SKID_COMMERGEPP_RSSI=on, commergepp_rssi.py): keyframes whose levels of the
fixed RF anchor exclude one place give no affinity cell, and a hypothesis whose two keyframes' levels exclude the
separation it claims does not enter the pool.  What passes is treated by the branch as before.

stdin   records  [1 byte type][uint32 LE length][body]
          K  keyframe: [uint8 robot index][float64 LE stamp, s][InLiER++ PROTOCOL v1 payload]
          S  a robot's dense scan, the answer to scans_wanted: [uint8 robot index][uint64 LE keyframe][uint32 LE n]
             [n x 3 float32 LE, sensor frame]; n = 0xFFFFFFFF: the robot no longer has it
          R  a level of a fixed anchor at a robot: [uint8 robot index][float64 LE stamp, s][float64 LE dBm]
             [float64 LE level at 1 m, dBm][anchor id, UTF-8]; sent as measured, before the keyframes of that time
          A  (SKID_MEET_DIRECT) the level a robot's own arrival rule reads, at a keyframe: [uint8 robot index]
             [float64 LE stamp, s][float64 LE dBm]; only the meeting trigger uses it (R levels do not)
          M  (SKID_MEET_MATE_REGISTER) the node's proximity meeting with a teammate: [uint8 robot index]
             [float64 LE stamp, s][uint32 LE meeting number]; one meet_direct episode with it, answered by one
             "meet_proximity" event (commergepp_meet.py)
          D  (SKID_MATCHER=solid) a keyframe's R-SOLiD, before its K: [uint8 robot index][uint64 LE keyframe]
             [n x float32 LE]
          L  (SKID_JOIN_CLOSE) the level this worker's own robot measures of a teammate's radio: [uint8 robot index]
             [float64 LE stamp, s][float64 LE dBm][float64 LE level at 1 m, dBm]
          F  the run is over: Server.finish() (every open region is closed)
          P  (SKiD-SLAM++) ping: answered with {"event": "pong"} once every record before it is processed, so that a
             driver can feed several workers in a fixed order
        end of file: leave.
stdout  one JSON object per line: ready (first), keyframe, region, mewc_limit, pair (a pair without a join whose
        evidence changed: hypotheses, the server's consistent set, regions waiting), join, finished, error; with
        SKID_COMMERGEPP_GUIDED=on (commergepp_guided.py) also guided, scans_wanted, guided_registration, guided_error;
        with SKID_COMMERGEPP_RSSI=on rssi_rejected (a hypothesis the anchor's levels exclude), and keyframe carries
        the keyframe's levels and how many affinity candidates the levels have removed so far; with
        SKID_CROSS_LEVEL_GATE=on level_rejected (a hypothesis whose frame transform tilts > LEVEL_MAX_DEG).
        Robots are named by their ROS ids; transforms are 4x4, row-major, p_target_map = T p_source_map.
stderr  the server's own prints."""
import json
import os
import struct
import sys
import time

import numpy as np

inv = np.linalg.inv


def rows(T):
    return [[float(v) for v in r] for r in np.asarray(T)]


def hold_tile_record(sub, found, threshold, left, still, held, skip):
    """SKID_HOLD_TILE_LOG: what the hold gate saw in one tile of a pair's affinity (``sub`` = the tile's block, ``found``
    = its regions in pair coordinates, before the taken-overlap filter): the tile's max, its cells >= threshold, every
    region (rows a0:a1, columns b0:b1, mean, area), the robots' left / standing flags, whether it was held already,
    and why it was skipped ('' = looked at). Logging only."""
    return dict(max=round(float(sub.max()), 4) if sub.size else 0.0, over=int((sub >= threshold).sum()),
                regions=[dict(a=[int(g.a0), int(g.a1)], b=[int(g.b0), int(g.b1)], mean=round(float(g.mean), 4),
                              area=int(g.area)) for g in found],
                left=[bool(x) for x in left], still=[bool(x) for x in still], held=bool(held), skip=skip)


def min_area_override(cfg, value):
    """SKID_MERGE_MIN_AREA: the smallest bounding box (keyframes^2) a region needs, for this worker only (default: the
    config's, Commerge's 6). Used by both the branch's selection of closed regions and the hold gate. '' = unchanged."""
    if value in (None, ""):
        return cfg
    n = int(value)
    if n < 1:
        raise ValueError("SKID_MERGE_MIN_AREA must be an integer >= 1")
    cfg.commergepp.commerge.min_area = n
    return cfg


LEVEL_MAX_DEG = 1.0     # SKID_CROSS_LEVEL_GATE: a hypothesis whose frame transform tilts more than this is no hypothesis


def tilt_deg(H):
    """deg: how far the transform ``H`` (4x4) turns the vertical, the angle between its z axis and the world's."""
    return float(np.degrees(np.arccos(np.clip(np.asarray(H, dtype=float)[2, 2], -1.0, 1.0))))


def level_gate(value):
    """SKID_CROSS_LEVEL_GATE = on | off (default off): every robot's map frame is gravity-level (GT odometry, or LIO
    through the fixed-gravity adapter), so the true transform between two of them turns only about the vertical. A
    hypothesis whose frame transform ``X_a T X_b^-1`` tilts more than LEVEL_MAX_DEG is dropped before the server sees
    it (no cross event, no pool, no PCM in the SKiD back end). Run 11: robot1-robot3 region registrations
    come in two modes, level (tilt <= 0.65 deg, z right) and tilted (1.5-3.3 deg about one horizontal axis, z ~1 m
    high); 14 of the 23 robot1 accepted were tilted and moved the drone frame up 0.35 m. Returns the max tilt in
    degrees, or None when off."""
    if value in (None, "", "off"):
        return None
    if value != "on":
        raise ValueError("SKID_CROSS_LEVEL_GATE must be on or off")
    return LEVEL_MAX_DEG


def greedy_clique(M):
    """A clique of the weighted graph ``M`` (symmetric or upper triangle; 0: not adjacent) without a solver: from the
    heaviest edge, the vertex adjacent to every member that adds the most weight, until none is left.  The same
    input gives the same clique on any machine: what a region gets when the MEWC solver has nothing at its time
    limit."""
    W = np.triu(np.asarray(M, dtype=np.float64), 1)
    W = W + W.T
    n = len(W)
    if n == 0 or not (W > 0).any():
        return list(range(min(n, 1)))
    i, j = np.unravel_index(int(np.argmax(W)), W.shape)
    members, gain, ok = [int(i), int(j)], W[i] + W[j], (W[i] > 0) & (W[j] > 0)
    while ok.any():
        k = int(np.argmax(np.where(ok, gain, -1.0)))
        members.append(k)
        gain, ok = gain + W[k], ok & (W[k] > 0)
    return sorted(members)


FAR_M, FAR_DEG = 2.0, 5.0      # a join's member counts as far from the joined transform beyond either


class Worker:
    def __init__(self, config, robots, out):
        import commergepp.selection as selection
        from commergepp.inlier import Server, load

        solve = selection.mewc

        def mewc(M, time_limit=0.0, solver="gurobi"):
            """The branch's MEWC; at its time limit the incumbent is used as the branch does, a deterministic
            greedy clique when the solver has none (the branch would drop the region), and either is reported."""
            picked = solve(M, time_limit, solver)
            info = selection.last_solve or {}
            if info.get("time_limit_hit"):
                action = "incumbent"
                if not picked:
                    picked, action = greedy_clique(M), "greedy"
                gap = info.get("gap", float("nan"))
                self.say("mewc_limit", stamp=float(self.srv.now), cells=int(len(M)), seconds=float(info.get("runtime", 0.0)),
                         gap=float(gap) if np.isfinite(gap) else None, picked=len(picked), action=action)
            return picked

        selection.mewc = mewc

        class Noting(Server):
            """Server; each registration's submap sizes (keyframes, keypoints) noted on its hypothesis."""

            def _register(this, pair, SA, SB, a0, b0):
                c, sizes = super()._register(pair, SA, SB, a0, b0)
                c.keyframes, c.sets = (len(set(SA)), len(set(SB))), (sorted(set(SA)), sorted(set(SB)))
                if self.near is not None:
                    c.near_dbm = self.near.close(pair.r, pair.s, this.now)
                c.keypoints = (int(sizes[0]), int(sizes[1]))
                return c, sizes

            def _affinity(this, side, tok, kp, q):
                """SKID_COMMERGEPP_RSSI: the keyframe's anchor levels are noted; cells with keyframes whose levels
                exclude one place stay 0 (``ratio``: not verified at all, below; the other modes: masked here)."""
                rssi = self.rssi
                if rssi is None:
                    return super()._affinity(side, tok, kp, q)
                r, o = self.robot_of(q[0]), self.robot_of(side)
                if q[1] not in rssi.kf.get(r, {}):
                    rssi.keyframe(r, q[1], this.now)
                out = super()._affinity(side, tok, kp, q)
                cells = int(np.count_nonzero(out))
                out = np.where(rssi.cells(r, q[1], o, side.keys), out, 0.0)
                rssi.count["cells"] += cells
                rssi.count["cells_removed"] += cells - int(np.count_nonzero(out))
                return out

            def _ratio(this, q_tok, q_kp, q, d, shift, cfg):
                rssi = self.rssi
                if rssi is not None and not rssi.cell(self.robot_of(q[0]), q[1], self.robot_of(d[0]), d[1]):
                    rssi.count["verifications_skipped"] += 1
                    return 0.0
                return super()._ratio(q_tok, q_kp, q, d, shift, cfg)

            def _hypothesis(this, c):
                """SKID_COMMERGEPP_RSSI: a hypothesis whose keyframes' anchor distances differ by more than the
                separation it claims is not a hypothesis (whoever made it: a region, the guided registration)."""
                if self.level_max_deg is not None:       # SKID_CROSS_LEVEL_GATE: a tilted frame transform is no hypothesis
                    c.tilt_deg = tilt_deg(c.H)
                    if c.tilt_deg > self.level_max_deg:
                        c.level_rejected = True
                        self.level_rejected += 1
                        self.say("level_rejected", stamp=float(this.now), max_deg=self.level_max_deg,
                                 **self.hypothesis(c))
                        return
                rssi = self.rssi
                if rssi is not None:
                    ok, c.rssi = rssi.hypothesis(c.ra, c.a, c.rb, c.b, c.T)
                    if not ok:
                        c.rssi_rejected = True
                        self.say("rssi_rejected", stamp=float(this.now), **self.hypothesis(c), **c.rssi)
                        return
                if self.near is not None and not (c.ra in this.graph.joined and c.rb in this.graph.joined):
                    ok, note = self.near.check(c, this.now)      # SKID_JOIN_CLOSE: no join with a robot that is not near
                    if not ok:
                        self.say("near_rejected", stamp=float(this.now), **self.hypothesis(c), **note)
                        return
                if not self.crosses:
                    super()._hypothesis(c)
                    return
                both = c.ra in this.graph.joined and c.rb in this.graph.joined
                c.cross_id, self.cross_id = self.cross_id, self.cross_id + 1
                self.say("cross", stamp=float(this.now), cross_id=c.cross_id, target_robot_id=self.id[c.ra],
                         source_robot_id=self.id[c.rb], target_keyframe_id=int(c.a), source_keyframe_id=int(c.b),
                         fit=float(c.score), T=rows(c.T), X_target=rows(c.X_a), X_source=rows(c.X_b),
                         guided=bool(getattr(c, "guided", False)), stage="after_join" if both else "before_join",
                         tilt_deg=round(tilt_deg(c.H), 3),
                         source=getattr(c, "source", "guided" if getattr(c, "guided", False) else "region"))
                super()._hypothesis(c)
                if both:     # gated against the worker's graph at once
                    self.say("cross_verdict", stamp=float(this.now), cross_id=c.cross_id, accepted=bool(c.accepted),
                             gate="graph_chi2", tilt_deg=round(tilt_deg(c.H), 3))
                else:
                    self.pending.append(c)
                still = []
                for d in self.pending:      # a pool is emptied by its join: in the clique (or agreeing) or not
                    pair = this.pairs.get((d.ra, d.rb)) or this.pairs.get((d.rb, d.ra))
                    pool = pair.pool if pair is not None else []
                    if d.accepted or not any(x is d for x in pool):
                        self.say("cross_verdict", stamp=float(this.now), cross_id=d.cross_id, accepted=bool(d.accepted),
                                 gate="join_clique", tilt_deg=round(tilt_deg(d.H), 3))
                    else:
                        still.append(d)
                self.pending = still

            def _select(this, final):
                """The branch's selection, then (SKID_COMMERGEPP_HOLD_REGIONS) the tiles a robot is still in but
                does not move in: the branch takes a tile's regions once both robots have left it, because until
                then the region can grow; a robot that stands still adds nothing to it, so the region is as
                complete as it gets and is taken now.  Robots that meet and hold (a rendezvous) otherwise never
                get a hypothesis from the ground they share.  What is accepted is unchanged: the hypothesis goes
                into the same PCM pool under the same join rule.  One region per tile, the one with the most
                affinity (mean x area; the best mean alone is often one keyframe against the other robot's
                repeated standing keyframes, a poor registration): the robots are
                in one place, and several registrations of one place would only repeat one measurement (its yaw
                error with it) in the join's fit.  A standing robot keeps sending keyframes; the tile is not
                looked at again."""
                super()._select(final)
                tile = this.jc.max_span
                if final or self.hold is None or this.cc is None or not tile:
                    return
                cc = this.cc
                for pair in this.pairs.values():
                    p = (pair.r, pair.s)
                    if set(p) <= this.graph.joined:
                        continue
                    still = [self.standing(this.side[r]) for r in p]
                    if not any(still):
                        continue
                    aff = pair.scores(cc.normalize, cc.min_entries)
                    rows, cols = (selection.cuts(np.array([this.side[r].X[k] for k in this.side[r].keys[:n]]).reshape(-1, 4, 4), tile)
                                  for r, n in zip(p, aff.shape))
                    for a0, a1 in rows:
                        for b0, b1 in cols:
                            left = (a1 < aff.shape[0], b1 < aff.shape[1])
                            if self.tile_log and not all(left):   # SKID_HOLD_TILE_LOG (logging only)
                                self.log_tile(this, p, (a0, a1, b0, b1), aff, cc, left, still)
                            if all(left) or not all(l or st for l, st in zip(left, still)):
                                continue                                  # the branch's own case, or a robot still moving in it
                            if (p, a0, b0) in self.held_tiles:
                                continue
                            found = [selection.Region(g.a0 + a0, g.a1 + a0, g.b0 + b0, g.b1 + b0, g.mean)
                                     for g in selection.regions(aff[a0:a1, b0:b1], cc.threshold, cc.min_area)]
                            found = [g for g in found if not any(g.a0 < t.a1 and t.a0 < g.a1 and g.b0 < t.b1 and t.b0 < g.b1
                                                                 for t in pair.taken)]
                            if not found or (cc.regions and len(this.regions) >= cc.regions):
                                continue
                            reg = max(found, key=lambda g: g.mean * g.area)      # the most affinity, not a thin strip
                            self.held_tiles.add((p, a0, b0))
                            pair.taken.add(reg)
                            self.held_regions += 1
                            this._region(pair, reg)

        if not 2 <= len(robots) <= 26:
            raise ValueError("2 to 26 robots")
        self.robots, self.out, self.rssi = list(robots), out, None
        self.names = "abcdefghijklmnopqrstuvwxyz"[:len(robots)]      # Commerge++ names a robot by one character
        self.id = dict(zip(self.names, self.robots))
        self.cfg = min_area_override(load(config), os.environ.get("SKID_MERGE_MIN_AREA"))
        self.level_max_deg, self.level_rejected = level_gate(os.environ.get("SKID_CROSS_LEVEL_GATE")), 0
        self.srv = Noting(self.names, self.cfg)
        self.regions, self.joined = 0, set()
        self.robot_of = lambda side: next(r for r in self.names if self.srv.side[r] is side)
        # SKID_COMMERGEPP_RSSI = on | off: commergepp_rssi.py (candidates must agree with the levels of the fixed anchor)
        if os.environ.get("SKID_COMMERGEPP_RSSI", "off") == "on":
            import commergepp_rssi
            params = commergepp_rssi.Params()
            for name in ("sigma_db", "reach_m", "margin_m", "floor_dbm"):
                setattr(params, name, float(os.environ.get("SKID_COMMERGEPP_RSSI_" + name.upper(), getattr(params, name))))
            if params.sigma_db < 0 or params.reach_m <= 0 or params.margin_m < 0:
                raise ValueError("SKID_COMMERGEPP_RSSI_*: sigma_db >= 0, reach_m > 0, margin_m >= 0")
            self.rssi = commergepp_rssi.Consistency(params)
        self.pair_said, self.pair_looked = {}, 0
        # SKID_COMMERGEPP_HOLD_REGIONS = KEYFRAMES:METRES (a robot whose last KEYFRAMES keyframes lie within METRES
        # stands still) | off
        # (SKiD-SLAM++) SKIDPP_COMMERGEPP_CROSSES=on: every hypothesis is reported as a "cross" event with both
        # keyframes' poses, and Commerge++'s verdict on it as "cross_verdict" (default off: no such events)
        self.crosses = os.environ.get("SKIDPP_COMMERGEPP_CROSSES", "off") == "on"
        self.pending, self.cross_id = [], 0
        hold = os.environ.get("SKID_COMMERGEPP_HOLD_REGIONS", "off")
        self.hold = None if hold in ("", "off") else (int(hold.split(":")[0]), float(hold.split(":")[1]))
        if self.hold is not None and (self.hold[0] < 2 or self.hold[1] <= 0):
            raise ValueError("SKID_COMMERGEPP_HOLD_REGIONS: KEYFRAMES >= 2 and METRES > 0")
        self.held_regions, self.held_tiles = 0, set()
        # SKID_HOLD_TILE_LOG = on | off (default off): a "hold_tile" event whenever what the hold gate sees in a tile a
        # robot is still in changes (its max, cells >= threshold, regions with rows / columns, left / standing flags,
        # held, skip reason); logging only, the selection is unchanged
        self.tile_log = os.environ.get("SKID_HOLD_TILE_LOG", "off") == "on"
        self.tile_said = {}
        # SKID_COMMERGEPP_GUIDED = on | off: commergepp_guided.py (further hypotheses of a pair from keyframes the server
        # has, each passed by the present Commerge server's dense two-way acceptance; the join stays the branch's)
        self.guided = None
        if os.environ.get("SKID_COMMERGEPP_GUIDED", "off") == "on":
            import commergepp_guided
            params = commergepp_guided.Params()
            params.max_error_per_inlier = float(os.environ.get("SKID_COMMERGEPP_GUIDED_MAX_ERROR", params.max_error_per_inlier))
            params.reach_m = float(os.environ.get("SKID_COMMERGEPP_GUIDED_REACH_M", params.reach_m))
            self.guided = commergepp_guided.Guided(self, params)
        # SKID_CROSS_CONTRADICTION = on | off (default off): commergepp_contradiction.py (in the dense check the share of points that
        # one robot puts where the other looked through takes the place of the limit on the error per inlier)
        value = os.environ.get("SKID_CROSS_CONTRADICTION", "") or "off"
        if value not in ("on", "off"):
            raise ValueError("SKID_CROSS_CONTRADICTION must be on or off")
        if value == "on":
            if self.guided is None:
                raise ValueError("SKID_CROSS_CONTRADICTION=on needs SKID_COMMERGEPP_GUIDED=on (the dense check)")
            import commergepp_contradiction
            self.guided.contradiction = commergepp_contradiction.Contradiction()
        # SKID_MEET_DIRECT = on | off (default off): commergepp_meet.py (at a meeting -- both standing near the anchor --
        # anchors from the last 20 m of own keyframes replace the region selection; registration, the guided dense
        # check, PCM and the join rule as today). Needs SKID_COMMERGEPP_GUIDED=on.
        self.meet = None
        # SKID_MEET_MATE_REGISTER = on | off (default off): the node may ask for a meet_direct episode with a named
        # teammate (record M; commergepp_meet.Meet.proximity). Without SKID_MEET_DIRECT the module's own trigger is off.
        # SKID_MEET_BEFORE_JOIN = on | off (default off): the same record M, asked for by RobotMerge::mateLevel for a
        # teammate that is close by its radio level and not in the map yet; the episode is the same code.
        self.meet_register = (os.environ.get("SKID_MEET_MATE_REGISTER", "off") == "on"
                              or os.environ.get("SKID_MEET_BEFORE_JOIN", "off") == "on")
        if os.environ.get("SKID_MEET_DIRECT", "off") == "on":
            import commergepp_meet
            self.meet = commergepp_meet.Meet(self)
        elif self.meet_register:
            import commergepp_meet
            self.meet = commergepp_meet.Meet(self, direct=False)
        # SKID_JOIN_CLOSE = on | off (default off): commergepp_near.py (before a join a registration counts only with a
        # teammate that is near by its radio level)
        self.near = None
        value = os.environ.get("SKID_JOIN_CLOSE", "") or "off"
        if value not in ("on", "off"):
            raise ValueError("SKID_JOIN_CLOSE must be on or off")
        if value == "on":
            import commergepp_near
            self.near = commergepp_near.Near(self)
        # SKID_MATCHER = inlier (default: search and registration on InLiER, as before) | solid: commergepp_solid.py
        # (SOLiD finds the places, KISS-Matcher + small_gicp register the scans; every check after that as it is)
        self.solid = None
        matcher = os.environ.get("SKID_MATCHER", "") or "inlier"
        if matcher not in ("inlier", "solid"):
            raise ValueError("SKID_MATCHER must be inlier or solid")
        if matcher == "solid":
            import commergepp_solid
            self.solid = commergepp_solid.Solid(self)
        cp = self.cfg.commergepp
        self.say("ready", stream_key=int(self.cfg.key), residual_bits=int(self.cfg.residual_bits),
                 incremental=bool(self.cfg.incremental), map_robot=self.robots[0],
                 join=dict(min_clique=cp.join.min_clique, min_span=cp.join.min_span, max_span=cp.join.max_span),
                 commerge=dict(affinity=cp.commerge.affinity, threshold=cp.commerge.threshold, min_area=cp.commerge.min_area,
                               every=cp.commerge.every, fit=cp.commerge.fit, fit_score=cp.commerge.fit_score,
                               solver=cp.commerge.solver, max_edges=cp.commerge.max_edges,
                               time_limit=cp.commerge.time_limit),
                 hold_regions=None if self.hold is None else dict(keyframes=self.hold[0], metres=self.hold[1]),
                 meet_direct=None if self.meet is None else {k: getattr(self.meet.p, k) for k in (
                     "path_m", "step_m", "half_m", "max_anchors", "target_keyframes", "level_dbm", "level_window_s",
                     "rearm_m")},
                 rssi=None if self.rssi is None else {k: getattr(self.rssi.p, k) for k in (
                     "sigma_db", "reach_m", "margin_m", "hypothesis_error_m", "floor_dbm", "exponent", "max_age_s")},
                 guided=None if self.guided is None else {k: getattr(self.guided.p, k) for k in (
                     "step_m", "half_m", "nearest", "reach_m", "max_anchors", "max_rounds", "grow", "dense_keyframes",
                     "voxel_m", "correspondence_m", "min_range_m", "min_inliers", "max_error_per_inlier", "max_closure_m",
                     "max_closure_rad")},
                 contradiction=None if self.guided is None or self.guided.contradiction is None else {
                     k: getattr(self.guided.contradiction.p, k) for k in (
                         "max_share", "min_compared", "delta_m", "grow", "cell_deg", "min_cells", "ground_m", "voxel_m")})

    def log_tile(self, this, p, box, aff, cc, left, still):
        import commergepp.selection as selection
        a0, a1, b0, b1 = box
        held = (p, a0, b0) in self.held_tiles
        skip = ("moving" if not all(l or st for l, st in zip(left, still)) else "held" if held else "")
        found = [selection.Region(g.a0 + a0, g.a1 + a0, g.b0 + b0, g.b1 + b0, g.mean)
                 for g in selection.regions(aff[a0:a1, b0:b1], cc.threshold, cc.min_area)]
        rec = hold_tile_record(aff[a0:a1, b0:b1], found, cc.threshold, left, still, held, skip)
        key = (p, a0, b0)
        if self.tile_said.get(key) != rec:
            self.tile_said[key] = rec
            self.say("hold_tile", stamp=float(this.now), target_robot_id=self.id[p[0]], source_robot_id=self.id[p[1]],
                     tile=dict(a=[int(a0), int(a1)], b=[int(b0), int(b1)]), **rec)

    def standing_any(self, side):
        """standing() with the hold rule's numbers, or 10 keyframes within 0.5 m when the hold gate is off."""
        hold = self.hold
        if hold is None:
            self.hold = (10, 0.5)
        try:
            return self.standing(side)
        finally:
            self.hold = hold

    def standing(self, side):
        """A robot's last keyframes all within the hold distance of the latest: it stands still."""
        n, metres = self.hold
        keys = side.keys[-n:]
        if len(keys) < n:
            return False
        P = np.array([side.X[k][:3, 3] for k in keys])
        return bool(np.linalg.norm(P - P[-1], axis=1).max() <= metres)

    def say(self, event, **fields):
        self.out.write(json.dumps(dict(event=event, **fields)) + "\n")
        self.out.flush()

    def hypothesis(self, c):
        out = dict(target_robot_id=self.id[c.ra], source_robot_id=self.id[c.rb], target_keyframe_id=int(c.a),
                   source_keyframe_id=int(c.b), fit=float(c.score), hypothesis=bool(c.score >= self.srv.threshold),
                   accepted=bool(c.accepted), source=getattr(c, "source", "guided" if getattr(c, "guided", False) else "region"),
                   T=rows(c.H), keyframes=list(getattr(c, "keyframes", (0, 0))),
                   keypoints=list(getattr(c, "keypoints", (0, 0))),
                   tilt_deg=round(tilt_deg(c.H), 3))   # logging only, gate on or off: the tilt margin per pair
        if getattr(c, "rssi_rejected", False):          # fit enough, but the anchor's levels exclude it: not in the pool
            out.update(hypothesis=False, rssi_rejected=True)
        if getattr(c, "level_rejected", False):         # SKID_CROSS_LEVEL_GATE: tilted, not in the pool
            out.update(hypothesis=False, level_rejected=True, tilt_deg=round(float(c.tilt_deg), 3))
        return out

    def keyframe(self, robot, stamp, payload):
        srv, t0, logged = self.srv, time.perf_counter(), len(self.srv.log)
        srv.now = stamp
        k = srv.receive(self.names[robot], payload)
        srv.step()
        extra = {}
        if self.rssi is not None:
            n = self.rssi.count
            extra = dict(anchor_dbm={a: round(v[2], 2) for a, v in (self.rssi.kf.get(self.names[robot], {}).get(k) or {}).items()},
                         rssi_removed=int(n["cells_removed"] + n["verifications_skipped"]))
        self.say("keyframe", robot_id=self.robots[robot], keyframe_id=int(k), stamp=stamp, bytes=len(payload),
                 tokens=int(srv.sent[-1][2]), ms=1e3 * (time.perf_counter() - t0), **extra)
        self.report(logged)
        self.open_pairs()
        if self.meet is not None:
            try:
                self.meet.step(stamp)
            except Exception as error:      # the meeting path never takes the server down: an error ends it
                import traceback
                traceback.print_exc()
                self.say("meet_direct_error", reason="%s: %s" % (type(error).__name__, error))
                self.meet = None
        if self.solid is not None:       # no guided second place: it registers InLiER keypoints
            self.guide(lambda: self.solid.keyframe(self.names[robot], k, stamp))
            return
        self.guide(lambda: self.guided.step(stamp))

    def guide(self, call):
        """The guided registration never takes the server down: an error ends it, with an event."""
        if self.guided is None:
            return
        try:
            call()
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.say("guided_error", reason="%s: %s" % (type(error).__name__, error))
            self.guided = None

    def level(self, robot, anchor, stamp, dbm, level_1m):
        """A level of a fixed anchor at a robot (the node sends them as they are measured)."""
        if self.rssi is not None:
            self.rssi.sample(self.names[robot], anchor, stamp, dbm, level_1m)

    def arrival(self, robot, stamp, dbm):
        """SKID_MEET_DIRECT: the level the robot's own arrival rule reads (a flying robot's at the reference antenna
        height); the meeting trigger's level, the same rule for every robot."""
        if self.meet is not None:
            self.meet.note_level(self.names[robot], stamp, dbm)

    def proximity(self, robot, stamp, n):
        """SKID_MEET_MATE_REGISTER: the node's proximity meeting n with teammate ``robot`` -- one registration
        episode of this worker's robot with it (commergepp_meet.Meet.proximity). Always answered by one
        "meet_proximity" event (an error ends the meeting path, with an event, as elsewhere)."""
        row = dict(stamp=float(stamp), target_robot_id=self.robots[0], source_robot_id=self.robots[robot], meeting=int(n))
        if not self.meet_register or self.meet is None:
            self.say("meet_proximity", result="not_attempted", reason="off", **row)
            return
        logged = len(self.srv.log)
        try:
            self.srv.now = max(float(stamp), float(getattr(self.srv, "now", stamp) or stamp))
            self.meet.proximity(self.names[robot], self.srv.now, n)
        except Exception as error:
            import traceback
            traceback.print_exc()
            self.say("meet_direct_error", reason="%s: %s" % (type(error).__name__, error))
            self.say("meet_proximity", result="not_attempted", reason="error", **row)
            self.meet = None
        self.report(logged)

    def scan(self, robot, keyframe, points):
        """A robot's dense scan of one keyframe (sensor frame), asked for by a 'scans_wanted' event; None: not there."""
        self.guide(lambda: self.guided.scan(self.names[robot], keyframe, points, self.srv.now))

    def open_pairs(self, every=10):
        """For the active verification: each pair that has not joined, when its evidence changed -- its hypotheses
        with the server's own largest consistent set among them (the PCM clique the join rule looks at), and the
        regions that wait because a robot is still in them (looked for every ``every`` keyframes).  Read only."""
        from commergepp.hypothesis import max_clique, span
        from commergepp.merger import pair_regions
        srv, cc = self.srv, self.srv.cc
        self.pair_looked += 1
        look = self.pair_looked % every == 0
        for (r, s), pair in srv.pairs.items():
            if r in srv.graph.joined and s in srv.graph.joined:
                continue
            said = self.pair_said.get((r, s), (0, -1))
            waiting = said[1]
            if look and cc is not None and min(pair.n) > 0:
                found = [g for g in pair_regions(srv, (r, s), pair.scores(cc.normalize, cc.min_entries), True)
                         if g not in pair.taken]
                waiting = len(found)
            if (len(pair.pool), waiting) == said or (not pair.pool and waiting <= 0):
                continue
            self.pair_said[(r, s)] = (len(pair.pool), waiting)
            clique = sorted(max_clique(pair.adj)) if pair.pool else []
            keys = (srv.side[r].keys, srv.side[s].keys)
            self.say("pair", stamp=float(srv.now), target_robot_id=self.id[r], source_robot_id=self.id[s],
                     in_map=[self.id[x] for x in (r, s) if x in srv.graph.joined],
                     hypotheses=[self.hypothesis(c) for c in pair.pool], clique=[int(k) for k in clique],
                     clique_span_m=float(span([pair.pool[k] for k in clique])) if clique else 0.0,
                     regions_waiting=int(max(waiting, 0)),
                     waiting=[dict(target_keyframes=[int(keys[0][g.a0]), int(keys[0][g.a1 - 1])],
                                   source_keyframes=[int(keys[1][g.b0]), int(keys[1][g.b1 - 1])], mean=float(g.mean))
                              for g in (found[:5] if look and cc is not None and min(pair.n) > 0 else [])])

    def finish(self):
        logged = len(self.srv.log)
        self.srv.finish()
        self.report(logged)
        self.say("finished", stamp=self.srv.now, **({} if self.rssi is None else dict(rssi=dict(self.rssi.count))),
                 **({} if self.level_max_deg is None else dict(level_rejected=self.level_rejected)))

    def report(self, logged):
        """What the last call added: regions with their registrations, then joins."""
        srv = self.srv
        fresh = iter(srv.log[logged:])
        for g in srv.regions[self.regions:]:
            reg = g["region"]
            done = [self.hypothesis(c) for c in ([next(fresh, None)] if g["pairs"] and not srv.cc.pairwise else []) if c is not None]
            self.say("region", stamp=float(g["now"]), target_robot_id=self.id[g["pair"][0]], source_robot_id=self.id[g["pair"][1]],
                     target_keyframes=[int(v) for v in g["rows"]], source_keyframes=[int(v) for v in g["cols"]],
                     box=[int(reg.a1 - reg.a0), int(reg.b1 - reg.b0)], clique_pairs=int(g["pairs"]),
                     note=g["note"], registrations=done, waiting=len(srv.pairs[g["pair"]].pool),
                     regions_taken_standing=int(self.held_regions))
        self.regions = len(srv.regions)
        for new, m in srv.merges.items():
            if new in self.joined:
                continue
            self.joined.add(new)
            to = m["to"]
            pair = (to, new) if (to, new) in srv.pairs else (new, to)   # the pair's order: the earlier robot is the target
            best = max(m["clique"], key=lambda c: c.score)
            # Each member's own transform against the joined one, at its keyframe of the pair's second robot:
            # PCM's gate is wide (the branch's cross sigmas), so a member can be metres off the fit.
            H, off = inv(srv.T(pair[0])) @ srv.T(pair[1]), []
            for c in m["clique"]:
                D = inv(H) @ c.H
                p = np.r_[c.X_b[:3, 3], 1.0]
                off.append((float(np.linalg.norm((D @ p - p)[:3])),
                            float(np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1.0, 1.0))))))
            self.say("join", stamp=float(m["now"]), robot_id=self.id[new], to_robot_id=self.id[to],
                     target_robot_id=self.id[pair[0]], source_robot_id=self.id[pair[1]],
                     T=rows(inv(srv.T(pair[0])) @ srv.T(pair[1])),          # the pose graph's, after the join
                     T_map=rows(srv.T(new)), clique=len(m["clique"]), span_m=float(m["span"]),
                     member_offsets=[[round(d, 3), round(a, 3)] for d, a in off],
                     members_far=sum(1 for d, a in off if d > FAR_M or a > FAR_DEG),
                     anchor=self.hypothesis(best), hypotheses=[self.hypothesis(c) for c in m["clique"]],
                     uplink_bytes={self.id[r]: int(b) for r, b in m.get("uplink", {}).items()})


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    out = os.fdopen(os.dup(1), "w")          # the protocol's own pipe; everything else printed goes to stderr
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    try:
        worker = Worker(sys.argv[1], sys.argv[2:], out)
        stdin = sys.stdin.buffer
        while True:
            head = stdin.read(5)
            if len(head) < 5:
                break
            kind, n = head[:1], struct.unpack("<I", head[1:])[0]
            body = stdin.read(n)
            if len(body) < n:
                break
            if kind == b"K":
                robot, stamp = struct.unpack_from("<Bd", body)
                worker.keyframe(robot, stamp, body[9:])
            elif kind == b"S":
                robot, keyframe, n = struct.unpack_from("<BQI", body)
                worker.scan(robot, keyframe, None if n == 0xFFFFFFFF else
                            np.frombuffer(body, "<f4", 3 * n, 13).reshape(n, 3).copy())
            elif kind == b"R":
                robot, stamp, dbm, level_1m = struct.unpack_from("<Bddd", body)
                worker.level(robot, body[25:].decode(), stamp, dbm, level_1m)
            elif kind == b"A":
                robot, stamp, dbm = struct.unpack_from("<Bdd", body)
                worker.arrival(robot, stamp, dbm)
            elif kind == b"M":
                robot, stamp, n = struct.unpack_from("<BdI", body)
                worker.proximity(robot, stamp, n)
            elif kind == b"L":
                robot, stamp, dbm, level_1m = struct.unpack_from("<Bddd", body)
                if worker.near is not None:
                    worker.near.sample(worker.names[robot], stamp, dbm, level_1m)
            elif kind == b"D":
                robot, keyframe = struct.unpack_from("<BQ", body)
                if worker.solid is not None:
                    worker.solid.descriptor(worker.names[robot], keyframe, np.frombuffer(body, "<f4", -1, 9))
            elif kind == b"F":
                worker.finish()
            elif kind == b"P":
                worker.say("pong")
            else:
                raise ValueError("unknown record %r" % kind)
    except Exception as error:               # the node decides what a dead server means
        import traceback
        traceback.print_exc()
        out.write(json.dumps(dict(event="error", reason="%s: %s" % (type(error).__name__, error))) + "\n")
        out.flush()
        sys.exit(1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:   # the end of the run, not an error
        sys.exit(130)
