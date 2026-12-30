# Direct registration at a meeting, SKID_MEET_DIRECT=on (default off).
"""At a meeting the two robots stand together near the anchor P and see the same area, so the overlap Commerge's
affinity selection looks for is known.  This replaces ONLY that selection for such a pair: hypotheses come from anchors
cut along the last ``path_m`` of the source robot's own keyframes, each registered against the target robot's
recent keyframes by the branch's own ``_register`` (InLiER++, global, no initial guess).  Everything after that is the
usual path: a hypothesis below ``commerge.fit`` is dropped; the rest go through the guided two-way dense check
(commergepp_guided.dense_check, scans asked of the robots) and, if kept, into the pair's PCM pool
(``Server._hypothesis``): min_clique, min_span, the join fit and the chi2 gate are the branch's.

Trigger, per pair, once per meeting episode:
  - both robots standing (the worker's hold rule: the last KEYFRAMES keyframes within METRES of the newest),
  - both robots' newest anchor level >= ``level_dbm`` (the rendezvous hold level, SKID_ARRIVAL_DBM, default -40 dBm:
    within a few m of P), each measured within ``level_window_s`` of now; the level is the one each robot's own
    arrival rule reads (worker record A, carried with its keyframes): a flying robot's at the reference antenna
    height (rssi_aerial_arrival_level.py), a ground robot's as measured -- one rule and one number for every robot,
  - exactly one robot of the pair already in this worker's map (as guided: otherwise nothing can join here).
Re-armed once either robot's newest keyframe is more than ``rearm_m`` from where it stood at the episode.
Anchors: the source robot's keyframes on the last ``path_m`` m of its path (standing ones thinned to one), cut every
``step_m`` m of path; an anchor = its keyframes within ``half_m`` m of path.  ``path_m`` = 2 x min_span (the affinity
tile), so the anchors' keyframes can span the join's min_span without driving.  At most ``max_anchors``.
Target side: the target robot's keyframes on its last ``path_m`` m, the same thinning, at most ``target_keyframes``,
registered at its newest keyframe.  Every step is a "meet_direct" event.

SKID_MEET_MATE_REGISTER=on (default off; with SKID_MEET_MATE_PROXIMITY_M, the coop node's proximity meeting): the
node asks for one episode of this robot with a named teammate (``Meet.proximity``, worker record M).  ONLY the
trigger differs: no standing, no anchor level, and the pair may have both robots in the map already.  The anchors,
``_register``, the fit floor, the dense check, the level / RSSI gates and ``Server._hypothesis`` are the same code:
a pair with one robot out pools its hypotheses (they accumulate over meetings) and joins by min_clique / min_span;
a pair with both in gets the server's graph check per hypothesis.  Its events carry trigger = "proximity"; the
episode always ends with one "meet_proximity" event (what was registered, kept, added, and the time it took)."""
import time
import os

import numpy as np


class Params:
    path_m = 20.0               # m of each robot's own path before and at the meeting
    step_m = 5.0                # anchors every this much path (guided's step_m)
    half_m = 5.0                # an anchor's keyframes: within this much path of it (guided's half_m)
    max_anchors = 5             # registrations per episode, at most
    target_keyframes = 20       # target robot's keyframes per registration, at most
    thin_m = 0.3                # keyframes closer than this to the one kept before are one place (guided's thin)
    level_dbm = -40.0           # SKID_ARRIVAL_DBM: the rendezvous hold level
    level_window_s = 10.0       # both levels this recent
    rearm_m = 2.0               # a new episode once a robot moved this far
    # SKID_MEET_DIRECT_RETRY_S (default 0 = off): a pair still not joined this long after its episode gets another one
    # without having moved, at most retry_max times in a row. Without it a single episode that just fails the dense
    # check (seen: 0.54-0.57 against 0.5) leaves the robots waiting in place and the team never fuses. The other
    # conditions (both standing, both levels) still apply; while they keep an episode from starting, the reason is
    # logged.
    retry_s = 0.0
    retry_max = 5
    waiting_log_s = 30.0


def path_lengths(P):
    """Cumulative 3-D path length along positions ``P`` (n x 3)."""
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))] if len(P) else np.zeros(0)


def thin(keys, P, thin_m):
    """``keys`` (in order) without those within ``thin_m`` of the one kept before: a standing robot is one place."""
    out, last = [], None
    for k, q in zip(keys, P):
        if last is None or np.linalg.norm(q - last) >= thin_m:
            out.append(k)
            last = q
    return out


def recent(keys, P, path_m, thin_m):
    """The keyframes of the last ``path_m`` m of path (thinned), oldest first, with their positions."""
    pos = dict(zip(keys, P))
    ks = thin(keys, P, thin_m)
    if keys and (not ks or ks[-1] != keys[-1]):
        ks.append(keys[-1])                     # the newest (standing) keyframe always
    Q = np.array([pos[k] for k in ks]) if ks else np.zeros((0, 3))
    L = path_lengths(Q)
    if not len(L):
        return [], Q
    keep = L >= L[-1] - path_m - thin_m          # thin_m: a standing robot's jitter does not cut the last metre
    return [k for k, x in zip(ks, keep) if x], Q[keep]


def anchors(keys, P, p):
    """Anchors on the last ``p.path_m`` m: [(anchor key, [its keyframes within half_m of path])], newest first,
    every ``p.step_m`` m back from the newest, at most ``p.max_anchors``."""
    ks, Q = recent(keys, P, p.path_m, p.thin_m)
    if not ks:
        return []
    L = path_lengths(Q)
    out = []
    for back in np.arange(0.0, L[-1] - L[0] + 1e-6, p.step_m):
        i = int(np.argmin(np.abs(L - (L[-1] - back))))
        if out and out[-1][0] == ks[i]:
            continue
        out.append((ks[i], [k for k, x in zip(ks, L) if abs(x - L[i]) <= p.half_m]))
        if len(out) >= p.max_anchors:
            break
    return out


class Trigger:
    """Episodes per pair: fire once when both stand near P, re-arm after a robot moved ``rearm_m``."""

    def __init__(self, p):
        self.p, self.at = p, {}                 # pair -> (pos_r, pos_s) at its last episode
        self.t, self.n = {}, {}                 # pair -> time of its last episode, retries without motion since

    def armed(self, pair, pos_r, pos_s, now=None):
        last = self.at.get(pair)
        if last is None:
            return True
        if max(np.linalg.norm(pos_r - last[0]), np.linalg.norm(pos_s - last[1])) > self.p.rearm_m:
            del self.at[pair]
            self.n[pair] = 0
            return True
        if (self.p.retry_s > 0 and now is not None and now - self.t.get(pair, now) >= self.p.retry_s
                and self.n.get(pair, 0) < self.p.retry_max):
            del self.at[pair]
            self.n[pair] = self.n.get(pair, 0) + 1
            return True
        return False

    def why_not(self, pair, now, standing, levels, pos_r, pos_s):
        """The first condition that keeps an episode from starting now ("" if none); changes nothing."""
        last = self.at.get(pair)
        if last is not None and max(np.linalg.norm(pos_r - last[0]), np.linalg.norm(pos_s - last[1])) <= self.p.rearm_m:
            if not (self.p.retry_s > 0 and now - self.t.get(pair, now) >= self.p.retry_s):
                return "not_moved"
            if self.n.get(pair, 0) >= self.p.retry_max:
                return "retries_used"
        if not all(standing):
            return "not_standing"
        for lv in levels:
            if lv is None:
                return "no_level"
            if lv[1] < self.p.level_dbm:
                return "level_low"
            if now - lv[0] > self.p.level_window_s:
                return "level_old"
        return ""

    def check(self, pair, now, standing, levels, pos_r, pos_s):
        """True: start an episode (and disarm). ``standing`` = (r, s) flags; ``levels`` = ((stamp, dbm) or None) x 2."""
        if not all(standing) or any(lv is None or lv[1] < self.p.level_dbm or now - lv[0] > self.p.level_window_s
                                    for lv in levels) or not self.armed(pair, pos_r, pos_s, now):
            return False
        for lv in levels:
            if lv is None or lv[1] < self.p.level_dbm or now - lv[0] > self.p.level_window_s:
                return False
        self.at[pair] = (np.array(pos_r, dtype=float), np.array(pos_s, dtype=float))
        self.t[pair] = float(now)
        return True


class Meet:
    """The worker side: called after each keyframe; registrations through the server, the dense check and the pool
    through the guided module (which must be on)."""

    def __init__(self, worker, params=None, direct=True):
        self.w, self.p = worker, params or Params()
        self.direct = direct                    # False: SKID_MEET_MATE_REGISTER without SKID_MEET_DIRECT (no own trigger)
        self.p.level_dbm = float(os.environ.get("SKID_MEET_LEVEL_DBM", os.environ.get("SKID_ARRIVAL_DBM", self.p.level_dbm)))
        self.p.retry_s = float(os.environ.get("SKID_MEET_DIRECT_RETRY_S", self.p.retry_s))
        self.trigger, self.level = Trigger(self.p), {}
        self.said = {}                          # pair -> (time, reason) of the last "waiting" event
        self.episodes = 0

    def note_level(self, robot, stamp, dbm):
        old = self.level.get(robot)
        if old is None or stamp > old[0] or (stamp == old[0] and dbm > old[1]):
            self.level[robot] = (float(stamp), float(dbm))

    def proximity(self, s, now, n=0):
        """SKID_MEET_MATE_REGISTER: one episode of this worker's own robot (the target) with teammate ``s``, asked
        for by the node at a proximity meeting. Ends with a "meet_proximity" event, at once or after the dense check."""
        w, srv = self.w, self.w.srv
        r = w.names[0]
        row = dict(stamp=float(now), target_robot_id=w.id[r], source_robot_id=w.id[s], meeting=int(n))
        pair = srv.pairs.get((r, s))
        why = ("no_pair" if pair is None or r == s else "needs_guided" if w.guided is None
               else "few_keyframes" if len(srv.side[r].keys) < 2 or len(srv.side[s].keys) < 2 else "")
        if why:
            w.say("meet_proximity", result="not_attempted", reason=why, **row)
            return
        self.episode((r, s), pair, now, (None, None), proximity=dict(n=int(n), t0=time.perf_counter()))

    def step(self, now):
        if not self.direct:
            return
        w, srv, p = self.w, self.w.srv, self.p
        for (r, s), pair in srv.pairs.items():
            # only where this worker can use it, as guided does: exactly one robot of the pair already in its map
            # (the worker's own robot is in from the start, so its pairs with a mate qualify)
            if [r in srv.graph.joined, s in srv.graph.joined].count(True) != 1:
                continue
            R, C = srv.side[r], srv.side[s]
            if len(R.keys) < 2 or len(C.keys) < 2:
                continue
            pos_r, pos_s = R.X[R.keys[-1]][:3, 3], C.X[C.keys[-1]][:3, 3]
            standing = (w.standing_any(R), w.standing_any(C))
            levels = (self.level.get(r), self.level.get(s))
            if not self.trigger.check((r, s), now, standing, levels, pos_r, pos_s):
                if p.retry_s > 0 and (r, s) in self.trigger.t:  # after a first episode: why there is no next one
                    why = self.trigger.why_not((r, s), now, standing, levels, pos_r, pos_s)
                    old = self.said.get((r, s))
                    if why and (old is None or old[1] != why or now - old[0] >= p.waiting_log_s):
                        self.said[(r, s)] = (now, why)
                        w.say("meet_direct", result="waiting", reason=why, stamp=float(now), target_robot_id=w.id[r],
                              source_robot_id=w.id[s], retries=int(self.trigger.n.get((r, s), 0)))
                continue
            self.episode((r, s), pair, now, levels)

    def episode(self, rs, pair, now, levels, proximity=None):
        w, srv, p = self.w, self.w.srv, self.p
        r, s = rs
        R, C = srv.side[r], srv.side[s]
        self.episodes += 1
        row = dict(stamp=float(now), target_robot_id=w.id[r], source_robot_id=w.id[s], episode=self.episodes,
                   levels_dbm=[None if lv is None else round(lv[1], 2) for lv in levels])
        if proximity is not None:
            row.update(trigger="proximity", meeting=proximity["n"])
            joined0 = sorted(w.id[x] for x in (r, s) if x in srv.graph.joined)
            pool0 = len(pair.pool)

            def closing(fits, made, at, register_ms):
                """The episode's one closing event. added: hypotheses that passed every gate and entered the pair's
                pool (one robot out) or the pose graph (both in: the server's graph check accepted them)."""
                both = len(joined0) == 2
                gone = [c for c in made if getattr(c, "level_rejected", False) or getattr(c, "rssi_rejected", False)]
                added = [c for c in made if c not in gone and (c.accepted if both else True)]
                w.say("meet_proximity", result="done", registrations=len(fits), passed_fit=int(sum(fits)),
                      passed_dense=len(made), gate_rejected=len(gone), added=len(added),
                      path="graph_check" if both else "pool", pool=[pool0, len(pair.pool)], in_map_before=joined0,
                      in_map_after=sorted(w.id[x] for x in (r, s) if x in srv.graph.joined),
                      joined=bool(len(joined0) < 2 and r in srv.graph.joined and s in srv.graph.joined),
                      register_ms=round(register_ms, 1), total_ms=round(1e3 * (time.perf_counter() - proximity["t0"]), 1),
                      **dict(row, stamp=float(at)))
        if w.guided is None:
            w.say("meet_direct", result="needs_guided", **row)
            return
        PA = np.array([R.X[k][:3, 3] for k in R.keys])
        SA, _ = recent(list(R.keys), PA, p.path_m, p.thin_m)
        SA = SA[-p.target_keyframes:]
        PB = np.array([C.X[k][:3, 3] for k in C.keys])
        cuts = anchors(list(C.keys), PB, p)
        t_reg = time.perf_counter()
        solid = getattr(w, "solid", None)
        if solid is None:
            self.registered(rs, now, row, SA, cuts, (srv._register(pair, SA, SB, SA[-1], b0)[0] for b0, SB in cuts),
                            t_reg, proximity, closing if proximity is not None else None)
        elif cuts:      # SKID_MATCHER=solid: the scans first, then KISS-Matcher in _register's place
            solid.register(rs, [(SA, SB, SA[-1], b0) for b0, SB in cuts], now, lambda got, at: self.registered(
                rs, at, dict(row, stamp=float(at)), SA, cuts, (c for c, _ in got), t_reg, proximity,
                closing if proximity is not None else None))
        elif proximity is not None:
            closing([], [], now, 0.0)

    def registered(self, rs, now, row, SA, cuts, crosses, t_reg, proximity, closing):
        """The episode's registrations (one per anchor in ``cuts``): those that fit go to the dense check."""
        w, srv = self.w, self.w.srv
        r, s = rs
        cands, fits = [], []
        for (b0, SB), c in zip(cuts, crosses):
            c.meet = True
            w.say("meet_direct", result="registered", target_keyframes=[int(k) for k in SA],
                  source_keyframes=[int(k) for k in SB], fit=float(c.score), passed_fit=bool(c.score >= srv.threshold),
                  **row)
            fits.append(bool(c.score >= srv.threshold))
            if c.score >= srv.threshold:
                cands.append((c, SA, SB))
        register_ms = 1e3 * (time.perf_counter() - t_reg)
        w.say("meet_direct", result="episode", anchors=len(cuts), candidates=len(cands), **row)
        if not cands:
            if proximity is not None:
                closing(fits, [], now, register_ms)
            return
        g = w.guided
        check = dict(id=g.next_id, pair=(r, s), c1=cands[0][0], asked=now, key=("meet", r, s, self.episodes),
                     row=dict(row, prior=[int(cands[0][0].a), int(cands[0][0].b)], prior_fit=float(cands[0][0].score),
                              anchors=len(cuts), candidates=len(cands), candidates_span_m=0.0),
                     prior_sets=([], []), source="meet_direct" if proximity is None else "meet_proximity",
                     anchors=[(c, g.distinct(r, A), g.distinct(s, B), 0.0) for c, A, B in cands])
        if proximity is not None:              # both robots in the map is no reason to stop; one closing event
            check.update(proximity=True, on_done=lambda made, at: closing(fits, made, at, register_ms))
        g.next_id += 1
        g.checks[check["id"]] = check
        g.ask(check, "candidates", now)            # the guided dense check, then the branch's pool and join rule
