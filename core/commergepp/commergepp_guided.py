# From the lab's earlier multi-robot exploration code (Commerge++ merge server, commergepp_guided.py).
# In SKiD-SLAM++ one instance runs per robot (core/tools/replay), fed only with what that robot holds or received.
"""Guided registration for the Commerge++ merge server (SKID_COMMERGEPP_GUIDED=on): the join rule met from data the
server already has, without driving.  Runs inside commergepp_worker.py (the Commerge++ environment), no ROS.

Commerge++ joins a robot when join.min_clique hypotheses agree over join.min_span m; its hypotheses come from
affinity regions, which need the two robots at the same place (within about 2 m).  Robots that meet at one point get
one hypothesis and no join.  Here, once a pair that can join has a hypothesis H:

  1. H predicts where the joining robot's other keyframes lie in the other robot's map.  Every STEP m along the
     joining robot's track an anchor whose predicted place has keyframes of the other robot within REACH m is
     registered by the branch's own refine() started from H (the anchor's keyframes within HALF m of path against
     the other robot's NEAREST keyframes there).  Results that fit (the branch's commerge.fit) and agree with H (the
     branch's PCM test) are candidates.  On their own they are NOT evidence: a wrong H is "confirmed" this way
     (measured: 19-31 of 41 wrong transforms joined).
  2. The present Commerge server's acceptance decides: two-way GICP on the keyframes' dense scans (asked from the
     robots through the present server's scan exchange), accepted when both ways converge with >= 100 inliers, close
     within 0.5 m / 0.1 rad and the error per inlier is <= the limit (0.5; with SKID_CROSS_CONTRADICTION=on the share of
     contradicting points takes the place of this limit, commergepp_contradiction.py).  First H itself on its own keyframes
     (only its scans are asked for); only if it passes, the candidates' scans are asked for and each is checked.  A candidate that passes is a hypothesis of the pair with the GICP's
     transform, given to the branch's own pool (OnlineMerger._hypothesis): the join is the branch's, unchanged.

Nothing here accepts a join; a pair whose data holds no second place, or whose scans do not pass the dense check,
is left as it is (the active verification drive is the fallback).  Every step is an event."""
import math
import time

import numpy as np
from scipy.spatial import cKDTree

inv = np.linalg.inv
SEEN_THROUGH = ("contradiction", "compared", "contradiction_seconds")    # what commergepp_contradiction.py adds to a check


class Params:
    step_m = 5.0                # anchors along the joining robot's track
    half_m = 5.0                # an anchor's keyframes: within this much path of it
    nearest = 20                # the other robot's keyframes at the predicted place
    reach_m = 10.0              # the predicted place must have a keyframe of the other robot this near
    max_anchors = 4             # candidates sent to the dense check per round (two more than the join rule needs)
    max_rounds = 4              # dense-check rounds per pair (each costs scans from the robots)
    grow = 20                   # a prior without a second place is looked at again after this many new keyframes
    dense_keyframes = 10        # scans asked per robot and check (evenly from the set)
    # no time limit on a check here: the node answers every scan it was asked for (one that did not come as missing),
    # through the same queue as the keyframes, so the answers arrive, behind the keyframes that wait before them
    # the present server's fine step and acceptance (official_commerge_server.cpp)
    voxel_m = 0.4
    correspondence_m = 2.0
    min_range_m = 3.0
    min_points = 200
    min_inliers = 100
    max_error_per_inlier = 0.5
    max_closure_m = 0.5
    max_closure_rad = 0.1
    threads = 2


def cumulative(P):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1))] if len(P) else np.zeros(0)


def spread(items, n):
    """At most ``n`` of ``items``, evenly, the first and the last kept."""
    items = list(items)
    if len(items) <= n:
        return items
    return [items[i] for i in sorted({int(round(x)) for x in np.linspace(0, len(items) - 1, n)})]


def dense_check(A, B, H, p):
    """The present server's two-way GICP and acceptance on clouds ``A`` (target map) and ``B`` (source map) from
    ``H`` (target map from source map).  dict(accepted, failed, fitness, inliers, closure, H, seconds, points)."""
    import small_gicp
    t0 = time.perf_counter()
    res = dict(points=[int(len(A)), int(len(B))], accepted=False, failed=[])
    if len(A) < p.min_points or len(B) < p.min_points:
        res["failed"] = ["insufficient_assembled_points"]
        return res
    kw = dict(registration_type="GICP", downsampling_resolution=p.voxel_m, max_correspondence_distance=p.correspondence_m,
              num_threads=p.threads)
    f = small_gicp.align(A, B, init_T_target_source=H, **kw)
    b = small_gicp.align(B, A, init_T_target_source=inv(H), **kw)
    ff = f.error / f.num_inliers if f.num_inliers else math.inf
    fb = b.error / b.num_inliers if b.num_inliers else math.inf
    closure = f.T_target_source @ b.T_target_source
    ct = float(np.linalg.norm(closure[:3, 3]))
    cr = float(math.acos(max(-1.0, min(1.0, (np.trace(closure[:3, :3]) - 1) / 2))))
    failed = []
    if not f.converged:
        failed.append("forward_not_converged")
    if not b.converged:
        failed.append("reverse_not_converged")
    if f.num_inliers < p.min_inliers:
        failed.append("forward_gicp_inliers")
    if b.num_inliers < p.min_inliers:
        failed.append("reverse_gicp_inliers")
    if ct > p.max_closure_m:
        failed.append("inverse_translation_error")
    if cr > p.max_closure_rad:
        failed.append("inverse_rotation_error")
    if not (ff <= p.max_error_per_inlier and fb <= p.max_error_per_inlier):
        failed.append("gicp_fitness")
    res.update(accepted=not failed, failed=failed, fitness=[float(ff), float(fb)], inliers=[int(f.num_inliers), int(b.num_inliers)],
               closure=[ct, cr], H=np.asarray(f.T_target_source), seconds=time.perf_counter() - t0)
    return res


class Guided:
    def __init__(self, worker, params=None):
        self.w, self.p = worker, params or Params()
        self.contradiction = None               # SKID_CROSS_CONTRADICTION: commergepp_contradiction.Contradiction
        self.checks, self.scans, self.next_id = {}, {}, 1
        self.rounds, self.rejected, self.passed, self.seen, self.done = {}, set(), set(), {}, set()
        self.refined = {}                       # (prior, anchor) -> its registration: an anchor is registered once
        self.said = {}                          # prior -> (anchors, candidates) last reported without a second place

    # ---------------------------------------------------------------- geometry on the server's keyframes
    def thin(self, r):
        """r's keyframes, none within 0.3 m of the one kept before it (a standing robot is one keyframe)."""
        side, ks, last = self.w.srv.side[r], [], None
        for k in side.keys:
            q = side.X[k][:3, 3]
            if last is None or np.linalg.norm(q - last) >= 0.3:
                ks.append(k)
                last = q
        return ks

    def anchors(self, r, s, H):
        srv, p = self.w.srv, self.p
        kr, ks = self.thin(r), self.thin(s)
        if len(kr) < 3 or len(ks) < 3:
            return []
        PR = np.array([srv.side[r].X[k][:3, 3] for k in kr])
        PS = np.array([srv.side[s].X[k][:3, 3] for k in ks])
        sS = cumulative(PS)
        Q = PS @ H[:3, :3].T + H[:3, 3]
        tree, out = cKDTree(PR[:, :2]), []
        for pos in np.arange(0.0, sS[-1] + 1e-6, p.step_m):
            i = min(int(np.searchsorted(sS, pos)), len(ks) - 1)
            d, j = tree.query(Q[i, :2])
            if d > p.reach_m:
                continue
            dd, jj = tree.query(Q[i, :2], k=min(p.nearest, len(kr)), distance_upper_bound=d + 10.0)
            SA = sorted(kr[q] for q, x in zip(np.atleast_1d(jj), np.atleast_1d(dd)) if np.isfinite(x))
            SB = [ks[m] for m in range(len(ks)) if abs(sS[m] - sS[i]) <= p.half_m]
            out.append((kr[j], ks[i], SA, SB, float(d)))
        return out

    def refine(self, r, s, SA, SB, a0, b0, H):
        from commergepp.hypothesis import Cross
        from commergepp.inlier.register import refine, submap
        srv = self.w.srv
        R, C, ic = srv.side[r], srv.side[s], srv.ic.inlier
        A = submap([(R.X[k], *R.kf[k]) for k in SA], SA.index(a0), ic)
        B = submap([(C.X[k], *C.kf[k]) for k in SB], SB.index(b0), ic)
        T, f = refine(np.asarray(B[0].p), np.asarray(A[0].p), inv(R.X[a0]) @ H @ C.X[b0], **srv._refine)
        c = Cross(a0, b0, f, T, R.X[a0], C.X[b0], ra=r, rb=s)
        c.keyframes, c.keypoints = (len(SA), len(SB)), (len(A[0].p), len(B[0].p))
        return c

    def distinct(self, r, ks):
        """``ks`` of robot r without those standing where another of them stands, at most dense_keyframes."""
        side, out, P = self.w.srv.side[r], [], []
        for k in sorted(ks):
            q = side.X[k][:3, 3]
            if not P or min(np.linalg.norm(q - x) for x in P) >= 0.3:
                out.append(k)
                P.append(q)
        return spread(out, self.p.dense_keyframes)

    # ---------------------------------------------------------------- per keyframe
    def step(self, now):
        from commergepp.hypothesis import consistent, max_clique, span
        srv, p = self.w.srv, self.p
        for (r, s), pair in srv.pairs.items():
            joined = srv.graph.joined
            if [r in joined, s in joined].count(True) != 1 or not pair.pool:
                continue
            if any(c["pair"] == (r, s) for c in self.checks.values()) or self.rounds.get((r, s), 0) >= p.max_rounds:
                continue
            n = len(srv.side[r].keys) + len(srv.side[s].keys)
            clique = max_clique(pair.adj)
            for i in sorted(range(len(pair.pool)), key=lambda i: (i not in clique, -pair.pool[i].score)):
                c1 = pair.pool[i]
                key = (r, s, c1.a, c1.b)
                if getattr(c1, "guided", False) or key in self.rejected or n - self.seen.get(key, -p.grow) < p.grow:
                    continue
                self.seen[key] = n
                self.look(r, s, c1, now)
                break

    def look(self, r, s, c1, now):
        """The candidates of prior ``c1``; if they could meet the join rule, the dense check is started."""
        from commergepp.hypothesis import consistent, max_clique, span
        srv, p, key = self.w.srv, self.p, (r, s, c1.a, c1.b)
        got = []
        for an in self.anchors(r, s, c1.H):
            if (r, s, an[0], an[1]) in self.done:
                continue
            k = key + (an[0], an[1])
            if k not in self.refined:
                self.refined[k] = self.refine(r, s, an[2], an[3], an[0], an[1], c1.H)
            got.append((an, self.refined[k]))
        kept = [(an, g) for an, g in got if g.score >= srv.threshold and consistent(c1, g, srv.S, srv.jc.pcm_chi2)]
        pool = [c for c in srv.pairs[(r, s)].pool if c is c1 or consistent(c1, c, srv.S, srv.jc.pcm_chi2)] + [g for _, g in kept]
        adj = {i: {j for j in range(len(pool)) if j != i and consistent(pool[i], pool[j], srv.S, srv.jc.pcm_chi2)}
               for i in range(len(pool))}
        best = [pool[i] for i in max_clique(adj)]
        row = dict(stamp=float(now), target_robot_id=self.w.id[r], source_robot_id=self.w.id[s],
                   prior=[int(c1.a), int(c1.b)], prior_fit=float(c1.score), anchors=len(got), candidates=len(kept),
                   candidates_span_m=float(span(best)) if best else 0.0)
        if not kept or len(best) < srv.jc.min_clique or span(best) < srv.jc.min_span:
            if self.said.get(key) != (len(got), len(kept)):          # the data holds no second place: the drive's case
                self.said[key] = (len(got), len(kept))
                self.w.say("guided", result="no_second_place", **row)
            return
        # the candidates that are min_span from the prior's keyframe first (they carry the span), the nearest to the
        # other robot's keyframes first among them
        far = lambda g: float(np.linalg.norm(g.X_b[:3, 3] - c1.X_b[:3, 3])) >= srv.jc.min_span
        kept.sort(key=lambda x: (not far(x[1]), x[0][4]))
        kept = kept[:p.max_anchors]
        sets = getattr(c1, "sets", ([c1.a], [c1.b]))
        check = dict(id=self.next_id, pair=(r, s), c1=c1, asked=now, row=row, key=key,
                     prior_sets=(self.distinct(r, sets[0]), self.distinct(s, sets[1])),
                     anchors=[(g, self.distinct(r, an[2]), self.distinct(s, an[3]), an[4]) for an, g in kept])
        self.next_id += 1
        self.rounds[(r, s)] = self.rounds.get((r, s), 0) + 1
        self.checks[check["id"]] = check
        if key in self.passed:
            self.ask(check, "candidates", now)
        else:
            self.ask(check, "prior", now)

    def ask(self, check, stage, now):
        r, s = check["pair"]
        if stage == "prior":
            want = {(r, k) for k in check["prior_sets"][0]} | {(s, k) for k in check["prior_sets"][1]}
        else:
            want = set()
            for g, SA, SB, _ in check["anchors"]:
                want |= {(r, k) for k in SA} | {(s, k) for k in SB}
        check.update(stage=stage, want=want, asked=now)
        need = sorted(k for k in want if k not in self.scans)
        self.w.say("guided", result="scans_asked", check=check["id"], stage=stage, scans=len(need), **dict(check["row"], stamp=float(now)))
        if need:
            self.w.say("scans_wanted", check=check["id"], scans=[[self.w.id[x], int(k)] for x, k in need])
        else:
            self.advance(check, now)

    def scan(self, robot, keyframe, points, now):
        """A scan the node got from a robot (None: the robot no longer has it)."""
        self.scans[(robot, int(keyframe))] = points
        for check in list(self.checks.values()):
            if all(k in self.scans for k in check["want"]):
                self.advance(check, now)

    def fetch(self, pair, want, now, then):
        """SKID_MATCHER=solid: ``then(check, time)`` once every scan of ``want`` {(robot, keyframe)} is here (or missing)."""
        check = dict(id=self.next_id, pair=pair, stage="register", want=set(want), asked=now, on_scans=then)
        self.next_id += 1
        self.checks[check["id"]] = check
        need = sorted(k for k in check["want"] if k not in self.scans)
        if need:
            self.w.say("scans_wanted", check=check["id"], scans=[[self.w.id[x], int(k)] for x, k in need])
        else:
            self.advance(check, now)

    def candidates(self, pair, cands, now, key, row, source, **more):
        """SKID_MATCHER=solid: the dense check of registered hypotheses [(Cross, SA, SB)], then the pool, as a meeting's."""
        r, s = pair
        check = dict(id=self.next_id, pair=pair, c1=cands[0][0], asked=now, key=key, row=row, prior_sets=([], []), source=source,
                     anchors=[(c, self.distinct(r, A), self.distinct(s, B), 0.0) for c, A, B in cands], **more)
        self.next_id += 1
        self.checks[check["id"]] = check
        self.ask(check, "candidates", now)

    def cloud(self, r, ks, min_range_m=None):
        min_range_m = self.p.min_range_m if min_range_m is None else min_range_m
        side, P = self.w.srv.side[r], []
        for k in ks:
            q = self.scans.get((r, k))
            if q is None or not len(q):
                continue
            q = q[np.linalg.norm(q, axis=1) >= min_range_m].astype(np.float64)
            T = side.X[k]
            P.append(q @ T[:3, :3].T + T[:3, 3])
        return np.vstack(P) if P else np.zeros((0, 3))

    def placed(self, r, ks):
        """[(scan in the sensor frame, its pose in r's map)] of the keyframes ``ks`` of r whose scan is here."""
        S = [(self.scans.get((r, k)), self.w.srv.side[r].X[k]) for k in ks]
        return [(q, T) for q, T in S if q is not None and len(q)]

    def judged(self, r, s, SA, SB, H):
        """The dense check of r's keyframes ``SA`` and s's ``SB`` from ``H``, by the rule that is switched on."""
        q = dense_check(self.cloud(r, SA), self.cloud(s, SB), H, self.p)
        if self.contradiction is not None:
            self.contradiction.judge(q, self.placed(r, SA), self.placed(s, SB))
        return q

    def note(self, check, now, **more):
        want = check["want"]
        return dict(check["row"], check=check["id"], stamp=float(now), stage=check["stage"], scans=len(want),
                    scans_missing=int(sum(self.scans.get(k) is None for k in want)),
                    scan_points=int(sum(len(self.scans[k]) for k in want if self.scans.get(k) is not None)), **more)

    def drop(self, check):
        del self.checks[check["id"]]
        keep = getattr(getattr(self.w, "solid", None), "keep_scans", 0)     # SKID_MATCHER=solid: asked for once, used again
        for k in list(self.scans):
            if not any(k in c["want"] for c in self.checks.values()) and (self.scans[k] is None or len(self.scans) > keep):
                del self.scans[k]

    def advance(self, check, now):
        """All scans of the check's stage are here: the dense check of the prior, then of each candidate."""
        from commergepp.hypothesis import Cross
        if check.get("on_scans"):                 # SKID_MATCHER=solid: scans for a registration
            return check["on_scans"](check, now)
        srv, p = self.w.srv, self.p
        r, s = check["pair"]
        c1 = check["c1"]
        # SKID_MEET_MATE_REGISTER (check["proximity"]): a pair with both robots in the map is checked too -- its
        # hypotheses go to the server's graph check (Server._hypothesis), not to a pool
        both_in = not check.get("proximity") and r in srv.graph.joined and s in srv.graph.joined
        if both_in:
            self.w.say("guided", result="joined_meanwhile", **self.note(check, now))
            return self.drop(check)
        if check["stage"] == "prior":
            res = self.judged(r, s, *check["prior_sets"], c1.H)
            check["prior_check"] = {k: res.get(k) for k in ("points", "fitness", "inliers", "closure", "failed", "seconds")}
            check["prior_check"].update((k, res[k]) for k in SEEN_THROUGH if k in res)
            if not res["accepted"]:
                self.rejected.add(check["key"])
                self.w.say("guided", result="prior_rejected", prior_check=check["prior_check"], **self.note(check, now))
                return self.drop(check)
            self.passed.add(check["key"])
            self.w.say("guided", result="prior_passed", prior_check=check["prior_check"], **self.note(check, now))
            return self.ask(check, "candidates", now)
        logged, kept, made = len(srv.log), 0, []
        for g, SA, SB, d in check["anchors"]:
            if not check.get("proximity") and r in srv.graph.joined and s in srv.graph.joined:
                break
            self.done.add((r, s, g.a, g.b))
            q = self.judged(r, s, SA, SB, g.H)
            reason = "kept" if q["accepted"] else ",".join(q["failed"])
            self.w.say("guided_registration", stamp=float(now), check=check["id"], target_robot_id=self.w.id[r],
                       source_robot_id=self.w.id[s], target_keyframe_id=int(g.a), source_keyframe_id=int(g.b),
                       distance_m=float(d), fit=float(g.score), scans=[len(SA), len(SB)], points=q["points"],
                       dense_fitness=q.get("fitness"), dense_inliers=q.get("inliers"), closure=q.get("closure"),
                       seconds=q.get("seconds"), kept=bool(q["accepted"]), reason=reason,
                       **{k: q[k] for k in SEEN_THROUGH if k in q})
            if not q["accepted"]:
                continue
            c = Cross(g.a, g.b, g.score, inv(g.X_a) @ q["H"] @ g.X_b, g.X_a, g.X_b, ra=r, rb=s)
            c.guided, c.keyframes, c.keypoints = True, g.keyframes, g.keypoints
            c.near_dbm = getattr(g, "near_dbm", None)     # SKID_JOIN_CLOSE: how near the robots were at the attempt
            c.source = check.get("source", "guided")      # SKID_MEET_DIRECT: "meet_direct" 
            kept += 1
            srv._hypothesis(c)                    # the branch's pool and join rule (both in the map: its graph check)
            made.append(c)
        srv._optimize()
        self.w.say("guided", result="checked", prior_check=check.get("prior_check"), kept=kept, **self.note(check, now))
        self.drop(check)
        self.w.report(logged)                     # a join, if the rule is now met
        if check.get("on_done"):                  # SKID_MEET_MATE_REGISTER: the meeting's closing event
            check["on_done"](made, now)
