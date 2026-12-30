# Matching without InLiER, SKID_MATCHER=solid (default inlier: this module is not loaded).
"""SOLiD finds the places, KISS-Matcher + small_gicp register them.  Replaces, for every pair with this worker's own robot:

  search        InLiER's affinity regions -> each keyframe's R-SOLiD (record D) against the pair's keyframes held so far:
                the best one of the other robot among the KNN nearest (the robot's own count, as in core's MapFusion),
                cosine similarity >= MIN_SIMILARITY
  registration  Server._register (InLiER tokens and keypoints) -> KISS-Matcher, then small_gicp (core's KissGicp settings,
                skid_kiss_register) on the JOINED scans of up to 10 keyframes per side: the proposals above and the
                meetings (commergepp_meet) alike.  The scans are asked for first, as for the dense check
  fit gate      share of the source's InLiER keypoints within 0.5 m of the target's -> the same share of the source's scan
                points (VOXEL_M voxels), the same limit (commerge.fit)
  second place  Guided.step refines InLiER keypoints -> not run; SOLiD's proposals give the second places

The rest is the same as with InLiER: the two-way dense check, the level gate, the anchor-level gate, the pool and join
rule, the graph check and the back end's PCM.  One rule is added: a proposal is tried only if one of its two keyframes
is NEW_GROUND_M away from those of every proposal of the pair tried before, so that two standing robots do not confirm
one registration with itself; JOINED_GROUND_M once the pair is in one map, where a proposal only corrects the frame."""
import os
import struct
import subprocess
import time

import numpy as np
from scipy.spatial import cKDTree

inv = np.linalg.inv


class Params:
    knn = 30                    # MapFusionConfig / solid::Config: nearest keyframes looked at
    min_similarity = 0.5        # MapFusionConfig::loop_threshold 0.5
    new_ground_m = 2.0          # as the meetings' rearm_m
    joined_ground_m = 10.0      # the same once the pair is in one map: a loop now and then holds the frame, more only cost time
    joined_near_m = 20.0        # and only where the map puts the two keyframes this near each other
    dropped_every_s = 60.0      # proposal_dropped: at most one line per pair in this time
    keep_scans = 400            # scans kept for further registrations (about 80 kB each), so that none is sent twice
    half_m = 5.0                # a proposal's keyframes: within this much path of it (guided's half_m)
    thin_m = 0.3                # keyframes closer than this to the one kept before are one place
    voxel_m = 0.4               # the fit share's points
    fit_m = 0.5                 # the fit share's radius (InLiER's refine: FIT)
    restart = 100               # KISS-Matcher v1.0.2 leaks memory per call: its process is replaced after this many


class Kiss:
    """skid_kiss_register: one process, a pair of clouds in, the transform target <- source out."""

    def __init__(self, path, restart):
        self.path, self.restart, self.p, self.n = path, restart, None, 0

    def __call__(self, target, source):
        if self.p is None or self.n >= self.restart:
            self.close()
            self.p, self.n = subprocess.Popen([self.path], stdin=subprocess.PIPE, stdout=subprocess.PIPE), 0
        self.n += 1
        for c in (target, source):
            c = np.ascontiguousarray(c, dtype="<f4")
            self.p.stdin.write(struct.pack("<I", len(c)) + c.tobytes())
        self.p.stdin.flush()
        b = self.p.stdout.read(1 + 16 * 8)
        if len(b) != 129:
            raise RuntimeError("skid_kiss_register ended")
        return bool(b[0]), np.frombuffer(b, "<f8", 16, 1).reshape(4, 4).copy()

    def close(self):
        if self.p is not None:
            self.p.stdin.close()
            self.p.wait()
            self.p = None


def voxel(P, size):
    return P[np.unique(np.floor(P / size).astype(np.int64), axis=0, return_index=True)[1]]


def search(query, other, own, p):
    """Index in ``other`` (n x d, unit rows) of the proposal for ``query`` (unit), or None.  ``own``: the query robot's own
    keyframes, the query itself among them: they compete for the ``p.knn`` places."""
    n = len(other)
    if not n or n + len(own) <= p.knn:
        return None
    s = np.concatenate([other @ query, own @ query])
    for j in np.argsort(-s, kind="stable")[:p.knn]:
        if j < n:
            return int(j) if s[j] >= p.min_similarity else None
    return None


class Solid:
    def __init__(self, worker, params=None, kiss=None):
        if worker.guided is None:
            raise ValueError("SKID_MATCHER=solid needs SKID_COMMERGEPP_GUIDED=on (the dense check)")
        path = os.environ.get("SKID_KISS_REGISTER", "")
        if kiss is None and not os.access(path, os.X_OK):
            raise ValueError("SKID_MATCHER=solid needs SKID_KISS_REGISTER, the skid_kiss_register executable (%r)" % path)
        self.w, self.p = worker, params or Params()
        self.keep_scans = self.p.keep_scans
        self.kiss = kiss or Kiss(path, self.p.restart)
        self.vec = {r: {} for r in worker.names}        # robot -> keyframe -> unit R-SOLiD
        self.tried, self.busy = {}, set()               # pair -> [(own position, its position)]; pairs with a proposal under way
        self.dropped = {}                               # pair -> what SKID_JOIN_CLOSE dropped so far (log only)
        srv = worker.srv
        srv.cc.every = 10 ** 9                          # no affinity regions
        srv._affinity = lambda side, tok, kp, q: np.zeros(len(side.keys))
        srv._register = self._none

    @staticmethod
    def _none(*_):
        raise RuntimeError("SKID_MATCHER=solid: InLiER registration asked for")

    # ---------------------------------------------------------------- search
    def descriptor(self, robot, keyframe, v):
        v = np.asarray(v, dtype=np.float64)
        n = np.linalg.norm(v)
        if not np.isfinite(n) or n == 0:
            return
        self.vec[robot][keyframe] = v / n

    def keyframe(self, robot, k, now):
        """Keyframe ``k`` of ``robot`` is in: the proposals of each pair of this worker's own robot it belongs to."""
        srv, me = self.w.srv, self.w.names[0]
        q = self.vec[robot].get(k)
        if q is None:
            return
        for mate in self.w.names[1:]:
            if robot not in (me, mate):
                continue
            other = mate if robot == me else me
            ko = [j for j in srv.side[other].keys if j in self.vec[other]]
            if not ko:
                continue
            own = np.array([self.vec[robot][j] for j in srv.side[robot].keys if j in self.vec[robot]])
            j = search(q, np.array([self.vec[other][x] for x in ko]), own, self.p)
            if j is not None:
                a, b = (k, ko[j]) if robot == me else (ko[j], k)
                self.propose(me, mate, a, b, now)

    def propose(self, r, s, a, b, now):
        srv, pair = self.w.srv, (r, s)
        pa, pb = srv.side[r].X[a][:3, 3], srv.side[s].X[b][:3, 3]
        joined = {r, s} <= set(srv.graph.joined)
        near = getattr(self.w, "near", None)
        if near is not None and not joined:              # SKID_JOIN_CLOSE: it would not count
            if near.close(r, s, now) is None:
                return self.note_dropped(pair, "not_close", now)
            if not near.recent(r, a) or not near.recent(s, b):
                return self.note_dropped(pair, "old_keyframes", now)
        if joined and np.linalg.norm((inv(srv.graph.pose((r, a))) @ srv.graph.pose((s, b)))[:3, 3]) > self.p.joined_near_m:
            return                                       # the map puts the two places apart: the graph check would refuse it
        d = self.p.joined_ground_m if joined else self.p.new_ground_m
        if pair in self.busy or any(np.linalg.norm(pa - x) < d and np.linalg.norm(pb - y) < d
                                    for x, y in self.tried.get(pair, [])):
            return
        self.tried.setdefault(pair, []).append((pa.copy(), pb.copy()))
        self.busy.add(pair)
        SA, SB = self.around(r, a), self.around(s, b)
        row = dict(target_robot_id=self.w.id[r], source_robot_id=self.w.id[s])

        def registered(got, at):
            self.busy.discard(pair)
            c, missing = got[0]
            fit = c.score >= srv.threshold
            self.w.say("solid_proposal", stamp=float(at), target_keyframe_id=int(a), source_keyframe_id=int(b),
                       fit=float(c.score), passed_fit=bool(fit), scans_missing=missing, **row)
            if fit:
                self.w.guided.candidates(pair, [(c, SA, SB)], at, ("solid", r, s, int(a), int(b)),
                                         dict(row, stamp=float(at), prior=[int(a), int(b)], prior_fit=float(c.score), anchors=1,
                                              candidates=1, candidates_span_m=0.0), "solid", proximity=True)

        self.register(pair, [(SA, SB, a, b)], now, registered)

    def note_dropped(self, pair, reason, now):
        """Log only: the proposals of ``pair`` that SKID_JOIN_CLOSE dropped so far, counted; a line at the first one and then at
        most every dropped_every_s, with the next one dropped. Such a proposal was not checked further: not whether its place was
        tried before, and not whether it is right. The last counts of a run can be up to that time old."""
        d = self.dropped.setdefault(pair, dict(not_close=0, old_keyframes=0, first=float(now), said=None))
        d[reason] += 1
        if d["said"] is None or now - d["said"] >= self.p.dropped_every_s:
            d["said"] = now
            self.w.say("proposal_dropped", stamp=float(now), target_robot_id=self.w.id[pair[0]], source_robot_id=self.w.id[pair[1]],
                       since=d["first"], not_close=d["not_close"], old_keyframes=d["old_keyframes"])

    def around(self, r, k):
        """r's keyframes held within half_m of path of ``k`` (thinned)."""
        from commergepp_meet import path_lengths, thin
        side = self.w.srv.side[r]
        ks = sorted(set(thin(side.keys, [side.X[x][:3, 3] for x in side.keys], self.p.thin_m)) | {k})
        L = path_lengths(np.array([side.X[x][:3, 3] for x in ks]))
        i = ks.index(k)
        return [x for x, y in zip(ks, L) if abs(y - L[i]) <= self.p.half_m]

    # ---------------------------------------------------------------- registration
    def register(self, pair, sets, now, then):
        """``sets`` [(SA, SB, a0, b0)] registered once their scans are here: ``then([(Cross, scans missing)], time)``."""
        g, (r, s) = self.w.guided, pair
        jobs = [(g.distinct(r, SA), g.distinct(s, SB), a0, b0) for SA, SB, a0, b0 in sets]

        near = getattr(self.w, "near", None)
        level = None if near is None else near.close(r, s, now)

        def scans_here(check, at):
            got = [self.one(pair, *j) for j in jobs]
            for c, _ in got:
                c.near_dbm = level
            then(got, at)                                # may start the dense check on the same scans
            g.drop(check)

        g.fetch(pair, {(r, k) for j in jobs for k in j[0]} | {(s, k) for j in jobs for k in j[1]}, now, scans_here)

    def one(self, pair, SA, SB, a0, b0):
        from commergepp.hypothesis import Cross
        g, srv, (r, s) = self.w.guided, self.w.srv, pair
        Xa, Xb = srv.side[r].X[a0], srv.side[s].X[b0]
        A, B = g.cloud(r, SA, 0.0), g.cloud(s, SB, 0.0)
        missing = int(sum(g.scans.get((r, k)) is None for k in SA) + sum(g.scans.get((s, k)) is None for k in SB))
        T, fit = np.eye(4), 0.0
        if min(len(A), len(B)) >= g.p.min_points:
            into = lambda P, X: (P - X[:3, 3]) @ X[:3, :3]
            ok, T = self.kiss(into(A, Xa), into(B, Xb))
            if ok:
                H, V = Xa @ T @ inv(Xb), voxel(B, self.p.voxel_m)
                d, _ = cKDTree(voxel(A, self.p.voxel_m)).query(V @ H[:3, :3].T + H[:3, 3], distance_upper_bound=self.p.fit_m)
                fit = float(np.mean(np.isfinite(d)))
        c = Cross(a0, b0, fit, T, Xa, Xb, ra=r, rb=s)
        c.keyframes, c.keypoints, c.sets = (len(SA), len(SB)), (0, 0), (SA, SB)
        return c, missing
