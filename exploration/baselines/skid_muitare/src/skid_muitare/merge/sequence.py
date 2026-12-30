"""AutoMerge-style sequence selection, online, for two robots that are still exploring (MUI-TARE's source of
"matched sequences", Alg. 1 line 2; the paper uses AutoMerge, whose online code is not public).

The selection itself is Commerge's re-implementation of AutoMerge's selection (``commerge.baselines.automerge``,
public, BSD-3), called unchanged on the cosine affinity of the two robots' place descriptors (this environment's
R-SOLiD, 40 values per keyframe). This module only prepares its input and reads its output:

* keyframes are thinned to one per ``spacing_m`` of travel (the sequence search assumes that both robots move about
  one keyframe per step; this environment makes one keyframe per second, also when a robot stands);
* only keyframes whose scans the robots still hold are used (their scan cache is ``history_keyframes`` long);
* the search also runs on the reversed query order, for an overlap driven in opposite directions (the baseline
  alone only finds same-direction sequences);
* every region the baseline returns holds a matched sequence (the longest chain of the matches the baseline built
  its regions from, inside that region), with its length L and descriptor distance of Eq. 1;
* of all regions of both directions the one whose matched sequence has the highest inner connection w (Eq. 1) is
  the overlap: MUI-TARE's own measure of a match. The baseline itself ranks its regions by mean similarity and area,
  for whole recorded sequences; on two robots' growing histories that rank often put a large region without a
  sequence before the true overlap (test_sequence.py holds the cases);
* the scans of the region are asked for, thinned evenly to ``max_region_keyframes`` per robot when it is larger
  (what this environment's own registration joins per side).

The baseline clusters with scikit-learn, or SciPy >= 1.7. Where neither is available (this image: SciPy 1.3) the
k-means of this module takes its place (k-means++ seeding, Lloyd iterations, fixed seed).
"""
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .coordinator import MatchedSequence
from .inner_connection import ConnectionParams, feature_distance, inner_connection


@dataclass(frozen=True)
class OnlineParams:
    spacing_m: float = 1.0            # keyframe thinning
    history_keyframes: int = 512      # the robots' scan cache in this environment (keyframes as they are made)
    history_margin: int = 24          # keyframes that arrive while a selection is on its way
    max_region_keyframes: int = 10    # scans asked per robot for one registration (this environment's registration joins 10)
    search_reverse: bool = True
    min_length: int = 3               # matched keyframes of a valid sequence (IsMatchValid)
    max_gap: int = 2                  # query keyframes without a match tolerated inside a sequence
    line_tolerance: int = 2           # deviation (keyframes) from a unit-slope line between matches
    # AutoMergeParams of the baseline. ds and min_area are sized for the online history; the rest
    # are the baseline's defaults.
    min_area: int = 1
    ds: int = 10
    contrast_r: int = 50
    vmin: float = 0.8
    vmax: float = 1.2
    r_window: int = 10
    ratio: float = 0.8
    n_clusters: int = 5
    ransac_iters: int = 100
    padding: int = 20
    seed: int = 0


def kmeans_numpy(points, k, seed):
    """Labels of a k-means clustering: k-means++ seeding and Lloyd iterations, deterministic."""
    points = np.asarray(points, dtype=float)
    rng = np.random.RandomState(seed)
    centres = [points[rng.randint(len(points))]]
    for _ in range(1, k):
        d2 = np.min([np.sum((points - c) ** 2, axis=1) for c in centres], axis=0)
        total = d2.sum()
        centres.append(points[rng.choice(len(points), p=d2 / total)] if total > 0 else centres[0])
    centres = np.array(centres)
    labels = np.zeros(len(points), dtype=int)
    for iteration in range(100):
        new = np.argmin(((points[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2), axis=1)
        if iteration and np.array_equal(new, labels):
            break
        labels = new
        for c in range(k):
            if np.any(labels == c):
                centres[c] = points[labels == c].mean(axis=0)
    return labels


def baseline():
    """Commerge's AutoMerge baseline module, with a k-means it can run in this environment."""
    from commerge.baselines import automerge
    try:
        import sklearn.cluster  # noqa: F401
    except ImportError:
        import inspect
        from scipy.cluster.vq import kmeans2
        if 'seed' not in inspect.signature(kmeans2).parameters:
            automerge._kmeans = kmeans_numpy
    return automerge


class KeyframeStore:
    """Thinned keyframes of one robot: a keyframe is kept when the robot has moved ``spacing_m``
    since the last kept one, and dropped when its scan has left the robot's cache."""

    def __init__(self, params=OnlineParams()):
        self.params = params
        self.reset()

    def reset(self):
        self.ids, self.positions, self.descriptors, self._arrival = [], [], [], []
        self.received = 0
        self.last_id = -1

    def add(self, keyframe_id, position, descriptor):
        """Returns True when the keyframe was kept."""
        if keyframe_id <= self.last_id:
            return False
        self.last_id = int(keyframe_id)
        self.received += 1
        position = np.asarray(position, dtype=float).reshape(3)
        kept = not self.positions or np.linalg.norm(position - self.positions[-1]) >= self.params.spacing_m
        if kept:
            self.ids.append(int(keyframe_id))
            self.positions.append(position)
            self.descriptors.append(np.asarray(descriptor, dtype=float).reshape(-1))
            self._arrival.append(self.received)
        horizon = self.received - (self.params.history_keyframes - self.params.history_margin)
        while self._arrival and self._arrival[0] <= horizon:
            for column in (self.ids, self.positions, self.descriptors, self._arrival):
                del column[0]
        return kept

    def __len__(self):
        return len(self.ids)

    def arrays(self):
        if not self.ids:
            return np.zeros(0, dtype=np.int64), np.zeros((0, 3)), np.zeros((0, 0))
        return np.array(self.ids, dtype=np.int64), np.array(self.positions), np.array(self.descriptors)


@dataclass
class Overlap:
    """The selected region and its matched sequence, in keyframe ids."""
    region_a: List[int]
    region_b: List[int]
    pairs: List[Tuple[int, int]]
    length: int
    distance: float
    reverse: bool
    score: float
    ratio: float
    box: Tuple[int, int, int, int]

    @property
    def exchange_pairs(self):
        """The matched pairs whose two keyframes are both among the scans asked for (always the last pair)."""
        a, b = set(self.region_a), set(self.region_b)
        return [p for p in self.pairs if p[0] in a and p[1] in b]

    def sequence(self, target, source, stamp=0.0, selection_id=0):
        return MatchedSequence(target, source, list(self.pairs), self.length, self.distance,
                               list(self.region_a), list(self.region_b), stamp, selection_id)


def _longest_run(matches, max_gap, tolerance):
    """Longest chain of matches (a, b), sorted by b, whose neighbours are at most ``max_gap``
    unmatched query keyframes apart and stay on a unit-slope line within ``tolerance``."""
    best, run = [], []
    for a, b in matches:
        if run:
            db, da = b - run[-1][1], a - run[-1][0]
            if not (0 < db <= max_gap + 1 and abs(da - db) <= tolerance):
                run = []
        run.append((a, b))
        if len(run) > len(best):
            best = list(run)
    return best


def _search(affinity, params, module):
    """Every region of the baseline on this affinity that holds a matched sequence, in the
    baseline's order: [(box, ratio, run, score)]."""
    p = module.AutoMergeParams(min_area=params.min_area, contrast_r=params.contrast_r, ds=params.ds,
                               vmin=params.vmin, vmax=params.vmax, r_window=params.r_window, ratio=params.ratio,
                               n_clusters=params.n_clusters, ransac_iters=params.ransac_iters,
                               padding=params.padding, best_only=False, seed=params.seed)
    ds = p.ds + (p.ds % 2)
    if min(affinity.shape) < ds + 2:
        return []
    regions = module.automerge_regions(affinity, p)
    if not regions:
        return []
    # The matches the baseline built its regions from (same functions, same input).
    m = module.sequence_matches(module.enhance_contrast(np.clip(1.0 - affinity, 0, 1), p.contrast_r), p)
    rows = affinity.shape[0]
    good = [(min(int(m[q, 0]), rows - 1), q) for q in range(len(m)) if np.isfinite(m[q, 0]) and m[q, 1] < p.ratio]
    found = []
    for (a0, a1, b0, b1), ratio in regions:
        run = _longest_run([(a, q) for a, q in good if a0 <= a < a1 and b0 <= q < b1],
                           params.max_gap, params.line_tolerance)
        if run:
            # The baseline's region score: similar sequences and a large overlap first.
            score = 0.7 * float(affinity[a0:a1, b0:b1].mean()) + 0.3 * min((a1 - a0) * (b1 - b0) / 50000.0, 1.0)
            found.append(((a0, a1, b0, b1), float(ratio), run, score))
    return found


def _region_ids(ids, lo, hi, keep, limit):
    """Keyframe ids of the region [lo, hi): all of them, or ``limit`` of them spread evenly when the
    region is larger. The indices in ``keep`` are always among them."""
    index = np.arange(lo, hi)
    if len(index) > limit:
        keep = sorted(set(int(k) for k in keep if lo <= int(k) < hi))[:limit]
        spread = index[np.linspace(0, len(index) - 1, max(limit - len(keep), 0)).round().astype(int)]
        index = np.unique(np.concatenate([spread, np.asarray(keep, dtype=int)]).astype(int))
    return [int(ids[i]) for i in index]


def select_overlap(ids_a, descriptors_a, ids_b, descriptors_b, params=OnlineParams(), module=None,
                   connection=ConnectionParams()) -> Optional[Overlap]:
    """The overlap between robot A (reference) and robot B (query): of the regions AutoMerge's selection finds, the
    one whose matched sequence has the highest inner connection.

    ids: keyframe ids in travel order; descriptors: (N, D) place descriptors (SOLiD range part).
    Returns None when the baseline selects no region with a matched sequence.
    """
    from commerge.selection import cosine_affinity
    module = module or baseline()
    ids_a, ids_b = np.asarray(ids_a), np.asarray(ids_b)
    da, db = np.asarray(descriptors_a, dtype=float), np.asarray(descriptors_b, dtype=float)
    if len(ids_a) != len(da) or len(ids_b) != len(db):
        raise ValueError('one descriptor per keyframe id')
    if len(ids_a) == 0 or len(ids_b) == 0:
        return None
    affinity = cosine_affinity(da, db)
    candidates = []
    for reverse in ((False, True) if params.search_reverse else (False,)):
        found = _search(affinity[:, ::-1] if reverse else affinity, params, module)
        for box, ratio, run, score in found:
            if reverse:
                n = affinity.shape[1]
                box = (box[0], box[1], n - box[3], n - box[2])
                run = [(a, n - 1 - b) for a, b in run]
            distance = feature_distance(da[[a for a, _ in run]], db[[b for _, b in run]])
            candidates.append((inner_connection(distance, len(run), connection), box, ratio, run, score, reverse, distance))
    if not candidates:
        return None
    # Eq. 1 ranks the matched sequences (first found wins a tie: the baseline's order, forward before reverse)
    best = max(candidates, key=lambda c: c[0])
    _, (a0, a1, b0, b1), ratio, run, score, reverse, distance = best
    rows = [a for a, _ in run]
    cols = [b for _, b in run]
    return Overlap(region_a=_region_ids(ids_a, a0, a1, [rows[-1]], params.max_region_keyframes),
                   region_b=_region_ids(ids_b, b0, b1, [cols[-1]], params.max_region_keyframes),
                   pairs=[(int(ids_a[a]), int(ids_b[b])) for a, b in run], length=len(run),
                   distance=distance, reverse=reverse, score=score, ratio=ratio,
                   box=(int(a0), int(a1), int(b0), int(b1)))
