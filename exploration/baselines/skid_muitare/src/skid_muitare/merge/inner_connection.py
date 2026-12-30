"""Inner connection, active-merge distance and verification gain of MUI-TARE (Eq. 1-3 of the RA-L version).

J. Yan et al., "MUI-TARE: Cooperative Multi-Agent Exploration With Unknown Initial Position",
IEEE RA-L 8(7), 2023. Re-implementation from the text; the authors released no code. (The arXiv
version 1 has another Eq. 2 and no values: it is not what this module follows.)

Eq. 1   w = exp( -(||F_i - F_j||^2 + C_w) / (2 L^2 + eps) ),  eps = 1e-4 (footnote 1)
        F_i, F_j: the place descriptors of the overlap, concatenated, so ||F_i - F_j||^2 is the sum over the
        matched keyframes; L: the number of consecutive matched frames.
Eq. 2   A_dist = L_thresh - L_t: the frame viewpoints of the other agent still to visit, each L from Eq. 1
        with ||F_i - F_j|| ~ 0 (the paper's assumption for a correct match):
            A_dist = sqrt(C_w) ( sqrt(-1 / (2 ln w_thresh)) - sqrt(-1 / (2 ln w_t)) )
        The last line of Eq. 2 as printed has sqrt(1 / (2 ln w)), which is not real for w < 1, and its two terms
        in the opposite order of the line before: read here as a misprint of the line above.
Eq. 3   G = (w_t - w_t0 + C_t) / (|t - t0| + eps),  C_t = 2, eps = 1e-4 (footnote 2)

Not in the paper, decided here (README, "Constants of the merge stage"): C_w, w_thresh, the threshold of G, the
unit of t (seconds), and that a keyframe's descriptor is L2-normalised (||f_i - f_j||^2 = 2 (1 - cosine), the
measure the sequence selection uses).
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class ConnectionParams:
    # Eq. 1. eps: footnote 1. w_thresh and C_w are ours: w_thresh 0.5 from the paper's Fig. 5 (W = 0.38: short,
    # unstable overlap; W = 0.51: long, stable overlap), and C_w so that L_thresh = 20 matched keyframes of equal
    # descriptors give w_thresh: C_w = 2 L_thresh^2 ln 2 (then L = 14 gives 0.24 and L = 17 gives 0.38).
    c_w: float = 2.0 * 20.0 ** 2 * math.log(2.0)        # 554.52
    eps: float = 1e-4
    w_thresh: float = 0.5
    # Eq. 3. C_t and eps: footnote 2. With them G is about (2 + rise of w) / t: its threshold is a time budget.
    # Ours: without a rise of w ActiveMerge ends after gain_budget_s (three times the 40 s that 20 frame viewpoints
    # take at 0.5 m/s, the slower ground robot's speed in the campus profile); a rise of 0.1 allows 5 % more.
    c_t: float = 2.0
    gain_eps: float = 1e-4
    gain_budget_s: float = 120.0

    def __post_init__(self):
        if not (self.c_w > 0 and self.eps > 0 and 0 < self.w_thresh < 1):
            raise ValueError('Eq. 1 needs c_w > 0, eps > 0 and 0 < w_thresh < 1')
        if not (self.c_t >= 0 and self.gain_eps > 0 and self.gain_budget_s > 0):
            raise ValueError('Eq. 3 needs c_t >= 0, gain_eps > 0 and gain_budget_s > 0')

    @property
    def gain_thresh(self):
        """Threshold of G, per second: G of an overlap whose w has not risen for gain_budget_s."""
        return self.c_t / (self.gain_budget_s + self.gain_eps)

    @property
    def l_thresh(self):
        """L at which equal descriptors reach w_thresh (Eq. 1 solved for L, ||F_i - F_j|| = 0)."""
        return length_at(self.w_thresh, self)


def feature_distance(desc_a, desc_b):
    """||F_i - F_j||^2 of the concatenated descriptors: the sum over the matched keyframe pairs of the squared
    distance of their L2-normalised descriptors.

    desc_a, desc_b: (K, D) descriptors of the K matched pairs (row k of one matches row k of the
    other). Each pair adds a value in [0, 4]; 0 when there is no pair.
    """
    a = np.atleast_2d(np.asarray(desc_a, dtype=float))
    b = np.atleast_2d(np.asarray(desc_b, dtype=float))
    if a.shape != b.shape:
        raise ValueError('matched descriptors must have the same shape')
    if a.size == 0:
        return 0.0
    na = np.linalg.norm(a, axis=1, keepdims=True)
    nb = np.linalg.norm(b, axis=1, keepdims=True)
    a = np.divide(a, na, out=np.zeros_like(a), where=na > 0)
    b = np.divide(b, nb, out=np.zeros_like(b), where=nb > 0)
    return float(np.sum((a - b) ** 2))


def inner_connection(distance, length, params=ConnectionParams()):
    """Eq. 1 for one pair of segments (i != j). distance = ||F_i - F_j||^2, length = L."""
    if distance < 0 or length < 0 or not math.isfinite(distance) or not math.isfinite(length):
        raise ValueError('descriptor distance and overlap length must be finite and non-negative')
    return math.exp(-(distance + params.c_w) / (2.0 * length * length + params.eps))


def length_at(w, params=ConnectionParams()):
    """L of Eq. 1 for this w with ||F_i - F_j|| = 0, as Eq. 2 takes it: sqrt(C_w) sqrt(-1 / (2 ln w))."""
    if not 0.0 < w < 1.0:
        raise ValueError('Eq. 2 is defined for 0 < w < 1')
    return math.sqrt(params.c_w) * math.sqrt(-1.0 / (2.0 * math.log(w)))


def estimate_dist(w, params=ConnectionParams()):
    """Eq. 2: A_dist = L_thresh - L_t, the number of frame viewpoints (keyframes) of the other agent still to
    visit; 0 once w >= w_thresh."""
    if not 0.0 < w < 1.0:
        raise ValueError('Eq. 2 is defined for 0 < w < 1')
    if w >= params.w_thresh:
        return 0.0
    return length_at(params.w_thresh, params) - length_at(w, params)


def verification_gain(w_now, w_start, elapsed_s, params=ConnectionParams()):
    """Eq. 3. elapsed_s = |t - t0| >= 0: seconds since the agent started to extend the overlap."""
    if elapsed_s < 0:
        raise ValueError('the time since the start must be non-negative')
    return (w_now - w_start + params.c_t) / (elapsed_s + params.gain_eps)
