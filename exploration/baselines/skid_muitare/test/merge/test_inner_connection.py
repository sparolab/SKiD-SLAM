import math

import numpy as np
import pytest

from skid_muitare.merge.inner_connection import (ConnectionParams, estimate_dist, feature_distance, inner_connection,
                                      length_at, verification_gain)

P = ConnectionParams()


def test_feature_distance_of_identical_descriptors_is_zero():
    f = np.random.RandomState(0).rand(7, 40)
    assert feature_distance(f, f) == pytest.approx(0.0, abs=1e-12)


def test_feature_distance_ignores_descriptor_scale():
    f = np.random.RandomState(1).rand(5, 40)
    g = np.random.RandomState(2).rand(5, 40)
    assert feature_distance(f, g) == pytest.approx(feature_distance(3.0 * f, 0.2 * g))


def test_feature_distance_is_two_minus_two_cosine():
    a = np.array([[1.0, 0.0]])
    assert feature_distance(a, np.array([[0.0, 2.0]])) == pytest.approx(2.0)
    assert feature_distance(a, np.array([[-1.0, 0.0]])) == pytest.approx(4.0)
    b = np.array([[1.0, 1.0]])
    assert feature_distance(a, b) == pytest.approx(2.0 - 2.0 * math.cos(math.pi / 4))


def test_feature_distance_rejects_unpaired_input_and_handles_no_pair():
    with pytest.raises(ValueError):
        feature_distance(np.zeros((2, 3)), np.zeros((3, 3)))
    assert feature_distance(np.zeros((0, 40)), np.zeros((0, 40))) == 0.0


def test_feature_distance_is_the_sum_over_the_matched_keyframes():
    # F_i, F_j are the descriptors of the overlap, concatenated: ||F_i - F_j||^2 adds up over its frames
    a = np.array([[1.0, 0.0], [1.0, 0.0], [0.0, 3.0]])
    b = np.array([[0.0, 2.0], [-1.0, 0.0], [0.0, 1.0]])
    assert feature_distance(a, b) == pytest.approx(2.0 + 4.0 + 0.0)
    assert feature_distance(a[:1], b[:1]) + feature_distance(a[1:], b[1:]) == pytest.approx(feature_distance(a, b))


def test_inner_connection_is_eq1():
    assert inner_connection(0.05, 4, P) == pytest.approx(math.exp(-(0.05 + P.c_w) / (2 * 16 + P.eps)))


def test_the_papers_constants():
    assert P.eps == 1e-4                                   # footnote 1
    assert P.c_t == 2.0 and P.gain_eps == 1e-4             # footnote 2


def test_inner_connection_grows_with_length_and_falls_with_distance():
    lengths = [inner_connection(0.05, n, P) for n in range(0, 60)]
    assert all(a <= b for a, b in zip(lengths, lengths[1:])) and all(a < b for a, b in zip(lengths[3:], lengths[4:]))
    distances = [inner_connection(d, 10, P) for d in np.linspace(0, 40, 20)]
    assert all(a > b for a, b in zip(distances, distances[1:]))
    assert all(0.0 <= w < 1.0 for w in lengths + distances)


def test_no_overlap_gives_no_connection():
    assert inner_connection(0.05, 0, P) < 1e-10


def test_threshold_and_c_w_are_ours_from_the_papers_figure():
    # w_thresh 0.5 at L_thresh = 20 keyframes of equal descriptors; the figure's 0.25 and 0.38 are 14 and 17
    assert P.w_thresh == 0.5 and P.c_w == pytest.approx(2 * 20 ** 2 * math.log(2))
    assert P.l_thresh == pytest.approx(20.0)
    assert inner_connection(0.0, 20, P) == pytest.approx(0.5, abs=1e-6)
    assert inner_connection(0.0, 14, P) == pytest.approx(0.24, abs=0.01)
    assert inner_connection(0.0, 17, P) == pytest.approx(0.38, abs=0.01)


def test_with_real_descriptors_the_threshold_is_reached_at_21_keyframes_whatever_their_distance():
    # the sum of the keyframes' squared distances (each at most 2 for descriptors without negative values) is
    # small against C_w: w is a measure of the overlap's length (only below 3.5e-6 per keyframe would 20 do)
    for per_keyframe in (1e-3, 0.02, 0.2, 1.0, 2.0):
        assert inner_connection(per_keyframe * 20, 20, P) < P.w_thresh <= inner_connection(per_keyframe * 21, 21, P)


def test_length_at_inverts_eq1_for_equal_descriptors():
    for n in (3, 9, 14, 20, 31):
        assert length_at(inner_connection(0.0, n, P), P) == pytest.approx(n, abs=1e-4)
    for w in (0.0, 1.0, -0.2, 1.4):
        with pytest.raises(ValueError):
            length_at(w, P)


def test_estimate_dist_is_eq2():
    # A_dist = L_thresh - L_t = sqrt(C_w) (sqrt(-1 / (2 ln w_thresh)) - sqrt(-1 / (2 ln w_t))), in frame viewpoints
    w = 0.3
    printed = math.sqrt(P.c_w) * (math.sqrt(-1 / (2 * math.log(P.w_thresh))) - math.sqrt(-1 / (2 * math.log(w))))
    assert estimate_dist(w, P) == pytest.approx(printed) and printed > 0
    for n in (3, 9, 14, 19):
        assert estimate_dist(inner_connection(0.0, n, P), P) == pytest.approx(20 - n, abs=1e-4)


def test_estimate_dist_is_zero_at_the_threshold_and_shrinks_towards_it():
    assert estimate_dist(P.w_thresh, P) == 0.0
    assert estimate_dist(0.8, P) == 0.0
    values = [estimate_dist(inner_connection(0.05 * n, n, P), P) for n in range(1, 20)]
    assert all(a > b > 0 for a, b in zip(values, values[1:]))
    # a real descriptor distance lowers w: a little more than L_thresh - L remains
    assert all(20 - n <= v < 20 - n + 0.1 for n, v in zip(range(1, 20), values))


def test_estimate_dist_needs_a_connection_inside_the_unit_interval():
    for w in (0.0, 1.0, -0.2, 1.4):
        with pytest.raises(ValueError):
            estimate_dist(w, P)


def test_verification_gain_is_eq3():
    assert verification_gain(0.41, 0.24, 9.0, P) == pytest.approx((0.17 + 2.0) / (9.0 + 1e-4))
    with pytest.raises(ValueError):
        verification_gain(0.3, 0.3, -1.0, P)


def test_gain_threshold_is_a_time_budget():
    # ours: without a rise of w the gain is below its threshold after gain_budget_s; a rise of 0.1 allows 5 % more
    assert P.gain_budget_s == 120.0 and P.gain_thresh == pytest.approx(2.0 / 120.0, rel=1e-5)
    assert verification_gain(0.3, 0.3, 119.5, P) > P.gain_thresh > verification_gain(0.3, 0.3, 120.5, P)
    assert verification_gain(0.4, 0.3, 125.5, P) > P.gain_thresh > verification_gain(0.4, 0.3, 126.5, P)


def test_parameters_are_checked():
    for bad in (dict(c_w=0.0), dict(eps=0.0), dict(w_thresh=1.0), dict(w_thresh=0.0), dict(gain_eps=0.0),
                dict(gain_budget_s=0.0), dict(c_t=-1.0)):
        with pytest.raises(ValueError):
            ConnectionParams(**bad)
