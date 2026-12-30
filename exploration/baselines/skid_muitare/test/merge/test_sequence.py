import numpy as np
import pytest

import commerge  # noqa: F401,E402  (no skip: without it the selection cannot run)

from skid_muitare.merge.sequence import (KeyframeStore, OnlineParams, _longest_run, baseline, kmeans_numpy,  # noqa: E402
                                      select_overlap)
from skid_muitare.merge.inner_connection import ConnectionParams, inner_connection  # noqa: E402


def world(n, seed=0, dim=40, smooth=4):
    """One descriptor per metre of a corridor network: non-negative, similar for neighbouring
    places, and with the large common part that SOLiD descriptors of different places share."""
    rng = np.random.RandomState(seed)
    raw = rng.rand(n + 2 * smooth, dim)
    kernel = np.ones(2 * smooth + 1) / (2 * smooth + 1)
    local = np.stack([np.convolve(raw[:, d], kernel, mode='valid') for d in range(dim)], axis=1)
    local = (local - local.mean(axis=0)) / local.std(axis=0)
    return 1.0 + 0.25 * local + 0.5 * np.linspace(1.0, 0.2, dim)[None, :]


def observe(places, world_descriptors, seed, noise=0.01):
    rng = np.random.RandomState(seed)
    d = world_descriptors[places]
    return np.clip(d + noise * rng.randn(*d.shape), 0, None)


WORLD = world(900)
A_PLACES = np.arange(0, 150)


def test_store_keeps_one_keyframe_per_metre():
    store = KeyframeStore(OnlineParams(spacing_m=1.0))
    kept = [store.add(i, [0.4 * i, 0.0, 0.0], np.ones(40)) for i in range(26)]
    assert store.ids == [0, 3, 6, 9, 12, 15, 18, 21, 24] and sum(kept) == 9
    # A robot that stands still adds nothing; repeated or old keyframes are ignored.
    assert not store.add(26, [9.6, 0.0, 0.0], np.ones(40))
    assert not store.add(26, [50.0, 0.0, 0.0], np.ones(40))
    assert not store.add(3, [50.0, 0.0, 0.0], np.ones(40))
    ids, positions, descriptors = store.arrays()
    assert ids.shape == (9,) and positions.shape == (9, 3) and descriptors.shape == (9, 40)


def test_store_drops_keyframes_the_merge_server_no_longer_holds():
    store = KeyframeStore(OnlineParams(spacing_m=1.0, history_keyframes=50, history_margin=10))
    for i in range(100):
        store.add(i, [2.0 * i, 0.0, 0.0], np.ones(40))
    assert store.ids == list(range(60, 100))
    store.reset()
    assert len(store) == 0 and store.arrays()[0].shape == (0,)


def test_kmeans_separates_two_groups_and_is_deterministic():
    rng = np.random.RandomState(3)
    points = np.vstack([rng.randn(30, 2), rng.randn(30, 2) + [40.0, 40.0]])
    labels = kmeans_numpy(points, 2, 0)
    assert len(set(labels[:30])) == 1 and len(set(labels[30:])) == 1 and labels[0] != labels[-1]
    assert np.array_equal(labels, kmeans_numpy(points, 2, 0))
    assert set(kmeans_numpy(np.zeros((5, 2)), 2, 0)) <= {0, 1}


def test_longest_run_tolerates_gaps_but_not_jumps():
    matches = [(10, 0), (11, 1), (13, 3), (14, 4), (40, 5), (41, 6), (42, 7)]
    assert _longest_run(matches, max_gap=2, tolerance=2) == [(10, 0), (11, 1), (13, 3), (14, 4)]
    assert _longest_run(matches, max_gap=0, tolerance=2) == [(40, 5), (41, 6), (42, 7)]
    assert _longest_run([], 2, 2) == []


def test_baseline_can_cluster_in_this_environment():
    module = baseline()
    labels = module._kmeans(np.array([[0.0, 0.0], [0.1, 0.0], [9.0, 9.0], [9.1, 9.0]]), 2, 0)
    assert labels[0] == labels[1] != labels[2] == labels[3]


def test_same_direction_overlap_is_found_with_its_matched_sequence():
    b_places = np.concatenate([np.arange(500, 560), np.arange(60, 110)])
    ids_a, ids_b = 1000 + np.arange(len(A_PLACES)), 5000 + 2 * np.arange(len(b_places))
    overlap = select_overlap(ids_a, observe(A_PLACES, WORLD, 1), ids_b, observe(b_places, WORLD, 2),
                             OnlineParams(max_region_keyframes=500))
    assert overlap is not None and not overlap.reverse
    places_a = np.array([A_PLACES[a - 1000] for a, _ in overlap.pairs])
    places_b = np.array([b_places[(b - 5000) // 2] for _, b in overlap.pairs])
    assert np.abs(places_a - places_b).max() <= 3          # the pairs are the same places
    assert overlap.length == len(overlap.pairs) >= 20
    assert overlap.distance / overlap.length < 0.01          # per matched keyframe; the distance is their sum
    # The whole padded region is exchanged and contains the matched keyframes.
    assert {a for a, _ in overlap.pairs} <= set(overlap.region_a)
    assert {b for _, b in overlap.pairs} <= set(overlap.region_b)
    assert len(overlap.region_a) > overlap.length and len(overlap.region_b) > overlap.length
    assert inner_connection(overlap.distance, overlap.length) > ConnectionParams().w_thresh    # 42 keyframes; 21 reach it
    sequence = overlap.sequence('robot1', 'robot2', 12.0, 4)
    assert sequence.representative == overlap.pairs[-1] and sequence.region_a == overlap.region_a
    assert overlap.exchange_pairs == overlap.pairs          # nothing was thinned away


def test_opposite_direction_overlap_needs_the_reverse_search():
    b_places = np.concatenate([np.arange(500, 560), np.arange(110, 60, -1)])
    ids_a, ids_b = np.arange(len(A_PLACES)), np.arange(len(b_places))
    da, db = observe(A_PLACES, WORLD, 1), observe(b_places, WORLD, 2)
    overlap = select_overlap(ids_a, da, ids_b, db)
    assert overlap is not None and overlap.reverse and overlap.length >= 20
    places_b = np.array([b_places[b] for _, b in overlap.pairs])
    places_a = np.array([A_PLACES[a] for a, _ in overlap.pairs])
    assert np.abs(places_a - places_b).max() <= 3
    forward_only = select_overlap(ids_a, da, ids_b, db, OnlineParams(search_reverse=False))
    assert forward_only is None or forward_only.length < overlap.length


def test_short_overlap_has_a_weak_inner_connection():
    conn = ConnectionParams()
    lengths = {}
    for shared in (14, 45):
        b_places = np.concatenate([np.arange(500, 560), np.arange(60, 60 + shared)])
        overlap = select_overlap(np.arange(len(A_PLACES)), observe(A_PLACES, WORLD, 1),
                                 np.arange(len(b_places)), observe(b_places, WORLD, 2))
        assert overlap is not None
        lengths[shared] = overlap.length
    assert lengths[14] < lengths[45]
    assert inner_connection(0.02, lengths[14], conn) < conn.w_thresh <= inner_connection(0.02, lengths[45], conn)


def test_region_is_thinned_to_the_transport_limit_and_keeps_the_representative():
    b_places = np.concatenate([np.arange(500, 520), np.arange(20, 140)])
    # Same-direction search only: this test is about the size of the region. (With both directions
    # the baseline's region score prefers a short reversed sequence in this scene.)
    params = OnlineParams(max_region_keyframes=25, search_reverse=False)
    overlap = select_overlap(np.arange(len(A_PLACES)), observe(A_PLACES, WORLD, 1),
                             np.arange(len(b_places)), observe(b_places, WORLD, 2), params)
    assert overlap is not None
    assert 20 <= len(overlap.region_a) <= 25 and 20 <= len(overlap.region_b) <= 25 and not overlap.reverse
    assert overlap.pairs[-1][0] in overlap.region_a and overlap.pairs[-1][1] in overlap.region_b
    # The server exchanges the region plus the keyframes of the pairs it is given: no scan more.
    assert overlap.exchange_pairs[-1] == overlap.pairs[-1] and len(overlap.exchange_pairs) < len(overlap.pairs)
    assert {a for a, _ in overlap.exchange_pairs} <= set(overlap.region_a)
    assert {b for _, b in overlap.exchange_pairs} <= set(overlap.region_b)
    # The matched sequence itself is not thinned.
    assert overlap.length == len(overlap.pairs) > 25


def test_default_region_fits_the_scan_transport():
    b_places = np.concatenate([np.arange(500, 520), np.arange(20, 140)])
    overlap = select_overlap(np.arange(len(A_PLACES)), observe(A_PLACES, WORLD, 1),
                             np.arange(len(b_places)), observe(b_places, WORLD, 2))
    assert len(overlap.region_a) <= 10 and len(overlap.region_b) <= 10


def test_sequence_message_keeps_the_whole_matched_sequence():
    from skid_muitare.merge.coordinator import MatchedSequence
    message = {'target_robot_id': 'robot1', 'source_robot_id': 'robot2', 'pairs': [[5, 9]],
               'sequence': [[1, 5], [2, 6], [5, 9]], 'length': 3, 'distance': 0.1}
    sequence = MatchedSequence.from_dict(message)
    assert sequence.pairs == [(1, 5), (2, 6), (5, 9)] and sequence.representative == (5, 9)
    del message['sequence']
    assert MatchedSequence.from_dict(message).pairs == [(5, 9)]


def test_min_area_gates_small_regions():
    b_places = np.concatenate([np.arange(500, 560), np.arange(60, 110)])
    args = (np.arange(len(A_PLACES)), observe(A_PLACES, WORLD, 1), np.arange(len(b_places)), observe(b_places, WORLD, 2))
    assert select_overlap(*args, OnlineParams(min_area=10 ** 6)) is None


def test_histories_shorter_than_a_sequence_select_nothing():
    d = observe(np.arange(8), WORLD, 1)
    assert select_overlap(np.arange(8), d, np.arange(8), d) is None
    assert select_overlap([], np.zeros((0, 40)), np.arange(8), d) is None
    with pytest.raises(ValueError):
        select_overlap(np.arange(3), d, np.arange(8), d)


# Two robots' whole histories (512 keyframes each, the robots' scan cache), most of them of places the other robot
# never saw: the overlap is the region whose matched sequence has the highest inner connection, not the baseline's
# first region (large, of average similarity, without a sequence).
BIG = world(3000, seed=3)


def histories(shared, reverse=False, middle=False):
    a = np.arange(0, 512)
    own = np.arange(1000, 1000 + 512 - shared)
    part = np.arange(100, 100 + shared)[::-1] if reverse else np.arange(100, 100 + shared)
    b = np.concatenate([own[:200], part, own[200:]]) if middle else np.concatenate([own, part])
    return a, observe(a, BIG, 1), b.astype(int), observe(b.astype(int), BIG, 2)


@pytest.mark.parametrize('shared, reverse, middle', [(30, False, False), (60, False, False), (200, False, False),
                                                    (60, True, False), (200, True, True), (60, False, True)])
def test_the_overlap_is_found_in_whole_histories(shared, reverse, middle):
    a, da, b, db = histories(shared, reverse, middle)
    overlap = select_overlap(a, da, np.arange(len(b)), db)
    assert overlap is not None and overlap.reverse == reverse
    assert overlap.length >= 0.4 * shared and overlap.length >= 20
    for ka, kb in overlap.pairs:                                   # every matched pair: one place, within the tolerance
        assert 100 <= ka < 100 + shared and abs(int(b[kb]) - ka) <= 3, (ka, int(b[kb]))
    assert len(overlap.region_a) <= 10 and len(overlap.region_b) <= 10
    assert overlap.pairs[-1][0] in overlap.region_a and overlap.pairs[-1][1] in overlap.region_b
    assert inner_connection(overlap.distance, overlap.length) >= ConnectionParams().w_thresh


def test_histories_without_a_common_place_give_no_sequence_that_could_merge():
    lengths = []
    for k in range(4):
        places = world(3000, seed=10 + k)
        a, b = np.arange(0, 512) + 100 * k, np.arange(2000, 2512) + 30 * k
        overlap = select_overlap(np.arange(512), observe(a, places, 1), np.arange(512), observe(b, places, 2))
        if overlap is not None:
            # chance matches make short chains (they are valid sequences: their registration is what refuses them);
            # none comes near the threshold of the merge
            lengths.append(overlap.length)
            assert overlap.length <= 12
            assert inner_connection(overlap.distance, overlap.length) < 0.15 < ConnectionParams().w_thresh
    assert lengths, 'no chance sequence in four pairs of histories: the case this test is about did not occur'
