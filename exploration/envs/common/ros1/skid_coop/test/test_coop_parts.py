"""skid_coop.coop_parts (SKID_COOP_ASK_MISSING): what a link lost is asked for and comes back. python3 -m pytest test (no ROS)"""
import itertools
import math
import random
import struct

import numpy as np
import pytest

from linksim import Net, P, cells, terrain

R2, R4 = ['robot1', 'robot2'], ['robot1', 'robot2', 'robot3', 'robot4']


def allowed_s(n_cells):
    """from the contact on: 15 s and 1 s for each piece"""
    return 15 + math.ceil(n_cells / P.PIECE_CELLS)


def down_between(a, b, pair=None):
    return lambda x, y, t: not (a <= t < b and (pair is None or {x, y} <= set(pair)))


def talk(net, robots, until, n=50, every=2.0, seed=0):
    """every robot announces n new map cells and a patch of ground every 2 s"""
    count = {r: 0 for r in robots}
    rng = random.Random(seed)

    def each(t):
        if t < until and abs(t / every - round(t / every)) < 1e-9:
            for i, r in enumerate(robots):
                net.announce(r, P.MAP, cells(n, count[r], y=1000 * i, value=rng.choice([1.0, -1.0])))
                k = count[r] // n
                net.announce(r, P.TERRAIN, terrain([(x, y) for x in range(8) for y in range(k % 40, k % 40 + 8)], k, r, t))
                count[r] += n
    return each


def test_nothing_lost_nothing_asked_and_the_same_cells():
    net = Net(R2)
    sent = []
    each = talk(net, R2, 60)
    net.run(80, each)
    assert not [e for e in net.log if e[3] in (P.REQUEST, P.PIECE, P.ACK)]
    for a, b in (R2, R2[::-1]):
        own = net.p[b].own.store
        for s in P.STREAMS:
            got = [x for _, x in net.handed[a, b] if x.stream == s]
            assert len(got) == len(own[s]) > 20
            for x, y in zip(got, own[s]):
                assert x.stamp == y.stamp and x.frame == y.frame
                assert bytes(x.data) == bytes(y.data) if s == P.TERRAIN else np.array_equal(x.data, y.data)
        assert not net.p[a].mates[b].s[P.MAP].newest


def test_the_extra_bytes_when_nothing_is_lost():
    net = Net(R2)
    net.run(200, talk(net, R2, 200))
    data = sum(len(a.data) * 16 if s == P.MAP else len(a.data) for r in R2 for s in P.STREAMS for a in net.p[r].own.store[s])
    # an announcement without the switch: 116 and 32 bytes a cell (map), 12 and the same bytes (terrain)
    before = sum(116 + 32 * len(a.data) if s == P.MAP else 12 + len(a.data)
                 for r in R2 for s in P.STREAMS for a in net.p[r].own.store[s])
    assert data < net.bytes() <= 1.02 * before


@pytest.mark.parametrize('n', [50, 3000])
def test_a_long_gap_is_closed_in_time(n):
    net = Net(R2, down_between(20, 120))
    net.run(120, talk(net, R2, 118, n))
    lost = net.missing('robot2', 'robot1')
    assert lost > 50 and net.missing('robot1', 'robot2') > 50
    lost_cells = sum(len(net.p['robot1'].own.store[P.MAP][m - 1].data) for m in range(1, 60)
                     if not net.p['robot2'].mates['robot1'].s[P.MAP].has(m))
    net.run(120 + allowed_s(lost_cells) + allowed_s(64 * 60) - 15)
    for a, b in (R2, R2[::-1]):
        assert net.missing(a, b) == 0
        assert net.cells(a, b) == net.truth(b) and net.cells(a, b, P.TERRAIN) == net.truth(b, P.TERRAIN)


def test_pieces_are_small_and_apart():
    net = Net(R2, down_between(5, 60))
    net.announce('robot1', P.MAP, cells(10))
    net.run(6)
    net.announce('robot1', P.MAP, cells(15198, 10))
    net.announce('robot1', P.TERRAIN, terrain([(x, y) for x in range(160) for y in range(100)], 7))
    net.run(100)
    assert net.missing('robot2', 'robot1') == 0
    pieces = [e for e in net.log if e[3] == P.PIECE]
    assert len(pieces) >= 8
    assert max(e[4] for e in pieces) < P.PIECE_CELLS * 16 + 200
    times = sorted(e[0] for e in pieces)
    assert min(b - a for a, b in zip(times, times[1:])) >= P.PIECE_PAUSE_S - 1e-9
    assert max(len(a.data) for _, a in net.handed['robot2', 'robot1'] if a.stream == P.MAP) <= P.PIECE_CELLS
    assert net.cells('robot2', 'robot1') == net.truth('robot1')
    assert net.cells('robot2', 'robot1', P.TERRAIN) == net.truth('robot1', P.TERRAIN)


def test_two_robots_ask_the_same_sender_at_once():
    r = R4[:3]
    net = Net(r, down_between(4, 60))
    net.run(6)
    net.announce('robot1', P.MAP, cells(30000))
    net.run(60)
    net.run(60 + allowed_s(30000))
    assert net.missing('robot2', 'robot1') == net.missing('robot3', 'robot1') == 0


def test_one_robot_asks_two_senders_at_once():
    r = R4[:3]
    net = Net(r, down_between(4, 60))
    net.run(6)
    net.announce('robot1', P.MAP, cells(30000))
    net.announce('robot2', P.MAP, cells(30000, y=900))
    net.run(60 + allowed_s(30000))
    assert net.missing('robot3', 'robot1') == net.missing('robot3', 'robot2') == 0


def test_a_drop_in_the_middle_of_an_answer():
    up = lambda a, b, t: not (4 <= t < 60 or 64 <= t < 200)
    net = Net(R2, up)
    net.run(6)
    for i in range(10):
        net.announce('robot1', P.MAP, cells(5000, 5000 * i))
    net.run(64)
    came = {id(a): len(a.data) for _, a in net.handed['robot2', 'robot1']}
    part = sum(came.values())
    assert 0 < part < 50000
    net.run(200 + allowed_s(50000))
    assert net.missing('robot2', 'robot1') == 0
    assert sum(len(a.data) for _, a in net.handed['robot2', 'robot1']) == 50000    # every cell once
    again = net.bytes(P.PIECE)
    assert again <= 1.10 * (10 * 116 + 32 * 50000)
    assert net.bytes(P.PIECE, delivered=False) <= 2 * (P.PIECE_CELLS * 16 + 200)    # at most what was on its way


def test_a_sender_that_has_died():
    net = Net(R2, down_between(4, 60))
    net.run(6)
    net.announce('robot1', P.MAP, cells(40000))
    net.run(63)
    assert net.missing('robot2', 'robot1') == 1
    net.dead.add('robot1')
    t = net.t
    net.run(400)
    late = [e for e in net.log if e[1] == 'robot2' and e[3] == P.REQUEST and e[0] > t + 10]
    assert not late
    assert len(net.queue['robot2', 'robot1']) < 40


def test_a_sender_that_starts_again():
    net = Net(R2)
    net.run(20, talk(net, R2, 20))
    first = net.cells('robot2', 'robot1')
    net.p['robot1'] = P.Parts('robot1', R2, 4711)
    net.up = down_between(20, 70)
    net.announce('robot1', P.MAP, cells(20, 5000))
    net.run(60)
    net.announce('robot1', P.MAP, cells(20, 6000))
    net.run(110)
    assert net.missing('robot2', 'robot1') == 0
    got = net.cells('robot2', 'robot1')
    assert all(got[k] == v for k, v in first.items())            # what it had, it keeps
    assert all(got[k] == v for k, v in net.truth('robot1').items())


@pytest.mark.parametrize('up_s,down_s,until', [(1.0, 1.0, 60.0), (5.0, 40.0, 600.0)])
def test_a_flapping_link(up_s, down_s, until):
    up = lambda a, b, t: t >= until or t % (up_s + down_s) < up_s
    net = Net(R2, up)
    net.run(until, talk(net, R2, until, 300))
    net.run(until + 200)
    asks = sorted(e[0] for e in net.log if e[1] == 'robot2' and e[3] == P.REQUEST)
    assert all(b - a >= P.ASK_GAP_S - 1e-9 for a, b in zip(asks, asks[1:]))
    assert net.missing('robot2', 'robot1') == 0
    numbers = [len(a.data) for _, a in net.handed['robot2', 'robot1'] if a.stream == P.MAP]
    assert sum(numbers) == sum(len(a.data) for a in net.p['robot1'].own.store[P.MAP])    # nothing twice
    lost = sum(e[4] for e in net.log if e[3] == P.ANNOUNCEMENT and not e[5])
    assert net.bytes(P.PIECE) <= 1.10 * lost + 1


def test_older_ground_never_replaces_newer_in_any_order():
    """announcements 1..5 of the same cells: whatever is lost and in whatever order the rest comes, the newest stays"""
    places = [(x, y) for x in range(20) for y in range(20)]
    for order in itertools.permutations(range(1, 6)):
        s = P.Sender(1)
        for n in range(1, 6):
            s.announce(P.Announcement(P.TERRAIN, n, '', terrain(places[n * 20:], n * 10)))
            s.announce(P.Announcement(P.MAP, n, 'map', cells(100 - 10 * n, 10 * n, value=float(n))))
        r = P.Receiver()
        r.on_status(1, (5, 5))
        ground, value = {}, {}
        for i, n in enumerate(order):
            for stream in P.STREAMS:
                a = s.store[stream][n - 1]
                if i % 2:
                    got = r.on_piece(1, stream, [(n, 0, 1, a)], 0.0)
                else:
                    got = r.on_announcement(1, n, a)
                for x in got:
                    if stream == P.TERRAIN:
                        _, tiles = P.terrain_tiles(x.data)
                        raw = np.frombuffer(b''.join(t[3] for t in tiles), P._CELL)
                        ground.update(zip(P.terrain_keys(tiles).tolist(), raw['ground'].tolist()))
                    else:
                        value.update(zip(P.map_keys(x.data).tolist(), x.data[:, 3].tolist()))
        want_g, want_v = {}, {}
        for n in range(1, 6):
            _, tiles = P.terrain_tiles(s.store[P.TERRAIN][n - 1].data)
            want_g.update((k, n * 10) for k in P.terrain_keys(tiles).tolist())
            want_v.update((k, float(n)) for k in P.map_keys(s.store[P.MAP][n - 1].data).tolist())
        assert ground == want_g and value == want_v
        assert r.request(100.0) is None and not r.s[P.MAP].newest and not r.s[P.TERRAIN].newest


def test_a_receiver_that_joins_late_gets_every_cell_once():
    from skid_coop import coop_logic as C
    net = Net(R2, down_between(0, 60))
    net.run(150, talk(net, R2, 100))
    view = C.CoopView('robot2', ['robot1'])
    for t, a in net.handed['robot2', 'robot1']:
        if a.stream == P.MAP:
            assert view.on_mate_known('robot1', a.data, a.frame, a.stamp) == []
    view.on_merge(['robot2', 'robot1'], [np.eye(4), np.eye(4)])
    known = [o for o in view.tick(151.0) if isinstance(o, C.TeamKnown)]
    assert len(known) == 1
    all_ = sum(len(a.data) for a in net.p['robot1'].own.store[P.MAP])
    assert len(known[0].points) == all_ == len(net.truth('robot1'))


def test_four_robots():
    net = Net(R4, lambda a, b, t: t >= 90 or t < 10 or {a, b} == {'robot1', 'robot2'})
    net.run(90, talk(net, R4, 88, 1000))
    n = {(a, b): net.missing(a, b) for a in R4 for b in R4 if a != b}
    assert n['robot1', 'robot2'] == 0 and n['robot3', 'robot1'] > 40
    net.run(90 + allowed_s(80 * 500) + allowed_s(64 * 44) - 15)
    assert all(net.missing(a, b) == 0 for a in R4 for b in R4 if a != b)


def test_a_gap_at_the_very_end_is_found_from_the_status():
    net = Net(R2, down_between(10, 60))
    net.announce('robot1', P.MAP, cells(10))
    net.run(12)
    net.announce('robot1', P.MAP, cells(10, 10))
    net.announce('robot1', P.TERRAIN, terrain([(1, 1)], 5))
    net.run(60 + allowed_s(10) + 1)
    assert net.missing('robot2', 'robot1') == 0 and len(net.cells('robot2', 'robot1')) == 20


def test_a_lost_request_a_lost_piece_and_a_lost_confirmation():
    """not only a link that is down: single messages that vanish"""
    for kind in (P.REQUEST, P.PIECE, P.ACK):
        net = Net(R2, down_between(4, 60))
        hit = []

        def lose(t, a, b, k, data, kind=kind):
            if k == kind and len(hit) < 1:
                hit.append(t)
                return True
            return False
        net.lose = lose
        net.run(6)
        net.announce('robot1', P.MAP, cells(20000))
        net.run(60 + allowed_s(20000) + 10)
        assert hit and net.missing('robot2', 'robot1') == 0, kind
        assert sum(len(a.data) for _, a in net.handed['robot2', 'robot1']) == 20000


def test_terrain_bytes_are_those_of_the_core():
    d = terrain([(0, 0), (0, 15), (15, 0), (-1, -1), (17, 3)], -12, 'robot2', 3.5)
    head, tiles = P.terrain_tiles(d)
    assert P.terrain_bytes(head, tiles) == d and len(P.terrain_keys(tiles)) == 5
    assert struct.unpack_from('<I', d, 0)[0] == 0x32525443 and [t[:2] for t in tiles] == [(-1, -1), (0, 0), (1, 0)]
    # tile (0, 0): cells x * 16 + y = 0, 15, 240; bit j stands in byte j / 8 at place j % 8
    assert tiles[1][2][0] == 1 and tiles[1][2][1] == 0x80 and tiles[1][2][30] == 1
    for cut in (d[:-1], d + b'x', b'abcd' + d[4:]):
        with pytest.raises((ValueError, struct.error)):
            P.terrain_tiles(cut)


def test_foreign_and_broken_messages():
    p = P.Parts('robot1', R2, 1)
    assert p.receive('robot9', b'SP', 0.0) == ([], [])
    with pytest.raises((ValueError, struct.error)):
        p.receive('robot2', b'XX\x01\x01\x00\x00\x00\x00', 0.0)
    with pytest.raises((ValueError, struct.error)):
        p.receive('robot2', b'SP', 0.0)


def test_when_a_request_is_made():
    r = P.Receiver()
    r.on_status(7, (3, 0))
    assert r.request(100.0) == [(P.MAP, 1, 3, 0)]
    r.on_status(7, (4, 0))
    assert r.request(100.5) is None and r.request(105.0) is None        # the answer is awaited: no second one
    one = P.Announcement(P.MAP, 0, 'map', cells(5))
    r.on_piece(7, P.MAP, [(1, 0, 1, one)], 106.0)
    assert r.request(115.9) is None                                     # 10 s from the last piece
    assert r.request(116.0) == [(P.MAP, 2, 4, 0)]
    r.on_piece(7, P.MAP, [(n, 0, 1, one) for n in (2, 3, 4)], 116.25)
    assert r.request(116.5) is None                                     # nothing is missing
    r.on_status(7, (5, 0))
    assert r.request(116.75) is None and r.request(117.0) == [(P.MAP, 5, 5, 0)]     # a new gap: 1 s from the last request


def test_a_chunk_that_comes_twice_is_handed_on_once():
    r = P.Receiver()
    r.on_status(7, (1, 0))
    a, b = (P.Announcement(P.MAP, 0, 'map', cells(5, k)) for k in (0, 5))
    assert len(r.on_piece(7, P.MAP, [(1, 0, 2, a)], 1.0)) == 1
    assert r.on_piece(7, P.MAP, [(1, 0, 2, a)], 1.5) == []
    assert r.request(20.0) == [(P.MAP, 1, 1, 2)]                        # only the second chunk
    assert len(r.on_piece(7, P.MAP, [(1, 1, 2, b)], 21.0)) == 1
    assert r.on_piece(7, P.MAP, [(1, 1, 2, b)], 21.5) == [] and r.request(40.0) is None


@pytest.mark.parametrize('chunks', [64, 65, 66, 130, 300])
def test_a_very_large_announcement_ends(chunks):
    """above 64 chunks (the bits of a mask) and above 255 (a byte): several numbers, and the answer comes to its end"""
    n = (chunks - 1) * P.PIECE_CELLS + 7
    net = Net(R2, down_between(4, 60))
    net.run(6)
    c = np.zeros((n, 4), np.float32)
    c[:, 0], c[:, 1], c[:, 3] = np.arange(n) % 2000 * 0.8, np.arange(n) // 2000 * 0.8, 1
    net.announce('robot1', P.MAP, c)
    assert len(net.p['robot1'].own.store[P.MAP]) == (chunks + 63) // 64
    net.run(60 + allowed_s(n))
    assert net.missing('robot2', 'robot1') == 0
    pieces = sum(e[3] == P.PIECE for e in net.log)
    assert chunks <= pieces <= chunks + 1
    net.run(net.t + 60)
    assert sum(e[3] == P.PIECE for e in net.log) == pieces              # nothing more is sent
    got = np.concatenate([a.data for _, a in net.handed['robot2', 'robot1']])
    assert np.array_equal(got, c)                                       # every cell once, in the order announced


def test_a_very_large_piece_of_ground_ends():
    d = terrain([(x, y) for x in range(560) for y in range(560)], 7)      # 313 600 cells
    s = P.Sender(1)
    messages = s.announce(P.Announcement(P.TERRAIN, 0.0, '', d))
    assert len(messages) == len(s.store[P.TERRAIN]) == 2
    assert all(len(P.chunks_of(a)) <= P.MAX_CHUNKS for a in s.store[P.TERRAIN])
    keys = np.concatenate([P.terrain_keys(P.terrain_tiles(a.data)[1]) for a in s.store[P.TERRAIN]])
    assert np.array_equal(keys, P.terrain_keys(P.terrain_tiles(d)[1]))
    net = Net(R2, down_between(4, 60))
    net.run(6)
    net.announce('robot1', P.TERRAIN, d)
    net.run(60 + allowed_s(320000) + 10)
    assert net.missing('robot2', 'robot1') == 0
    assert net.cells('robot2', 'robot1', P.TERRAIN) == net.truth('robot1', P.TERRAIN)


def test_an_empty_announcement_gets_no_number():
    p = P.Parts('robot1', R2, 1)
    assert p.announce(P.MAP, 0.0, 'map', np.zeros((0, 4))) == [] and not p.own.store[P.MAP]


def test_the_state_for_the_log():
    p = P.Parts('robot1', R2, 1)
    p.mates['robot2'].on_status(9, (5, 1))
    p.mates['robot2'].on_announcement(9, 3, P.Announcement(P.MAP, 0, 'map', cells(3)))
    assert p.state() == {'robot2': {'map': {'latest': 5, 'missing': [[1, 2], [4, 5]]}, 'terrain': {'latest': 1, 'missing': [[1, 1]]}}}
