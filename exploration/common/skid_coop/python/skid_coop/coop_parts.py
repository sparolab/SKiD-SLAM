"""Numbered map and terrain announcements, and asking a teammate for the ones the link lost (SKID_COOP_ASK_MISSING, default off).

A link that is down for more than 30 s drops what waits in it, and an announcement is made once. With the switch every announcement of
a robot carries a number (one count for the map, one for the terrain). The link keeps the order, so a number that is passed over is lost: the
receiver asks the sender for it, and the sender answers from its store, to this robot only. The latest number of each stream is named to the
team at least every 2 s: an announcement names its own, and the other stream's when that is due; only for what is left a status is sent.

  announcement   to all      number, the other stream's latest if due, map: stamp and frame, the cells   } on coop_parts
  status         to all      latest number of the streams that are due                                   }
  request        to sender   the missing numbers (ranges), and the missing chunks of those that came in part   } coop_ask_to_<robot>
  ack            to sender   the piece that came: the next one may follow                                      }
  piece          to asker    chunks of announcements, at most PIECE_CELLS cells                                  coop_piece_to_<robot>

No ROS and no clock in here: the node passes the time in. All values little endian.
"""
from __future__ import annotations

import struct
from collections import deque

import numpy as np

MAP, TERRAIN = 0, 1
STREAMS = (MAP, TERRAIN)
ANNOUNCEMENT, STATUS, REQUEST, PIECE, ACK = 1, 2, 3, 4, 5

# The numbers and their reasons stand beside the values they are taken from.
STATUS_S = 2.0           # the period of the planner's announcements: every latest number is named at least this often
NAME_TOO_S = 1.0         # half of it: an announcement names the other stream's latest number too when that is this old
ASK_GAP_S = 1.0          # coop::Approach::kRepeatS: at the earliest this long after the last request to the same robot
ASK_AGAIN_S = 10.0       # coop::Approach::kAnswerS: no piece for this long: the request is made again
HEARD_S = 3.0            # as heard_only: nothing is asked of, or sent to, a robot not heard for this long
PIECE_CELLS = 4096       # below the largest single announcement seen so far (about 15 000 cells)
PIECE_PAUSE_S = 0.5      # half of kRepeatS
SILENT_S = 30.0          # a teammate that is heard this long without any of these messages: probably set differently (log only)
MAX_RANGES = 1000        # of one request; what is left is asked for in the next one
MAX_CHUNKS = 64          # of one number (the bits of a request's mask): a larger announcement gets several numbers

VERSION = 2
_HEAD = struct.Struct('<2sBBI')            # 'SP', version, kind and flags, epoch (of the robot whose numbers are meant)
_KIND = 0x0f                               # flags of an announcement: _TER it is terrain, _OTHER the other stream's number follows;
_TER, _OTHER = 0x10, 0x20                  # of a status: _MAPS, _TERS the numbers that follow
_MAPS, _TERS = 0x10, 0x20
_WHERE = struct.Struct('<dB')              # map only: stamp, length of the frame name (0: the usual '<robot>/map')
_CHUNK = struct.Struct('<IBBI')            # number, chunk, chunks, bytes of the cells; map: _WHERE and the frame name before them
_TERRAIN_MAGIC = 0x32525443                # encodeTerrain (core/src/coop/terrain.cpp)
_CELL = np.dtype([('ground', '<i2'), ('step', 'u1'), ('gx', 'i1'), ('gy', 'i1')])


class Announcement(object):
    """One announcement as it is stored and handed on. data: MAP N x 4 float32; TERRAIN the bytes of encodeTerrain."""
    __slots__ = ('stream', 'stamp', 'frame', 'data')

    def __init__(self, stream, stamp, frame, data):
        self.stream, self.stamp, self.frame, self.data = stream, float(stamp), frame, data


# ---- terrain bytes (the layout of encodeTerrain) --------------------------------------------------------------------
def terrain_tiles(data):
    """(head bytes before the tile count, [(tx, ty, bitmap bytes, cell bytes)])"""
    if len(data) < 5 or struct.unpack_from('<I', data, 0)[0] != _TERRAIN_MAGIC:
        raise ValueError('terrain: bad magic')
    o = 5 + data[4] + 8
    head = data[:o]
    n, = struct.unpack_from('<I', data, o)
    o += 4
    tiles = []
    for _ in range(n):
        tx, ty = struct.unpack_from('<hh', data, o)
        bits = data[o + 4:o + 36]
        if len(bits) != 32:
            raise ValueError('terrain: message cut')
        count = int(np.unpackbits(np.frombuffer(bits, np.uint8)).sum())
        o += 36
        cells = data[o:o + 5 * count]
        if len(cells) != 5 * count:
            raise ValueError('terrain: message cut')
        o += 5 * count
        tiles.append((tx, ty, bits, cells))
    if o != len(data):
        raise ValueError('terrain: trailing bytes')
    return head, tiles


def terrain_bytes(head, tiles):
    return head + struct.pack('<I', len(tiles)) + b''.join(struct.pack('<hh', t[0], t[1]) + t[2] + t[3] for t in tiles)


def _tile_places(tile):
    return np.flatnonzero(np.unpackbits(np.frombuffer(tile[2], np.uint8), bitorder='little'))


def terrain_keys(tiles):
    """the cells of the tiles as numbers, in the order of the bytes"""
    out = [((t[0] + 32768) << 24 | (t[1] + 32768) << 8) + _tile_places(t).astype(np.int64) for t in tiles]
    return np.concatenate(out) if out else np.zeros(0, np.int64)


def terrain_keep(head, tiles, keep):
    """the same message with only the cells marked in `keep` (one entry per cell), None when none is left"""
    left, o = [], 0
    for t in tiles:
        place = _tile_places(t)
        k = keep[o:o + len(place)]
        o += len(place)
        if k.all():
            left.append(t)
        elif k.any():
            bits = np.zeros(256, np.uint8)
            bits[place[k]] = 1
            left.append((t[0], t[1], np.packbits(bits, bitorder='little').tobytes(),
                         np.frombuffer(t[3], _CELL)[k].tobytes()))
    return terrain_bytes(head, left) if left else None


def map_keys(cells):
    """a cell's centre to 5 cm as one number: equal for the same cell, whatever the cell size"""
    q = np.rint(np.asarray(cells, np.float64)[:, :3] * 20).astype(np.int64) + (1 << 20)
    return q[:, 0] << 42 | q[:, 1] << 21 | q[:, 2]


# ---- chunks ---------------------------------------------------------------------------------------------------------
def chunks_of(a):
    """[(cells, bytes)]: the announcement in parts of at most PIECE_CELLS cells, the same ones every time"""
    if a.stream == MAP:
        c = np.asarray(a.data, '<f4')
        return [(len(c[i:i + PIECE_CELLS]), c[i:i + PIECE_CELLS].tobytes()) for i in range(0, len(c), PIECE_CELLS)]
    head, tiles = terrain_tiles(a.data)
    out, part, n = [], [], 0
    for t in tiles:
        k = len(t[3]) // 5
        if part and n + k > PIECE_CELLS:
            out.append((n, terrain_bytes(head, part)))
            part, n = [], 0
        part.append(t)
        n += k
    if part:
        out.append((n, terrain_bytes(head, part)))
    return out


def in_numbers(a):
    """the announcement as one or more, each of at most MAX_CHUNKS chunks, in the same order"""
    if a.stream == MAP:
        most = MAX_CHUNKS * PIECE_CELLS
        return [a] if len(a.data) <= most else [Announcement(MAP, a.stamp, a.frame, a.data[i:i + most])
                                                for i in range(0, len(a.data), most)]
    if len(a.data) <= 5 * PIECE_CELLS:       # 5 bytes a cell: one chunk
        return [a]
    all_ = chunks_of(a)
    if len(all_) <= MAX_CHUNKS:
        return [a]
    out = []
    for i in range(0, len(all_), MAX_CHUNKS):
        parts = [terrain_tiles(b) for _, b in all_[i:i + MAX_CHUNKS]]
        out.append(Announcement(TERRAIN, a.stamp, a.frame, terrain_bytes(parts[0][0], [t for _, tiles in parts for t in tiles])))
    return out


# ---- a robot's own numbers ------------------------------------------------------------------------------------------
class Sender(object):
    def __init__(self, epoch, robot=''):
        self.epoch = int(epoch) & 0xffffffff
        self.frame = robot + '/map'
        self.named = {s: -1e18 for s in STREAMS}   # when its latest number was last named to the team
        self.store = {s: [] for s in STREAMS}      # number n at place n - 1
        self.asked = {}                            # asker -> dict(queue, last, wait, id)
        self.piece_id = 0

    def head(self, kind, epoch=None):
        return _HEAD.pack(b'SP', VERSION, kind, self.epoch if epoch is None else epoch)

    def where(self, a):
        """stamp and frame of a map announcement; nobody reads those of the terrain"""
        if a.stream == TERRAIN:
            return b''
        frame = b'' if a.frame == self.frame else a.frame.encode()
        return _WHERE.pack(a.stamp, len(frame)) + frame

    def announce(self, a, now):
        """Stores the announcement; returns its messages: one, none when it is empty, several when it is very large."""
        a.data = np.array(a.data, '<f4').reshape(-1, 4) if a.stream == MAP else bytes(a.data)
        if not len(a.data):
            return []
        out = []
        for x in in_numbers(a):
            self.store[x.stream].append(x)
            kind, numbers, other = ANNOUNCEMENT, [len(self.store[x.stream])], TERRAIN if x.stream == MAP else MAP
            if x.stream == TERRAIN:
                kind |= _TER
            self.named[x.stream] = now
            if self.store[other] and now - self.named[other] >= NAME_TOO_S - 1e-6:
                kind |= _OTHER
                numbers.append(len(self.store[other]))
                self.named[other] = now
            out.append(self.head(kind) + struct.pack('<%dI' % len(numbers), *numbers) + self.where(x)
                       + (x.data.tobytes() if x.stream == MAP else x.data))
        return out

    def status(self, now):
        """the latest numbers that nothing has named for STATUS_S, None when there are none"""
        due = [s for s in STREAMS if self.store[s] and now - self.named[s] >= STATUS_S - 1e-6]
        if not due:
            return None
        for s in due:
            self.named[s] = now
        flags = (_MAPS if MAP in due else 0) | (_TERS if TERRAIN in due else 0)
        return self.head(STATUS | flags) + struct.pack('<%dI' % len(due), *(len(self.store[s]) for s in due))

    def on_request(self, asker, epoch, wanted):
        """wanted: [(stream, first, last, mask)]; mask 0: whole announcements, else the chunks wanted of `first`"""
        if epoch != self.epoch:
            return
        queue = {s: deque() for s in STREAMS}
        for stream, first, last, mask in sorted(wanted, key=lambda w: w[1]):
            have = self.store.get(stream, ())
            for n in range(max(1, first), min(last, len(have)) + 1):
                queue[stream].append((n, mask))
        old = self.asked.get(asker, {})
        self.asked[asker] = dict(queue=queue, last=old.get('last', -1e18), wait=None, turn=old.get('turn', TERRAIN))

    def on_ack(self, asker, epoch, piece):
        q = self.asked.get(asker)
        if q and epoch == self.epoch and q['wait'] == piece:
            q['wait'] = None

    def next_piece(self, asker, now):
        """The next piece for this robot if one is due: the last one was confirmed and the pause is over."""
        q = self.asked.get(asker)
        if not q or q['wait'] is not None or now - q['last'] < PIECE_PAUSE_S - 1e-6:
            return None
        s = q['turn'] if q['queue'][q['turn']] else (TERRAIN if q['turn'] == MAP else MAP)     # map and terrain in turn
        queue, parts, cells = q['queue'][s], [], 0
        while queue:
            n, mask = queue[0]
            a = self.store[s][n - 1]
            all_ = chunks_of(a)
            want = [i for i in range(len(all_)) if not mask or mask >> i & 1]
            take = []
            for i in want:
                if cells and cells + all_[i][0] > PIECE_CELLS:
                    break
                cells += all_[i][0]
                take.append(i)
            for i in take:
                parts.append(_CHUNK.pack(n, i, len(all_), len(all_[i][1])) + self.where(a) + all_[i][1])
            if len(take) < len(want):     # the rest of this announcement goes with the next piece of the stream
                queue[0] = (n, sum(1 << i for i in want[len(take):]))
                break
            queue.popleft()
        if not parts:
            del self.asked[asker]
            return None
        self.piece_id = self.piece_id % 0xffffffff + 1
        q['last'], q['wait'], q['turn'] = now, self.piece_id, TERRAIN if s == MAP else MAP
        return self.head(PIECE) + struct.pack('<IBH', self.piece_id, s, len(parts)) + b''.join(parts)


# ---- a teammate's numbers -------------------------------------------------------------------------------------------
class _Stream(object):
    def __init__(self):
        self.latest = 0       # the highest number known to exist
        self.upto = 0         # every number up to here has come
        self.beyond = set()   # and these above it
        self.part = {}        # number -> [chunks, set of those that came]
        self.newest = {}      # while a number is missing: cell -> the highest number it came with

    def has(self, n):
        return n <= self.upto or n in self.beyond

    def close(self, n):
        self.part.pop(n, None)
        self.beyond.add(n)
        while self.upto + 1 in self.beyond:
            self.upto += 1
            self.beyond.discard(self.upto)
        if self.upto >= self.latest:
            self.newest = {}     # nothing older can come any more

    def missing(self):
        return [n for n in range(self.upto + 1, self.latest + 1) if n not in self.beyond]


class Receiver(object):
    """What came from one teammate, and what has to be asked for."""

    def __init__(self):
        self.epoch = None
        self.s = {k: _Stream() for k in STREAMS}
        self.last_ask, self.last_piece, self.open = -1e18, -1e18, set()

    def _epoch(self, epoch):
        if epoch != self.epoch:      # the first message, or the sender has started again: its numbers begin anew
            self.epoch = epoch
            self.s = {k: _Stream() for k in STREAMS}
            self.last_ask, self.last_piece, self.open = -1e18, -1e18, set()

    def _newer_only(self, st, a, n):
        """The announcement without the cells that already came with a higher number; None when none is left"""
        if a.stream == MAP:
            keys = map_keys(a.data)
        else:
            head, tiles = terrain_tiles(a.data)
            keys = terrain_keys(tiles)
        newest = st.newest
        keep = np.fromiter((newest.get(k, 0) <= n for k in keys.tolist()), bool, len(keys))
        newest.update((k, n) for k, w in zip(keys.tolist(), keep.tolist()) if w)
        if keep.all():
            return a
        if a.stream == MAP:
            return Announcement(MAP, a.stamp, a.frame, a.data[keep]) if keep.any() else None
        data = terrain_keep(head, tiles, keep)
        return Announcement(TERRAIN, a.stamp, a.frame, data) if data else None

    def on_announcement(self, epoch, n, a):
        self._epoch(epoch)
        st = self.s[a.stream]
        st.latest = max(st.latest, n)
        if st.has(n):
            return []
        if n in st.part:       # pieces of it came first
            out = self._newer_only(st, a, n)
        elif st.upto + 1 == n and not st.newest:
            out = a            # nothing is missing: handed on as it came
        else:
            out = self._newer_only(st, a, n)
        st.close(n)
        return [out] if out is not None else []

    def on_status(self, epoch, latest):
        self._epoch(epoch)
        for k, n in latest:
            self.s[k].latest = max(self.s[k].latest, n)

    def on_piece(self, epoch, stream, parts, now):
        if epoch != self.epoch:
            return []
        self.last_piece = now
        st, out = self.s[stream], []
        for n, i, of, a in parts:
            if st.has(n):
                continue
            got = st.part.setdefault(n, [of, set()])[1]
            if i in got:
                continue
            got.add(i)
            st.latest = max(st.latest, n)
            left = self._newer_only(st, a, n)
            if left is not None:
                out.append(left)
            if len(got) >= of:
                st.close(n)
        return out

    def request(self, now):
        """[(stream, first, last, mask)] to ask for now, or None"""
        gaps = {(k, n) for k in STREAMS for n in self.s[k].missing()}
        self.open &= gaps
        if not gaps or now - self.last_ask < ASK_GAP_S - 1e-6:
            return None
        if self.open and now - max(self.last_ask, self.last_piece) < ASK_AGAIN_S:
            return None          # the answer is on its way
        want = []
        for k in STREAMS:
            st = self.s[k]
            for n in st.missing():
                if n in st.part:
                    of, got = st.part[n]
                    mask = sum(1 << i for i in range(of) if i not in got)
                    want.append([k, n, n, mask])
                elif want and want[-1][0] == k and want[-1][2] == n - 1 and not want[-1][3]:
                    want[-1][2] = n
                else:
                    want.append([k, n, n, 0])
        want = want[:MAX_RANGES]
        self.open = {(k, n) for k, a, b, _ in want for n in range(a, b + 1)}
        self.last_ask = now
        return [tuple(w) for w in want]


# ---- the robot ------------------------------------------------------------------------------------------------------
class Parts(object):
    """All of it for one robot. Every method returns what the node has to do:
    messages (to, kind, bytes), to None: all teammates; and handed on (teammate, Announcement)."""

    def __init__(self, robot, mates, epoch):
        self.robot = robot
        self.own = Sender(epoch, robot)
        self.mates = {m: Receiver() for m in mates if m != robot}
        self.heard = {}
        self.first, self.told = {}, set()    # when each was first heard at all; who sent parts, or was reported
        self.events = []

    def announce(self, stream, stamp, frame, data, now):
        return [(None, ANNOUNCEMENT, b) for b in self.own.announce(Announcement(stream, stamp, frame, data), now)]

    def hear(self, mate, now):
        """any message of this teammate came"""
        self.heard[mate] = now
        if now - self.first.setdefault(mate, now) >= SILENT_S and mate not in self.told:
            self.told.add(mate)
            self.events.append({'event': 'no_parts_from', 'mate': mate, 'heard_s': round(now - self.first[mate], 1)})

    def _hears(self, mate, now):
        return now - self.heard.get(mate, -1e18) <= HEARD_S

    def receive(self, mate, data, now):
        """(messages, handed on)"""
        r = self.mates.get(mate)
        if r is None:
            return [], []
        data = bytes(data)
        magic, version, kind, epoch = _HEAD.unpack_from(data, 0)
        if magic != b'SP' or version != VERSION:
            raise ValueError('coop parts: not a message of this version')
        self.told.add(mate)
        self.hear(mate, now)
        flags, kind, o = kind & ~_KIND, kind & _KIND, _HEAD.size
        if kind == ANNOUNCEMENT:
            stream = TERRAIN if flags & _TER else MAP
            n, = struct.unpack_from('<I', data, o)
            o += 4
            if flags & _OTHER:
                r.on_status(epoch, [(MAP if stream == TERRAIN else TERRAIN, struct.unpack_from('<I', data, o)[0])])
                o += 4
            stamp, frame, o = self._where(mate, stream, data, o)
            return [], [(mate, x) for x in r.on_announcement(epoch, n, self._read(stream, stamp, frame, data[o:]))]
        if kind == STATUS:
            named = [s for s, f in ((MAP, _MAPS), (TERRAIN, _TERS)) if flags & f]
            r.on_status(epoch, list(zip(named, struct.unpack_from('<%dI' % len(named), data, o))))
            return [], []
        if kind == REQUEST:
            n, = struct.unpack_from('<H', data, o)
            want = [struct.unpack_from('<BIIQ', data, o + 2 + 17 * i) for i in range(n)]
            self.own.on_request(mate, epoch, want)
            self.events.append({'event': 'asked_by', 'mate': mate, 'numbers': sum(w[2] - w[1] + 1 for w in want)})
            return [], []
        if kind == ACK:
            self.own.on_ack(mate, epoch, struct.unpack_from('<I', data, o)[0])
            return [], []
        if kind == PIECE:
            piece, stream, n = struct.unpack_from('<IBH', data, o)
            o += 7
            parts = []
            for _ in range(n):
                num, i, of, size = _CHUNK.unpack_from(data, o)
                stamp, frame, o = self._where(mate, stream, data, o + _CHUNK.size)
                parts.append((num, i, of, self._read(stream, stamp, frame, data[o:o + size])))
                o += size
            before = sum(len(r.s[s].missing()) for s in STREAMS)
            got = r.on_piece(epoch, stream, parts, now)
            left = sum(len(r.s[s].missing()) for s in STREAMS)
            if before and not left:
                self.events.append({'event': 'gaps_closed', 'mate': mate})
            return [(mate, ACK, self.own.head(ACK, epoch) + struct.pack('<I', piece))], [(mate, x) for x in got]
        raise ValueError('coop parts: unknown kind %d' % kind)

    def state(self):
        """for the log: per teammate and stream the latest number known and the missing ones as [first, last]"""
        out = {}
        for m, r in self.mates.items():
            for s, name in ((MAP, 'map'), (TERRAIN, 'terrain')):
                gaps = []
                for n in r.s[s].missing():
                    if gaps and gaps[-1][1] == n - 1:
                        gaps[-1][1] = n
                    else:
                        gaps.append([n, n])
                out.setdefault(m, {})[name] = {'latest': r.s[s].latest, 'missing': gaps}
        return out

    @staticmethod
    def _where(mate, stream, data, o):
        """(stamp, frame, place behind them)"""
        if stream == TERRAIN:
            return 0.0, '', o
        stamp, k = _WHERE.unpack_from(data, o)
        o += _WHERE.size
        return stamp, data[o:o + k].decode() if k else mate + '/map', o + k

    @staticmethod
    def _read(stream, stamp, frame, body):
        if stream == MAP:
            body = np.frombuffer(body, '<f4').reshape(-1, 4)
        elif stream != TERRAIN:
            raise ValueError('coop parts: unknown stream %d' % stream)
        return Announcement(stream, stamp, frame, body)

    def tick(self, now):
        """messages; call it at least every PIECE_PAUSE_S"""
        out = []
        status = self.own.status(now)
        if status:
            out.append((None, STATUS, status))
        for m in sorted(self.mates):
            if not self._hears(m, now):
                continue
            r = self.mates[m]
            want = r.request(now)
            if want:
                out.append((m, REQUEST, self.own.head(REQUEST, r.epoch) + struct.pack('<H', len(want))
                            + b''.join(struct.pack('<BIIQ', *w) for w in want)))
                self.events.append({'event': 'asks', 'mate': m, 'numbers': len(r.open)})
            piece = self.own.next_piece(m, now)
            if piece:
                out.append((m, PIECE, piece))
        return out
