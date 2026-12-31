"""Which robot looks at which side of which rock (numpy only; rock_alloc.py is the ROS 2 node, one per inspecting robot).

One robot (the rover) explores and registers rocks (rocks.py); the others share out view points so that the sides nobody has seen
get seen. A task is a view point `offset` m outside a rock's edge in one of 8 directions that shows at least `min_new` unseen of
its 24 sides. Its value is the unseen outline it shows [m] / (way + `spare` m); the way is the rover's track where that is no long
detour, else the straight line; view points beyond `max_way` m only count when nothing nearer is open. With an
end of the mission those that can be reached and looked at before it come first; without one, `late` = walk: go to the best other one
(a robot on its way sees sides from up to 12 m), stand: stay. Everything is computed in the rover's planner frame, so all robots use the same rock positions.

`method`, for comparisons: outline (above) | distance (the same auction, the nearest view point wins) | nearest (every robot goes to
its nearest view point; what the others have seen counts, their claims do not) | none (no view points: the robots stand).

Agreement without a server: a sequential single-item auction with renewal. Every robot broadcasts its whole state (pose, claim
with bid, sides it has seen, view points it was refused) on every change and as a heartbeat. From the states each robot computes
the same auction: claims of robots on their way stand, and the sides they will show count as seen; the best bid of all free robots
wins one task, then the next free robot bids on what is left. It bids again at every arrival and refusal; at a new
rock only for a task `switch` + the share of its way already done times as good, and never within `keep` m of its view point.
Late and lost messages: two robots that chose without knowing each other's claim compare them when the messages arrive; if one
view point makes the other useless (or they are closer than `apart`), the higher bid stays (equal: the first name) and the other
robot bids again. A robot unheard for `silent_s` loses its claim, not the sides it has seen. Nobody ever waits for an answer.

Compared with CBBA (core/coop/cbba.hpp, used for regions): the same are bids on marginal gain with the others' winners taken into
account, highest bid wins, whole state in every message, release and new bid when outbid. Different: a robot holds one task, no
bundle; a rock has no single winner, because two robots may look at different sides of it, so claims are compared by what they
show and not by a key; and there are no rounds and no winner tables passed on, every robot hears every other one directly."""
import math

import numpy as np

from rocks import SIDES, sides_from

DEFAULTS = dict(method='outline', offset=3.0, min_new=3, spare=2.0, apart=1.5, hold_s=5.0, settle_s=2.0, silent_s=10.0, retry_s=120.0, mate_retry_s=20.0, switch=1.3, keep=6.0, unconfirmed=2,
                use_track=True, detour=1.5, gate=1.5, robot_radius=2.0, sure=3.0, max_way=40.0, speed=0.2,
                late='walk')
DIRS = 8
ANGLE = np.arange(DIRS) * 2 * np.pi / DIRS
UNIT = np.stack([np.cos(ANGLE), np.sin(ANGLE)], -1)
SHOWS = np.array([[sides_from(*u) >> k & 1 for k in range(SIDES)] for u in UNIT], bool)     # direction x side
MATE = 'another robot in the way'                       # route.py: says nothing about the ground
FOR_GOOD = ('goal on closed ground', 'too steep')      # refusals that a second try does not change, when they come from nearby


def to_sides(bits):
    return np.array([int(bits) >> k & 1 for k in range(SIDES)], bool)


def to_bits(sides):
    return int(sum(1 << int(k) for k in np.where(sides)[0]))


def turn_bits(bits, yaw):
    """The sides after the frame was turned: a side facing a faces a + yaw in the new frame."""
    return to_bits(np.roll(to_sides(bits), int(round(yaw * SIDES / (2 * math.pi)))))


def planar(T):
    """(x, y, yaw) of a 4x4 transform between two level frames."""
    return float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0])


def move(f, x, y, a=0.0):
    """Pose (x, y, a) through f = (x, y, yaw)."""
    c, s = math.cos(f[2]), math.sin(f[2])
    b = f[2] + a
    return f[0] + c * x - s * y, f[1] + s * x + c * y, math.atan2(math.sin(b), math.cos(b))


def inverse(f):
    c, s = math.cos(f[2]), math.sin(f[2])
    return -c * f[0] - s * f[1], s * f[0] - c * f[1], -f[2]


def move_rocks(rocks, f):
    out = []
    for r in rocks:
        x, y, _ = move(f, r['x'], r['y'])
        out.append(dict(r, x=x, y=y, seen=turn_bits(r.get('seen', 0), f[2])))
    return out


class Track:
    """Where the rover has driven: ways along it instead of straight across."""

    def __init__(self, points):
        self.p = np.asarray(points, float).reshape(-1, 2)
        self.s = np.r_[0, np.cumsum(np.hypot(*np.diff(self.p, axis=0).T))] if len(self.p) else np.zeros(0)

    def ways(self, a, B, detour):
        """Way from a to every point of B (..., 2)."""
        straight = np.hypot(B[..., 0] - a[0], B[..., 1] - a[1])
        if len(self.p) < 2:
            return straight
        da = np.hypot(*(self.p - a).T)
        db = np.hypot(self.p[:, 0] - B[..., None, 0], self.p[:, 1] - B[..., None, 1])
        i, j = da.argmin(), db.argmin(-1)
        along = da[i] + db.min(-1) + abs(self.s[j] - self.s[i])
        return np.where(along <= detour * straight, along, straight)


class Auction:
    """One robot's side of it. Times are seconds of one clock; positions are in the rover's planner frame."""

    def __init__(self, me, log=None, **params):
        self.me, self.P, self.log = me, {**DEFAULTS, **params}, log or (lambda **k: None)
        self.rocks, self.own, self.track = [], [], Track([])
        self.pose, self.been, self.way = None, [], 0.0
        self.ahead = []                              # the next metres this robot is about to walk (goto.py)
        self.mates, self.agreed = {}, set()          # name -> [message, time it came]; claims already compared
        self.claim, self.phase, self.n, self.since = None, 'wait', 0, None     # wait | free | going | holding
        self.until = 0.0
        self.refused = []                            # [x, y, direction, until, times]
        self.looked = []                             # [x, y, bits, own]: view points reached; own: sides of them this robot's lidar has seen
        self.dropped, self.way0 = set(), 0.0
        self.rebid = False
        self.end = None                              # end of the mission [s], None: open
        self.closed_in, self.took, self.last_t, self.idle = 20.0 * self.P['speed'], 20.0, None, False    # for pace(): 20 s at the assumed speed

    # -- what comes in --------------------------------------------------------------------------------------------------
    def set_rocks(self, rocks):
        """The rover's registered rocks (rock_map.py's list)."""
        new = [r for r in rocks if self.find(self.rocks, r['x'], r['y'], r['width']) is None]
        self.rebid |= bool(new) and bool(self.rocks)
        self.rocks = [dict(r) for r in rocks]

    def set_own(self, rocks):
        self.own = rocks

    def set_pose(self, x, y):
        if self.pose is not None:
            self.way += math.hypot(x - self.pose[0], y - self.pose[1])
        self.pose = (x, y)

    def set_been(self, been):
        """Where this robot was: [x, y, from, to] in s."""
        self.been = been

    def on_message(self, m, t):
        """State of another robot; an older one than the last is ignored."""
        old = self.mates.get(m['robot'])
        if m['robot'] != self.me and (old is None or m['t'] > old[0]['t']):
            self.mates[m['robot']] = [m, t]

    def pace(self):
        """How fast this robot gets nearer to its view points [m/s], detours and turns included: what it did so far, at first `speed`."""
        return max(self.closed_in / self.took, 0.05)

    def way_to(self, view):
        B = np.array([view], float)
        a = np.asarray(self.pose, float)
        return float(self.track.ways(a, B, self.P['detour'])[0] if self.P['use_track'] else math.dist(a, view))

    def in_time(self, way, pace, t):
        """Can view points this far away still be reached and looked at?"""
        return np.full(np.shape(way), True) if self.end is None else way / pace + self.P['hold_s'] + 5.0 <= self.end - t

    def others(self, t):
        """[name, place, next metres, it goes first] of the robots heard so far; one that went silent is taken to stand where it was last.
        The first name goes first: both know that without asking."""
        return [(k, m['pose'], m.get('ahead', []) if t - got <= self.P['silent_s'] else [], k < self.me)
                for k, (m, got) in self.mates.items() if m['pose']]

    def message(self, t):
        c = self.claim
        return dict(robot=self.me, t=round(t, 3), pose=self.pose and [round(v, 2) for v in self.pose],
                    ahead=[[round(v, 2) for v in p] for p in self.ahead], phase=self.phase, pace=round(self.pace(), 3),
                    claim=c and {k: c[k] for k in ('id', 'x', 'y', 'width', 'dir', 'view', 'bid', 'given')},
                    seen=[[round(r['x'], 2), round(r['y'], 2), round(r['width'], 2), r['seen']] for r in self.own if r['seen']],
                    looked=[[round(x, 2), round(y, 2), b, own] for x, y, b, own in self.looked],
                    refused=[[round(x, 2), round(y, 2), j, round(u, 1)] for x, y, j, u, _ in self.refused],
                    been=[[round(v, 1) for v in b] for b in self.been])

    # -- what is known -------------------------------------------------------------------------------------------------
    def find(self, rocks, x, y, width=0.0):
        """Index of the rock at (x, y) (rocks.py: RockMap.same), or None."""
        d = [math.hypot(r['x'] - x, r['y'] - y) for r in rocks]
        k = [i for i, r in enumerate(rocks) if d[i] < max(self.P['gate'], max(r['width'], width) / 2)]
        return min(k, key=lambda i: d[i]) if k else None

    def seen(self, looked=True):
        """rock x side: seen by a lidar; looked: also what the view points already visited must have shown (for the bids: nobody goes there
        again), whether or not a lidar found the rock there."""
        S = np.array([to_sides(r.get('seen', 0)) for r in self.rocks], bool).reshape(-1, SIDES)
        rows = [(r['x'], r['y'], r['width'], r['seen']) for r in self.own] + [s for m, _ in self.mates.values() for s in m['seen']]
        if looked:
            rows += [(x, y, 0.0, b) for x, y, b, _ in self.visits()]
        for x, y, w, b in rows:
            i = self.find(self.rocks, x, y, w)
            if i is not None:
                S[i] |= to_sides(b)
        return S

    def visits(self):
        return self.looked + [v for m, _ in self.mates.values() for v in m['looked']]

    def gone(self, r):
        """A rock that no inspecting robot has in its own map although `unconfirmed` visits ended at it: no rock."""
        n = [own for x, y, _, own in self.visits() if self.find([r], x, y) is not None]
        if len(n) < self.P['unconfirmed'] or any(n):
            return False
        own = [(q['x'], q['y'], q['width']) for q in self.own] + [s[:3] for m, _ in self.mates.values() for s in m['seen']]
        return all(self.find([r], *q) is None for q in own)

    def out(self, r):
        return self.is_robot(r) or self.gone(r)

    def is_robot(self, r):
        """A rock that is one of the inspecting robots: it was beside this place when the rover first saw the rock, and on it since."""
        if 'first' not in r:
            return False
        def on(been, start, end, radius):
            return any(a - 2.0 <= end and start <= b + 2.0 and math.hypot(r['x'] - x, r['y'] - y) < radius for x, y, a, b in been)
        return any(on(b, r['first'], r['first'], 2 * self.P['robot_radius']) and on(b, r['first'], r['last'], self.P['robot_radius'])
                   for b in [self.been] + [m['been'] for m, _ in self.mates.values()])

    def outline(self, looked=False):
        """Outline no lidar has seen, over all rocks [m]; looked: without the sides that visits must have shown."""
        S = self.seen(looked)
        return sum(float((~s).sum()) * math.pi * r['width'] / SIDES for s, r in zip(S, self.rocks) if not self.out(r))

    def alive(self, t):
        return {k: m for k, (m, got) in self.mates.items() if t - got <= self.P['silent_s'] and m['phase'] != 'wait'}

    # -- the auction ---------------------------------------------------------------------------------------------------
    def tasks(self, S, pose, refused, t, claims, stands=(), pace=None):
        """Value of every view point for a robot at `pose`, given the others' claims (rock x direction, -inf: none)."""
        P, w = self.P, np.array([r['width'] for r in self.rocks])
        C = np.array([(r['x'], r['y']) for r in self.rocks])
        V = C[:, None] + (w[:, None, None] / 2 + P['offset']) * UNIT[None]
        S = S.copy()
        for c in claims:
            i = self.find(self.rocks, c['x'], c['y'], c['width'])
            if i is not None:
                S[i] |= SHOWS[c['dir']]
        new = (SHOWS[None] & ~S[:, None]).sum(-1)
        ok = new >= P['min_new']
        for q in [c['view'] for c in claims] + list(stands):
            ok &= np.hypot(V[..., 0] - q[0], V[..., 1] - q[1]) >= P['apart']
        for x, y, j, until in refused:
            i = self.find(self.rocks, x, y)
            if i is not None and t < until:
                ok[i, j] = False
        ok &= ~np.array([self.out(r) for r in self.rocks], bool)[:, None]
        way = self.track.ways(np.asarray(pose), V, P['detour']) if P['use_track'] else np.hypot(V[..., 0] - pose[0], V[..., 1] - pose[1])
        timely = ok & self.in_time(way, pace or self.pace(), t)
        ok = timely if timely.any() or P['late'] == 'stand' else ok
        near = ok & (way <= P['max_way'])                # far ones only when nothing nearer is open
        ok = near if near.any() else ok
        gain = new * (math.pi * w[:, None] / SIDES) if P['method'] == 'outline' else 1.0
        return np.where(ok & (P['method'] != 'none'), gain / (way + P['spare']), -np.inf), V

    def best(self, S, pose, refused, t, claims, stands=(), pace=None):
        v, V = self.tasks(S, pose, refused, t, claims, stands, pace)
        i, j = np.unravel_index(int(v.argmax()), v.shape)
        if not np.isfinite(v[i, j]):
            return None
        r = self.rocks[i]
        return dict(x=r['x'], y=r['y'], width=r['width'], rock=r.get('id', int(i)), dir=int(j), view=[float(a) for a in V[i, j]], bid=float(v[i, j]))

    def my_refused(self):
        return [r[:4] for r in self.refused]

    def auction(self, t):
        """My task when all free robots bid one after the other, or None."""
        S, mates = self.seen(), {} if self.P['method'] == 'nearest' else self.alive(t)
        claims = [m['claim'] for m in mates.values() if m['claim']]
        free = {self.me: (self.pose, self.my_refused(), self.pace())}
        free.update({k: (m['pose'], m['refused'], m.get('pace')) for k, m in mates.items() if m['phase'] == 'free' and m['pose']})
        while free:
            bids = {k: self.best(S, p, ref, t, claims, pace=v) for k, (p, ref, v) in free.items()}
            bids = {k: b for k, b in bids.items() if b}
            if self.me not in bids:
                return None
            k = min(bids, key=lambda k: (-bids[k]['bid'], k))
            if k == self.me:
                break
            claims.append(bids[k])
            del free[k]
        # a robot that found no task stands somewhere: not beside it
        stands = [m['pose'] for q, m in mates.items() if q in free and q not in bids]
        return self.best(S, self.pose, self.my_refused(), t, claims, stands)

    def take(self, t, b, why):
        self.n += 1
        self.claim = dict(b, id='%s-%d-%.1f' % (self.me, self.n, t), given={k: m['claim'] and m['claim']['id'] for k, (m, _) in self.mates.items()})
        self.way0 = self.way_to(b['view'])
        self.phase, self.last_t, self.idle = 'going', (t, self.way0), False
        self.log(event='claim', t=t, why=why, **{k: self.claim[k] for k in ('id', 'rock', 'x', 'y', 'width', 'dir', 'view', 'bid', 'given')})

    def own_sides(self, c):
        """How many of the sides a claim's view point shows this robot's lidar has seen."""
        i = self.find(self.own, c['x'], c['y'], c['width'])
        return 0 if i is None else int((to_sides(self.own[i]['seen']) & SHOWS[c['dir']]).sum())

    def drop(self, t, why, **more):
        c = self.claim
        if c:                                        # off: way left to the view point [m]; own: sides of it this robot's lidar has seen
            self.log(event='release', t=t, id=c['id'], why=why, off=math.dist(self.pose, c['view']), own=self.own_sides(c), of=int(SHOWS[c['dir']].sum()), **more)
        self.claim, self.phase = None, 'free'

    def compare(self, t):
        """Claims made without knowing each other. True: mine has to go."""
        if self.P['method'] == 'nearest':
            return False
        for k, m in self.alive(t).items():
            c = m['claim']
            if not c or self.phase != 'going' or (self.claim['id'], c['id']) in self.agreed:
                continue
            self.agreed.add((self.claim['id'], c['id']))
            if c['given'].get(self.me) == self.claim['id'] or self.claim['given'].get(k) == c['id']:
                continue
            if m['phase'] != 'holding' and (-c['bid'], k) > (-self.claim['bid'], self.me):
                continue                                   # mine stays; the other robot does the same comparison
            useless = math.dist(self.claim['view'], c['view']) < self.P['apart']
            i, j = (self.find(self.rocks, q['x'], q['y'], q['width']) for q in (self.claim, c))
            if i is not None and i == j:
                mine, other = (SHOWS[q['dir']] & ~self.seen()[i] for q in (self.claim, c))
                useless |= bool((mine & other).any()) and (mine & ~other).sum() < self.P['min_new']
            if useless:
                self.log(event='outbid', t=t, id=self.claim['id'], by=c['id'], bid=self.claim['bid'], other=c['bid'])
                return True
        return False

    # -- what happens --------------------------------------------------------------------------------------------------
    def arrived(self, t):
        if self.phase == 'going':
            self.phase, self.until = 'holding', t + self.P['hold_s']
            self.log(event='arrived', t=t, id=self.claim['id'], pose=self.pose)

    def failed(self, t, reason, distance=0.0):
        """The way to the claim is refused, seen from `distance` m: from afar the robot's map is rough, so that is not final."""
        if self.phase != 'going':
            return
        c = self.claim
        old = next((r for r in self.refused if r[2] == c['dir'] and math.hypot(r[0] - c['x'], r[1] - c['y']) < self.P['gate']), None)
        mate = reason == MATE
        times = (old[4] if old else 0) + (not mate)
        if old:
            self.refused.remove(old)
        good = not mate and (reason in FOR_GOOD and distance < self.P['sure'] or times >= 2)
        self.refused.append([c['x'], c['y'], c['dir'], 1e12 if good else t + self.P['mate_retry_s' if mate else 'retry_s'], times])
        self.drop(t, 'refused', reason=reason, again=not good)
        i = self.find(self.rocks, c['x'], c['y'], c['width'])
        if i is not None:
            unseen = ~self.seen()[i]
            new = np.where((SHOWS & unseen).sum(-1) >= self.P['min_new'])[0]
            no = {r[2] for r in self.refused if r[3] > 1e11 and self.find(self.rocks, r[0], r[1]) == i}
            if len(new) and set(new.tolist()) <= no:
                self.log(event='gave_up', t=t, x=c['x'], y=c['y'], unseen=int(unseen.sum()))

    def measure(self, t):
        """Every 10 s of a claim: way made good towards the view point, for pace()."""
        t0, way0 = self.last_t
        if t - t0 >= 10.0:
            way = self.way_to(self.claim['view'])
            keep = 0.5 ** ((t - t0) / 60.0)                # what is a minute old counts half
            self.closed_in, self.took, self.last_t = keep * self.closed_in + max(way0 - way, 0.0), keep * self.took + t - t0, (t, way)

    def tidy(self, t):
        """End the hold; follow the rock; let a claim go that shows nothing new any more or whose rock is gone."""
        if self.phase == 'holding' and t >= self.until:
            c = self.claim
            self.looked.append([c['x'], c['y'], to_bits(SHOWS[c['dir']]), self.own_sides(c)])
            self.drop(t, 'done')
        for r in self.rocks:
            if r.get('id') not in self.dropped and self.gone(r):
                self.dropped.add(r.get('id'))
                self.log(event='no rock', t=t, rock=r.get('id'), x=r['x'], y=r['y'], width=r['width'], height=r.get('height'))
        if self.phase != 'going':
            return
        c = self.claim
        self.measure(t)
        i = self.find(self.rocks, c['x'], c['y'], c['width'])
        if i is None:
            return self.drop(t, 'rock gone')
        r = self.rocks[i]
        if math.hypot(r['x'] - c['x'], r['y'] - c['y']) > 0.5 or abs(r['width'] - c['width']) > 1.0:
            view = np.array([r['x'], r['y']]) + (r['width'] / 2 + self.P['offset']) * UNIT[c['dir']]
            c.update(x=r['x'], y=r['y'], width=r['width'], view=[float(v) for v in view])
            self.last_t = (t, self.way_to(c['view']))
        if not (SHOWS[c['dir']] & ~self.seen()[i]).any():
            self.drop(t, 'seen')
        elif self.out(r):
            self.drop(t, 'robot' if self.is_robot(r) else 'no rock')
        elif self.P['late'] == 'stand' and not self.in_time(0.8 * self.way_to(c['view']), self.pace(), t):       # 0.8: not back and forth at the limit
            self.drop(t, 'no time')

    def choose(self, t):
        if self.pose is None:
            return
        if self.phase == 'wait':                     # a moment to hear the others first
            self.since, self.phase = t, 'free'
        if self.compare(t):
            self.drop(t, 'outbid')
        if t - self.since < self.P['settle_s'] or not self.rocks:
            return
        if self.phase == 'free':
            b = self.auction(t)
            if b:
                self.take(t, b, 'free')
            elif not self.idle:
                self.idle = True
                self.log(event='idle', t=t, left=None if self.end is None else self.end - t, pace=self.pace())
        elif self.phase == 'going' and self.rebid and self.P['switch'] > 0:       # a new rock: only a clearly better task
            mates = {} if self.P['method'] == 'nearest' else self.alive(t)
            S, claims, ref = self.seen(), [m['claim'] for m in mates.values() if m['claim']], self.my_refused()
            i = self.find(self.rocks, self.claim['x'], self.claim['y'], self.claim['width'])
            now, b = self.tasks(S, self.pose, ref, t, claims)[0][i, self.claim['dir']], self.best(S, self.pose, ref, t, claims)
            left = self.way_to(self.claim['view'])
            spent = max(self.way0 - left, 0.0) / max(self.way0, 1e-6)      # share of the way done
            if b and left > self.P['keep'] and b['bid'] > (self.P['switch'] + spent) * max(now, 0.0):
                self.drop(t, 'better')
                self.take(t, b, 'new rock')
        self.rebid = False

    def step(self, t):
        """-> the claim to walk to, or None. Call it at least once a second and after every arrival, refusal or message."""
        self.tidy(t)
        self.choose(t)
        return self.claim
