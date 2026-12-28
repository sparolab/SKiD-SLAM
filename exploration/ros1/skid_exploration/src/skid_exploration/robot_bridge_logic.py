"""The decisions of the ground robot's planner bridge (scripts/planner/gbplanner_robot_bridge.py) that need no ROS: which waypoint of a path,
when a goal counts as refused, the way back, the watch for a trapped robot, the drive to a verification pose."""
import math


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def art_waypoint_index(points, lookahead_index, art):
    """Index of the path point sent as the waypoint: the look-ahead point for the AEDE local planner, the end of
    the path for ART Planner (it plans the whole way; a point that moves along the path with the robot would be
    a new goal every few seconds)."""
    return points - 1 if art else lookahead_index


def art_unreachable(status, target, tolerance_m=0.35):
    """True if the ART adapter's status (the dict of /<robot>/planner_adapter/status) says that it has no path
    to target, the waypoint sent to it. The adapter takes a waypoint that moved up to 0.3 m as the same goal;
    it reports UNREACHABLE after 8 s without a path (12 s while ART is still searching). Not when the reason is
    the planner itself (no answer, no service, no map): another path from GBPlanner would not help."""
    if not isinstance(status, dict) or not status.get('unreachable') or target is None:
        return False
    if status.get('last_failure') in ('timeout', 'no_service', 'no_map'):
        return False
    goal = status.get('goal')
    try:
        return math.hypot(float(goal[0]) - target[0], float(goal[1]) - target[1]) <= tolerance_m
    except (TypeError, ValueError, IndexError):
        return False


def untraversable_rectangle(discs, pose, clear_m):
    """Corners [(x, y) * 4] of the rectangle around discs [(x, y, radius), ...]: the place ahead of the robot that
    the ART adapter closed because the robot did not get on there (one disc, or one ahead and one to either side),
    as an untraversable area for the exploration planner. Its side nearest the robot is at least clear_m from
    pose (x, y): the planner rejects a vertex whose robot box (a square, it has no yaw) touches such an area,
    and the robot's own position has to stay a valid start. None if nothing is left of the rectangle."""
    if not discs:
        return None
    cx, cy = sum(d[0] for d in discs) / len(discs), sum(d[1] for d in discs) / len(discs)
    distance = math.hypot(cx - pose[0], cy - pose[1])
    if distance < 1e-3:
        return None
    hx, hy = (cx - pose[0]) / distance, (cy - pose[1]) / distance        # from the robot to the place
    ahead = [(d[0] - pose[0]) * hx + (d[1] - pose[1]) * hy for d in discs]
    side = [-(d[0] - pose[0]) * hy + (d[1] - pose[1]) * hx for d in discs]
    near = max(clear_m, min(a - d[2] for a, d in zip(ahead, discs)))
    far = max(a + d[2] for a, d in zip(ahead, discs))
    right, left = min(b - d[2] for b, d in zip(side, discs)), max(b + d[2] for b, d in zip(side, discs))
    if far - near < 0.2:
        return None
    return [(pose[0] + a * hx - b * hy, pose[1] + a * hy + b * hx)
            for a, b in ((near, left), (far, left), (far, right), (near, right))]


class WayBack:
    """The way back when the robot does not get away from a place (with ART navigation; without it as well with
    way_back_robots all, see way_back_applies).

    Seen on Campus (one ANYmal C, GBPlanner 3 + ART). (a) The adapter reported the end of the planner's path
    UNREACHABLE, PCI was asked to plan again, and GBPlanner had no path at all from where the robot stood
    ("Starting position is not clear", a graph of one vertex and no edge: its robot box is a square without yaw,
    wider than the robot, and a wall end was inside it), for 32 s in one run and for the last 93 s of another.
    (b) The robot stood before a bank it does not climb; every 14 s ART refused the path, the planner was asked
    again and sent the next path over the same bank, nine times in 130 s. In both the robot stood where the
    planner had no way on for it, while the ground it had walked on to get there is ground it can walk on, and
    the planner had paths from there. So the newest point of the robot's own track that is back_m away (straight
    line) becomes the waypoint
      (a) no_path_s after the first request for another path if no path worth following has come since; a path
          that comes while the robot walks back ends the way back (the planner has a way from here),
      (b) after_s after that request if the robot is still within leave_m of the place although paths came;
          the robot then walks all the way to the point,
    and at that point, or after timeout_s, the planner is asked again; from there the same rules apply, with the
    point back_m farther back. Times are seconds (floats), poses (x, y, ...). No ROS in here.

    no_repeat (three-robot run ih1: the robot had slid into a hollow and never moved back_m, so the newest track
    point back_m away stayed the same one, up a rise it does not climb; it was given three times, 60 s each): a
    point the robot did not reach within timeout_s is not given again, nor any track point within back_m of it,
    so the next way back leads to the newest point beyond it. False: as before.

    short_track (SKID_ANYMAL_NAV_FIX, F5; False: as before): no track point back_m away (a recorded run: the whole track
    of the robot since its start lay within 3 m, way_back_no_track twice) is not the end of it: the farthest track
    point at least leave_m away is taken (the ground the robot walked on is ground it can walk on, and leave_m is
    what this class itself takes as having got away)."""

    def __init__(self, back_m, after_s, timeout_s, no_path_s=10.0, leave_m=1.0, spacing_m=0.5, reach_m=0.6, keep=400,
                 no_repeat=False, short_track=False):
        self.no_repeat = bool(no_repeat)
        self.short_track = bool(short_track)
        self.failed = []       # (x, y) of the points the robot did not reach in time, the last 20
        self.back_m, self.after_s, self.timeout_s = back_m, after_s, timeout_s
        self.no_path_s, self.leave_m = no_path_s, leave_m
        self.spacing_m, self.reach_m, self.keep = spacing_m, reach_m, keep
        self.track = []        # (x, y) every spacing_m, oldest first; cut back at every way back
        self.waiting = None    # [time, x, y, a path came since] of the first request at the place the robot is at
        self.target = None     # (x, y) while the robot walks back
        self.deadline = None
        self.for_path = False  # the way back under way began under (a)
        self.count = 0

    def record(self, pose):
        """Call regularly. The way back itself is not recorded."""
        if self.target is None and (not self.track or math.hypot(pose[0] - self.track[-1][0],
                                                               pose[1] - self.track[-1][1]) >= self.spacing_m):
            self.track.append((pose[0], pose[1]))
            del self.track[:-self.keep]

    def clear(self):
        """Something else moved or held the robot (the RSSI arrival): no request pending, no way back under way."""
        self.waiting = self.target = self.deadline = None

    def asked_again(self, t, pose):
        """The planner was asked for another path because the robot could not go on."""
        if self.back_m > 0.0 and self.waiting is None and self.target is None:
            self.waiting = [t, pose[0], pose[1], False]

    def force(self, t, pose):
        """Start the way back with the next step(), as after_s at the place would (F6, refusal_loop)."""
        if self.back_m > 0.0 and self.target is None:
            self.waiting = [t - max(self.after_s, self.no_path_s) - 1.0, pose[0], pose[1], True]

    def path_arrived(self, length_m):
        """A path from the planner (PCI answers a stop with a path of length 0: that is none)."""
        if length_m < 0.5:
            return
        if self.target is not None and self.for_path:
            self.target = self.deadline = self.waiting = None
        elif self.waiting is not None:
            self.waiting[3] = True

    def point_back(self, pose):
        """Index of the newest track point at least back_m from the robot, or None."""
        for i in range(len(self.track) - 1, -1, -1):
            if math.hypot(self.track[i][0] - pose[0], self.track[i][1] - pose[1]) >= self.back_m and \
                    all(math.hypot(self.track[i][0] - x, self.track[i][1] - y) >= self.back_m for x, y in self.failed):
                return i
        if self.short_track:
            best, best_d = None, self.leave_m
            for i, (x, y) in enumerate(self.track):
                d = math.hypot(x - pose[0], y - pose[1])
                if d >= best_d and all(math.hypot(x - fx, y - fy) >= self.leave_m for fx, fy in self.failed):
                    best, best_d = i, d
            return best
        return None

    def step(self, t, pose):
        """Call regularly. Returns (waypoint or None, event or None); events: 'start', 'reached', 'timeout',
        'no_track'. After 'reached' and 'timeout' the caller asks the planner again."""
        if self.target is not None:
            if math.hypot(pose[0] - self.target[0], pose[1] - self.target[1]) <= self.reach_m or t > self.deadline:
                event = 'timeout' if t > self.deadline else 'reached'
                if event == 'timeout' and self.no_repeat:
                    self.failed.append(self.target)
                    del self.failed[:-20]
                self.target, self.deadline, self.waiting = None, None, [t, pose[0], pose[1], False]
                return None, event
            return self.target, None
        if self.back_m <= 0.0 or self.waiting is None:
            return None, None
        since, x, y, path_came = self.waiting
        if t < since or math.hypot(pose[0] - x, pose[1] - y) >= self.leave_m:
            self.waiting = None        # the robot got away (or the clock was set back)
            return None, None
        if t - since < (self.after_s if path_came else self.no_path_s):
            return None, None
        index = self.point_back(pose)
        if index is None:
            self.waiting = None
            return None, 'no_track'
        self.target, self.deadline, self.for_path = self.track[index], t + self.timeout_s, not path_came
        del self.track[index + 1:]
        self.count += 1
        return self.target, 'start'


def refusal_loop(now_s, moved_s, refused_s, stall_s):
    """SKID_ANYMAL_NAV_FIX (F6): True when ART has refused waypoints (the last at refused_s) and the robot has not
    moved 0.3 m (the stall watchdog's motion) for stall_s since moved_s. Each refusal asks the planner again and its
    new path counted as activity, so the stall watchdog never fired in such a loop (9H8WLh 136-240 s: eight
    refusals, 104 s without motion, ended by chance). The caller starts the way back."""
    return moved_s is not None and refused_s is not None and refused_s >= moved_s and now_s - moved_s > stall_s


def way_back_applies(art, robots):
    """True if WayBack runs for this robot: always with ART navigation; without it (the AEDE local planner drives,
    SKID_NAV other than art) only with robots 'all' (SKID_GB_WAY_BACK=all). Without ART the planner is asked again
    only by the stall watchdog (no ART adapter reports unreachable ends or closed places), so the way back starts
    no_path_s after a stall restart that brought no path (a recorded run: the Scout's start cell was not clear
    after it had climbed onto an obstacle, and every call for 590 s gave a graph of one vertex and no path), or
    after_s after it when paths came and the robot is still within leave_m of the place."""
    return bool(art) or robots == 'all'


GOAL_REFUSALS = ('invalid_goal', 'no_solution', 'no_known_ground', 'cross_slope', 'no_valid_goal')


def stuck_numbers(status):
    """Numbers of the places the ART adapter holds closed because the robot did not get on there (its status,
    field blocks: x, y, radius, number, kind; rows without a kind are of that kind). One number per stuck event."""
    out = set()
    if not isinstance(status, dict):
        return out
    try:
        for row in status.get('blocks') or []:
            if len(row) < 5 or row[4] == 'stuck':
                out.add(int(row[3]))
    except (TypeError, ValueError, IndexError):
        return set()
    return out


def refused_goal_rectangle(status, goal, pose, half_m, clear_m, while_closed=False):
    """(corners or None, why not) for a waypoint the ART adapter reports UNREACHABLE: the square of half side
    half_m around goal, turned to the line from the robot (untraversable_rectangle with one disc, so its near side
    stays clear_m from the robot), to be given to the exploration planner as an untraversable area. Only when the
    refusal is about the goal (GOAL_REFUSALS; not 'invalid_start', which is the robot's own place) and the
    adapter holds no place closed after a stuck event: such a place is reported itself, and a refusal while it
    is closed may be its doing, not the goal's. while_closed (SKID_ART_GOAL_FIX; default False = the behaviour
    before): report it also while such a place is closed. A recorded run: with the place closed after a stuck event,
    five refusals in 40 s (156-196 s) were never reported, and the planner kept sending goals in the same spot."""
    reason = status.get('reason') if isinstance(status, dict) else None
    if reason not in GOAL_REFUSALS:
        return None, 'reason'
    if stuck_numbers(status) and not while_closed:
        return None, 'closed_place_active'
    corners = untraversable_rectangle([(goal[0], goal[1], half_m)], pose, clear_m)
    return corners, None if corners is not None else 'too_near'


class TrapWatch:
    """With ART navigation: when to stop trying to leave a place.

    Three-robot run ih1 (ANYmal C, GBPlanner 3 + ART): the robot slid into a hollow whose every open side rises
    more than its gait climbs. For 270 s it was sent to nine goals in five directions and three times on its way
    back; five times the adapter found it walking on the spot. Nothing in planning gets a robot out of such a
    place, and the fleet did not know. In the 33 earlier single-robot records no place saw more than two stuck
    events, and none where the robot then went on saw more than one.

    A failure is a stuck event of the adapter (10 s of commanded walking with under 1 m of progress), a way
    back that ended by its timeout, or (refusals true) a waypoint ART refused. `failures` of them while the robot
    stays within radius_m of the place of the first one make it trapped: the caller stops the planner, holds the
    robot where it stands and announces it.

    The refusals (off unless asked for) are for a robot enclosed by ground ART does not plan over (its slope
    limits, closed places): it does not walk, so it has no stuck event, and it is not sent back; every goal the
    planner chooses is refused. Only refusals in a row count: when the robot is more than progress_m (1 m, the
    adapter's measure of getting on) from where the last waypoint was refused, it has walked to a goal in
    between and the refusals before are dropped. Stuck events and failed ways back stay. Off by default, because
    three refused goals do not show that the robot is enclosed: in the validation run of the slope limits (ART
    notes, run h3) the planner chose three goals in a row across a face over the limits while 219 m2 of the
    robot's own map, the way it came included, were within them.
    Every retry_s after that (the adapter's closed places have expired by then and the map may have grown) one
    more attempt is made; the next failure ends it. The robot stays `trapped` until it is radius_m away from
    the place. failures 0: never (as before). Times in seconds, poses (x, y, ...). No ROS in here."""

    def __init__(self, failures, radius_m, retry_s, refusals=False, progress_m=1.0):
        self.failures, self.radius_m, self.retry_s = int(failures), float(radius_m), float(retry_s)
        self.refusals, self.progress_m = bool(refusals), float(progress_m)
        self.refused_at = None  # where the robot stood when the last waypoint was refused
        self.place = None       # (x, y) of the first failure of the series
        self.kinds = []         # the failures of the series, oldest first
        self.trapped = False    # announced
        self.holding = False    # the robot is held (not during an attempt)
        self.next_try = None
        self.seen = 0           # failures counted when the robot was last held
        self.count = 0          # times trapped

    def failure(self, pose, kind):
        if self.failures <= 0 or (kind == 'refused' and not self.refusals):
            return
        if kind == 'refused':
            if self.refused_at is not None and not self.trapped and \
                    math.hypot(pose[0] - self.refused_at[0], pose[1] - self.refused_at[1]) > self.progress_m:
                self.kinds = [k for k in self.kinds if k != 'refused']      # it got on in between
                if not self.kinds:
                    self.place = None
            self.refused_at = (pose[0], pose[1])
        if self.place is not None and math.hypot(pose[0] - self.place[0], pose[1] - self.place[1]) > self.radius_m:
            if self.trapped:
                return                       # step() takes the announcement back first
            self.place, self.kinds = None, []    # another place: another series
        if self.place is None:
            self.place = (pose[0], pose[1])
        self.kinds.append(kind)
        del self.kinds[:-50]

    def step(self, t, pose):
        """Call regularly, after the failures of this cycle. Returns 'trapped' (hold from now on and announce),
        'hold' (an attempt failed: hold again), 'retry' (make one attempt), 'left' (the robot got away: plan
        again, take the announcement back) or None."""
        if self.failures <= 0 or self.place is None:
            return None
        if math.hypot(pose[0] - self.place[0], pose[1] - self.place[1]) > self.radius_m:
            was = self.trapped
            self.place, self.kinds, self.trapped, self.holding, self.next_try = None, [], False, False, None
            self.refused_at = None
            return 'left' if was else None
        if self.next_try is not None and t < self.next_try - self.retry_s:
            self.next_try = t + self.retry_s          # the clock was set back
        if not self.trapped:
            if len(self.kinds) >= self.failures:
                self.trapped = self.holding = True
                self.next_try, self.seen = t + self.retry_s, len(self.kinds)
                self.count += 1
                return 'trapped'
            return None
        if not self.holding:
            if len(self.kinds) > self.seen:
                self.holding, self.next_try, self.seen = True, t + self.retry_s, len(self.kinds)
                return 'hold'
            return None
        self.seen = len(self.kinds)
        if self.retry_s > 0.0 and t >= self.next_try:
            self.holding = False
            return 'retry'
        return None


class VerificationDrive:
    """The merge server's active verification as this robot sees it: a latched flag and a stream of goals.

    The server sends one of a pair's robots along the other's track to get further hypotheses (its rules:
    skid_keyframe/scripts/commergepp_verification.py). While the flag is set AND a goal no older than
    ``fresh_s`` is there, the goal replaces the planner's waypoint. A flag without goals (the server has gone, or
    has not sent the first goal yet) changes nothing: the robot does what it did. ``step`` says what to drive to
    and when a drive starts and ends, so that the caller stops the planner once and takes it up again once."""

    def __init__(self, fresh_s=1.0):
        self.fresh_s = float(fresh_s)
        self.active = False         # /<robot>/merge_verification/active
        self.goal = None            # (x, y, z, time of receipt) of the newest goal
        self.driving = False
        self.count = 0              # drives started
        self.reported = None        # the goal reported unreachable (once per goal)

    def set_active(self, active):
        self.active = bool(active)

    def set_goal(self, x, y, z, t):
        self.goal = (float(x), float(y), float(z), float(t))

    def step(self, t):
        """(goal or None, 'start' | 'end' | None) at time ``t``."""
        goal = self.goal
        if self.active and goal is not None and 0.0 <= t - goal[3] <= self.fresh_s:
            what = None if self.driving else 'start'
            if what:
                self.driving, self.reported = True, None
                self.count += 1
            return goal[:3], what
        if self.driving:
            self.driving = False
            return None, 'end'
        return None, None

    def unreachable(self, goal):
        """True the first time ``goal`` is found unreachable: one report per goal."""
        if self.reported is not None and math.dist(self.reported, goal) < 0.35:
            return False
        self.reported = tuple(goal)
        return True


class GoalCommit:
    """SKID_ANYMAL_NAV_FIX (F1): with ART navigation the waypoint is the end of PCI's path, and PCI plans again as soon
    as the robot is within its path_end_dist_thr (1.0 m) of that end. A path shorter than that is finished the moment
    it arrives, so new ends came every 0.2 to 2 s, often behind the robot: it turned 6 to 9 s in place to face one, walked
    a few tenths of a metre and got the next (seen in two runs).
    Here a goal, once sent, is kept until ART is done with it:
      - reached: the robot within reach_m of it (ART's own reach_m, 0.35 m) or ART reports REACHED for it;
      - refused: ART reports it UNREACHABLE (art_unreachable);
      - overdue: deadline = L / speed + turn / turn_rate + extra_s after it was taken: L the path still to walk, turn the
        angle between the heading and the goal, speed and turn_rate the robot's achieved ones (ANYmal C: 0.232 m/s,
        0.299 rad/s, GT over 43 Campus runs), extra_s ART's stuck_s (10 s, its
        time without progress);
    and newer path ends that arrive meanwhile are held back (the newest is sent after). A new end within same_m
    (ART's goal_change_m, 0.3 m) of the kept goal is the same goal and is sent as it is. Something else that drives
    the robot (the way back, a hold) or a planner restart ends the commitment (the caller: clear()). No ROS in here;
    times in seconds, poses (x, y, z, yaw)."""

    def __init__(self, speed, turn_rate, extra_s, reach_m=0.35, same_m=0.3, gap_s=1.0):
        self.speed, self.turn_rate, self.extra_s = float(speed), float(turn_rate), float(extra_s)
        self.reach_m, self.same_m, self.gap_s = float(reach_m), float(same_m), float(gap_s)
        self.goal = None        # (x, y, z) kept
        self.deadline = None
        self.seen = None        # last cycle in which the path's end was asked about
        self.held = 0           # newer ends held back for this goal
        self.done = None        # the goal just finished: not taken again
        self.count = 0          # goals kept

    def clear(self):
        self.goal = self.deadline = self.seen = None
        self.held = 0

    def _finished(self, t, pose, status):
        """Why the kept goal is finished, or None."""
        g = self.goal
        if math.hypot(pose[0] - g[0], pose[1] - g[1]) <= self.reach_m:
            return 'reached'
        if isinstance(status, dict):
            goal = status.get('goal')
            try:
                same = goal is not None and math.hypot(float(goal[0]) - g[0], float(goal[1]) - g[1]) <= self.reach_m
            except (TypeError, ValueError, IndexError):
                same = False
            if same and status.get('state') == 'REACHED':
                return 'reached'
            if art_unreachable(status, g):
                return 'unreachable'
        if t > self.deadline:
            return 'deadline'
        return None

    def step(self, t, pose, end, remaining_m, status=None):
        """The waypoint to send for the path's end `end` (x, y, z) with remaining_m of path left to it, and an event
        (('start' | 'reached' | 'unreachable' | 'deadline' | 'held'), dict) or None. status: the ART adapter's newest
        status (dict) if fresh, else None."""
        event = None
        if self.goal is not None and (self.seen is None or t < self.seen or t - self.seen > self.gap_s):
            self.clear()                         # the path was not followed in between: something else drove
        if self.goal is not None:
            why = self._finished(t, pose, status)
            if why is not None:
                event = (why, dict(goal=[round(v, 3) for v in self.goal], held=self.held))
                self.done = self.goal
                self.clear()
        if self.goal is None:
            if self.done is not None and math.hypot(end[0] - self.done[0], end[1] - self.done[1]) <= self.same_m:
                self.seen = None
                return tuple(end), event         # the goal just finished: sent as it is, not kept again
            self.done = None
            turn = abs(math.atan2(math.sin(math.atan2(end[1] - pose[1], end[0] - pose[0]) - pose[3]),
                                  math.cos(math.atan2(end[1] - pose[1], end[0] - pose[0]) - pose[3])))
            limit = max(0.0, remaining_m) / self.speed + turn / self.turn_rate + self.extra_s
            self.goal, self.deadline, self.held = tuple(end), t + limit, 0
            self.count += 1
            self.seen = t
            return self.goal, event or ('start', dict(goal=[round(v, 3) for v in end], limit_s=round(limit, 1),
                                                      turn_deg=round(math.degrees(turn), 1)))
        self.seen = t
        if math.hypot(end[0] - self.goal[0], end[1] - self.goal[1]) <= self.same_m:
            return tuple(end), event
        self.held += 1
        return self.goal, event


def walked_inside(corners, walked):
    """True if one of the points walked (x, y) lies inside the convex polygon corners [(x, y), ...]."""
    for p in walked:
        signs = set()
        for a, b in zip(corners, corners[1:] + corners[:1]):
            cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
            if abs(cross) > 1e-9:
                signs.add(cross > 0.0)
        if len(signs) <= 1:
            return True
    return False
