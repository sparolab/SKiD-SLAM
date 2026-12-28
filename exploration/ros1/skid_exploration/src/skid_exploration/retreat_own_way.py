"""SKID_AERIAL_RETREAT_OWN_WAY: other goals for a return to the arrival point that is not flyable any more.

The bridge asks the flight backend about the arrival point at every step, but always about the same point: once the
map holds something there, the return is refused for good and the drone hovers until the phase times out (a recorded
run: 107 s and 113 s). The body has flown a way from the arrival point to where it is now; its points nearest to the
arrival point are the next best places. Each is still asked of the backend like any goal, and flown over a checked
route; nothing here decides that a place is free."""
import collections
import math


class OwnWay:
    def __init__(self, spacing=0.5, length=400, min_gain=0.5, most=24):
        self.spacing, self.min_gain, self.most = spacing, min_gain, most
        self.points = collections.deque(maxlen=length)

    def add(self, position):
        """The body position, kept when it is `spacing` away from the last one kept."""
        p = tuple(float(v) for v in position[:3])
        if not self.points or math.dist(p, self.points[-1]) >= self.spacing:
            self.points.append(p)

    def towards(self, target, position):
        """Points of the flown way that are at least min_gain nearer to the target than the body is now, nearest to
        the target first, at most `most`. Never one farther away: the return only comes closer."""
        now = math.dist(target, position[:3])
        near = sorted((math.dist(target, p), i) for i, p in enumerate(self.points))
        return [self.points[i] for d, i in near if d <= now - self.min_gain][:self.most]
