"""When a robot is released from the rendezvous (ROS-free; map_dump.py's trigger).

Release = the first falling edge of either signal the rendezvous inlet latches for the robot:
  /<robot>/rf_arrival_hold          the arrival hold before the join (true -> false: released at the anchor)
  /<robot>/rssi_post_join_guidance  guidance to the anchor after the join; under the whole-team rendezvous it ends at
                                    the whole-team release (rssi_planner_inlet_node.cpp Tick: WholeTeamStep false)
A robot that joins without ever being held (0V4GS3 robot2: joined at 274.5 s, released by the whole team at 316.6 s)
has only the second edge, so the hold alone never triggered the dump. Later edges are ignored.
"""


class ReleaseTrigger(object):
    SIGNALS = ('hold', 'post_join_guidance')

    def __init__(self):
        self.on = dict((s, False) for s in self.SIGNALS)
        self.release_s = None
        self.cause = None

    def feed(self, signal, value, now):
        """One latched Bool of `signal` at `now`; returns True exactly once, at the release."""
        if signal not in self.on:
            raise ValueError(signal)
        if value:
            self.on[signal] = True
            return False
        if self.on[signal] and self.release_s is None:
            self.release_s = now
            self.cause = signal
            return True
        return False
