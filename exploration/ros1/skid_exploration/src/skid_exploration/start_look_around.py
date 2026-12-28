"""The start-up look-around of the ANYmal C (scripts/planner/start_look_around.py) without ROS: when the turn starts, how far it has
gone, when it is done, and what is commanded meanwhile."""
import math


class LookAround:
    """The look-around without ROS. Times in s, angles in rad."""

    WAITING, DELAY, TURNING, DONE = 'waiting', 'delay', 'turning', 'done'

    def __init__(self, yaw_rate=0.35, turn_rad=2.0 * math.pi, delay_s=5.0, timeout_s=60.0, tolerance_rad=0.05):
        if yaw_rate <= 0.0 or turn_rad <= 0.0 or delay_s < 0.0 or timeout_s <= 0.0:
            raise ValueError('yaw_rate, turn and timeout must be positive, delay non-negative')
        self.yaw_rate, self.turn, self.delay, self.timeout = yaw_rate, turn_rad, delay_s, timeout_s
        self.tolerance = tolerance_rad
        self.state = self.WAITING
        self.started = None          # time the turn began
        self.released_at = None      # time of the controller's first release
        self.turned = 0.0            # rad turned so far (signed, in the turn's direction)
        self.last_yaw = None
        self.timed_out = False

    def on_start(self, value, now):
        """The controller's start_exploration."""
        if value and self.state == self.WAITING:
            self.state, self.released_at = self.DELAY, now

    def on_yaw(self, yaw):
        if self.state == self.TURNING and self.last_yaw is not None:
            d = math.atan2(math.sin(yaw - self.last_yaw), math.cos(yaw - self.last_yaw))
            self.turned += d
        self.last_yaw = yaw

    def step(self, now):
        """Advance; returns the event that happened now ('start', 'done') or None."""
        if self.state == self.DELAY and now - self.released_at >= self.delay:
            self.state, self.started, self.turned = self.TURNING, now, 0.0
            return 'start'
        if self.state == self.TURNING:
            if self.turned >= self.turn - self.tolerance:
                self.state = self.DONE
                return 'done'
            if now - self.started > self.timeout:
                self.state, self.timed_out = self.DONE, True
                return 'done'
        return None

    @property
    def done(self):
        return self.state == self.DONE

    def yaw_command(self):
        """The yaw rate to command now: the turn's while turning, 0 before it, None after it (pass through)."""
        if self.state == self.DONE:
            return None
        return self.yaw_rate if self.state == self.TURNING else 0.0

    def start_signal(self, controller_start):
        return bool(controller_start) and self.done


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
