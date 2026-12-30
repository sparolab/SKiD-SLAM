"""Delivery rule of MGGPlanner's graph messages between two robots (SKID_MGG_LINK), without ROS.

relay: skid_link_relay carries the messages (this stack's link); source_topic() names where they arrive. The two
      modes below are a gate of this node alone, where this node reads the teammate's topic directly.

ideal: every message is delivered (upstream: topic_tools relay).
rssi: a message from a teammate is delivered only while the latest RSSI of that directed link (teammate -> this
      robot, /sionna_observation/links) is at least min_dbm and at most max_age_s old: one hop, no forwarding (MGG never
      forwards teammates' graphs). budget_bytes_per_s > 0 also caps the bytes per link over a window of window_s
      (0 = no cap). A dropped message is lost; MGG sends its whole
      graph again every 10 s.
"""


RELAY_NAME = 'mgg_graph'   # the name skid_link_relay carries (SKID_RELAY_EXTRA_BROADCAST)


def outbox_topic(robot):
    """Where a robot's MGGPlanner publishes its graph in relay mode (skid_link_relay's outbox)."""
    return '/%s/skid/out/%s' % (robot, RELAY_NAME)


def source_topic(mode, robot, mate):
    """The topic on which `robot` receives `mate`'s graph. relay: only what skid_link_relay delivered."""
    if mode == 'relay':
        return '/%s/skid/link/%s/%s' % (robot, mate, RELAY_NAME)
    if mode in ('ideal', 'rssi'):
        return '/%s/neighbour_graph_out' % mate
    raise ValueError('mode must be relay, ideal or rssi')


class LinkGate:
    def __init__(self, mode='ideal', min_dbm=-70.0, max_age_s=2.0, budget_bytes_per_s=0.0, window_s=10.0):
        if mode not in ('ideal', 'rssi'):
            raise ValueError('mode must be ideal or rssi')
        self.mode = mode
        self.min_dbm = float(min_dbm)
        self.max_age_s = float(max_age_s)
        self.budget = float(budget_bytes_per_s)
        self.window_s = float(window_s)
        self.rssi = {}  # sender -> (time, dBm)
        self.sent = {}  # sender -> [(time, bytes)]

    def observe(self, sender, now, dbm):
        self.rssi[sender] = (float(now), float(dbm))

    def decide(self, sender, now, size):
        """(deliver, reason) for a message of `size` bytes from `sender` at time `now`."""
        if self.mode == 'ideal':
            return True, 'ideal'
        seen = self.rssi.get(sender)
        if seen is None:
            return False, 'no_rssi'
        if now - seen[0] > self.max_age_s:
            return False, 'rssi_stale'
        if seen[1] < self.min_dbm:
            return False, 'rssi_low'
        if self.budget > 0:
            window = [(t, b) for t, b in self.sent.get(sender, []) if now - t < self.window_s]
            if sum(b for _, b in window) + size > self.budget * self.window_s:
                self.sent[sender] = window
                return False, 'budget'
            window.append((now, size))
            self.sent[sender] = window
        return True, 'rssi_ok'
