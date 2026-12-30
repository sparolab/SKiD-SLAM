"""SKID_COOP_AGREED_REGION, planner bridges (gbplanner_robot_bridge.py, gbplanner_aerial_bridge.py): restart the
planner once per new coop assignment, so its next path is planned toward the new coop target at once.

Without it GBPlanner reads gbplanner/coop_target only when the bridge asks it for a new path, after the current one is
flown (about every 14 to 21 s): a drone flew its old path away from its newly assigned region for 17 s. The coop node
publishes the new key on coop/assigned (coop_node.cpp, "assigned" / "changed"); the bridge stops PCI and asks for
automatic planning again (restart_planner). At most one restart per min_gap_s (the coop node's plan period, 5 s): rounds
that follow each other within a few seconds cost one restart, and the last key wins. ROS-free."""


class CoopAssignRestart(object):
    def __init__(self, min_gap_s=5.0):
        self.min_gap_s = float(min_gap_s)
        self.last_key, self.pending, self.last_restart = None, False, None

    def assigned(self, key):
        """A key from coop/assigned: a different non-empty key makes a restart due."""
        if key and key != self.last_key:
            self.pending = True
        self.last_key = key

    def due(self, t, blocked=False):
        """True once per pending assignment, when the bridge may restart now (not blocked by a hold, a retreat or a
        merge verification, which own the robot) and min_gap_s after the last restart. A blocked restart stays
        pending."""
        if not self.pending or blocked:
            return False
        if self.last_restart is not None and t - self.last_restart < self.min_gap_s:
            return False
        self.pending, self.last_restart = False, t
        return True
