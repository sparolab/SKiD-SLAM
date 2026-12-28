"""Team map placement from one robot's own merge state (no ROS, no Rerun).

In SKiD-SLAM++ every robot runs its own merge; /<robot>/skid/map_merge/state (CommergeMapMergeState) has
anchor_robot = that robot and transforms_common_from_local[i] = T(<robot>/map <- aligned_robots[i]/map). The Team
map draws each robot's map in its own local frame, placed by one robot's estimate (the logger's ~team_estimate,
default robot1):

- before any state of that robot arrives, every robot stays in its own frame at the view origin;
- with a state, the teammates it holds move to their estimated pose (frames.MergeAnimator: eased, in
  `duration` s of simulated time), and the anchor stays where it is drawn (its own frame is the common one even
  when the state does not list it);
- a later state with changed transforms (the robot's back end re-optimised its frames) moves them again;
  a teammate no longer listed goes back to the view origin.

StateEvents turns the successive states of every robot into the events of the plots row.
"""
from . import frames


class MergeState:
    """The fields of CommergeMapMergeState the viewer uses: anchor and {robot: pose anchor/map <- robot/map}."""

    def __init__(self, anchor, aligned, rejected=0, all_aligned=False):
        self.anchor = anchor
        self.aligned = dict(aligned)
        self.rejected = int(rejected)
        self.all_aligned = bool(all_aligned)

    @classmethod
    def from_lists(cls, anchor, robots, poses, rejected=0, all_aligned=False):
        aligned = {r: p for r, p in zip(robots, poses)}
        return cls(anchor, aligned, rejected, all_aligned)


class TeamPlacement:
    """Display transforms (view_from_local) of every robot's local frame in the Team map."""

    def __init__(self, robots, estimate='robot1', duration=1.5):
        self.robots = list(robots)
        self.estimate = estimate
        self.animator = frames.MergeAnimator(self.robots, duration)
        self.updates = 0

    def update(self, t, state):
        """A merge state of the estimating robot at simulated time t; other robots' states are ignored.
        Returns the robots whose motion starts now."""
        if state.anchor != self.estimate:
            return []
        aligned = dict(state.aligned)
        if aligned:
            aligned.setdefault(self.estimate, frames.IDENTITY)
        self.updates += 1
        return self.animator.update(t, self.estimate, aligned)

    def pose(self, robot, t):
        return self.animator.pose(robot, t)

    def moving(self, t):
        return any(self.animator.moving(r, t) for r in self.robots)

    def placed(self, robot, t):
        """Drawn at its estimated pose (placed and its motion finished)."""
        return self.animator.aligned(robot, t)


class StateEvents:
    """(kind, robot, text) events from successive merge states of every robot: merge_accepted when a robot
    first holds a frame for a teammate, merge_rejected when its rejected-alignment count grows, and
    verified_joint_map when the estimating robot first holds every teammate."""

    def __init__(self, estimate='robot1'):
        self.estimate = estimate
        self.held = {}  # robot -> teammates it holds a frame for
        self.rejected = {}
        self.all_aligned = False

    def update(self, state):
        robot = state.anchor
        out = []
        mates = set(state.aligned) - {robot}
        for mate in sorted(mates - self.held.get(robot, set())):
            out.append(('merge_accepted', robot, '%s holds a frame for %s' % (robot, mate)))
        for mate in sorted(self.held.get(robot, set()) - mates):
            out.append(('merge_rejected', robot, '%s dropped its frame for %s' % (robot, mate)))
        self.held[robot] = mates
        previous = self.rejected.get(robot)
        if previous is not None and state.rejected > previous:
            out.append(('merge_rejected', robot, '%s rejected %d alignment(s)' % (robot, state.rejected - previous)))
        self.rejected[robot] = state.rejected
        if robot == self.estimate and state.all_aligned and not self.all_aligned:
            out.append(('verified_joint_map', robot, '%s holds every teammate' % robot))
        if robot == self.estimate:
            self.all_aligned = state.all_aligned
        return out
