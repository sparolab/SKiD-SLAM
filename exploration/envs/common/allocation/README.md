# Allocation seam (stub)

Where the cooperative stage decides **which place belongs to which robot**. Nothing is built here yet.

## Today (default = coop_team rule 2, the the source stack behaviour)

The decision lives inside GBPlanner 3 / CUTE, in `gbplanner/coop_team.h` (added by
`exploration/patches/after_cute/gbplanner_ros.patch`):

- `Team::Mine(p, own, own_speed, now, pose_timeout)`: a place `p` counts for this robot unless a joined teammate
  with a live pose reaches it sooner (straight distance / the speed the teammate announces, `AchievedSpeed`).
  A teammate not heard for `pose_timeout` takes nothing; equal times count for both.
- `rrg.cpp` asks it through `Rrg::coopMine` for local-graph gain and for the frontiers of the global graph
  (`GlobalDivision`: own / a teammate's / aged; "helper" when no reachable frontier is the robot's own).

Rule 2 needs only, per joined teammate, its pose in this robot's frame and its announced speed. In the distributed
version both come from the robot's own estimate (its SKiD-SLAM map-fusion transform to that teammate) and the
peer-to-peer exchange, not from a central relay.

## Seam

One interface, called where `coopMine` is called today:

```text
owner(place, self, teammates[], now) -> self | teammate id | shared
  teammates[i] = { id, pose in self's frame, pose stamp, announced speed, joined }
```

- `rule2` (default): today's `Team::Mine`, unchanged results.
- Other allocators (e.g. SKiD-SLAM#'s task allocation, MRTA) plug in as further options selected by a setting,
  with the same inputs, so the planner stack is not forked.

The same answer also colours the frontiers in the Rerun robot tabs (own / left to a teammate / target).
