# Run13 handoff and next-step guide

This document is the handoff for continuing heterogeneous exploration with Claude. It describes the code already on `main`, the last complete Run13 result, why the trajectories looked wrong, and the intended next change.

## 1. What is already done

The current `main` commit is `6b88be5` (`Clean up Run13 cooperative exploration setup`). It includes:

- KISS-IMU and Holistic Fusion submodules pinned for the Run13-compatible stack.
- A read-only Run13 launcher at `exploration/scripts/run_run13.sh`.
- RSSI-first rendezvous. CBBA is disabled until accepted registration/fusion and a fresh teammate map snapshot are available.
- A fusion callback path in `skid_coop/coop_node.cpp` that triggers a fresh CBBA round after teammate cells arrive.
- Meeting coordination that prevents a scheduled second meeting from becoming the exploration objective.
- Safer map/team snapshots, merge wire checks, merge-meeting tests, region giveback/rekey behavior, and planner refusal logging.
- Removal of generated `exploration/artifacts/`, local `.catkin_tools/`, unused `initial_meeting` steering code, and one-off trajectory plotting scripts.

The last complete run is outside the repository at:

```text
/home/hogyun2/research_ws/SKiD-SLAMpp/outputs/anchor_run_6QKxG0
```

It reached `sim_s=1701.0`. Important logs are `gt_lio_diag.jsonl`, `coop_cbba_robot{1,2,3}.jsonl`, `robot2_art_nav.jsonl`, `robot3_aerial_events.jsonl`, the three `*_gbplanner_waypoints.jsonl` files, and `registration.log`.

## 2. How to run Run13

Run inside the prepared ROS 1 Noetic container. The launcher verifies the two submodule commits but does not mutate `.git`.

```bash
export SKID_KISSIMU_PYTHONPATH=/kiss/.pydeps38
export SKID_OUTPUTS=/sspp_outputs
export SKID_SLOT=43
bash exploration/scripts/run_run13.sh run13 1700
```

For a smoke launch, use a new slot and output directory. A full experiment must use a fresh output directory and must not overwrite `anchor_run_6QKxG0`.

The launcher contract is compatibility, not seed reproduction. A seed may be passed as the third argument, but Run13 is not defined by a magic seed.

## 3. What the current controller actually does

The current CBBA steering is still region-oriented, not a clean waypoint state machine:

1. CBBA assigns a frontier region and an agreed centre.
2. Before arrival, `Steer` publishes a point along the planned way to the region (`target_ahead_m=15 m`).
3. A robot is considered near the region at `near_region_m=10 m`.
4. `agreed_region`, `keep_while_progressing`, and `continue_rekey` keep the assignment alive across replans. New frontiers are associated with the nearest held region.
5. The assignment is released only on conditions such as `consumed`, `low_remaining`, `stalled_near`, no progress, or unreachable navigation.

Therefore, reaching the target does not currently mean “CBBA is released and local exploration is free.” The robot remains coupled to the old region until a giveback/re-auction condition fires. This is the main behavior to change next.

Relevant files:

- `core/include/skid_slam/coop/params.hpp`
- `core/include/skid_slam/coop/steer.hpp`
- `core/src/coop/steer.cpp`, `core/src/coop/cbba.cpp`, `core/src/coop/regions.cpp`
- `exploration/envs/common/ros1/skid_coop/src/coop_node.cpp`
- `exploration/envs/common/ros1/skid_coop/include/skid_coop/meeting_coordinator.hpp`
- `exploration/envs/common/ros1/skid_exploration/scripts/gbplanner_robot_bridge.py`
- `exploration/envs/common/ros1/skid_exploration/scripts/gbplanner_aerial_bridge.py`

## 4. Why Scout and ANYmal returned or moved back

This is not evidence that the GT map had no open space. Planning uses each robot's observed/frontier map, not the GT map. An open region in GT is invisible to CBBA until a robot observes it and publishes it.

### Scout

At the end of the full run, Scout was at approximately `(-47.6, -20.5)` in its planner frame but still held CBBA key `robot1:37:0`, whose agreed centre was `(-36.4, 44.4)`. The status reported about `65.9 m` centre distance and `90.4 m` way distance, with speed around `0.48 m/s`.

The log shows repeated `continued`/`adopt` rounds and a new far assignment after the old assignment disappeared from a fresh plan. `keep_while_progressing` and `continue_rekey` preserve the region through these replans. The visible return is therefore CBBA steering back toward a held/reassigned region, not a local planner deciding that nearby open space is bad.

### ANYmal

ANYmal ended near `(-29.5, 31.5)` while holding target centre `(26.0, 5.2)`; the centre distance was about `61.4 m` and way distance about `62.4 m`. Its speed in the CBBA status was only `0.19 m/s`.

Three effects compounded:

- It gave back a region for `no_progress` at about `1363.6 s`.
- It gave back another region as `consumed` at about `1413.4 s`, and that round returned zero regions; the idle-round recovery then auctioned again at about `1423.6 s`.
- `robot2_art_nav.jsonl` contains 91 `no_solution` plans. Near the end the planner repeatedly held a very short goal path around `0.4 m` while the higher-level CBBA target remained far away.

The combination of a far region assignment, low locomotion speed, and local planner refusal/short-path behavior made ANYmal appear to return or remain near the same area. Increasing speed alone will not solve the assignment semantics; the target must be released after arrival and the planner must be allowed to expand locally.

## 5. Why the drone appeared to stop near its last point

The drone was not globally frozen. `robot3_aerial_events.jsonl` shows repeated goal selection, trajectory activation, retargeting, arrival, and new scans all the way to `1697.916 s`.

The final sequence is:

- At `1694.215 s`, CBBA assigned `robot3:29:50` and restarted the aerial planner.
- At `1697.014 s`, the planner received `stop`, produced a short `1.92 m` hold path, and then performed automatic planning.
- At the end, the drone was around `(146.4, 77.7)` while the agreed centre was `(153.2, 88.4)`: about `12.7 m` away. The matched fresh-region centre was `(157.2, 87.6)`, with a way distance of `11.42 m`.
- `near_region_m` is `10 m`, so the robot was still just outside the current “arrived/normal local planning” boundary. CBBA still owned the target while the run's automatic stop arrived.

The apparent final stagnation is therefore the combination of a CBBA reassignment/restart close to the end, a short aerial local goal/hold path, and the run ending before the drone crossed the 10 m region threshold. It is not primarily a registration failure or a lack of aerial planner goals.

## 6. Desired next architecture

```text
RSSI rendezvous
  -> accepted registration/fusion
  -> one CBBA auction
  -> drive to the selected target
  -> target reached: release CBBA steering
  -> free local exploration around the target
  -> fusion, timer, stall, or frontier exhaustion
  -> explicit CBBA re-auction
```

Do not insert a cost that makes robots seek a second meeting point. Robots should meet naturally while expanding. A successful fusion may trigger one re-auction, but the auction objective remains exploration coverage, not meeting.

Recommended implementation shape:

1. Add explicit cooperative phases such as `assigned_travel`, `free_explore`, and `auction_pending`.
2. In `assigned_travel`, publish the CBBA goal/waypoint and monitor arrival.
3. On arrival, clear the active steering target and stop publishing a held `coop_target`; keep local GBPlanner/TARE exploration active.
4. Do not auction every local frontier immediately. Set `auction_pending` on a fusion callback, bounded timer, local frontier exhaustion, or a real stall.
5. When auctioning, use the current shared frontier snapshot and exclude already covered/explicitly avoided regions. Do not carry the previous region centre as a permanent pin into free exploration.
6. Keep the RSSI pre-fusion gate and the accepted-fusion fresh-map race fix.
7. Add unit tests for: target reached releases the target; fusion schedules exactly one re-auction; no second fixed meeting is created.

## 7. Verification checklist

Before changing behavior:

- Confirm `git status` is clean and work on `main`.
- Confirm the two pinned submodule commits in `run_run13.sh`.
- Use a fresh `SKID_OUTPUTS` path and slot.
- Keep GT out of planner inputs.

After changing behavior:

- Run shell syntax checks and the ROS-independent C++ build/tests in the dependency image.
- Run a short launch smoke test and verify all three `coop_cbba_robot*.jsonl` files contain a `start` event and `cbba_enabled` changes after fusion.
- Run a longer experiment and inspect `assigned -> near/arrived -> free_explore` for every robot.
- Confirm no immediate return to the old centre after arrival and that new auctions occur only on intended events.
- Inspect planner `no_solution` and speed separately from CBBA ownership.
- Plot GT and LIO trajectories only after the run; GT is evaluation-only.

## 8. Known verification limitation

Host-side CMake can fail before compilation if GTSAM is not installed. The Run13 Docker image/workspace contains the ROS 1 runtime and Holistic Fusion dependencies; use that environment for the full build. A foreground smoke launch can also be interrupted by a command-session timeout, so use a detached container process and poll its output when checking automatic `STOP` behavior.
