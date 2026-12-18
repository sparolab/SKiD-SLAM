# Patches

Our changes to the projects in `../thirdparty/`. The submodules stay at their upstream commits;
`../scripts/setup.sh --env <environment>` applies the patch set of that environment only (today `campus-ros1`:
all files here) once; a second run changes nothing, and a tree with an earlier version of a patch goes back to the
pinned commit first. Never commit inside a submodule.

The files are copied unchanged from the source stack (`ros1/robot/patches/` at 8cd9999, worktree `wt_tare_fix`, not yet on
the source stack `main`). Change them there first, or here with a note, so the two do not drift apart.

| Patch | Applied to | What it changes |
|---|---|---|
| `aede.patch` | `thirdparty/aede` | local planner / path follower: optional minimum command speed while following an aligned path |
| `art_planner.patch` | `thirdparty/art_planner` | links the catkinized ODE with Noetic's OMPL 1.6, slope limits per motion, ROS side without the learned motion cost; since 2026-12-18 (written here, not from the source stack) a goal-check log line on INVALID_GOAL (`goal_check.h`: body box or feet, unknown / masked cells under each foot; `~log_goal_check`, default false, on in `art_nav.launch`; gtest `test_goal_check`); and the service `~valid_goal` (`Planner::nearestValidGoal`: ART's own goal test, body box and feet, without planning: within goal_radius as its goal region samples, beyond on 0.1 m rings of new goals, robot side first; used by the ART adapter with SKID_ART_GOAL_FIX=on) |
| `champ.patch` | `thirdparty/champ` | quadruped controller: zero-stamped joint trajectories, so slower-than-real-time sims do not drop them |
| `husky.patch` | `thirdparty/husky` | the fork's VLP-16, IMU, GPS and RealSense off by default; optional dependencies only on request |
| `livox_laser_simulation.patch` | `thirdparty/livox_laser_simulation` | opt-in raw-beam scanner (range-bounded) for the drone's extra sensor, with a test |
| `ugv_gazebo_sim.patch` | `thirdparty/ugv_gazebo_sim` | Scout's skid-steer Gazebo plugin and controller |
| `after_cute/gbplanner_ros.patch` | CUTE-Planner's `gbplanner_ros/ros1`, after CUTE's own patch | RSSI guidance in GBPlanner 3 / CUTE and the cooperative stage `gbplanner/coop_team.h` (off unless enabled); since 2026-12-17 (written here, not from the source stack) also the whole-team rendezvous `PlanningParams/rssi_whole_team` (SKID_WHOLE_TEAM_RENDEZVOUS, default off): after a partial join the anchor side is exempt from coop rules 1 and 2, paths toward the anchor stay eligible (`rssi_guidance::Toward`), else a go-to toward the own anchor estimate; gtests in `test_rssi_guidance` |
| `after_cute/gbplanner_ros_aerial.patch` | the same, after `gbplanner_ros.patch` | the flying robot's part of the RSSI metrics |
| `after_cute/adaptive_obb_min_points.patch` | the same, after `gbplanner_ros_aerial.patch` | adaptive bounding box (`kPca`): with < 3 local surface points after the 1 m voxel filter (robot centre in an occupied voxel) it keeps the configured local box instead of `pcl::PCA` throwing and failing every `gbplanner_ros` call; unchanged with >= 3 points; gtest `test_adaptive_obb`. Not from the source stack (written here 2026-12-17; Hexplore copy in `outputs/hexplore_pca_fix/`) |
| `after_cute/geofence_root_exit.patch` | the same, last | `PlanningParams/geofence_clear_start` (SKID_GEOFENCE_CLEAR_START, default false = unchanged): an edge with the root of the local graph at one end is not checked against geofence areas that already intersect the robot box at the root (`GeofenceManager::getEdgeStatus`); other edges and sampled vertices still are, and the areas stay. Hexplore run uQEneN: an untraversable area the bridge reported 1.1 m from the robot came to 0.42 m after the robot walked on, and GBPlanner had no edge from the root for 380 s. gtest `test_geofence_root_exit` (planner_common). Not from the source stack (written here 2026-12-18; Hexplore copy `outputs/night_20261218/hexplore_geofence_root.patch`) |
| `after_cute/rssi_release.patch` | the same, after `geofence_root_exit.patch` | `PlanningParams/rssi_release_fix` (SKID_RSSI_RELEASE_FIX, default off = unchanged): on the whole-team release (`rssi_post_join_guidance` true -> false) the planner drops the RSSI anchor estimate and cue (before: the estimate held 30 s and an RSSI-forced global path was flown to its end, so the coop step waited: final run GY0ilI drone 75 s, run 9 V6d3Nl drone 80 s, run 8 4eTueu drone 62 s), ignores estimates and cues measured before the release, and publishes `gbplanner/rssi_release_abort` when its path under way was forced by the RSSI stage; the bridges then restart the planner (`~restart_on_rssi_release`). gtests `RssiRelease.*` in `test_rssi_guidance`. Written here 2026-12-18 (Hexplore copy `outputs/night_20261218/hexplore_rssi_release.patch`) |
| `after_cute/coop_gate_fallback.patch` | the same, after `rssi_release.patch` | `PlanningParams/coop_gate_fallback` (SKID_COOP_GATE_FALLBACK, default off = unchanged; with coop_cbba only): when the gate (route or straight) refused the coop target in this round and the planner takes its own global step, that step goes to the reachable stored frontier with the shortest route + straight remainder to the target (`coop_team::NearestFrontierByRoute`); log `gate_refused_fallback` {frontier, route_m, remaining_m, route_to_target_m} on `gbplanner/coop/status`. No new give-back reason (a dead end is left to no_progress). Final run GY0ilI robot1: refused 269-300 s, then a teammate's frontier 40 m west for 91 s. gtests `CoopTeam.GateFallback*` in `test_coop_team`. Written here 2026-12-18 |

## Fixes from the source stack's 2026-12-16/17 baseline round (campus, seed 103)

the source stack's list (`outputs/main_20261216/baseline_fixes.md`) also fixed the parts that ours uses. Only the rows
that concern our own method are kept here; the HEHA and M-TARE / MUI-TARE fixes stay in the source stack with those
baselines. "Verified" means the fix ran and its path fired in a full 900 s run.

| Fix | Commit | Carried here | Status |
|---|---|---|---|
| `SKID_GB_WAY_BACK`: way back along the robot's own track for GBPlanner / CUTE robots without ART | 6c46806 | the source stack package (GBPlanner robot bridge), not in this tree yet | not yet |
