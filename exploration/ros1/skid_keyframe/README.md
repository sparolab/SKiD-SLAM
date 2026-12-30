# skid_keyframe

Turns a robot's scans and odometry into the keyframes that robots exchange to merge their maps.

- Node `official_keyframe_adapter`, one per robot: publishes keyframes with a SOLiD descriptor, and with InLiER
  tokens as well when `inlier` is chosen; answers requests for stored scans; publishes the robot's map updates.
- `launch/adapter.launch` starts it, included by `skid_exploration/launch/include/skid_robot.launch`.
- Topics: `/<robot>/skid/scan_req` and `/<robot>/skid/scan_resp` (scans), `/<robot>/skid/map_updates` (map).
- Settings: `config/solid_vlp16.yaml` (SOLiD). `SKID_COMMERGE_CACHE_KEYFRAMES` and `SKID_COMMERGE_CACHE_MIB` limit the stored
  scans; an older scan cannot be registered.
- Needs the submodules `thirdparty/SOLiD` and `thirdparty/InLiER`. The headers without ROS are in
  [`common/skid_keyframe`](../../common/skid_keyframe).

Tests (gtest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_keyframe --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_keyframe
```
