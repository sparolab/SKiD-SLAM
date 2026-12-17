# Rendezvous (no ROS)

The pure logic of our RSSI rendezvous before the first map alignment, as header-only C++ (standard library only):

| Header | What it is |
|---|---|
| `include/local_coverage_planner/rf_arrival_state.h` | `rf_arrival::State`: arrival at the meeting place from the median of the last RSSI samples (hold with hysteresis; optional touch-and-return) |
| `include/local_coverage_planner/rssi_viewpoint_scoring.h` | `rssi_viewpoint`: the RSSI-gradient cue with its fail-closed checks (source, frame, timestamps, freshness) and the viewpoint score gain × (1 + λ · age decay · cos(gradient, displacement)) |

Tests: `test/test_rf_arrival_state.cpp` (against a verbatim copy of the logic it replaced) and
`test/test_rssi_viewpoint_scoring.cpp`; build them with `cmake -S . -B build && cmake --build build && ctest
--test-dir build` (GoogleTest).

Users: the planner inlet of the RSSI rendezvous for GBPlanner 3 / CUTE (the source stack's
`skid_rendezvous/src/rssi_planner_inlet_node.cpp`, to be brought over: see
`envs/gazebo/campus/ros1/README.md`), which includes both headers by these paths. Link the CMake target
`sspp_rendezvous` (or add `include/`) instead of reaching into a TARE tree.

Provenance:

- Authors: `rssi_viewpoint_scoring.h` is Miryeong Park's (git author miiiiiryeong; commits 84d743e 2026-11-13,
  8a09eef 2026-11-16, e5a160e 2026-11-23), extended by Hogyun Kim. `rf_arrival_state.h` is Hogyun Kim's (dbaeda6
  2026-11-18), built on Miryeong Park's RF-guided exploration (e5a160e and earlier). Both moved into the source stack in
  2d064b5.
- Files: the four files are taken unchanged from the source stack commit 8cd9999, `ros1/robot/patches/tare_planner.patch`
  (new files under `src/tare_planner/include/local_coverage_planner/` and `src/tare_planner/test/`), where they
  only lived inside the TARE patch. The include folder keeps the name `local_coverage_planner/` so that the inlet
  compiles unchanged.
