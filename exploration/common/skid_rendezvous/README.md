# Rendezvous (no ROS)

The pure logic of our RSSI rendezvous before the first map alignment, as header-only C++ (standard library only):

| Header | What it is |
|---|---|
| `include/local_coverage_planner/rf_arrival_state.h` | `rf_arrival::State`: arrival at the meeting place from the median of the last RSSI samples (hold with hysteresis; optional touch-and-return) |
| `include/local_coverage_planner/rssi_viewpoint_scoring.h` | `rssi_viewpoint`: the RSSI-gradient cue with its fail-closed checks (source, frame, timestamps, freshness) and the viewpoint score gain × (1 + λ · age decay · cos(gradient, displacement)) |

The folder also holds the ROS-free part of the `skid_rendezvous` package, one copy for its ROS 1 and ROS 2 builds
(`ros1/skid_rendezvous`, `ros2/skid_rendezvous`): `src/{rssi_gradient,rssi_grid,gradient_paths}.cpp`, the headers
in `include/skid_rendezvous/` and their gtests in `test/` (built by the two packages, not by the CMakeLists.txt
here).

Tests of the two headers above: `test/test_rf_arrival_state.cpp` (against a verbatim copy of the logic it replaced) and
`test/test_rssi_viewpoint_scoring.cpp`; build them with `cmake -S . -B build && cmake --build build && ctest
--test-dir build` (GoogleTest).

Users: the planner inlet of the RSSI rendezvous for GBPlanner 3 / CUTE (`ros1/skid_rendezvous/src/rssi_planner_inlet_node.cpp`), which includes both headers by these paths. Link the CMake target
`skidpp_rendezvous` (or add `include/`) instead of reaching into a TARE tree.

Provenance:

- Authors: `rssi_viewpoint_scoring.h` is Miryeong Park's, extended by Hogyun Kim. `rf_arrival_state.h` is Hogyun Kim's, built on Miryeong Park's RF-guided exploration.
- Files: the four files are taken unchanged from the source stack, `ros1/robot/patches/tare_planner.patch`
  (new files under `src/tare_planner/include/local_coverage_planner/` and `src/tare_planner/test/`), where they
  only lived inside the TARE patch. The include folder keeps the name `local_coverage_planner/` so that the inlet
  compiles unchanged.
