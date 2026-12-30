# FUEL subset and local modifications

Upstream: https://github.com/HKUST-Aerial-Robotics/FUEL
Pinned commit: `662dd23c7b52b258d3c4a0155ff6632118e8984f`.
Original source hashes and exact paths are in `UPSTREAM.json`. Original GPL-3.0
license text is retained in `LICENSE`; this package is distributed accordingly.

Imported implementation:

- `plan_env/raycast`: original voxel ray traversal, used once per instantaneous
  scan from the timestamp-matched physical sensor origin.
- `path_searching/astar2` and `matrix_hash`: original 26-connected 3D A*.
- `poly_traj/polynomial_traj`: original constrained minimum-jerk polynomial
  generation and position/velocity/acceleration evaluation.

Local patches:

- Ray traversal uses the actual floating-point segment direction and containing
  cell boundary, rather than integer endpoint deltas and modulo. In the upstream
  code, coordinates just below zero can skip a crossing, overshoot an endpoint
  axis, and run indefinitely. Here each axis becomes inactive at its endpoint cell;
  a Manhattan step budget and explicit completion state bound all traversals.
  Independent slab/plane-crossing regressions cover boundary ties, random rays,
  and replayed simulated rays. The observed map separately buffers free-cell updates
  until the complete measured segment has been traversed.
- `plan_env/sdf_map.h` and `edt_environment.h` are **new minimal adapters**, not
  copies of the upstream camera map. They delegate to one shared observed sparse
  occupancy and measured-ground map. The queries of the exploration planner and FUEL
  use identical unknown/body/AGL validity. An ESDF optimizer is unnecessary for this explicit swept-volume
  validator; no parallel map with inconsistent free-space semantics is created.
- A* initializes its pool count before construction completes, uses wall time for
  bounded search while simulation is paused, skips stale closed queue entries,
  and checks the final segment to the exact requested endpoint. The upstream
  tolerance-only endpoint acceptance could cross a wall/unknown space.
  The optional `keep_height` search uses horizontal neighbors and the start BODY
  Z reference for unknown-ground detours; normal observed-ground search stays 3D.
  The search takes the heights of a path as one value (`PathHeights`: the start BODY Z, and how far
  outside its height range a body that is outside already may stay); it hands it to the map's checks and decides nothing with it.
- Polynomial generation handles a single segment by solving the same six
  endpoint constraints directly. Upstream unconditionally indexes a matrix sized
  for at least two segments. `append` composes separately certified quintics for
  the corner-stop fallback without importing another trajectory library.

No frontier selector, exploration FSM, global TSP, planner-manager, external
simulator, NLopt or trajectory optimizer was imported. The exploration planner alone
chooses goals and their order. This package publishes the free/unknown boundary; it
does not rank it or create exploration targets.
