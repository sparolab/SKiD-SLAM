# Claude Handoff

Read `docs/RUN13_HANDOFF.md` before changing the exploration stack. It records the current Run13 contract, completed work, evidence from the last full run, and the next intended CBBA state-machine change.

## Current repository state

- Repository: `sparolab/SKiD-SLAM`
- Branch: `main`
- Base implementation commit: `6b88be5`
- Run13 KISS-IMU pin: `d76083be402f817951c57f57711e64ee39bbc7b5`
- Run13 Holistic Fusion pin: `6e2b3a8841d022552f83cfa90149ff2044645723`

Do not recreate a separate Run13 branch. Keep changes on `main` unless the user explicitly requests another branch.

## Working rules

1. Preserve the initial RSSI rendezvous and accepted registration/fusion gate.
2. CBBA must not steer robots before the first accepted fusion has supplied a fresh teammate map.
3. Do not add a fixed second meeting point. Robots should meet opportunistically while expanding their assigned areas.
4. The intended next behavior is: CBBA selects a target, the robot reaches it, the CBBA steering assignment is released, and the local explorer expands freely until a fusion/stall/timer event starts a new auction.
5. Keep GT out of planning. GT is for evaluation and plots only.
6. Do not commit generated experiment outputs, `.catkin_tools`, or one-off plot scripts.

Before a full run, verify the pinned submodules, use a new `SKID_OUTPUTS` directory/slot, and report whether the run reached its requested simulation time.
