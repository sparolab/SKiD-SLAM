# skid_rf_sim

Simulated radio levels between the robots and a fixed anchor, from the simulator's model poses. One model exists:
`distance_only`. Walls, materials, antenna direction and fading do not enter it.

```text
d    = max(3D distance between the two antennas, distance_min_m)      # distance_min_m: 1 m by default
gain = min(1, (299792458 / (4 * pi * frequency_hz * d))^2)
RSSI [dBm] = tx_power_dbm + 10 * log10(gain)
```

Every scene uses 2.412 GHz, 12 dBm and 5 Hz. No noise is added; a difference in height is part of the distance.
`path_count = 1` means one link computed by the formula, not a measured line of sight.

## What runs

| Part | File | What it does |
| --- | --- | --- |
| node `sionna_observation` | `scripts/sionna_observation_node.py` | reads `/gazebo/model_states`, makes one snapshot of all antennas per period, gives it to the worker, publishes the result |
| worker | `scripts/sionna_rt_worker.py` | a plain Python process (standard library only) that computes every directed link of a snapshot; newline JSON on stdin and stdout |
| contract | `python/skid_rf_sim/ipc_contract.py` | ROS-free checks of the snapshots, the fixed anchor, the simulated clock (pause, reset) and the antenna poses |
| launch | `launch/observation.launch` | arguments `config`, `scenario`, `robot_count`, `solo`, `log_dir`, `distance_min_m`, `propagation_model`, `enable_test_controls` |

Published: `/sionna_observation/links` (`SionnaLinkObservation`, one message per directed link),
`/sionna_observation/status` (`SionnaObservationStatus`, latched) and `/sionna_observation/radio_markers` (display
only, off in the scene configurations). A link message carries no position, bearing or range. The node also writes
`snapshots.jsonl`, `observations.jsonl`, `worker.jsonl` and `worker.stderr.log` into `log_dir`.

A model that leaves or moves the fixed anchor, a simulated clock that stands or goes back, a snapshot that is too old
and a worker that ends are each reported in the status and never published as a valid level. A configuration error
is logged and the node goes on spinning, so that the radio simulation cannot end a run.

## The names with "sionna"

The package once had a second model, ray tracing with Sionna RT (`propagation_model:=sionna_rt`). No scene could
select it, and it was removed with its scene converters and scene checks. The names it left stay as they are, because
other packages and the records of earlier runs use them: the node `sionna_observation`, its topics, the messages
`SionnaLinkObservation` and `SionnaObservationStatus` with their `sionna_version`, `mitsuba_version` and
`drjit_version` fields (always empty), the files `sionna_observation_node.py` and `sionna_rt_worker.py`, and the
default log folder `/tmp/skid_rf_sionna`.

- `SKID_RF_MODEL` has one value, `distance_only`. The scene profile (`skid_exploration/scripts/load_scene_profile.py`)
  and `run_scene.sh` refuse any other; the node and the worker refuse it too.
- The configurations in `config/` still hold `scene_path`, `scene_metadata_path`, `scene_metadata_sha256`,
  `material_profile`, `backend`, `worker_python` and `solver` entries. Nothing reads them. They were left so that the
  parameters of a run are the same as before the removal.

## Configurations

| File | Used by |
| --- | --- |
| `campus_fixed_anchor_three.yaml` | campus, and the two tests of this package that start the node |
| `mine_fixed_anchor_three.yaml` | mine |
| `indoor_far_anchor_three.yaml`, `tunnel_far_anchor_three.yaml` | indoor, tunnel |
| `radio_robot4.yaml` | added for a team of four |
| `garage.yaml` | default of `observation.launch`, and `test/sionna_observation_fault.test` |
| `indoor_fixed_anchor_three.yaml`, `tunnel_fixed_anchor_three.yaml` | no launch file |

Town and city load their own files from `envs/hercules/ros1/config/`.

## Tests

```bash
cd exploration/ros1/skid_rf_sim && PYTHONPATH=python python3 -m pytest test    # without ROS: contract, node callbacks, worker
rostest skid_rf_sim distance_only_observation.test       # node and worker with made poses: levels against the formula
rostest skid_rf_sim sionna_observation_fault.test         # pause, reset of the clock, and a worker that is killed
```

No test starts a simulator.
