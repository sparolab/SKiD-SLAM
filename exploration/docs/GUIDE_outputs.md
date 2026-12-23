# Outputs guide (SKiD-SLAM++ exploration)

[← exploration README](../README.md)

Each run writes one folder `anchor_run_XXXXXX/` below `/skidpp_outputs` in the container (`<outputs>` on the host,
or the docker volume `skid-exploration-outputs`); the file `LAST_RUN_<slot>` there holds the path of the latest run.

## Viewing a run

The run records `<run folder>/skid.rrd` for [Rerun](https://rerun.io): a team map placed by one
robot's own merge, each robot's own map with its planner graph and frontiers, a chase view per robot, and RSSI and
event plots. Open it on the host with a viewer of the same version as the logger (0.46.1); the viewer needs a GPU:

```bash
uv venv --python 3.12 <venv>
uv pip install --python <venv>/bin/python rerun-sdk==0.46.1
<venv>/bin/rerun <outputs>/anchor_run_XXXXXX/skid.rrd      # a recording, finished or still growing
```

The first run converts the scene mesh for the viewer once, which takes a few minutes and about 20 GB of memory;
`rerun:=false` skips the recording. Layout and live streaming: [`skid_rerun/README.md`](../envs/common/ros1/skid_rerun/README.md).

## Run folder

| File | Content |
|---|---|
| `scene_profile_env.txt`, `runtime_env.txt` | every `SKID_*` setting and the ports of the run, as launched |
| `exit_reason.txt` | why and at which simulated time the run ended |
| `launch.log` | roslaunch output |
| `ros_logs/` | every node's log |
| `registration.log` | registration requests, approvals, rejections and map joins, as they happen |
| `skid_merge/events_robot<n>.jsonl` | merge events of each robot: candidates, verdicts, joins, keyframes |
| `skid_merge/fusion_robot<n>.jsonl` | the robot-frame graph after each optimisation; `pcm`: a registration given to PCM; `cross_dropped`: a registration between joined robots not given to PCM (`reason`: `graph_chi2` = Commerge++ rejected it against its graph, `no_verdict` = no verdict came) |
| `skid_intra/intra_robot<n>.jsonl` | intra-robot loop closing: every candidate and verdict; an accepted loop also has its rotation against the raw odometry, `turn_vs_odom_deg` [roll, pitch, yaw] and `tilt_vs_odom_deg` (logging only; not in logs of earlier versions) |
| `coop_cbba_robot<n>.jsonl` | auctions: bids, assignments, give-backs, phases, meetings |
| `coop_status_robot<n>.jsonl` | cooperative steering status |
| `link_log.csv`, `link_state.csv`, `link_drops.csv` | the robot-to-robot link: log, link state, dropped messages |
| `robot<n>_rssi_inlet.jsonl` | RSSI rendezvous decisions |
| `gt_lio_diag.jsonl` | simulator pose and odometry of each robot over time (evaluation only) |
| `robot2_art_nav.jsonl`, `tbai_falls.jsonl`, `tbai_twist.jsonl`, `tbai_logs/` | ANYmal navigation and controller |
| `robot2_relevel_status.jsonl` | ANYmal re-level correction (with `SKID_R2_RELEVEL=on`) |
| `robot3_aerial_events.jsonl` | drone flight events |
| `keyframes/robot<n>.kfdump` | keyframe points and poses |
| `sim_rtf.log` | the simulation speed cap |
| `scan_health.txt` | scans the merge asked for and received, written at the end |
| `skid.rrd` | Rerun recording |

## Evaluation tools

None of these touches a running simulation. Ground truth from the simulator is used for evaluation only.

```bash
python3 exploration/scripts/scene_runs/registration_watch.py <run folder>   # registration summary
python3 exploration/scripts/scene_runs/scan_health.py <run folder>          # scan health of the merge
python3 core/tools/replay/merge_eval.py <run folder> --merge <run folder>/skid_merge   # merge error against ground truth (CSV)
python3 exploration/tools/explored_volume/scan_volume.py <run folder> --times 300 600 900 --out e.csv   # explored volume
```

- `exploration/tools/explored_volume/` computes the explored volume of a run from its keyframe dumps and the
  simulator poses ([README](../tools/explored_volume/README.md)).
- `exploration/tools/lio_check/` holds offline odometry checks on recorded bags (usage at the top of each script;
  `run_all.sh RAW_BAG OUT_DIR` runs the whole check).
- When comparing the odometry in `gt_lio_diag.jsonl` with ground truth, align the two at the odometry origin first:
  each robot's odometry starts in its own frame.
