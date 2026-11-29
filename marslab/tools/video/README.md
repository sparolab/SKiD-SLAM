# Videos (KROC 2027)

Recording runs on the server, post-processing on a desktop.

| File | What |
|---|---|
| `video_run.sh PLANNER TAG [SIM_S]` | One rover on Main Crater with a bystander camera (added to `config/scenes/main_crater/marslab.yaml` for the run only), the overhead camera (`MARSLAB_TOPCAM`, from `config/marslab/topcam.patch`, applied by `setup.sh`) and a bag. Results in `/data/Hogyun/overlay/TAG`. |
| `both.sh` | `video_run.sh` for CUTE and GBPlanner (600 sim s each). |
| `kroc_single.sh [TAG] [SIM_S]` | One rover, CUTE + heuristic travel map, RViz (`config/rviz/marslab.rviz`) on a virtual display, screen-recorded at 10 fps, plus a bag. |
| `toprec.py`, `specrec.py` | Image recorders for the overhead and bystander cameras (sim-time rate). |
| `bag2npz.py`, `tmstat.py` | Bag to NumPy for post-processing; travel-map statistics. |
| `post/` | Desktop post-processing: the 3-view overlay (bystander, same-view 2.5-D map, blend, over the overhead view) and the GSAT figures. `single_video.py` (env `MAPLABEL`) makes the overlay video; run it with a Python environment that has the GSAT dependencies. The `make_single_*.sh` wrappers still contain the original desktop paths. |
