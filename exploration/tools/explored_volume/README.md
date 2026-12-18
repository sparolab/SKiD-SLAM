# explored_volume

`scan_volume.py` computes the explored-volume metric "E" of a run from the recorded keyframe scans and GT. It uses no planner map, and the same code runs on our runs and on the Hexplore baselines. It needs only python3 and numpy. The script's docstring holds the full definition.

```
python3 scan_volume.py RUN_DIR --times 300 600 900 --out e.csv                   # each sensor's own max range
python3 scan_volume.py RUN_DIR --times 300 600 900 --range-m 30 --out e30.csv    # range-cap sensitivity
python3 scan_volume.py --reproduce-c RUN_DIR   # Hexplore metrics.py (md5 2fcde80e) vs its re-implementation here
python3 -m pytest -p no:cacheprovider test_scan_volume.py
```

What it reports:
- E_surf (headline): the 0.5 m voxels that hold a return.
- E_known: E_surf plus the voxels the rays pass through.
- Both are per robot and as the team union, cumulative from sim 0 to each time, in m³.

How it is computed:
- Inputs: `keyframes/<robot>.kfdump` and `gt_lio_diag.jsonl`.
- Each robot's keyframe sensor positions are fitted to the GT sensor positions; the lever arm is solved with the fit.
- Only voxels inside the campus box count.
- Range cap: each sensor's own simulated max range, from the URDF:
  - robot1 OS1-64: 130 m
  - robot2 Avia: 200 m
  - robot3 Mid-360: 200 m

Cite the script's md5 in every table that uses it. Checked on 2026-12-18:
- `--reproduce-c` gives the same voxel counts as Hexplore metrics.py on the Hexplore run Mtcbgf.
- Keyframe rate is 0.95-1.0 per s per robot on both sides (our runs and the Hexplore baselines).
