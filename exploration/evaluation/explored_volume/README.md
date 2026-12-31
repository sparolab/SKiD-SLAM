# explored_volume

`scan_volume.py` computes the explored volume of a run from the recorded keyframe scans and the ground truth. It uses no planner map, so runs of different planners can be compared. It needs only python3 and numpy. The script's docstring holds the full definition.

```
python3 scan_volume.py RUN_DIR --times 300 600 900 --out e.csv                   # each sensor's own max range
python3 scan_volume.py RUN_DIR --times 300 600 900 --range-m 30 --out e30.csv    # range-cap sensitivity
python3 scan_volume.py --reproduce-c RUN_DIR --metrics-dir DIR   # compare with another framework's metrics.py and kfdump.py (in DIR, not part of this repository)
python3 -m pytest -p no:cacheprovider test_scan_volume.py
```

What it reports:
- E_surf (the main number): the 0.5 m voxels that hold a return.
- E_known: E_surf plus the voxels the rays pass through.
- Both are per robot and as the team union, cumulative from sim 0 to each time, in m³.

How it is computed:
- Inputs: `keyframes/<robot>.kfdump` and `gt_lio_diag.jsonl`.
- Each robot's keyframe sensor positions are fitted to the GT sensor positions; the lever arm is solved with the fit.
- Only voxels inside the scene's space count, for every method alike (the docstring has the numbers and their sources): the campus box; for
  indoor, tunnel and mine the extent of the scene's mesh and 0.5 m more; in town the ground inside the outer walls and in city the ground inside
  the border, both with 0.5 m more; downward 1.5 m, because the placement sets a robot's floor up to 0.5 m too low. The scene is read from the run (`--scene` names it for a run without a record); an unknown scene is refused.
- Numbers of the mine and the tunnel from before 31 December 2026 are not comparable: the campus box was used there, which leaves out the mine beyond
  x = 131.9 m, where the ANYmal starts, and the tunnel beyond x = 131.9 m and y = -181.3 m.
- Range cap: each sensor's own simulated max range, from the URDF:
  - robot1 OS1-64: 130 m
  - robot2 Avia: 200 m
  - robot3 Mid-360: 200 m
  - town and city: what the simulator reported at the start (`launch.log`), 60 m with its default
