#!/usr/bin/env python3
"""Drop GSAT samples recorded while the rover is still starting to drive.

After a turn in place (or any stop) MarsLab holds the rover ~2 s to re-align the steering, then accelerates at
~0.11 m/s^2, so the first seconds of each drive compare a standing or slow rover with a rising command and get
label ~0 at the same spots every loop, regardless of terrain. Those rows would also mark the turn spots as
non-traversable in the future-trajectory labels, so they are removed from supervision.csv altogether (the
original is kept as supervision_raw.csv); scans without a CSV row are skipped by data_preprocess.py.
A drive (re)starts at the first sample after a gap > gap_s (turn-in-place samples are not recorded).

python3 scripts/gsat_drop_start_lag.py <dataset>/original [--settle 6.0] [--gap 0.5]"""
import argparse, csv, os, shutil
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('folder'); ap.add_argument('--settle', type=float, default=6.0); ap.add_argument('--gap', type=float, default=0.5)
a = ap.parse_args()
path, raw = os.path.join(a.folder, 'supervision.csv'), os.path.join(a.folder, 'supervision_raw.csv')
if not os.path.exists(raw):
    shutil.copy(path, raw)
with open(raw) as f:
    rows = list(csv.reader(f))
header, rows = rows[0], rows[1:]
t = np.array([int(r[0]) for r in rows]) / 1e9
l = np.array([float(r[header.index('Travel_label')]) for r in rows])
start = np.r_[True, np.diff(t) > a.gap]
since = t - np.maximum.accumulate(np.where(start, t, -np.inf))
keep = since >= a.settle
with open(path, 'w', newline='') as f:
    w = csv.writer(f, lineterminator='\n'); w.writerow(header); w.writerows(r for r, k in zip(rows, keep) if k)
print(f'{a.folder}: kept {keep.sum()}/{len(rows)} rows; label<0.5 {np.sum(l < 0.5)} -> {np.sum(l[keep] < 0.5)}; '
      f'mean {l.mean():.2f} -> {l[keep].mean():.2f}')
