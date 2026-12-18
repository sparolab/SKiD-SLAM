#!/usr/bin/env python3
"""Table of the GT-derived IMU diagnosis: simulated IMU (eval_fastlio_<r>.json), noise-free GT IMU
(diag_noisyimu_<r>_clean.json), datasheet-noise GT IMU seeds (diag_noisyimu_<r>_s*.json): median [min, max]."""
import glob, json, os, sys
import numpy as np
D = sys.argv[1] if len(sys.argv) > 1 else "."
K = (("ate_rmse_m", "ATE m"), ("final_err_m", "final m"), ("final_yaw_err_deg", "final yaw deg"))
print("| robot | IMU | n | " + " | ".join(k[1] for k in K) + " | diverged |")
print("|---|---|---|" + "---|" * len(K) + "---|")
for r in ("robot1", "robot2", "robot3"):
    for lab, pat in (("simulated", "eval_fastlio_%s.json" % r), ("GT, no noise", "diag_noisyimu_%s_clean.json" % r),
                     ("GT + datasheet noise", "diag_noisyimu_%s_s*.json" % r)):
        fs = sorted(f for f in glob.glob(os.path.join(D, pat)) if not f.endswith(".cpu.json"))
        if r == "robot2" and lab == "GT, no noise" and not fs:
            fs = glob.glob(os.path.join(D, "diag_gtimu_eval_robot2.json"))
        if not fs:
            print("| %s | %s | 0 | (missing) |" % (r, lab)); continue
        e = [json.load(open(f)) for f in fs]
        cells = []
        for k, _ in K:
            v = np.array([x[k] for x in e])
            cells.append("%.2f" % v[0] if len(v) == 1 else "%.2f [%.2f, %.2f]" % (np.median(v), v.min(), v.max()))
        print("| %s | %s | %d | %s | %d/%d |" % (r, lab, len(e), " | ".join(cells), sum(bool(x["diverged"]) for x in e), len(e)))
