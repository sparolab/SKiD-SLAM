#!/usr/bin/env python3
"""Table of eval_*.json, *.cpu.json and imu_check_*.json in a run_all.sh output dir. usage: summarize.py DIR"""
import glob, json, os, sys

d = sys.argv[1]
print("| robot | method | path m | ATE m | final m | max m (t s) | drift % | yaw deg/m | worst 10 s (t s) | diverged | CPU |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for r in ("robot1", "robot2", "robot3"):
    for m in ("fastlio", "kiss"):
        f = os.path.join(d, "eval_%s_%s.json" % (m, r))
        if not os.path.exists(f):
            print("| %s | %s | (missing) |||||||||" % (r, m)); continue
        e = json.load(open(f))
        c = os.path.join(d, "%s_%s.tum.cpu.json" % (m, r)); cpu = ""
        if os.path.exists(c):
            c = json.load(open(c))
            cpu = ("%.0f ms/scan" % (1e3 * c["work_cpu_s_per_scan"]) if "work_cpu_s_per_scan" in c
                   else "%.0f ms/scan" % (1e3 * c["cpu_s_mean"]))
        if "ate_rmse_m" not in e:
            print("| %s | %s | %s |||||||yes| %s |" % (r, m, e.get("why", ""), cpu)); continue
        print("| %s | %s | %.0f | %.2f | %.2f | %.2f (%.0f) | %.2f | %.4f | %.2f (%.0f) | %s | %s |" % (
            r, m, e["path_m"], e["ate_rmse_m"], e["final_err_m"], e["max_err_m"], e["t_max_err_s"],
            e["trans_drift_pct"], e["yaw_drift_deg_per_m"], e["worst_10s_growth_m"], e["t_worst_10s_s"],
            "yes" if e["diverged"] else "no", cpu))
print()
for f in sorted(glob.glob(os.path.join(d, "imu_check_*.json"))):
    i = json.load(open(f))
    print("%s: gyro/twist slope %s, twist/pose slope %s, gyro/pose slope %s, |yaw| ratio %.3f, lag %.3f s, "
          "acc mean err %s, still %s" % (
              i["robot"], [round(x, 3) for x in i["gyro_vs_twist"]["slope_xyz"]],
              [round(x, 3) for x in i["twist_vs_pose"]["slope_xyz"]], [round(x, 3) for x in i["gyro_vs_pose"]["slope_xyz"]],
              i["yaw"]["abs_ratio"], i["lag_s"], [round(x, 3) for x in i["accel"]["mean_err_xyz"]], i.get("still")))
