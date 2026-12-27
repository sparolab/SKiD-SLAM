"""noise_test_offline.py: NZ1-NZ3 offline: compiles noise_offline.cpp (same header as the simulator) and scores it."""
import json, subprocess, sys
subprocess.check_call(['clang++-12', '-O2', '-std=c++14', '-I/work/HERCULES/Unreal/Plugins/AirSim/Source/Hercules', '/work/checks/noise_offline.cpp', '-o', '/tmp/noise_offline']); bad = 0; R = []
for l in subprocess.check_output(['/tmp/noise_offline'], text=True).splitlines():
    w = l.split(); v = dict(zip(w[-4::2], map(float, w[-3::2]))) if w[0] != 'constant' else {}
    ok = {'white': lambda: abs(v['ratio'] - 1) <= .01 and abs(v['lag1']) < .005, 'walk': lambda: abs(v['ratio'] - 1) <= .05 and abs(v['mean_se']) < 4, 'start': lambda: abs(v['ratio'] - 1) <= .03 and abs(v['mean_se']) < 4, 'constant': lambda: w[1] == '1'}[w[0]]()
    bad += not ok; R.append((l, ok)); print('PASS' if ok else 'FAIL', l)
json.dump(R, open('/work/tools/noise_offline.json', 'w'), indent=1); sys.exit(bad)
