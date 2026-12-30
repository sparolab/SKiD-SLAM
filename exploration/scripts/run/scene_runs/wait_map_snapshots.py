#!/usr/bin/env python3
"""Planner map snapshots at the waiting robot's decisions (SKID_WAIT_MAP_SNAPSHOTS=true; default false = none).

Follows <run>/<robot>_rssi_inlet.jsonl and, at wait_start, wait_turn_back and wait_release, asks the robot's planner
to save its voxblox map (/<robot>/gbplanner_node/save_map) to <run>/wait_maps/<robot>_<event>_<sim s>.vxblx, at most
--max per robot. From these maps one can work out afterwards how much unknown volume a waiting robot could have
reached within its return bound, compared with what it sees from where it waits. Logging only; never moves a robot.

  wait_map_snapshots.py RUN --robots robot1,robot2,robot3 --parent-pid PID [--max 12]
"""
import argparse
import json
import os
import subprocess
import time

EVENTS = ('wait_start', 'wait_turn_back', 'wait_release')


def main():
    a = argparse.ArgumentParser()
    a.add_argument('run')
    a.add_argument('--robots', default='robot1,robot2,robot3')
    a.add_argument('--parent-pid', type=int, default=0)
    a.add_argument('--max', type=int, default=12)
    args = a.parse_args()
    out = os.path.join(args.run, 'wait_maps')
    robots = args.robots.split(',')
    offsets, saved = {r: 0 for r in robots}, {r: 0 for r in robots}
    log = open(os.path.join(args.run, 'wait_map_snapshots.log'), 'a')
    while True:
        if args.parent_pid:
            try:
                os.kill(args.parent_pid, 0)
            except OSError:
                return 0
        for robot in robots:
            path = os.path.join(args.run, '%s_rssi_inlet.jsonl' % robot)
            if not os.path.exists(path):
                continue
            with open(path) as stream:
                stream.seek(offsets[robot])
                while True:
                    line = stream.readline()
                    if not line.endswith('\n'):
                        break
                    offsets[robot] = stream.tell()
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue
                    if event.get('event') not in EVENTS or saved[robot] >= args.max:
                        continue
                    os.makedirs(out, exist_ok=True)
                    name = '%s_%s_%.1f.vxblx' % (robot, event['event'], float(event.get('sim_s', 0)))
                    call = ['rosservice', 'call', '/%s/gbplanner_node/save_map' % robot,
                            "file_path: '%s'" % os.path.join(out, name)]
                    try:
                        r = subprocess.run(call, capture_output=True, text=True, timeout=30)
                        ok = r.returncode == 0
                        msg = (r.stderr or r.stdout).strip()[:200]
                    except subprocess.TimeoutExpired:
                        ok, msg = False, 'timeout'
                    saved[robot] += ok
                    log.write('%s %s %s %s\n' % (robot, name, 'saved' if ok else 'FAILED', msg))
                    log.flush()
        time.sleep(2)


if __name__ == '__main__':
    raise SystemExit(main())
