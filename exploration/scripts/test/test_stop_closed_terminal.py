#!/usr/bin/env python3
"""Ctrl-C, and the terminal closes during the clean-up of the run: nothing may be left, no process and no lock. No ROS.

The cleanup() of run_scene.sh with stand-ins for roslaunch and the helpers, N times at once (first argument, default 3; 45 s in all).
roslaunch gives up 17 s after Ctrl-C and docker exec closes the terminal, while the clean-up waits 20 s for helpers that ignore SIGINT."""
import fcntl
import os
import pty
import re
import signal
import subprocess
import sys
import tempfile
import time

here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
source = open(os.path.join(here, 'run_scene.sh')).read()
cleanup = re.search(r"^cleanup\(\) \{.*?^trap 'task_run_stop_reason=\"SIGHUP\".*?$", source, re.S | re.M)[0]
SCRIPT = '''exec 9>"$RUN/lock"; flock -n 9 || exit 9
LAUNCH=0; REG_WATCH=0; MP=1; task_run_stop_reason=x; task_last_sim_time=1; run_start_s=1
echo '{}' > "$RUN/cpp_controller.jsonl"
%s
setsid sleep 1000 9>&- & LAUNCH=$!
setsid bash -c 'while kill -0 "$0" 2>/dev/null; do sleep .25; done' $$ 9>&- & REG_WATCH=$!
sleep 1000 9>&- &     # a script's background process ignores SIGINT
echo ready; while sleep 1; do :; done
''' % cleanup


def processes(run):
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            if ('SKID_SCENE_RUN_ID=' + run).encode() in open('/proc/%s/environ' % pid, 'rb').read().split(b'\0'):
                found.append(int(pid))
        except OSError:
            pass
    return found


runs = []
for _ in range(int(sys.argv[1]) if len(sys.argv) > 1 else 3):
    folder = tempfile.TemporaryDirectory()
    master, slave = pty.openpty()
    env = dict(os.environ, RUN=folder.name, SKID_SCENE_RUN_ID=folder.name, HERE=here + '/run/scene_runs', SKID_SIM_RTF_MAX='0',
               PYTHONDONTWRITEBYTECODE='1')
    runs.append((folder, master, subprocess.Popen(['setsid', 'bash', '-c', SCRIPT], stdin=subprocess.DEVNULL, stdout=slave,
                                                  stderr=slave, env=env)))
    os.close(slave)
time.sleep(3)
for _, _, run in runs:
    run.send_signal(signal.SIGINT)
time.sleep(17)
for _, master, _ in runs:
    os.close(master)
time.sleep(15)
fail = 0
for folder, _, run in runs:
    left = processes(folder.name)
    try:
        fcntl.flock(open(folder.name + '/lock'), fcntl.LOCK_EX | fcntl.LOCK_NB)
        locked = False
    except OSError:
        locked = True
    ok = run.poll() == 130 and not left and not locked and os.path.exists(folder.name + '/cpp_controller.jsonl.gz')
    print('ok: nothing left' if ok else 'FAIL: exit %s, %d processes left, lock %s' % (run.poll(), len(left), 'held' if locked else 'free'))
    fail |= not ok
    for pid in left:
        os.kill(pid, signal.SIGKILL)
    run.wait()
    folder.cleanup()
sys.exit(fail)
