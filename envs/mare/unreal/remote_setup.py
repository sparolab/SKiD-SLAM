"""Prepares a running MARE editor before Play over Python Remote Execution: stops Play, spawns rovers 2..FLEET
(spawn_rovers.py), sets every rover's lidar pattern (lidar_config.py, skipped for LIDAR=stock), starts Play again.
Run with the engine's Python in the mare/unreal image (scripts/run.sh does):
  python3 -I remote_setup.py FLEET SPACING_M [HFOV VFOV HSAMPLES CHANNELS RATE MAX_RANGE FOLLOW | stock]"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ["MARE_SUITE"], "Unreal-Moon-Terrain-Generation", "Terrain_Studio", "unreal_link"))
import remote_execution

session = remote_execution.RemoteExecution()
session.start()
deadline = time.monotonic() + 30
while not session.remote_nodes:
    if time.monotonic() > deadline:
        sys.exit("No Unreal Editor answered")
    time.sleep(0.1)
session.open_command_connection(session.remote_nodes[0]["node_id"])


def run(code):
    r = session.run_command(code)
    out = [str(e.get("output", "")).rstrip() for e in r.get("output", [])]
    if not r.get("success"):
        sys.exit("Failed in Unreal: %s\n%s" % (r.get("result"), "\n".join(out)))
    return out


def run_file(name, args):
    code = "import sys\nsys.argv = %r\n" % ([name] + list(args)) + open(os.path.join(HERE, name)).read()
    for line in run(code):
        print(line)


LES = "import unreal\nles = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)\n"


def playing():
    return any(l.strip() == "True" for l in run(LES + "print(bool(les.is_in_play_in_editor()))"))


def set_play(on):
    if playing() != on:
        run(LES + ("les.editor_request_begin_play()" if on else "les.editor_request_end_play()"))
        for _ in range(120):
            time.sleep(0.5)
            if playing() == on:
                return
        sys.exit("Play did not %s" % ("start" if on else "stop"))


fleet, spacing, lidar = int(sys.argv[1]), sys.argv[2], sys.argv[3:]
set_play(False)
if fleet > 1:
    run_file("spawn_rovers.py", [str(fleet), spacing])
if lidar and lidar[0] != "stock":
    run_file("lidar_config.py", lidar)
set_play(True)
print("MARE_SETUP Play restarted")
