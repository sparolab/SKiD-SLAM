"""Prepares a running MARE editor before Play over Python Remote Execution: stops Play, moves the level's rover
by $ROVER_START and spawns robots 2..FLEET (spawn_rovers.py), sets every rover's lidar pattern (lidar_config.py, skipped
for LIDAR=stock), starts Play again.
Run with the engine's Python in the mare/unreal image (scripts/run.sh does):
MEMBERS: one letter per robot, r (rover) or h (humanoid, spawn_humanoids.py), e.g. rhh.
  python3 -I remote_setup.py MEMBERS SPACING_M [HFOV VFOV HSAMPLES CHANNELS RATE MAX_RANGE FOLLOW | stock]"""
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


members, spacing, lidar = sys.argv[1], sys.argv[2], sys.argv[3:]
set_play(False)
start = os.environ.get("ROVER_START", "0 0 0")
if "r" in members[1:] or (members[0] == "r" and start != "0 0 0"):
    run_file("spawn_rovers.py", [members, spacing, start])
if "h" in members:
    run_file("spawn_humanoids.py", [])
if lidar and lidar[0] != "stock":
    run_file("lidar_config.py", lidar)
set_play(True)
if "h" in members:
    time.sleep(3)          # the humanoids' parts are created when Play starts
    run_file("humanoid_play.py", [])
print("MARE_SETUP Play restarted")
