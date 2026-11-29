"""Sets the lidar pattern in a running MARE editor over Python Remote Execution: stops Play, runs
lidar_config.py with the given arguments in the editor world, starts Play again. Run with the engine's Python
in the mare/unreal image (scripts/run.sh does): python3 -I remote_lidar.py HFOV VFOV HSAMPLES CHANNELS RATE MAX_RANGE FOLLOW"""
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


set_play(False)
code = "import sys\nsys.argv = %r\n" % (["lidar_config.py"] + sys.argv[1:]) + open(os.path.join(HERE, "lidar_config.py")).read()
for line in run(code):
    print(line)
set_play(True)
print("MARE_LIDAR Play restarted")
