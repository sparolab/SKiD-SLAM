"""Frames of the rovers in a running MARE Play session, over Python Remote Execution (run with the engine's Python in
the mare/unreal image; scripts/capture.sh does): the Play viewport is pointed at the level's RoverOrbitCamera (the
dashboard's chase camera; actors cannot be spawned into the Play world from Python) and a `Shot` (viewport screenshot,
~0.1 s, the simulation keeps running; HighResShot re-renders and stalled it to real-time factor ~0.03) is taken every
DT s. Frames land in MARE's Saved/Screenshots as ScreenShot<NNNNN>.png.
  python3 -I capture_frames.py N_FRAMES DT"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.environ["MARE_SUITE"], "Unreal-Moon-Terrain-Generation", "Terrain_Studio", "unreal_link"))
import remote_execution

n, dt = int(sys.argv[1]), float(sys.argv[2])
s = remote_execution.RemoteExecution(); s.start()
t = time.monotonic()
while not s.remote_nodes and time.monotonic() - t < 30:
    time.sleep(0.1)
s.open_command_connection(s.remote_nodes[0]["node_id"])


def run(code):
    r = s.run_command(code)
    if not r.get("success"):
        sys.exit("Failed in Unreal: %s" % r.get("result"))
    return [str(e.get("output", "")).rstrip() for e in r.get("output", [])]


print(run('''
import unreal
w = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
cam = next(a for a in unreal.GameplayStatics.get_all_actors_of_class(w, unreal.CameraActor) if a.get_actor_label() == 'RoverOrbitCamera')
unreal.GameplayStatics.get_player_controller(w, 0).set_view_target_with_blend(cam)
print('CAP view RoverOrbitCamera')
''')[-1])
SHOT = ("import unreal\nunreal.SystemLibrary.execute_console_command("
        "unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world(), 'Shot')\n")
for i in range(n):
    t0 = time.monotonic()
    run(SHOT)
    time.sleep(max(0.0, dt - (time.monotonic() - t0)))
print('CAP done %d frames' % n)
