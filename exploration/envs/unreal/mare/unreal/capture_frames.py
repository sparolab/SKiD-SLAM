"""Frames of the rovers in a running MARE Play session, over Python Remote Execution (run with the engine's Python in
the mare/unreal image; scripts/capture.sh does): the Play viewport is pointed at the level's RoverOrbitCamera (the
dashboard's chase camera; actors cannot be spawned into the Play world from Python) and a `Shot` (viewport screenshot,
~0.1 s, the simulation keeps running; HighResShot re-renders and stalled it to real-time factor ~0.03) is taken every
DT s. Frames land in MARE's Saved/Screenshots as ScreenShot<NNNNN>.png.
  python3 -I capture_frames.py N_FRAMES DT
  python3 -I capture_frames.py view AZIMUTH DISTANCE HEIGHT FOV WxH   one HighResShot of all robots: the same camera,
      DISTANCE m from the middle of the robots in the direction AZIMUTH [deg, Unreal's axes], HEIGHT m above the ground there"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.environ["MARE_SUITE"], "Unreal-Moon-Terrain-Generation", "Terrain_Studio", "unreal_link"))
import remote_execution

view = sys.argv[2:7] if sys.argv[1] == 'view' else None
n, dt = (1, 0.0) if view else (int(sys.argv[1]), float(sys.argv[2]))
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
if view:
    az, dist, height, fov = [float(v) for v in view[:4]]
    for line in run('''
import math
import unreal
w = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
every = unreal.GameplayStatics.get_all_actors_of_class(w, unreal.Actor)
places = []
for a in every:
    if a.get_class().get_name() in ('Leo_Raph_C', 'Yutu_Rover_C') or isinstance(a, unreal.MjArticulation):
        part = next((c for c in a.get_components_by_class(unreal.SceneComponent) if c.get_name() in ('base_link', 'pelvis')), None)
        places.append(part.get_world_location() if part else a.get_actor_location())
        print('CAP robot %%s at %%s' %% (a.get_name(), places[-1]))
mid = unreal.Vector(*[sum(getattr(p, k) for p in places) / len(places) for k in 'xyz'])
at = mid + unreal.Vector(math.cos(math.radians(%r)), math.sin(math.radians(%r)), 0.0) * (%r * 100.0)
ground = [a for a in every if isinstance(a, unreal.LandscapeProxy) or a.get_class().get_name() == 'Actor']
hit = unreal.SystemLibrary.line_trace_single(w, at + unreal.Vector(0, 0, 5000), at - unreal.Vector(0, 0, 5000), unreal.TraceTypeQuery.TRACE_TYPE_QUERY1,
                                             True, [a for a in every if a not in ground], unreal.DrawDebugTrace.NONE, True)
at.z = (hit.to_tuple()[4].z if hit else mid.z) + %r * 100.0
cam = next(a for a in every if isinstance(a, unreal.CameraActor) and a.get_actor_label() == 'RoverOrbitCamera')
cam.set_actor_tick_enabled(False)
cam.camera_component.set_field_of_view(%r)
cam.set_actor_location_and_rotation(at, unreal.MathLibrary.find_look_at_rotation(at, mid), False, True)
for a in every:
    if isinstance(a, unreal.DirectionalLight):
        d = a.get_actor_forward_vector()
        print('CAP %%s shines towards azimuth %%.0f deg, %%.0f deg down' %% (a.get_actor_label(), math.degrees(math.atan2(d.y, d.x)), math.degrees(math.asin(-d.z))))
print('CAP camera at %%s' %% cam.get_actor_location())
''' % (az, az, dist, height, fov)):
        print(line)
    time.sleep(1.5)          # exposure and temporal anti-aliasing settle
    run("import unreal\nw = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()\n"
        "for c in ('DisableAllScreenMessages', 'HighResShot %s'): unreal.SystemLibrary.execute_console_command(w, c)\n" % view[4])
    time.sleep(4)
    print('CAP done view')
    sys.exit()
SHOT = ("import unreal\nunreal.SystemLibrary.execute_console_command("
        "unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world(), 'Shot')\n")
for i in range(n):
    t0 = time.monotonic()
    run(SHOT)
    time.sleep(max(0.0, dt - (time.monotonic() - t0)))
print('CAP done %d frames' % n)
