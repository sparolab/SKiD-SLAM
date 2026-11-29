"""Runs inside the MARE editor (sent by remote_lidar.py while Play is stopped): sets the rover's UnrealLidarCam
to a spinning-lidar pattern for FAST-LIO, without saving any asset.
  sys.argv = [_, HFOV, VFOV, HSAMPLES, CHANNELS, RATE_HZ, MAX_RANGE, FOLLOW]
The component builds its beams at BeginPlay, so this has to run in the editor world before Play. Values are set
without change notification: a notified edit re-runs the rover's construction script, which replaces its
components (TRASH_*) and breaks the Blueprint's references to them. FOLLOW = 'keep' leaves the camera it
follows (Navcam_Center, which moves with the rover), 'none' clears it. Prints MARE_LIDAR lines."""
import sys
import unreal

a = sys.argv[1:]
values = {'horizontal_fov': float(a[0]), 'vertical_fov': float(a[1]), 'horizontal_samples': int(a[2]),
          'channels': int(a[3]), 'scan_rate_hz': float(a[4])}
if len(a) > 5:
    values['max_range'] = float(a[5])
follow = a[6] if len(a) > 6 else 'keep'
if follow != 'keep':
    values['follow_component_name'] = '' if follow == 'none' else follow

world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
cls = unreal.load_class(None, '/Script/UnrealLidarCam.UnrealLidarCam')
never = unreal.PropertyAccessChangeNotifyMode.NEVER
n = 0
for actor in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor):
    comps = list(actor.get_components_by_class(cls))
    try:
        ref = actor.get_editor_property('LidarCam')     # the rover Blueprint's own reference
        if ref and ref not in comps:
            comps.append(ref)
    except Exception:
        pass
    for c in comps:
        for k, v in values.items():
            c.set_editor_property(k, v, never)
        print('MARE_LIDAR %s.%s -> %s' % (actor.get_actor_label(), c.get_name(),
              {k: c.get_editor_property(k) for k in values}))
        n += 1
print('MARE_LIDAR set %d component(s)' % n)
