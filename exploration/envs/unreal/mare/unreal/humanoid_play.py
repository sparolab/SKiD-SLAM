"""Runs inside the MARE editor right after Play has started (sent by remote_setup.py): switches off Unreal's overlap events
of the humanoids' parts, which exist only then. MuJoCo does their physics and nothing uses the events, but Unreal computed
them for about 95 parts per robot whenever a body moved: 10 ms per robot and frame. Prints MARE_FLEET lines."""
import unreal

never = unreal.PropertyAccessChangeNotifyMode.NEVER
world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.MjArticulation):
    parts = a.get_components_by_class(unreal.PrimitiveComponent)
    for c in parts:
        c.set_editor_property('generate_overlap_events', False, never)   # notified, the editor would build the parts anew: they stay behind
    print('MARE_FLEET %s: overlap events off for %d parts' % (a.get_name(), len(parts)))
