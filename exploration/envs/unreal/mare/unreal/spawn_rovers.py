"""Runs inside the MARE editor (sent by remote_setup.py while Play is stopped): spawns rovers 2..FLEET as copies of
the level's rover (same Blueprint class), SPACING m to its left in a row, and moves every port of their components
(the TCP link to GNC's rover node, the sensor streams) up by 100 per rover, so each talks to its own GNC nodes:
rover k uses 3003 + 100 (k - 1) for the rover link, 3007 + 100 (k - 1) for the lidar, ... Nothing is saved.
  sys.argv = [_, FLEET, SPACING_M]
Prints MARE_FLEET lines."""
import sys
import unreal

fleet = int(sys.argv[1]); spacing = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
never = unreal.PropertyAccessChangeNotifyMode.NEVER
rovers = [a for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor)
          if a.get_class().get_name() in ('Leo_Raph_C', 'Yutu_Rover_C')]   # Yutu's class is Yutu_Rover_C
primary = [a for a in rovers if not a.get_actor_label().startswith('MARE_rover')]
if not primary:
    raise RuntimeError('no rover in the level')
primary = primary[0]
loc, rot = primary.get_actor_location(), primary.get_actor_rotation()
fwd = primary.get_actor_right_vector()          # Unreal: +Y right; "left" = -right
for k in range(2, fleet + 1):
    label = 'MARE_rover%d' % k
    a = next((r for r in rovers if r.get_actor_label() == label), None)
    if a is None:
        p = loc - fwd * (spacing * 100.0 * (k - 1)) + unreal.Vector(0.0, 0.0, 50.0)
        a = actors.spawn_actor_from_class(primary.get_class(), p, rot)
        a.set_actor_label(label)
    moved = []
    for c in a.get_components_by_class(unreal.ActorComponent):
        for prop in ('connection_port', 'server_port'):
            primary_port = None
            try:
                v = c.get_editor_property(prop)
            except Exception:
                continue
            # The primary's component of the same name gives the base port.
            for pc in primary.get_components_by_class(c.get_class()):
                if pc.get_name() == c.get_name():
                    primary_port = pc.get_editor_property(prop)
            base = primary_port if primary_port is not None else v
            c.set_editor_property(prop, base + 100 * (k - 1), never)
            moved.append('%s.%s=%d' % (c.get_name(), prop, base + 100 * (k - 1)))
    print('MARE_FLEET %s at %s: %s' % (label, a.get_actor_location(), ', '.join(moved)))
print('MARE_FLEET %d rover(s)' % fleet)
