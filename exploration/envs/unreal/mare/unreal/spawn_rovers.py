"""Runs inside the MARE editor (sent by remote_setup.py while Play is stopped): spawns rovers 2..FLEET as copies of
the level's rover (same Blueprint class), SPACING m to its left in a row, and moves every port of their components
(the TCP link to GNC's rover node, the sensor streams) up by 100 per rover, so each talks to its own GNC nodes:
rover k uses 3003 + 100 (k - 1) for the rover link, 3007 + 100 (k - 1) for the lidar, ... Nothing is saved.
  sys.argv = [_, MEMBERS, SPACING_M, START]   MEMBERS: one letter per robot, r (rover) or h (humanoid, not spawned here)
START "x y turn" (option rover_start) first moves the level's rover, and with it the row, keeping its height above ground.
Prints MARE_FLEET lines."""
import sys
import unreal

members = sys.argv[1]; fleet = len(members); spacing = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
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
dx, dy, turn = [float(v) for v in (sys.argv[3] if len(sys.argv) > 3 else '0 0 0').split()]
if dx or dy or turn:
    ground = [a for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor)
              if isinstance(a, unreal.LandscapeProxy) or a.get_class().get_name() == 'Actor']   # terrain, rocks
    others = [a for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor) if a not in ground]

    def ground_z(p):
        up = unreal.Vector(0, 0, 10000)
        hit = unreal.SystemLibrary.line_trace_single(world, p + up, p - up, unreal.TraceTypeQuery.TRACE_TYPE_QUERY1,
                                                     True, others, unreal.DrawDebugTrace.NONE, True)
        if not hit:
            raise RuntimeError('rover_start: no ground at %s' % p)
        return hit.to_tuple()[4].z

    p = loc + unreal.Vector(dx * 100.0, dy * 100.0, 0.0)
    p.z = ground_z(p) + loc.z - ground_z(loc) + 10.0
    primary.set_actor_location_and_rotation(p, unreal.Rotator(roll=rot.roll, pitch=rot.pitch, yaw=rot.yaw + turn), False, True)
    loc, rot = primary.get_actor_location(), primary.get_actor_rotation()
    print('MARE_FLEET the level rover starts at %s, turned %g deg' % (loc, turn))
fwd = primary.get_actor_right_vector()          # Unreal: +Y right; "left" = -right
for k in range(2, fleet + 1):
    if members[k - 1] != 'r':
        continue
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
print('MARE_FLEET %d rover(s)' % members.count('r'))
