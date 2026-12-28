"""Runs inside the MARE editor (sent by remote_setup.py while Play is stopped): puts the fleet's humanoids into the
rover's level, from humanoids.json next to this file (written by scripts/run.sh). For each one the H1 Blueprint
(imported from h1/h1.xml the first time, kept in Content/MuJoCoImports) and its own MuJoCo heightfield that follows it,
plus one MuJoCo manager and one MareHumanoids actor (unreal/MAREHumanoid) that steps, controls and reports all of them.
Member k stands in the rovers' row, SPACING m (k - 1) from the level's rover, and faces where that rover faces, moved
by the option humanoid_start.
When member 1 is a humanoid, the level's rover is removed. Nothing in the level is saved. Prints MARE_FLEET lines."""
import json
import os
import sys
import unreal

BASE = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir()), 'skidsharp')
cfg = json.load(open(os.path.join(BASE, 'humanoids.json')))
world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
editor = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
every = unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor)
for a in every:
    if a.get_actor_label().startswith('MARE_humanoid'):
        editor.destroy_actor(a)
every = unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Actor)
rovers = [a for a in every if a.get_class().get_name() in ('Leo_Raph_C', 'Yutu_Rover_C')]
primary = next(a for a in rovers if not a.get_actor_label().startswith('MARE_rover'))
if any(isinstance(a, unreal.AMjManager) for a in every):
    raise RuntimeError('humanoids need a level without MuJoCo (the rover levels), this one has its own manager')

# The importer asks for a Python with trimesh to convert the meshes; setup.sh has done that, so it gets a no-op.
ini = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_plugins_dir()),
                   'UnrealRoboticsLab', 'Config', 'LocalUnrealRoboticsLab.ini')
BLUEPRINT = '/Game/MuJoCoImports/h1'
if not unreal.EditorAssetLibrary.does_asset_exist(BLUEPRINT):
    old = open(ini).read() if os.path.exists(ini) else None
    with open(ini, 'w') as f:
        f.write('[PythonSettings]\nPythonPath=/bin/true\n')
    try:
        if not unreal.MareHumanoids.import_mjcf(os.path.join(BASE, 'h1', 'h1.xml')):
            raise RuntimeError('importing the H1 failed: see LogMareHumanoid in the Unreal log')
    finally:
        os.remove(ini)
        if old is not None:
            with open(ini, 'w') as f:
                f.write(old)
    unreal.EditorAssetLibrary.save_directory('/Game/MuJoCoImports', only_if_is_dirty=False)
    print('MARE_FLEET H1 imported to ' + BLUEPRINT)
h1_class = unreal.EditorAssetLibrary.load_blueprint_class(BLUEPRINT)

ground = [a for a in every if isinstance(a, unreal.LandscapeProxy) or a.get_class().get_name() == 'Actor']   # terrain, rocks
ignore = [a for a in every if a not in ground]
base = next((c for c in primary.get_components_by_class(unreal.SceneComponent) if c.get_name() == 'base_link'), None)
yaw = (base.get_world_rotation() if base else primary.get_actor_rotation()).yaw
dx, dy, turn = cfg['start']
yaw += turn
start, row = primary.get_actor_location(), primary.get_actor_right_vector()


def spawn(cls, at, label, yaw_deg=0.0):
    a = editor.spawn_actor_from_class(cls, at, unreal.Rotator(roll=0.0, pitch=0.0, yaw=yaw_deg))
    a.set_actor_label(label)
    return a


manager = spawn(unreal.AMjManager, start, 'MARE_humanoid_mujoco')
manager.set_editor_property('auto_create_simulate_widget', False)
robots, terrains = [], []
for m in cfg['members']:
    k = m['k']
    p = start - row * (cfg['spacing'] * 100.0 * (k - 1)) + unreal.Vector(dx * 100.0, dy * 100.0, 0.0)
    hit = unreal.SystemLibrary.line_trace_single(
        world, p + unreal.Vector(0, 0, 10000), p - unreal.Vector(0, 0, 10000), unreal.TraceTypeQuery.TRACE_TYPE_QUERY1,
        True, ignore, unreal.DrawDebugTrace.NONE, True)
    p.z = hit.to_tuple()[4].z if hit else start.z
    robot = spawn(h1_class, p, 'MARE_humanoid%d' % k, yaw)
    hf = spawn(unreal.MjHeightfieldActor, p, 'MARE_humanoid%d_terrain' % k)
    hf.set_editor_property('show_grid', False)
    hf.bounds_box.set_box_extent(unreal.Vector(2000.0, 2000.0, 6000.0))   # 40 x 40 m, 7.8 cm apart, as MARE's own
    hf.set_editor_property('resolution', 512)
    hf.set_editor_property('h_field_name', 'humanoid%d_terrain' % k)
    hf.set_editor_property('force_recache', True)
    hf.set_editor_property('trace_whitelist', ground)
    roll = spawn(unreal.MareRollingTerrain, p, 'MARE_humanoid%d_rolling' % k)
    roll.set_editor_property('heightfield', hf)
    roll.set_editor_property('rover', robot)
    roll.set_editor_property('follow_body', 'pelvis')
    robots.append(robot); terrains.append(hf)
    print('MARE_FLEET humanoid %d at %s, yaw %.0f deg, link %d, lidar %d' % (k, p, yaw, m['link_port'], m['lidar_port']))

h = spawn(unreal.MareHumanoids, start, 'MARE_humanoids')
L = cfg['lidar']
for name, value in (('robots', robots), ('terrains', terrains),
                    ('link_ports', [m['link_port'] for m in cfg['members']]),
                    ('lidar_ports', [m['lidar_port'] for m in cfg['members']]),
                    ('record_file', os.path.join(BASE, 'h1_poses.bin')),
                    ('control_file', os.path.join(BASE, 'h1_control.bin') if cfg.get('record_control') else ''),
                    ('stand_mode', bool(cfg.get('stand_mode'))), ('noslip_iterations', int(cfg.get('noslip_iterations', 0))),
                    ('policy_file', os.path.join(BASE, 'h1', cfg.get('policy', 'policy.bin'))),
                    ('lidar_xyz', unreal.Vector(*L['xyz'])), ('lidar_rpy', unreal.Vector(*L['rpy_deg'])),
                    ('lidar_horizontal_fov', L['hfov']), ('lidar_vertical_fov', L['vfov']),
                    ('lidar_columns', L['columns']), ('lidar_channels', L['channels']),
                    ('lidar_rate_hz', L['rate_hz']), ('lidar_max_range', L['max_range'])):
    h.set_editor_property(name, value)
film = cfg.get('film') or []
if film:                                 # cameras that follow the robots (unreal/MAREHumanoid's MareFilm), pictures into Saved/skidsharp/film
    f = spawn(unreal.MareFilm, start, 'MARE_humanoid_film')
    first = [] if any(m['k'] == 1 for m in cfg['members']) else [primary]
    f.set_editor_property('actors', first + robots)
    f.set_editor_property('targets', ['base_link'] * len(first) + ['pelvis'] * len(robots))
    f.set_editor_property('views', film)
    f.set_editor_property('folder', os.path.join(BASE, 'film'))
    f.set_editor_property('exposure', cfg.get('film_exposure', 0.0))
    f.set_editor_property('while_file', 'on')
    print('MARE_FLEET film: ' + '; '.join(film))
if any(m['k'] == 1 for m in cfg['members']):
    editor.destroy_actor(primary)
    # Terrain Studio's editor watcher (Content/Python) draws the level rover's wheel tracks. Without that rover it looks
    # for it among all 4000 actors every frame, 70 ms each time: off for this editor session.
    if 'unreal_watcher' in sys.modules:
        sys.modules['unreal_watcher'].uninstall_watcher()
    print('MARE_FLEET the level rover is removed (member 1 is a humanoid)')
print('MARE_FLEET %d humanoid(s)' % len(robots))
