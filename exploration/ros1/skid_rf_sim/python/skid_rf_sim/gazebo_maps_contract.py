"""Separate opt-in multi-model world contract; legacy scene checks unchanged."""
import math
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from .ipc_contract import ContractError
from .scene_contract import sha256, GAZEBO_MAPS_SCENARIOS, TRAVEL_SCENARIOS


def validate_gazebo_maps_scene(config, metadata):
    scenario = config.get('scenario')
    if (scenario not in GAZEBO_MAPS_SCENARIOS + TRAVEL_SCENARIOS or metadata.get('scenario') != scenario
            or config.get('scene_id') != metadata.get('scene_id')):
        raise ContractError('gazebo_maps scene identity mismatch')
    if scenario in TRAVEL_SCENARIOS:
        manifest_path = Path(metadata.get('archive_manifest_path', ''))
        if (metadata.get('source_kind') != 'user_sim_zip' or metadata.get('upstream_revision') is not None
                or metadata.get('saved_state_policy') != 'first_state_model_and_link_world_poses_baked; clock reset'
                or sha256(manifest_path) != metadata.get('archive_manifest_sha256')):
            raise ContractError('travel archive provenance mismatch')
        manifest = json.loads(manifest_path.read_text())
        if (manifest.get('source_kind') != 'user_sim_zip'
                or manifest.get('world_member') != metadata.get('archive_world_member')
                or not str(manifest.get('world_member', '')).endswith('/travel_1/hill.world')):
            raise ContractError('travel world member mismatch')
        for asset in manifest.get('files', []):
            relative = Path(asset['relative_path'])
            if relative.is_absolute() or '..' in relative.parts or sha256(manifest_path.parent/relative) != asset['sha256']:
                raise ContractError('travel extracted source changed: '+str(relative))
    elif metadata.get('upstream_revision') != '6ecf68cf659e122be58fc09c7a2af61b956c3301':
        raise ContractError('gazebo_maps upstream revision mismatch')
    if sha256(config['scene_metadata_path']) != config.get('scene_metadata_sha256'):
        raise ContractError('gazebo_maps metadata hash mismatch')
    if Path(config['scene_path']).resolve() != Path(metadata['generated_xml']).resolve():
        raise ContractError('gazebo_maps XML path mismatch')
    for key in ('source_world', 'gazebo_world', 'generated_xml', 'generated_ply'):
        if sha256(metadata[key]) != metadata.get(key + '_sha256'):
            raise ContractError('gazebo_maps asset hash mismatch: ' + key)
    if not metadata.get('source_assets'):
        raise ContractError('gazebo_maps source provenance missing')
    for asset in metadata['source_assets']:
        if sha256(asset['path']) != asset['sha256']:
            raise ContractError('gazebo_maps source model/mesh changed: ' + asset['path'])
    for asset in metadata.get('generated_collision_assets', []):
        if sha256(asset['path']) != asset['sha256']:
            raise ContractError('gazebo_maps generated terrain collision changed: ' + asset['path'])
    if (metadata.get('geometry_source') != 'static collision surfaces'
            or metadata.get('geometry_clipped') is not False
            or metadata.get('geometry_decimated') is not False
            or metadata.get('triangle_count', 0) < 1
            or metadata.get('sionna_from_gazebo_world') != 'identity; metres; right-handed Z-up'):
        raise ContractError('gazebo_maps geometry contract mismatch')
    if metadata.get('material_profile') is not None or config.get('material_profile') is not None:
        validate_classified_materials(config, metadata)
    elif metadata.get('radio_material') != dict(type='concrete', surface_slab_thickness_m=.1,
                                               calibrated_measurement=False):
        raise ContractError('gazebo_maps legacy material contract mismatch')
    for key, bound in (('minimum', metadata['bounds_min_m']), ('maximum', metadata['bounds_max_m'])):
        actual = config.get('scene_bounds', {}).get(key, [])
        if (len(actual) != 3 or len(bound) != 3
                or not all(math.isfinite(float(v)) for v in actual + bound)
                or any(abs(a-b) > 1e-5 for a,b in zip(actual, bound))):
            raise ContractError('gazebo_maps bounds mismatch')
    world = ET.parse(metadata['gazebo_world']).getroot().find('world')
    if scenario in TRAVEL_SCENARIOS and world.findall('state'):
        raise ContractError('travel world contains an unbaked saved state')
    anchor = world.find("model[@name='anchor_1']")
    if (world.findall('.//include') or world.findall('.//population') or world.findall('.//plugin')
            or anchor is None or anchor.findtext('static') != 'true' or anchor.findall('.//collision')):
        raise ContractError('gazebo_maps unresolved models/populations or invalid anchor')
    position = metadata['placement']['anchor_position']
    radio = config.get('radios', {}).get('anchor_1', {})
    if (config.get('fixed_radio_ids') != ['anchor_1']
            or config.get('active_robot_ids') != ['robot1', 'robot2', 'robot3']
            or radio.get('source_type') != 'fixed_anchor'
            or radio.get('verify_gazebo_model_name') != 'anchor_1'
            or radio.get('fixed_position') != position
            or radio.get('fixed_orientation_sionna') != [0., 0., 0.]
            or list(map(float, anchor.findtext('pose').split())) != position + [0., 0., 0.]):
        raise ContractError('gazebo_maps fixed anchor installation mismatch')
    return True


def validate_classified_materials(config, metadata):
    """Separate versioned RF-only option; legacy uniform material still valid."""
    profile_id = 'gazebo_maps_materials_v1'
    if (config.get('material_profile') != profile_id or metadata.get('material_profile') != profile_id
            or metadata.get('radio_material') != dict(type='object_classified', calibrated_measurement=False)):
        raise ContractError('gazebo_maps classified material identity mismatch')
    for key in ('material_profile', 'base_scene_metadata', 'base_radio'):
        if sha256(metadata[key+'_path']) != metadata.get(key+'_sha256'):
            raise ContractError('gazebo_maps material provenance hash mismatch: '+key)
    profile = json.loads(Path(metadata['material_profile_path']).read_text())
    base = json.loads(Path(metadata['base_scene_metadata_path']).read_text())
    if (profile.get('profile_id') != profile_id or profile.get('calibrated_measurement') is not False
            or metadata.get('material_frequency_hz') != profile.get('frequency_hz')
            or config.get('frequency_hz') != profile.get('frequency_hz')
            or config.get('solver') != metadata.get('inherited_solver')
            or metadata.get('gazebo_world_sha256') != base.get('gazebo_world_sha256')
            or metadata.get('generated_ply_sha256') != base.get('generated_ply_sha256')
            or metadata.get('placement') != base.get('placement')):
        raise ContractError('gazebo_maps material changed frequency/solver/physical world/reference geometry')
    mode = metadata.get('rf_geometry_profile')
    if mode not in ('material_v1_original_faces', 'material_v1_single_panels'):
        raise ContractError('gazebo_maps unknown classified RF geometry')
    replacements = metadata.get('single_slab_replacements', [])
    if mode == 'material_v1_original_faces' and replacements:
        raise ContractError('gazebo_maps original-face profile has replacements')
    if len({r['name'] for r in replacements}) != len(replacements):
        raise ContractError('gazebo_maps repeated single-slab panel')
    for row in replacements:
        size, axis, thickness = row['source_box_size_m'], row['short_axis'], row['thickness_m']
        ordered = sorted(size)
        policy = profile['thin_box_policy']
        if (axis not in (0,1,2) or not all(math.isfinite(v) and v > 0 for v in size)
                or thickness != size[axis] or thickness != ordered[0]
                or thickness > policy['maximum_thickness_m']
                or thickness/ordered[1] > policy['maximum_thickness_to_next_extent']
                or row['original_triangles'] != 12 or row['replacement_triangles'] != 2):
            raise ContractError('gazebo_maps invalid single-slab thickness/geometry')
    parts = metadata.get('material_parts', [])
    root = ET.parse(config['scene_path']).getroot()
    shapes, materials = root.findall('shape'), root.findall('bsdf')
    if not parts or len(parts) != len(shapes) or len(parts) != len(materials):
        raise ContractError('gazebo_maps material scene partition mismatch')
    if len({p['id'] for p in parts}) != len(parts):
        raise ContractError('gazebo_maps duplicate material part')
    for part in parts:
        if sha256(part['path']) != part['sha256']:
            raise ContractError('gazebo_maps material PLY changed: '+part['id'])
        shape = root.find("shape[@id='mesh-"+part['id']+"']")
        mat = root.find("bsdf[@id='rfmat-"+part['id']+"']")
        if shape is None or mat is None:
            raise ContractError('gazebo_maps missing material/shape')
        spec = part['material']
        declared = profile['materials'][part['material_key']]
        thickness = spec['thickness_m']
        if (not math.isfinite(thickness) or thickness <= 0 or spec['plugin'] != declared['plugin']
                or mat.get('type') != spec['plugin'] or part['status'] != declared['status']
                or mat.find("float[@name='thickness']") is None
                or float(mat.find("float[@name='thickness']").get('value')) != thickness):
            raise ContractError('gazebo_maps material thickness/plugin/status mismatch')
        if thickness != declared['thickness_m'] and not (
                part['material_key'] == 'building_concrete_assumed'
                and any(thickness == row['thickness_m'] for row in replacements)):
            raise ContractError('gazebo_maps unproven panel thickness')
        if spec['plugin'] == 'itu-radio-material':
            node = mat.find("string[@name='type']")
            if spec.get('itu_type') != declared['itu_type'] or node is None or node.get('value') != spec['itu_type']:
                raise ContractError('gazebo_maps ITU material mismatch')
        else:
            expected = dict(relative_permittivity=declared['relative_permittivity'],
                conductivity=2*math.pi*profile['frequency_hz']*8.8541878128e-12*declared['loss_factor'])
            for key, value in expected.items():
                node = mat.find("float[@name='"+key+"']")
                if (not math.isfinite(value) or spec.get(key) != value or node is None
                        or float(node.get('value')) != value):
                    raise ContractError('gazebo_maps custom dielectric mismatch')
        filename, ref = shape.find("string[@name='filename']"), shape.find("ref[@name='bsdf']")
        normal = shape.find("boolean[@name='face_normals']")
        if (shape.get('type') != 'ply' or filename is None or ref is None or normal is None
                or normal.get('value') != 'true' or ref.get('id') != 'rfmat-'+part['id']
                or (Path(config['scene_path']).parent/filename.get('value')).resolve() != Path(part['path']).resolve()):
            raise ContractError('gazebo_maps material mesh linkage mismatch')
    if (sum(p['triangle_count'] for p in parts) != metadata.get('rf_triangle_count')
            or metadata['rf_triangle_count'] != base['triangle_count']-10*len(replacements)
            or sum(a['source_face_count'] for a in metadata['material_assignments']) != base['triangle_count']):
        raise ContractError('gazebo_maps classified triangle accounting mismatch')
