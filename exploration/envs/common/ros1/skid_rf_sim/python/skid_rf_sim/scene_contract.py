"""Offline asset identity checks for opt-in Campus RF sensor infrastructure."""
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .ipc_contract import ContractError


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


AEDE_SCENARIOS = ('tunnel', 'indoor')
GAZEBO_MAPS_SCENARIOS = ('large_mine', 'military_fortress', 'small_maze')
TRAVEL_SCENARIOS = ('travel_hill',)


def validate_scene_scenario(scenario, metadata):
    if scenario not in ('garage', 'campus', 'flat_fixed_anchor') + AEDE_SCENARIOS + GAZEBO_MAPS_SCENARIOS + TRAVEL_SCENARIOS:
        raise ContractError('Unsupported RF scene scenario')
    declared = metadata.get('scenario')
    if declared is not None and declared != scenario:
        raise ContractError('RF scene scenario mismatch')
    if not str(metadata.get('scene_id', '')).startswith(scenario + '_'):
        raise ContractError('RF scene identity does not belong to scenario')


def validate_campus_scene(config, metadata):
    from .campus_fence_contract import PROFILE as FENCE_PROFILE
    profile = metadata.get('geometry_profile')
    if profile not in (None, FENCE_PROFILE) or config.get('geometry_profile') != profile:
        raise ContractError('Campus geometry representation mismatch')
    if config.get('scenario') != 'campus' or metadata.get('scenario') != 'campus':
        raise ContractError('Campus scenario identity mismatch')
    if config.get('scene_id') != metadata.get('scene_id'):
        raise ContractError('Campus scene identity mismatch')
    expected = config.get('scene_metadata_sha256')
    if not expected or sha256(config['scene_metadata_path']) != expected:
        raise ContractError('Campus metadata SHA-256 mismatch')
    if Path(config['scene_path']).resolve() != Path(metadata['generated_xml']).resolve():
        raise ContractError('Campus XML path mismatch')
    for key in ('source_dae', 'source_world', 'generated_ply', 'generated_xml'):
        path = Path(metadata.get(key, ''))
        if not path.is_file() or sha256(path) != metadata.get(key + '_sha256'):
            raise ContractError('Campus asset SHA-256 mismatch: ' + key)
    if (metadata.get('geometry_clipped') is not False or metadata.get('geometry_decimated') is not False
            or metadata.get('triangle_count', 0) <= 0 or metadata.get('geometry_instance_count', 0) <= 0):
        raise ContractError('Campus full-surface provenance is missing')
    if metadata.get('sionna_from_gazebo_world') != 'identity; metres; right-handed Z-up':
        raise ContractError('Campus coordinate contract mismatch')
    lower, upper = metadata['bounds_min_m'], metadata['bounds_max_m']
    if (len(lower) != 3 or len(upper) != 3 or not all(math.isfinite(float(v)) for v in lower + upper)
            or not all(a < b for a, b in zip(lower, upper))):
        raise ContractError('Invalid Campus bounds')
    for key, expected_bounds in (('minimum', lower), ('maximum', upper)):
        actual = config.get('scene_bounds', {}).get(key, [])
        if (len(actual) != 3 or not all(math.isfinite(float(v)) for v in actual)
                or any(abs(float(a)-b) > 1e-5 for a, b in zip(actual, expected_bounds))):
            raise ContractError('Campus configured bounds mismatch')
    material = metadata.get('radio_material', {})
    if (material.get('calibrated_measurement') is not False
            or material.get('type') != 'concrete' or material.get('surface_slab_thickness_m') != .1):
        raise ContractError('Campus declared uncalibrated material contract changed')
    if profile == FENCE_PROFILE:
        from .campus_fence_contract import validate_fence_parts
        validate_fence_parts(config, metadata, sha256)
    elif (metadata.get('material_profile') is not None or config.get('material_profile') is not None
            or metadata.get('render_mesh_parts')):
        from .campus_material_contract import validate_material_parts
        validate_material_parts(config, metadata, sha256)
    return True


def validate_flat_fixed_anchor_scene(config, metadata):
    """Fail closed on changed floor geometry, marker installation, or assets."""
    if metadata.get('geometry_profile') == 'flat_fixed_anchor_two_walls_v1':
        # Separate opt-in infrastructure; legacy flat/feature checks below unchanged.
        from .walls_scene_contract import validate
        return validate(config, metadata)
    if (config.get('scenario') != 'flat_fixed_anchor'
            or metadata.get('scenario') != 'flat_fixed_anchor'
            or config.get('scene_id') != metadata.get('scene_id')):
        raise ContractError('Flat fixed-anchor scene identity mismatch')
    feature_profile = 'flat_fixed_anchor_features_v1'
    profile = metadata.get('geometry_profile')
    if (profile not in (None, feature_profile)
            or config.get('geometry_profile') != profile
            or (profile == feature_profile and config.get('scene_id') != feature_profile)):
        raise ContractError('Flat fixed-anchor geometry profile mismatch')
    with_features = profile == feature_profile
    if (not config.get('scene_metadata_sha256')
            or sha256(config['scene_metadata_path']) != config['scene_metadata_sha256']):
        raise ContractError('Flat fixed-anchor metadata SHA-256 mismatch')
    if Path(config['scene_path']).resolve() != Path(metadata['generated_xml']).resolve():
        raise ContractError('Flat fixed-anchor XML path mismatch')
    for key in ('source_world', 'generated_ply', 'generated_xml'):
        path = Path(metadata.get(key, ''))
        if not path.is_file() or sha256(path) != metadata.get(key + '_sha256'):
            raise ContractError('Flat fixed-anchor asset SHA-256 mismatch: ' + key)
    world = ET.parse(metadata['source_world']).getroot().find('world')
    ground = world.find("model[@name='ground']")
    anchor = world.find("model[@name='anchor_1']")
    expected_colliders = 7 if with_features else 1
    if (ground is None or anchor is None or len(world.findall('.//collision')) != expected_colliders
            or anchor.findall('.//collision') or anchor.findtext('static') != 'true'
            or ground.findtext('static') != 'true'):
        raise ContractError('Flat world collider count or static visual-only anchor mismatch')
    if ([float(v) for v in ground.findtext('pose').split()] != [0., 0., -.1, 0., 0., 0.]
            or [float(v) for v in ground.findtext('.//collision/geometry/box/size').split()]
            != [1000., 1000., .2]):
        raise ContractError('Flat ground box geometry mismatch')
    expected_anchor = metadata['fixed_anchor']
    anchor_pose = [float(v) for v in anchor.findtext('pose').split()]
    if (anchor_pose[:3] != expected_anchor['position']
            or anchor_pose[3:] != [0., 0., 0.]
            or config.get('fixed_radio_ids') != [expected_anchor['id']]
            or config.get('active_robot_ids') != ['robot1', 'robot2']):
        raise ContractError('Flat fixed-anchor physical identity mismatch')
    radio = config['radios'][expected_anchor['id']]
    if (radio['fixed_position'] != expected_anchor['position']
            or radio['fixed_orientation_sionna'] != expected_anchor['orientation']
            or radio.get('verify_gazebo_model_name') != expected_anchor['id']):
        raise ContractError('RF anchor and Gazebo installation disagree')
    if (metadata.get('sionna_from_gazebo_world') != 'identity; metres; right-handed Z-up'
            or metadata.get('geometry_clipped') is not False
            or metadata.get('geometry_decimated') is not False
            or metadata.get('vertex_count') != (56 if with_features else 8)
            or metadata.get('triangle_count') != (84 if with_features else 12)):
        raise ContractError('Flat exact-ground coordinate/geometry contract mismatch')
    for key, expected in (('minimum', [-500., -500., -.2]),
                          ('maximum', [500., 500., 3. if with_features else 0.])):
        if config.get('scene_bounds', {}).get(key) != expected:
            raise ContractError('Flat configured scene bounds mismatch')
    material = metadata.get('radio_material', {})
    if (material.get('calibrated_measurement') is not False
            or material.get('type') != 'concrete'
            or material.get('surface_slab_thickness_m') != .1):
        raise ContractError('Flat uncalibrated material contract changed')
    if with_features:
        _validate_flat_feature_geometry(world, metadata)
    return True


def _validate_flat_feature_geometry(world, metadata):
    """Validate only the explicit six-box variant; never relax the legacy floor."""
    centers = [(-12., -8., 1.5), (-12., 8., 1.5), (12., -8., 1.5),
               (12., 8., 1.5), (-30., 10., 1.5), (30., -10., 1.5)]
    features = [dict(name='lidar_box_' + str(index + 1), center=list(center), size=[2., 2., 3.])
                for index, center in enumerate(centers)]
    if (metadata.get('feature_boxes') != features
            or metadata.get('geometry_instance_count') != 7
            or metadata.get('clear_corridor_abs_y_m') != 7.
            or metadata.get('bounds_min_m') != [-500., -500., -.2]
            or metadata.get('bounds_max_m') != [500., 500., 3.]):
        raise ContractError('Flat feature-box metadata mismatch')
    boxes = [dict(name='ground', center=[0., 0., -.1], size=[1000., 1000., .2])] + features
    vertices, faces = [], []
    box_faces = ((0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
                 (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
                 (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7))
    try:
        for box in boxes:
            models = world.findall("model[@name='" + box['name'] + "']")
            if len(models) != 1:
                raise ValueError('missing or duplicate feature model')
            model = models[0]
            links = model.findall('link')
            collisions = model.findall('.//collision')
            if (model.findtext('static') != 'true' or len(links) != 1 or len(collisions) != 1
                    or [float(v) for v in model.findtext('pose').split()] != box['center'] + [0., 0., 0.]
                    or [float(v) for v in collisions[0].findtext('geometry/box/size').split()] != box['size']):
                raise ValueError('feature model pose, size, or collision mismatch')
            for element in (links[0], collisions[0]):
                if element.find('pose') is not None:
                    raise ValueError('unexpected nested geometry transform')
            x, y, z = box['center']
            a, b, c = [value / 2. for value in box['size']]
            offset = len(vertices)
            vertices.extend([(x-a, y-b, z-c), (x+a, y-b, z-c), (x+a, y+b, z-c), (x-a, y+b, z-c),
                             (x-a, y-b, z+c), (x+a, y-b, z+c), (x+a, y+b, z+c), (x-a, y+b, z+c)])
            faces.extend(tuple(index + offset for index in face) for face in box_faces)
        lines = Path(metadata['generated_ply']).read_text().splitlines()
        end = lines.index('end_header')
        header = [line for line in lines[:end] if not line.startswith('comment ')]
        if header != ['ply', 'format ascii 1.0', 'element vertex 56', 'property float x',
                      'property float y', 'property float z', 'element face 84',
                      'property list uchar int vertex_indices']:
            raise ValueError('unexpected feature mesh format')
        actual_vertices = [tuple(map(float, line.split())) for line in lines[end+1:end+57]]
        actual_faces = [tuple(map(int, line.split())) for line in lines[end+57:]]
        if actual_vertices != vertices or actual_faces != [(3,) + face for face in faces]:
            raise ValueError('feature mesh is not the exact Gazebo collision surfaces')
        scene = ET.parse(metadata['generated_xml']).getroot()
        shapes = scene.findall('shape')
        if (len(shapes) != 1 or shapes[0].get('type') != 'ply'
                or shapes[0].find('transform') is not None
                or (Path(metadata['generated_xml']).parent /
                    shapes[0].find("string[@name='filename']").get('value')).resolve()
                != Path(metadata['generated_ply']).resolve()):
            raise ValueError('feature XML does not reference the exact collision mesh')
    except (AttributeError, KeyError, TypeError, ValueError, OSError, ET.ParseError) as error:
        raise ContractError('Flat feature-box geometry mismatch: ' + str(error)) from error


def validate_aede_scene(config, metadata):
    """Full-surface AEDE mesh scenes (tunnel, indoor) from convert_aede_scene.py: same
    identity, hash, coordinate, bounds and uncalibrated-material checks as Campus."""
    scenario = config.get('scenario')
    if scenario not in AEDE_SCENARIOS or metadata.get('scenario') != scenario:
        raise ContractError('AEDE scenario identity mismatch')
    if config.get('scene_id') != metadata.get('scene_id'):
        raise ContractError('AEDE scene identity mismatch')
    expected = config.get('scene_metadata_sha256')
    if not expected or sha256(config['scene_metadata_path']) != expected:
        raise ContractError('AEDE metadata SHA-256 mismatch')
    if Path(config['scene_path']).resolve() != Path(metadata['generated_xml']).resolve():
        raise ContractError('AEDE XML path mismatch')
    for key in ('source_dae', 'source_world', 'generated_ply', 'generated_xml'):
        path = Path(metadata.get(key, ''))
        if not path.is_file() or sha256(path) != metadata.get(key + '_sha256'):
            raise ContractError('AEDE asset SHA-256 mismatch: ' + key)
    if (metadata.get('geometry_clipped') is not False or metadata.get('geometry_decimated') is not False
            or metadata.get('triangle_count', 0) <= 0):
        raise ContractError('AEDE full-surface provenance is missing')
    if metadata.get('sionna_from_gazebo_world') != 'identity; metres; right-handed Z-up':
        raise ContractError('AEDE coordinate contract mismatch')
    for key, expected_bounds in (('minimum', metadata['bounds_min_m']), ('maximum', metadata['bounds_max_m'])):
        actual = config.get('scene_bounds', {}).get(key, [])
        if len(actual) != 3 or any(abs(float(a) - b) > 1e-5 for a, b in zip(actual, expected_bounds)):
            raise ContractError('AEDE configured bounds mismatch')
    material = metadata.get('radio_material', {})
    if (material.get('calibrated_measurement') is not False
            or material.get('type') != 'concrete' or material.get('surface_slab_thickness_m') != .1):
        raise ContractError('AEDE declared uncalibrated material contract changed')
