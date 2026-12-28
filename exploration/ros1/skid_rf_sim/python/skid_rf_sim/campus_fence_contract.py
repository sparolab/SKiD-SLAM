"""Pinned opt-in RF-only fence mid-surfaces; legacy Campus contract is separate."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .ipc_contract import ContractError

PROFILE = 'campus_fence_mid_surfaces_v1'
MATERIAL_PROFILE = 'campus_source_label_wood_single_slab_v1'
FENCE_LABELS = frozenset(('woodFence_mat_NONE_002-material', 'woodFence_mat_NONE_003-material'))


def validate_fence_parts(config, metadata, sha256):
    if (config.get('geometry_profile') != PROFILE or metadata.get('geometry_profile') != PROFILE
            or config.get('material_profile') != MATERIAL_PROFILE
            or metadata.get('material_profile') != MATERIAL_PROFILE):
        raise ContractError('Campus fence representation/profile mismatch')
    conversion = metadata.get('fence_conversion', {})
    for name in ('non_fence_triangles_bit_identical', 'boundary_matching_verified', 'separate_instances_preserved'):
        if conversion.get(name) is not True:
            raise ContractError('Campus fence pairing evidence missing: ' + name)
    for name in ('Gazebo_geometry_changed', 'lidar_geometry_changed', 'runtime_solver_changed'):
        if conversion.get(name) is not False:
            raise ContractError('Campus fence scope changed: ' + name)
    for name, digest, source in (
            ('source_metadata', 'source_metadata_sha256', metadata),
            ('pairing_path', 'pairing_path_sha256', conversion)):
        path = Path(source.get(name, ''))
        if not path.is_file() or sha256(path) != source.get(digest):
            raise ContractError('Campus fence provenance/hash mismatch: ' + name)
    pairs = json.loads(Path(conversion['pairing_path']).read_text())
    if not pairs or len(pairs) != conversion.get('instance_count'):
        raise ContractError('Campus fence instance count mismatch')
    source_meta = json.loads(Path(metadata['source_metadata']).read_text())
    instances = {g['node_path']:g for g in source_meta['geometry_instances']
                 if any(x['source_material'] in FENCE_LABELS for x in g['groups'])}
    if len(instances) != len(pairs) or {p['node_path'] for p in pairs} != set(instances):
        raise ContractError('Campus fence source instance set mismatch')
    by_part = {}
    original_count = 0
    for i, pair in enumerate(pairs):
        source = instances[pair['node_path']]
        front, back, edge = (pair.get(k, []) for k in ('front_face_ids', 'back_face_ids', 'edge_face_ids'))
        begin, count = source['face_begin'], source['triangle_count']
        if (pair.get('pair_id') != i or pair.get('source_face_begin') != begin
                or pair.get('source_triangle_count') != count
                or pair.get('source_material') not in FENCE_LABELS
                or {g['source_material'] for g in source['groups']} != {pair.get('source_material')}
                or not front or not back
                or sorted(front+back+edge) != list(range(begin, begin+count))):
            raise ContractError('Campus fence surface accounting mismatch')
        thickness, actual = pair.get('applied_thickness_m', 0), pair.get('geometric_thickness_m', 0)
        if (not all(math.isfinite(float(t)) and float(t)>0 for t in (thickness, actual))
                or abs(thickness-actual)>5.0001e-5
                or not math.isfinite(pair.get('max_pair_outline_error_local', float('inf')))
                or pair.get('max_pair_outline_error_local', float('inf'))>1e-5):
            raise ContractError('Campus fence geometric thickness/pairing mismatch')
        name = pair['part']
        old = by_part.setdefault(name, [thickness, 0])
        if old[0] != thickness:
            raise ContractError('Campus fence thickness part mismatch')
        old[1] += len(front)
        original_count += count
    parts = metadata.get('render_mesh_parts', [])
    assignments = metadata.get('source_material_assignment', {})
    if set(assignments) != set(source_meta['source_material_assignment']):
        raise ContractError('Campus fence source material labels mismatch')
    for label, row in assignments.items():
        if label in FENCE_LABELS:
            selected = [p for p in pairs if p['source_material'] == label]
            if (row.get('parts') != sorted({p['part'] for p in selected})
                    or row.get('source_triangle_count') != sum(p['source_triangle_count'] for p in selected)
                    or row.get('rendered_triangle_count') != sum(len(p['front_face_ids']) for p in selected)
                    or row.get('measured_material') is not False):
                raise ContractError('Campus fence material provenance mismatch')
        elif row != source_meta['source_material_assignment'][label]:
            raise ContractError('Campus non-fence material provenance changed')
    expected_names = set(by_part) | {'source_label_wood', 'unclassified_legacy'}
    if len(parts)!=len(expected_names) or {p['name'] for p in parts}!=expected_names:
        raise ContractError('Campus fence rendered parts incomplete')
    root = ET.parse(metadata['generated_xml']).getroot()
    if len(root.findall('shape'))!=len(parts) or len(root.findall('bsdf'))!=len(parts):
        raise ContractError('Campus fence XML structure mismatch')
    for part in parts:
        name = part['name']
        thickness = by_part[name][0] if name in by_part else .1
        kind = 'concrete' if name=='unclassified_legacy' else 'wood'
        role = 'fence_mid_surface' if name in by_part else 'unchanged'
        if (part.get('role')!=role or part.get('itu_type')!=kind
                or part.get('surface_slab_thickness_m')!=thickness
                or (name in by_part and part.get('triangle_count')!=by_part[name][1])):
            raise ContractError('Campus fence material/count mismatch')
        for key in ('ply_path', 'source_index_path'):
            p=Path(part.get(key,''))
            if not p.is_file() or sha256(p)!=part.get(key+'_sha256'):
                raise ContractError('Campus fence actual rendered asset mismatch: '+key)
        shape=root.find("shape[@id='mesh-{}']".format(name))
        material=root.find("bsdf[@id='material-{}']".format(name))
        try:
            valid=(shape.get('type')=='ply' and shape.find('transform') is None
                and material.get('type')=='itu-radio-material'
                and Path(shape.find("string[@name='filename']").get('value')).resolve()==Path(part['ply_path']).resolve()
                and shape.find("ref[@name='bsdf']").get('id')=='material-'+name
                and shape.find("boolean[@name='face_normals']").get('value')=='true'
                and material.find("string[@name='type']").get('value')==kind
                and float(material.find("float[@name='thickness']").get('value'))==thickness)
        except (AttributeError, TypeError, ValueError):
            valid=False
        if not valid:
            raise ContractError('Campus fence XML asset/material assignment mismatch')
    total=sum(p['triangle_count'] for p in parts)
    mid=sum(r[1] for r in by_part.values())
    if (original_count!=conversion.get('original_fence_triangle_count')
            or mid!=conversion.get('mid_surface_triangle_count')
            or total!=conversion.get('rendered_triangle_count')
            or total!=metadata['triangle_count']-original_count+mid):
        raise ContractError('Campus fence overall source accounting mismatch')
    return True
