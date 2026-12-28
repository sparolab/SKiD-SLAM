"""Opt-in, uncalibrated source-label material assignment; no RF estimator."""
from pathlib import Path
import xml.etree.ElementTree as ET

from .ipc_contract import ContractError

PROFILE = 'campus_source_label_wood_v1'
WOOD_LABELS = frozenset(('woodFence_mat_NONE_002-material',
                        'woodFence_mat_NONE_003-material', 'bark2-material'))
KNOWN_UNKNOWN_LABELS = frozenset(('leaves2-material', 'TextureAtlas_1001_002-material',
    'TextureAtlas_1002_001-material', 'TextureAtlas_1003_001-material',
    'TextureAtlas_1004_001-material', 'TextureAtlas_1005_001-material'))
PART_TYPES = {'source_label_wood': 'wood', 'unclassified_legacy': 'concrete'}


def material_for_label(label):
    if label in WOOD_LABELS:
        return 'source_label_wood'
    if label in KNOWN_UNKNOWN_LABELS:
        return 'unclassified_legacy'
    raise ValueError('Unreviewed Campus visual material: ' + label)


def validate_material_parts(config, metadata, sha256):
    """Pin every actually rendered PLY and its XML material, not just a reference mesh."""
    if config.get('material_profile') != PROFILE or metadata.get('material_profile') != PROFILE:
        raise ContractError('Campus material profile mismatch')
    if metadata.get('geometry_equivalence', {}).get('all_original_faces_exactly_once') is not True:
        raise ContractError('Campus material partition lacks exact geometry evidence')
    parts = metadata.get('render_mesh_parts', [])
    if len(parts) != 2 or {p.get('name') for p in parts} != set(PART_TYPES):
        raise ContractError('Campus material partition is incomplete')
    if sum(p.get('triangle_count', 0) for p in parts) != metadata['triangle_count']:
        raise ContractError('Campus material triangle count mismatch')
    xml_path = Path(metadata['generated_xml'])
    root = ET.parse(str(xml_path)).getroot()
    if len(root.findall('shape')) != 2 or len(root.findall('bsdf')) != 2:
        raise ContractError('Campus material XML structure mismatch')
    for part in parts:
        name = part['name']
        if (part.get('itu_type') != PART_TYPES[name]
                or part.get('surface_slab_thickness_m') != .1):
            raise ContractError('Campus assumed material/thickness changed')
        for key in ('ply_path', 'source_index_path'):
            path = Path(part.get(key, ''))
            if not path.is_file() or sha256(path) != part.get(key + '_sha256'):
                raise ContractError('Campus rendered material asset mismatch: ' + key)
        shape = root.find("shape[@id='mesh-{}']".format(name))
        material = root.find("bsdf[@id='material-{}']".format(name))
        if (shape is None or material is None or shape.get('type') != 'ply'
                or material.get('type') != 'itu-radio-material'
                or shape.find('transform') is not None):
            raise ContractError('Campus material shape/transform mismatch')
        file_node = shape.find("string[@name='filename']")
        ref = shape.find("ref[@name='bsdf']")
        kind = material.find("string[@name='type']")
        thickness = material.find("float[@name='thickness']")
        normals = shape.find("boolean[@name='face_normals']")
        if (file_node is None or ref is None or kind is None or thickness is None
                or normals is None
                or (xml_path.parent / file_node.get('value')).resolve() != Path(part['ply_path']).resolve()
                or ref.get('id') != 'material-' + name or kind.get('value') != PART_TYPES[name]
                or float(thickness.get('value')) != .1 or normals.get('value') != 'true'):
            raise ContractError('Campus material XML assignment mismatch')
    labels = metadata.get('source_material_assignment', {})
    if set(labels) != WOOD_LABELS | KNOWN_UNKNOWN_LABELS:
        raise ContractError('Campus material source labels incomplete')
    for label, row in labels.items():
        if row.get('part') != material_for_label(label):
            raise ContractError('Campus material source mapping changed')
    return True
