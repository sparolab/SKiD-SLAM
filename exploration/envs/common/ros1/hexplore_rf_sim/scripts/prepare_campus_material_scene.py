#!/usr/bin/env python3
"""Partition unchanged Campus triangles by reviewed source labels for Sionna.

No reconstruction, simplification, welding, face removal or thickness change.
WoodFence/bark use ITU wood as an uncalibrated assumption. TextureAtlas and
leaves remain UNKNOWN and keep the previous concrete fallback, not a claim of
their physical composition. Outputs are new, opt-in RF assets only.
"""
import argparse
from collections import Counter
import copy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'python'))
from hexplore_rf_sim.campus_material_contract import (
    PROFILE, PART_TYPES, WOOD_LABELS, material_for_label)
from hexplore_rf_sim.scene_contract import sha256, validate_campus_scene
from convert_campus_scene import write_ply


def read_ply(path):
    with Path(path).open('rb') as stream:
        header = []
        while True:
            line = stream.readline().decode('ascii').strip()
            if not line:
                raise ValueError('Incomplete PLY')
            header.append(line)
            if line == 'end_header':
                break
        if 'format binary_little_endian 1.0' not in header:
            raise ValueError('Unexpected Campus PLY format')
        nv = int(next(s.split()[-1] for s in header if s.startswith('element vertex ')))
        nf = int(next(s.split()[-1] for s in header if s.startswith('element face ')))
        vertices = np.fromfile(stream, '<f4', count=nv * 3).reshape(nv, 3)
        records = np.fromfile(stream, dtype=[('count', 'u1'), ('indices', '<i4', (3,))], count=nf)
        if len(records) != nf or not np.all(records['count'] == 3):
            raise ValueError('Incomplete/non-triangle PLY')
        return vertices, records['indices'].copy()


def save(path, obj):
    with Path(path).open('x') as stream:
        json.dump(obj, stream, indent=2, allow_nan=False); stream.write('\n')


def make_scene(parts, control=False):
    root = ET.Element('scene', version='2.1.0')
    for part in parts:
        name = part['name']
        bsdf = ET.SubElement(root, 'bsdf', type='itu-radio-material', id='material-' + name)
        ET.SubElement(bsdf, 'string', name='type', value='concrete' if control else part['itu_type'])
        ET.SubElement(bsdf, 'float', name='thickness', value='0.1')
        shape = ET.SubElement(root, 'shape', type='ply', id='mesh-' + name)
        ET.SubElement(shape, 'string', name='filename', value=Path(part['ply_path']).name)
        ET.SubElement(shape, 'boolean', name='face_normals', value='true')
        ET.SubElement(shape, 'ref', name='bsdf', id='material-' + name)
    return ET.tostring(root, encoding='unicode') + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--base-config', type=Path, required=True)
    ap.add_argument('--output-dir', type=Path, required=True)
    args = ap.parse_args()
    cfg = yaml.safe_load(args.base_config.read_text())
    source_meta = Path(cfg['scene_metadata_path'])
    meta = json.loads(source_meta.read_text())
    validate_campus_scene(cfg, meta)
    protected = [args.base_config, source_meta, Path(meta['source_dae']), Path(meta['source_world']),
                 Path(meta['generated_ply']), Path(meta['generated_xml'])]
    hashes = {str(p.resolve()): sha256(p) for p in protected}
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    save(output / 'predeclared.json', dict(scope=__doc__, input_hashes=hashes,
         max_depth=8, assumed_wood_labels=sorted(WOOD_LABELS), geometry_changes=False,
         surface_slab_thickness_m=.1, calibration=False, Gazebo_started=False))
    vertices, faces = read_ply(meta['generated_ply'])
    ids_by_part = {name: [] for name in PART_TYPES}
    counts = Counter()
    coverage = np.zeros(len(faces), dtype=np.uint8)
    for instance in meta['geometry_instances']:
        for group in instance['groups']:
            label = group['source_material']
            begin = instance['face_begin'] + group['face_begin']
            end = instance['face_begin'] + group['face_end']
            ids = np.arange(begin, end, dtype=np.int32)
            ids_by_part[material_for_label(label)].append(ids)
            coverage[ids] += 1
            counts[label] += len(ids)
    assert np.all(coverage == 1)
    parts = []
    for name, kind in PART_TYPES.items():
        ids = np.sort(np.concatenate(ids_by_part[name]))
        vertex_ids, inverse = np.unique(faces[ids], return_inverse=True)
        part_vertices = vertices[vertex_ids]
        part_faces = inverse.reshape(-1, 3).astype(np.int32)
        path = output / (name + '.ply')
        index_path = output / (name + '_source_indices.npz')
        write_ply(path, part_vertices, part_faces)
        np.savez_compressed(index_path, source_face_ids=ids, source_vertex_ids=vertex_ids)
        # Verify serialized data, including winding, against every source face.
        actual_vertices, actual_faces = read_ply(path)
        assert np.array_equal(actual_vertices[actual_faces], vertices[faces[ids]])
        parts.append(dict(name=name, itu_type=kind, surface_slab_thickness_m=.1,
             triangle_count=len(part_faces), vertex_count=len(part_vertices),
             ply_path=str(path), ply_path_sha256=sha256(path),
             source_index_path=str(index_path), source_index_path_sha256=sha256(index_path)))
    xml = output / 'campus.xml'
    with xml.open('x') as stream:
        stream.write(make_scene(parts))
    with (output / 'partition_concrete_control.xml').open('x') as stream:
        stream.write(make_scene(parts, control=True))
    result = copy.deepcopy(meta)
    result.update(schema_version=4, scene_id='campus_aede_bf0cba7_source_label_wood_v1',
         material_profile=PROFILE, source_metadata=str(source_meta), source_metadata_sha256=sha256(source_meta),
         generated_xml=str(xml), generated_xml_sha256=sha256(xml),
         material_builder=str(Path(__file__).resolve()), material_builder_sha256=sha256(__file__),
         render_mesh_parts=parts,
         canonical_ply_role='Unchanged full-geometry reference; XML renders the exact partition in render_mesh_parts.',
         geometry_equivalence=dict(all_original_faces_exactly_once=True,
             all_serialized_triangle_coordinates_and_winding_bit_identical=True,
             vertex_welding=False, triangle_removal=False, decimation=False),
         source_material_assignment={label: dict(part=material_for_label(label),
             triangle_count=count, physical_classification='ASSUMED_WOOD_FROM_SOURCE_LABEL' if label in WOOD_LABELS else 'UNKNOWN',
             measured_material=False) for label, count in sorted(counts.items())})
    result['radio_material'] = dict(type='concrete', role='Legacy fallback for unknown surfaces only',
         surface_slab_thickness_m=.1, calibrated_measurement=False,
         material_classification_from_textures=False,
         overrides='ITU wood on source-labeled woodFence and bark; see render_mesh_parts')
    result['simplifications'] = [
         'Original triangle coordinates/winding retained exactly; only material partition changes.',
         'WoodFence and bark labels mapped to ITU wood, not measured site-specific material properties.',
         'TextureAtlas surfaces and leaves remain UNKNOWN with the legacy concrete fallback.',
         'All intersected faces retain nominal 0.1m slabs; no thickness calibration or paired-face correction.',
         'Existing geometry/short-segment rejection and no dynamic robot/body occlusion remain.']
    metadata_path = output / 'scene_metadata.json'
    save(metadata_path, result)
    new_cfg = copy.deepcopy(cfg)
    new_cfg.update(scene_id=result['scene_id'], material_profile=PROFILE,
         config_id='campus_fixed_anchor_three_source_label_wood_depth8_20261116_v1',
         scene_path=str(xml), scene_metadata_path=str(metadata_path),
         scene_metadata_sha256=sha256(metadata_path))
    new_cfg['solver']['max_depth'] = 8
    with (output / 'config.yaml').open('x') as stream:
        stream.write('# Opt-in partial material assignment; unknown surfaces retain concrete.\n')
        yaml.safe_dump(new_cfg, stream, sort_keys=False)
    validate_campus_scene(new_cfg, result)
    assert all(sha256(p) == h for p, h in hashes.items())
    save(output / 'build_summary.json', dict(input_hashes_unchanged=True,
         geometry_equivalence=result['geometry_equivalence'], parts=parts,
         metadata_sha256=new_cfg['scene_metadata_sha256'], config=str(output/'config.yaml'),
         scene_contract_passed=True, Gazebo_started=False))
    print(json.dumps(dict(config=str(output/'config.yaml'),
          parts=[dict(name=p['name'], triangles=p['triangle_count'], itu_type=p['itu_type']) for p in parts],
          metadata_sha256=new_cfg['scene_metadata_sha256'], geometry_unchanged=True)))


if __name__ == '__main__':
    main()
