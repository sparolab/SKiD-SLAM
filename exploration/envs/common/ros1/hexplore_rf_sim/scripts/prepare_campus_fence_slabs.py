#!/usr/bin/env python3
"""Build an opt-in RF-only mid-surface representation of paired fence faces.

Original Gazebo/DAE/LiDAR geometry is never edited. Each source fence instance
must be an extrusion with matching end-cap outlines. Preserve separate source
instances and all holes between boards; do not fit a solid fence-wide panel.
Sionna's slab material receives the geometric normal thickness, rounded to
0.1 mm solely to share materials. This is not a measured RF calibration.
"""
import argparse
from collections import Counter, defaultdict
import copy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'python'))
from hexplore_rf_sim.scene_contract import sha256, validate_campus_scene
from hexplore_rf_sim.campus_material_contract import material_for_label
from hexplore_rf_sim.campus_fence_contract import PROFILE, MATERIAL_PROFILE, FENCE_LABELS
from prepare_campus_material_scene import read_ply, save
from convert_campus_scene import write_ply

LOCAL_TOL = 1e-5
THICKNESS_QUANTUM_M = 1e-4


def boundary_edges(faces):
    counts = Counter(tuple(sorted((int(a), int(b)))) for f in faces
                     for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])))
    if any(n > 2 for n in counts.values()):
        raise ValueError('Non-manifold end cap')
    return sorted(edge for edge, n in counts.items() if n == 1)


def paired_mid_surface(vertices, faces, world_from_geometry):
    """Return a verified extrusion's mid-cap; reject rather than guess a pair."""
    vertices = np.asarray(vertices, dtype=np.float64)
    faces = np.asarray(faces, dtype=np.int64)
    transform = np.asarray(world_from_geometry, dtype=np.float64)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or faces.ndim != 2
            or faces.shape[1] != 3 or transform.shape != (4, 4)
            or not np.isfinite(vertices).all() or not np.isfinite(transform).all()
            or not np.array_equal(transform[3], [0., 0., 0., 1.])
            or len(faces) == 0 or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError('Invalid source geometry')
    inverse = np.linalg.inv(transform[:3, :3])
    local = (vertices - transform[:3, 3]) @ inverse.T
    normal_extents = np.ptp(local, axis=0) / np.linalg.norm(inverse.T, axis=0)
    min_extent = float(np.min(normal_extents))
    candidates = []
    for axis in (2, 0, 1):
        # Do not rescue a malformed thin cap by collapsing a different, long
        # dimension (which could fill holes or hide an unpaired internal layer).
        if normal_extents[axis] > min_extent + 1e-5:
            continue
        low, high = local[:, axis].min(), local[:, axis].max()
        if high - low <= 4 * LOCAL_TOL:
            continue
        at_low = np.abs(local[:, axis] - low) <= LOCAL_TOL
        at_high = np.abs(local[:, axis] - high) <= LOCAL_TOL
        if not np.all(at_low | at_high):
            continue
        front = np.flatnonzero(np.all(at_high[faces], axis=1))
        back = np.flatnonzero(np.all(at_low[faces], axis=1))
        if not len(front) or not len(back):
            continue
        front_ids, back_ids = np.unique(faces[front]), np.unique(faces[back])
        if len(front_ids) != len(back_ids):
            continue
        axes = [a for a in range(3) if a != axis]
        a, b = local[front_ids][:, axes], local[back_ids][:, axes]
        distance = np.linalg.norm(a[:, None] - b[None], axis=2)
        match = np.argmin(distance, axis=1)
        if len(np.unique(match)) != len(match) or np.max(distance[np.arange(len(a)), match]) > LOCAL_TOL:
            continue
        front_map = {int(v): i for i, v in enumerate(front_ids)}
        back_map = {int(back_ids[match[i]]): i for i in range(len(match))}
        front_faces = np.array([[front_map[int(v)] for v in f] for f in faces[front]])
        back_faces = np.array([[back_map[int(v)] for v in f] for f in faces[back]])
        edges = boundary_edges(front_faces)
        if not edges or edges != boundary_edges(back_faces):
            continue
        normal = inverse.T[:, axis].copy()
        normal /= np.linalg.norm(normal)
        normals = np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]],
                           vertices[faces[:, 2]] - vertices[faces[:, 0]])
        area2 = np.linalg.norm(normals, axis=1)
        if np.any(area2[np.r_[front, back]] <= 1e-12):
            continue
        fd = normals[front] @ normal / area2[front]
        bd = normals[back] @ normal / area2[back]
        if (np.min(np.abs(fd)) < .99999 or np.min(np.abs(bd)) < .99999
                or np.any(fd * fd[0] <= 0) or np.any(bd * fd[0] >= 0)):
            continue
        if abs(area2[front].sum() - area2[back].sum()) > 1e-4 * area2[front].sum():
            continue
        thickness = float((high - low) / np.linalg.norm(inverse.T[:, axis]))
        paired_back = back_ids[match]
        mid = (vertices[front_ids] + vertices[paired_back]) * .5
        # A pair is defined geometrically, never by an RF result or anchor pose.
        candidates.append(dict(vertices=mid, faces=front_faces, front=front, back=back,
            side=np.setdiff1d(np.arange(len(faces)), np.r_[front, back]),
            front_vertex_ids=front_ids, paired_back_vertex_ids=paired_back,
            axis=axis, thickness_m=thickness,
            max_pair_outline_error_local=float(distance[np.arange(len(a)), match].max()),
            boundary_edge_count=len(edges)))
    if not candidates:
        raise ValueError('No complete, matching opposite end-cap pair')
    # In a square post either transverse cap is equivalent in this slab model.
    # Resolve the numerical tie in the declared source-axis order, not by RF.
    minimum = min(r['thickness_m'] for r in candidates)
    return next(r for r in candidates if r['thickness_m'] <= minimum + 1e-5)


def scene_xml(parts, fixed_thickness=None):
    root = ET.Element('scene', version='2.1.0')
    for p in parts:
        material = ET.SubElement(root, 'bsdf', type='itu-radio-material', id='material-' + p['name'])
        ET.SubElement(material, 'string', name='type', value=p['itu_type'])
        thickness = fixed_thickness if fixed_thickness is not None and p['role'] == 'fence_mid_surface' else p['surface_slab_thickness_m']
        ET.SubElement(material, 'float', name='thickness', value=str(thickness))
        shape = ET.SubElement(root, 'shape', type='ply', id='mesh-' + p['name'])
        ET.SubElement(shape, 'string', name='filename', value=str(Path(p['ply_path']).resolve()))
        ET.SubElement(shape, 'boolean', name='face_normals', value='true')
        ET.SubElement(shape, 'ref', name='bsdf', id='material-' + p['name'])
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
    if meta.get('geometry_profile'):
        raise ValueError('Input must be the unchanged full source geometry')
    protected = [args.base_config, source_meta] + [Path(meta[k]) for k in
        ('source_dae', 'source_world', 'generated_ply', 'generated_xml')]
    protected += [Path(p[k]) for p in meta['render_mesh_parts'] for k in ('ply_path', 'source_index_path')]
    hashes = {str(p.resolve()): sha256(p) for p in protected}
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    save(output/'predeclared.json', dict(scope=__doc__, input_hashes=hashes,
        input_solver=cfg['solver'], geometric_pair_tolerance_local=LOCAL_TOL,
        thickness_quantum_m=THICKNESS_QUANTUM_M, Gazebo_started=False,
        approved_source_labels=sorted(FENCE_LABELS), max_depth_unchanged=True))
    vertices, faces = read_ply(meta['generated_ply'])
    buckets = defaultdict(lambda: dict(vertices=[], faces=[], source_front_face_ids=[], pair_ids=[], count=0))
    unchanged = defaultdict(list)
    pairs = []
    covered = np.zeros(len(faces), dtype=np.uint8)
    for instance in meta['geometry_instances']:
        groups = instance['groups']
        labels = {g['source_material'] for g in groups}
        if labels & FENCE_LABELS:
            if len(labels) != 1 or not labels <= FENCE_LABELS:
                raise ValueError('Mixed source fence instance: ' + instance['node_path'])
            start, count = instance['face_begin'], instance['triangle_count']
            source_faces = faces[start:start+count]
            begin, nv = instance['vertex_begin'], instance['vertex_count']
            result = paired_mid_surface(vertices[begin:begin+nv], source_faces-begin,
                                        instance['world_from_geometry'])
            tick = int(np.floor(result['thickness_m']/THICKNESS_QUANTUM_M + .5))
            if tick <= 0:
                raise ValueError('Nonpositive slab thickness')
            name = 'fence_mid_{:06d}'.format(tick)
            bucket = buckets[name]
            bucket['vertices'].append(result['vertices'])
            bucket['faces'].append(result['faces'] + bucket['count'])
            bucket['source_front_face_ids'].extend((start+result['front']).tolist())
            bucket['pair_ids'].extend([len(pairs)] * len(result['faces']))
            bucket['count'] += len(result['vertices'])
            bucket['thickness'] = tick * THICKNESS_QUANTUM_M
            pairs.append(dict(pair_id=len(pairs), node_path=instance['node_path'],
                source_material=next(iter(labels)), part=name, source_face_begin=start,
                source_triangle_count=count, source_vertex_begin=begin,
                front_face_ids=(start+result['front']).tolist(),
                back_face_ids=(start+result['back']).tolist(),
                edge_face_ids=(start+result['side']).tolist(),
                front_vertex_ids=(begin+result['front_vertex_ids']).tolist(),
                paired_back_vertex_ids=(begin+result['paired_back_vertex_ids']).tolist(),
                source_axis=result['axis'], geometric_thickness_m=result['thickness_m'],
                applied_thickness_m=bucket['thickness'],
                max_pair_outline_error_local=result['max_pair_outline_error_local'],
                boundary_edge_count=result['boundary_edge_count']))
            covered[start:start+count] += 1
        else:
            for group in groups:
                ids = np.arange(instance['face_begin']+group['face_begin'],
                                instance['face_begin']+group['face_end'])
                unchanged[material_for_label(group['source_material'])].extend(ids.tolist())
                covered[ids] += 1
    if not np.all(covered == 1):
        raise ValueError('Incomplete source surface accounting')
    parts = []
    for name, source_ids in sorted(unchanged.items()):
        source_ids = np.array(sorted(source_ids), dtype=np.int32)
        vertex_ids, inverse = np.unique(faces[source_ids], return_inverse=True)
        ply, index = output/(name+'.ply'), output/(name+'_source_indices.npz')
        write_ply(ply, vertices[vertex_ids], inverse.reshape(-1, 3))
        np.savez_compressed(index, source_face_ids=source_ids, source_vertex_ids=vertex_ids)
        actual_v, actual_f = read_ply(ply)
        assert np.array_equal(actual_v[actual_f], vertices[faces[source_ids]])
        parts.append(dict(name=name, role='unchanged', itu_type='wood' if name=='source_label_wood' else 'concrete',
            surface_slab_thickness_m=.1, triangle_count=len(source_ids), vertex_count=len(vertex_ids),
            ply_path=str(ply), ply_path_sha256=sha256(ply),
            source_index_path=str(index), source_index_path_sha256=sha256(index)))
    for name, bucket in sorted(buckets.items()):
        v, f = np.concatenate(bucket['vertices']), np.concatenate(bucket['faces'])
        ply, index = output/(name+'.ply'), output/(name+'_source_indices.npz')
        write_ply(ply, v, f)
        np.savez_compressed(index, source_front_face_ids=np.array(bucket['source_front_face_ids'],dtype=np.int32),
                            pair_ids=np.array(bucket['pair_ids'],dtype=np.int32))
        actual_v, actual_f = read_ply(ply)
        assert np.array_equal(actual_v, v.astype(np.float32)) and np.array_equal(actual_f, f)
        parts.append(dict(name=name, role='fence_mid_surface', itu_type='wood',
            surface_slab_thickness_m=bucket['thickness'], triangle_count=len(f), vertex_count=len(v),
            ply_path=str(ply), ply_path_sha256=sha256(ply),
            source_index_path=str(index), source_index_path_sha256=sha256(index)))
    pairing = output/'fence_pairs.json'
    save(pairing, pairs)
    xml = output/'campus.xml'
    with xml.open('x') as stream:
        stream.write(scene_xml(parts))
    # Separate offline geometry-only control: keep the old 0.1m material.
    with (output/'geometry_only_0p1m_control.xml').open('x') as stream:
        stream.write(scene_xml(parts, fixed_thickness=.1))
    result = copy.deepcopy(meta)
    assignments = copy.deepcopy(meta['source_material_assignment'])
    for label in FENCE_LABELS:
        selected = [p for p in pairs if p['source_material'] == label]
        assignments[label] = dict(parts=sorted({p['part'] for p in selected}),
            source_triangle_count=sum(p['source_triangle_count'] for p in selected),
            rendered_triangle_count=sum(len(p['front_face_ids']) for p in selected),
            physical_classification='ASSUMED_WOOD_FROM_SOURCE_LABEL', measured_material=False,
            thickness='normal separation of paired source mesh caps, rounded to 0.1 mm')
    result.update(schema_version=5, scene_id='campus_aede_bf0cba7_fence_mid_surfaces_v1',
        geometry_profile=PROFILE, material_profile=MATERIAL_PROFILE,
        source_metadata=str(source_meta), source_metadata_sha256=sha256(source_meta),
        generated_xml=str(xml), generated_xml_sha256=sha256(xml), render_mesh_parts=parts,
        canonical_ply_role='Unchanged full source geometry; rendered fence mid-surfaces differ explicitly.',
        geometry_equivalence=None, source_material_assignment=assignments,
        fence_conversion=dict(pairing_path=str(pairing), pairing_path_sha256=sha256(pairing),
            instance_count=len(pairs), original_fence_triangle_count=sum(p['source_triangle_count'] for p in pairs),
            mid_surface_triangle_count=sum(p['triangle_count'] for p in parts if p['role']=='fence_mid_surface'),
            rendered_triangle_count=sum(p['triangle_count'] for p in parts),
            thickness_quantum_m=THICKNESS_QUANTUM_M,
            non_fence_triangles_bit_identical=True, boundary_matching_verified=True,
            separate_instances_preserved=True, Gazebo_geometry_changed=False,
            lidar_geometry_changed=False, runtime_solver_changed=False),
        geometry_builder=str(Path(__file__).resolve()), geometry_builder_sha256=sha256(__file__),
        simplifications=[
            'Fence end caps are paired by complete matching outline, opposite normals and equal areas.',
            'One double-sided RF mid-surface replaces each extruded fence part, including its side faces.',
            'Front-view gaps and separate instances are preserved; finite edge/side-on volume is approximated by a thin slab.',
            'Wood is a source-label assumption; normal thickness is derived from mesh, not physical RF calibration.',
            'Bark and unclassified non-fence surfaces retain original geometry and material.',
            'RF sampling, path-depth settings and geometric rejection checks are unchanged.'])
    result['radio_material']['overrides'] = 'Wood fence mid-surfaces use mesh-derived slab thickness; bark retains the prior 0.1m wood assumption.'
    metadata_path = output/'scene_metadata.json'
    save(metadata_path, result)
    new_cfg = copy.deepcopy(cfg)
    new_cfg.update(geometry_profile=PROFILE, material_profile=MATERIAL_PROFILE, scene_id=result['scene_id'],
        config_id='campus_fixed_anchor_three_fence_mid_surfaces_depth8_20261116_v1',
        scene_path=str(xml), scene_metadata_path=str(metadata_path), scene_metadata_sha256=sha256(metadata_path))
    with (output/'config.yaml').open('x') as stream:
        yaml.safe_dump(new_cfg, stream, sort_keys=False)
    validate_campus_scene(new_cfg, result)
    assert all(sha256(p)==h for p,h in hashes.items())
    summary = dict(input_hashes_unchanged=True, config=str(output/'config.yaml'),
                   scene_contract_passed=True, conversion=result['fence_conversion'],
                   material_count=len(parts), Gazebo_started=False)
    save(output/'build_summary.json', summary)
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    main()
