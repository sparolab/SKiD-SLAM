#!/usr/bin/env python3
"""Transfer all instantiated AEDE Campus surfaces into Gazebo world coordinates.

Reuses the Garage converter's hashing and Sionna XML representation, not its
single-geometry/identity-transform assumptions. No geometry simplification.
Visual material bindings are provenance, not measured RF material properties.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from scene_conversion_common import COLLADA_NS as NS, sha256, scene_xml


def numbers(text, count):
    value = np.fromstring(text or '', sep=' ')
    if value.size != count or not np.isfinite(value).all():
        raise ValueError('Invalid finite transform/vector')
    return value


def pose_matrix(text):
    x, y, z, roll, pitch, yaw = numbers(text or '0 0 0 0 0 0', 6)
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    out = np.eye(4)
    out[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                   [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    out[:3, 3] = [x, y, z]
    return out


def world_mesh_transform(world):
    root = ET.parse(str(world)).getroot()
    model = root.find("world/model[@name='map']")
    if model is None or len(model.findall('link')) != 1:
        raise ValueError('Expected one map link in loaded Campus world')
    link = model.find('link')
    transforms, uris = [], []
    for kind in ('collision', 'visual'):
        parts = link.findall(kind)
        if len(parts) != 1 or parts[0].find('geometry/mesh') is None:
            raise ValueError('Expected one mesh ' + kind)
        part, mesh = parts[0], parts[0].find('geometry/mesh')
        if mesh.find('submesh') is not None:
            raise ValueError('Partial submesh world is unsupported')
        scale = np.diag(np.r_[numbers(mesh.findtext('scale', '1 1 1'), 3), 1.])
        transforms.append(pose_matrix(model.findtext('pose')) @ pose_matrix(link.findtext('pose'))
                          @ pose_matrix(part.findtext('pose')) @ scale)
        uris.append(mesh.findtext('uri'))
    if uris != ['model://campus/meshes/campus.dae'] * 2 or not np.allclose(*transforms, rtol=0, atol=1e-12):
        raise ValueError('Collision/visual Campus mesh or transforms disagree')
    return transforms[0]


def mesh_arrays(mesh):
    vertices = mesh.findall('c:vertices', NS)
    if len(vertices) != 1:
        raise ValueError('Expected one position vertex set')
    position = vertices[0].find("c:input[@semantic='POSITION']", NS)
    source = next(s for s in mesh.findall('c:source', NS) if '#' + s.attrib['id'] == position.attrib['source'])
    accessor = source.find('c:technique_common/c:accessor', NS)
    stride, count, offset = (int(accessor.get(k, d)) for k, d in [('stride', '1'), ('count', '0'), ('offset', '0')])
    values = np.fromstring(source.find('c:float_array', NS).text, sep=' ')
    if stride < 3 or count < 1 or values.size < offset + count * stride:
        raise ValueError('Invalid position accessor')
    points = values[offset:offset+count*stride].reshape(count, stride)[:, :3]
    if not np.isfinite(points).all():
        raise ValueError('Nonfinite geometry')
    faces, groups, start = [], [], 0
    for primitive in mesh:
        tag = primitive.tag.split('}')[-1]
        if tag in ('source', 'vertices', 'lines', 'extra'):
            continue
        if tag != 'triangles':
            raise ValueError('Unsupported surface primitive: ' + tag)
        inputs = primitive.findall('c:input', NS)
        width = max(int(v.get('offset', '0')) for v in inputs) + 1
        vertex = next(v for v in inputs if v.get('semantic') == 'VERTEX')
        if vertex.get('source') != '#' + vertices[0].get('id'):
            raise ValueError('Unexpected vertex source')
        indices = np.fromstring(primitive.find('c:p', NS).text, sep=' ', dtype=np.int64)
        triangle_count = int(primitive.get('count'))
        if indices.size != triangle_count * 3 * width:
            raise ValueError('Triangle count/index stream mismatch')
        tri = indices.reshape(-1, width)[:, int(vertex.get('offset', '0'))].reshape(-1, 3)
        if tri.size and (tri.min() < 0 or tri.max() >= len(points)):
            raise ValueError('Out-of-range triangle index')
        faces.append(tri)
        groups.append(dict(source_material=primitive.get('material', ''), triangle_count=triangle_count,
                           face_begin=start, face_end=start+triangle_count))
        start += triangle_count
    return points, np.concatenate(faces) if faces else np.empty((0, 3), dtype=np.int64), groups


def parse_campus(source, world_transform):
    root = ET.parse(str(source)).getroot()
    unit = root.find('c:asset/c:unit', NS)
    if unit is None or float(unit.get('meter', 'nan')) != 1 or root.findtext('c:asset/c:up_axis', namespaces=NS) != 'Z_UP':
        raise ValueError('Campus must be metre/Z_UP')
    scene_id = root.find('c:scene/c:instance_visual_scene', NS).get('url')
    scene = next(v for v in root.findall('c:library_visual_scenes/c:visual_scene', NS) if '#' + v.get('id') == scene_id)
    geometries = {g.get('id'): g.find('c:mesh', NS) for g in root.findall('c:library_geometries/c:geometry', NS)}
    points, faces, instances, vertex_offset, face_offset = [], [], [], 0, 0
    ignored_lines = sum(int(p.get('count')) for g in geometries.values() for p in g.findall('c:lines', NS))

    def visit(node, parent, path):
        nonlocal vertex_offset, face_offset
        transform = parent.copy()
        for child in node:
            tag = child.tag.split('}')[-1]
            if tag == 'matrix':
                transform = transform @ numbers(child.text, 16).reshape(4, 4)
            elif tag in ('translate', 'rotate', 'scale', 'lookat', 'skew', 'instance_node'):
                raise ValueError('Unimplemented node transform/reference: ' + tag)
        if not np.allclose(transform[3], [0, 0, 0, 1]) or abs(np.linalg.det(transform[:3, :3])) < 1e-12:
            raise ValueError('Non-affine or singular node transform')
        for instance in node.findall('c:instance_geometry', NS):
            geometry_id = instance.get('url').lstrip('#')
            local, tri, groups = mesh_arrays(geometries[geometry_id])
            world = local @ transform[:3, :3].T + transform[:3, 3]
            reflected = bool(np.linalg.det(transform[:3, :3]) < 0)
            if reflected:
                tri = tri[:, [0, 2, 1]]
            points.append(world.astype(np.float32))
            faces.append((tri + vertex_offset).astype(np.int32))
            bindings = {v.get('symbol'): v.get('target') for v in instance.findall('c:bind_material/c:technique_common/c:instance_material', NS)}
            instances.append(dict(node_path=path, geometry_id=geometry_id, world_from_geometry=transform.tolist(),
                vertex_begin=vertex_offset, vertex_count=len(local), face_begin=face_offset, triangle_count=len(tri),
                reflected_winding_corrected=reflected, material_bindings=bindings, groups=groups))
            vertex_offset += len(local)
            face_offset += len(tri)
        for child in node.findall('c:node', NS):
            visit(child, transform, path + '/' + child.get('id', 'unnamed'))
    for node in scene.findall('c:node', NS):
        visit(node, world_transform, node.get('id', 'unnamed'))
    if not points or not face_offset:
        raise ValueError('No instantiated surface triangles')
    return np.concatenate(points), np.concatenate(faces), instances, ignored_lines


def write_ply(path, points, faces):
    header = ('ply\nformat binary_little_endian 1.0\ncomment Full AEDE Campus surfaces in Gazebo world coordinates\n'
              'element vertex {}\nproperty float x\nproperty float y\nproperty float z\n'
              'element face {}\nproperty list uchar int vertex_indices\nend_header\n').format(len(points), len(faces))
    records = np.empty(len(faces), dtype=[('count', 'u1'), ('indices', '<i4', (3,))])
    records['count'], records['indices'] = 3, faces
    with Path(path).open('xb') as stream:
        stream.write(header.encode('ascii'))
        points.astype('<f4', copy=False).tofile(stream)
        records.tofile(stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dae', type=Path, required=True)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--expected-source-sha256', required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    source, world, output = args.source_dae.resolve(), args.world.resolve(), args.output_dir.resolve()
    if sha256(source) != args.expected_source_sha256:
        raise ValueError('Pinned Campus source hash mismatch')
    transform = world_mesh_transform(world)
    points, faces, instances, ignored_lines = parse_campus(source, transform)
    output.mkdir(parents=True, exist_ok=False)
    ply, xml = output / 'campus.ply', output / 'campus.xml'
    write_ply(ply, points, faces)
    with xml.open('x') as stream:
        stream.write(scene_xml('concrete', .1).replace('garage', 'campus'))
    metadata = dict(schema_version=3, scenario='campus', scene_id='campus_aede_bf0cba7_full_geometry_v1',
        source_dae=str(source), source_dae_sha256=sha256(source), source_world=str(world), source_world_sha256=sha256(world),
        converter=str(Path(__file__).resolve()), converter_sha256=sha256(__file__),
        collada_unit_meter=1., collada_up_axis='Z_UP', world_from_dae=transform.tolist(),
        sionna_from_gazebo_world='identity; metres; right-handed Z-up', geometry_instance_count=len(instances),
        vertex_count=len(points), triangle_count=len(faces), ignored_zero_area_line_primitives=ignored_lines,
        bounds_min_m=points.min(axis=0).astype(float).tolist(), bounds_max_m=points.max(axis=0).astype(float).tolist(),
        geometry_instances=instances, generated_ply=str(ply), generated_ply_sha256=sha256(ply),
        generated_xml=str(xml), generated_xml_sha256=sha256(xml), geometry_clipped=False, geometry_decimated=False,
        radio_material=dict(type='concrete', model='Sionna ITU-R P.2040 concrete', surface_slab_thickness_m=.1,
                            calibrated_measurement=False, material_classification_from_textures=False),
        simplifications=['Visual materials/textures are retained as provenance only, not verified RF classes.',
                         'All Campus surfaces use uncalibrated concrete and nominal 0.1m thickness; not surveyed Campus material fidelity.',
                         'No dynamic robot/body occlusion. No area is removed or replaced. Non-surface Collada lines do not enter RF mesh.'])
    with (output / 'scene_metadata.json').open('x') as stream:
        json.dump(metadata, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({k: metadata[k] for k in ['scene_id', 'vertex_count', 'triangle_count', 'bounds_min_m', 'bounds_max_m', 'generated_ply_sha256']}))


if __name__ == '__main__':
    main()
