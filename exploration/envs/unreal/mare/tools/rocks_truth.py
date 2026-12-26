#!/usr/bin/env python3
"""True rocks of a MARE level, for scoring rock maps (sharp/fleet/nodes/rock_map.py); no Unreal needed:
  tools/rocks_truth.py [OUT.npz=runs/rocks_<level>.npz] [LEVEL=Lunar_Terrain_Raph]        (numpy, scipy)
Terrain Studio placed the level's rocks as instances of seven meshes (input_rocks/*.gltf). Their transforms are read from the
level file. Frame: GNC's world, (-x, y, z) of Unreal in m, as /odom; a robot's own map is that minus its start position
("world origin at Unreal" in its log, not turned).
One row per rock: cent (x, y; middle of the outline), hull_n points of hull_xy (convex outline of what is above the ground),
zmin, zmax (the mesh, a fifth of which is buried), ground_z (terrain at the rock before it was placed), proto (mesh 0-6)."""
import glob
import json
import os
import sys

import numpy as np
from scipy.spatial import ConvexHull

ENV = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
SINK, MIN_RADIUS = 0.2, 0.30     # Terrain Studio: SINK_FRACTION; the smallest rock it plans [m]
TYPES = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}


def mesh(path):
    """Vertices [cm, Unreal's axes] and triangles of the first mesh (LOD0) of a glTF file."""
    d = json.load(open(path))
    raw = [open(os.path.join(os.path.dirname(path), b['uri']), 'rb').read() for b in d['buffers']]

    def read(i, n):
        a = d['accessors'][i]
        v, t = d['bufferViews'][a['bufferView']], np.dtype(TYPES[a['componentType']])
        return np.ndarray((a['count'], n), t, raw[v['buffer']], v.get('byteOffset', 0) + a.get('byteOffset', 0),
                          (v.get('byteStride', t.itemsize * n), t.itemsize))

    points, faces, k = [], [], 0
    for p in d['meshes'][next(n['mesh'] for n in d['nodes'] if 'mesh' in n)]['primitives']:
        points.append(read(p['attributes']['POSITION'], 3).astype(float))
        faces.append(read(p['indices'], 1).astype(int).reshape(-1, 3) + k)
        k += len(points[-1])
    return np.concatenate(points)[:, [0, 2, 1]] * 100.0, np.concatenate(faces)


def instances(path):
    """Every array of instance transforms (4 x 4, row vectors, cm) in a level file, in its order: int32 128, int32 count, matrices."""
    b, out, at = open(path, 'rb').read(), [], 0
    while (at := b.find(b'\x80\0\0\0', at)) >= 0:
        n = int.from_bytes(b[at + 4:at + 8], 'little')
        if 100 < n < 1_000_000 and at + 8 + 128 * n <= len(b):
            m = np.frombuffer(b, '<f8', 16 * n, at + 8).reshape(-1, 4, 4)
            if np.isfinite(m).all() and abs(m[:, :3, 3]).max() < 1e-6 and abs(m[:, 3, 3] - 1).max() < 1e-6:
                out.append(m)
                at += 8 + 128 * n
                continue
        at += 1
    return out


def above(points, faces, z):
    """The mesh above the height z: its vertices there and where its edges cross z."""
    a, b = points[faces[:, [0, 1, 2]].ravel()], points[faces[:, [1, 2, 0]].ravel()]
    k = (a[:, 2] > z) != (b[:, 2] > z)
    a, b = a[k], b[k]
    return np.concatenate([points[points[:, 2] > z], a + (b - a) * ((z - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None]])


def main(out=None, level='Lunar_Terrain_Raph'):
    files = sorted(glob.glob(os.path.join(ENV, 'thirdparty/Unreal-Moon-Terrain-Generation/input_rocks/*/*.gltf')))
    fields = instances(os.path.join(ENV, 'thirdparty/MARE-Lunar-Simulator/Content', level + '.umap'))
    if not files or len(files) != len(fields):
        sys.exit('%d rock meshes, but %d instance arrays in the level' % (len(files), len(fields)))
    cent, hulls, rows = [], [], []
    for k, (path, field) in enumerate(zip(files, fields)):
        p, f = mesh(path)
        low, high = p[:, 2].min(), p[:, 2].max()
        smallest = np.ptp(p[:, :2], axis=0).max() / 2 * np.linalg.norm(field[:, 0, :3], axis=1).min() / 100
        if abs(smallest - MIN_RADIUS) > 0.01:
            sys.exit('%s: smallest radius %.3f m, not %.2f: this array belongs to another mesh' % (path, smallest, MIN_RADIUS))
        q = above(p, f, low + SINK * (high - low))[:, :2]
        q = q[ConvexHull(q).vertices]
        for m in field:
            h = (q @ m[:2, :2] + m[3, :2]) / 100 * [-1, 1]
            hulls.append(h)
            cent.append((h.min(0) + h.max(0)) / 2)
            rows.append([(m[3, 2] + z * m[2, 2]) / 100 for z in (low, high, low + SINK * (high - low))] + [k])
    rows = np.array(rows)
    out = out or os.path.join(ENV, 'runs', 'rocks_%s.npz' % level)
    np.savez_compressed(out, cent=np.array(cent), hull_xy=np.concatenate(hulls), hull_n=np.array([len(h) for h in hulls]), zmin=rows[:, 0],
                        zmax=rows[:, 1], ground_z=rows[:, 2], proto=rows[:, 3].astype(np.int32))
    h = rows[:, 1] - rows[:, 2]
    print('%s: %d rocks, %d of them at least 0.25 m above the ground, highest %.1f m' % (out, len(h), (h >= 0.25).sum(), h.max()))


if __name__ == '__main__':
    main(*sys.argv[1:])
