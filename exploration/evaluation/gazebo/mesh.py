"""The triangles of a scene's mesh (Collada, .dae) in world coordinates, with the libraries of the exploration image only.

Read: geometries made of <triangles> with a float POSITION source, placed by the <matrix> of their nodes. Anything else in the file that would put
a surface into the scene (polygons, other kinds of placing, a unit other than the metre, an axis other than Z up) raises Unreadable, so that
nothing is left out in silence."""
import os
import xml.etree.ElementTree as ET

import numpy as np

AEDE = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'thirdparty', 'aede', 'src', 'vehicle_simulator', 'mesh'))
PLACE = {'campus': (0, 0, 1.), 'mine': (-2., 0, -1.)}      # of the mesh in the world file


class Unreadable(Exception):
    pass


def default_file(scene):
    """campus: fetched by setup_workspace.sh; mine: by fetch_assets.sh mine. None: no mesh is known for the scene"""
    if scene == 'campus':
        return os.path.join(AEDE, 'campus', 'meshes', 'campus.dae')
    if scene == 'mine':
        return os.path.join(os.environ.get('SKID_ASSETS_DIR', '/opt/skid_assets'), 'gazebo_maps', 'large_mine_abandoned', 'lc_mine', 'untitled2.dae')
    return None


def _tag(e):
    return e.tag.rsplit('}', 1)[-1]


def _kids(e, name):
    return [k for k in e if _tag(k) == name]


def _numbers(text, kind):
    return np.array((text or '').split(), dtype=kind)


def _geometry(g):
    """vertices of the triangles of one <geometry>: (n, 3, 3)"""
    out = []
    for mesh in g:
        if _tag(mesh) == 'extra':
            continue
        if _tag(mesh) != 'mesh':
            raise Unreadable('a geometry that is no mesh: ' + _tag(mesh))
        floats = {}
        for s in _kids(mesh, 'source'):
            for a in _kids(s, 'float_array'):
                floats['#' + s.get('id')] = _numbers(a.text, float)
        where = {}
        for v in _kids(mesh, 'vertices'):
            where['#' + v.get('id')] = next(i.get('source') for i in _kids(v, 'input') if i.get('semantic') == 'POSITION')
        for part in mesh:
            name = _tag(part)
            if name in ('polylist', 'polygons', 'trifans', 'tristrips'):
                raise Unreadable('surfaces given as ' + name)
            if name != 'triangles':
                continue
            inputs = _kids(part, 'input')
            step = 1 + max(int(i.get('offset')) for i in inputs)
            vertex = next(i for i in inputs if i.get('semantic') == 'VERTEX')
            index = np.concatenate([_numbers(p.text, np.int64) for p in _kids(part, 'p')] or [np.zeros(0, np.int64)])
            points = floats[where[vertex.get('source')]].reshape(-1, 3)
            out.append(points[index[int(vertex.get('offset'))::step]].reshape(-1, 3, 3))
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def _place(node, above, shapes, out):
    T = above
    for k in node:
        name = _tag(k)
        if name == 'matrix':
            T = T @ _numbers(k.text, float).reshape(4, 4)
        elif name in ('translate', 'rotate', 'scale', 'lookat', 'skew', 'instance_controller', 'instance_node'):
            raise Unreadable('a node placed or filled by ' + name)
    for k in node:
        if _tag(k) == 'instance_geometry':
            X = shapes[k.get('url')]
            out.append(X @ T[:3, :3].T + T[:3, 3])
        elif _tag(k) == 'node':
            _place(k, T, shapes, out)


def read(path):
    """(n, 3, 3), as placed by the file itself"""
    shapes, out = {}, []
    for _, e in ET.iterparse(path):
        name = _tag(e)
        if name == 'unit' and float(e.get('meter', 1)) != 1 or name == 'up_axis' and e.text.strip() != 'Z_UP':
            raise Unreadable('%s %s' % (name, e.get('meter') or e.text))
        if name == 'geometry':
            shapes['#' + e.get('id')] = _geometry(e)
            e.clear()
        elif name == 'visual_scene':
            for node in _kids(e, 'node'):
                _place(node, np.eye(4), shapes, out)
    if not out:
        raise Unreadable('no triangles')
    return np.concatenate(out)


def triangles(path, scene):
    return read(path) + np.array(PLACE[scene])
