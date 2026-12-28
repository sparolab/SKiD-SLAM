"""Robot and scene models for the viewer: URDF parsing, mesh conversion to .glb with a cache (no ROS, no Rerun).

Rerun shows .glb/.gltf/.obj/.stl, not COLLADA (.dae). Each mesh a URDF names is converted once with trimesh to
a .glb in the cache directory; the cache entry is keyed by the source file's name, size and modification time
and the scale, so a changed source is converted again and an unchanged one never.
"""
import hashlib
import os
import xml.etree.ElementTree as ElementTree

import numpy as np

from .frames import quat_from_rpy

CACHE_VERSION = 'skid_rerun-mesh-2'


def _origin(element):
    origin = element.find('origin') if element is not None else None
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if origin is not None:
        xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    return (np.array(xyz), quat_from_rpy(*rpy))


class Visual:
    def __init__(self, link, origin, kind, mesh=None, scale=(1.0, 1.0, 1.0), size=None, color=None):
        self.link, self.origin, self.kind = link, origin, kind
        self.mesh, self.scale, self.size, self.color = mesh, tuple(scale), size, color


class Joint:
    def __init__(self, name, kind, parent, child, origin):
        self.name, self.kind, self.parent, self.child, self.origin = name, kind, parent, child, origin


class Robot:
    """Links, joints and visuals of a URDF."""

    def __init__(self, urdf_text):
        root = ElementTree.fromstring(urdf_text)
        materials = {}
        for m in root.findall('material'):
            c = m.find('color')
            if c is not None and m.get('name'):
                materials[m.get('name')] = [float(v) for v in c.get('rgba').split()]
        self.links = [l.get('name') for l in root.findall('link')]
        self.joints = []
        for j in root.findall('joint'):
            self.joints.append(Joint(j.get('name'), j.get('type'), j.find('parent').get('link'),
                                     j.find('child').get('link'), _origin(j)))
        children = {j.child for j in self.joints}
        roots = [l for l in self.links if l not in children]
        if len(roots) != 1:
            raise ValueError('URDF must have one root link, has %s' % roots)
        self.root = roots[0]
        self.parent_joint = {j.child: j for j in self.joints}
        self.visuals = []
        for link in root.findall('link'):
            for v in link.findall('visual'):
                geometry = v.find('geometry')
                if geometry is None or len(geometry) == 0:
                    continue
                g = geometry[0]
                color = None
                material = v.find('material')
                if material is not None:
                    c = material.find('color')
                    color = [float(x) for x in c.get('rgba').split()] if c is not None else \
                        materials.get(material.get('name'))
                origin = _origin(v)
                if g.tag == 'mesh':
                    scale = [float(s) for s in g.get('scale', '1 1 1').split()]
                    self.visuals.append(Visual(link.get('name'), origin, 'mesh', mesh=g.get('filename'),
                                               scale=scale, color=color))
                elif g.tag == 'box':
                    self.visuals.append(Visual(link.get('name'), origin, 'box',
                                               size=[float(s) for s in g.get('size').split()], color=color))
                elif g.tag == 'cylinder':
                    self.visuals.append(Visual(link.get('name'), origin, 'cylinder',
                                               size=[float(g.get('radius')), float(g.get('length'))], color=color))
                elif g.tag == 'sphere':
                    self.visuals.append(Visual(link.get('name'), origin, 'sphere',
                                               size=[float(g.get('radius'))], color=color))

    def chain(self, link):
        """Links from the root to `link`, both included."""
        out = [link]
        while out[-1] in self.parent_joint:
            out.append(self.parent_joint[out[-1]].parent)
        return out[::-1]

    def entity_path(self, link):
        """Entity path of a link below the model entity: the kinematic chain, root excluded."""
        return '/'.join(self.chain(link)[1:])


def resolve_uri(uri, package_path):
    """package://pkg/rel or file:///abs -> absolute path. package_path(pkg) gives a package's directory."""
    if uri.startswith('package://'):
        package, _, rel = uri[len('package://'):].partition('/')
        return os.path.join(package_path(package), rel)
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return uri


def cache_key(path, scale=(1.0, 1.0, 1.0), extra=''):
    st = os.stat(path)
    # the file name, not the directory: the same file is mounted at other paths in the containers
    text = '%s|%s|%d|%d|%s|%s' % (CACHE_VERSION, os.path.basename(path), st.st_size, st.st_mtime_ns,
                                   ','.join('%g' % s for s in scale), extra)
    return hashlib.sha1(text.encode()).hexdigest()[:20]


class MeshCache:
    """Source mesh -> cached .glb. `convert(src, dst, scale)` writes the .glb (default: trimesh)."""

    def __init__(self, directory, convert=None):
        self.directory = directory
        self.convert = convert or convert_with_trimesh
        os.makedirs(directory, exist_ok=True)

    def glb(self, path, scale=(1.0, 1.0, 1.0), extra=''):
        if os.path.splitext(path)[1].lower() == '.glb' and tuple(scale) == (1.0, 1.0, 1.0):
            return path
        name = '%s_%s.glb' % (os.path.splitext(os.path.basename(path))[0], cache_key(path, scale, extra))
        out = os.path.join(self.directory, name)
        if not os.path.exists(out):
            partial = out + '.part%d' % os.getpid()
            self.convert(path, partial, scale)
            os.replace(partial, out)  # whole files only: another process may read the cache
        return out


def convert_with_trimesh(src, dst, scale=(1.0, 1.0, 1.0)):
    import trimesh
    scene = trimesh.load(src, force='scene')
    if tuple(scale) != (1.0, 1.0, 1.0):
        matrix = np.diag(list(scale) + [1.0])
        scene.apply_transform(matrix)
    data = scene.export(file_type='glb')
    with open(dst, 'wb') as f:
        f.write(data)


def cluster_vertices(vertices, faces, cell):
    """Vertex clustering decimation: vertices merged on a grid of `cell` m, collapsed faces dropped."""
    keys = np.floor(np.asarray(vertices) / cell).astype(np.int64)
    _, first, inverse_index = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    inverse_index = inverse_index.reshape(-1)
    sums = np.zeros((len(first), 3))
    np.add.at(sums, inverse_index, vertices)
    counts = np.bincount(inverse_index, minlength=len(first)).astype(float)
    merged = sums / counts[:, None]
    f = inverse_index[np.asarray(faces)]
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = np.sort(f[keep], axis=1)
    f = np.unique(f, axis=0)
    return merged, f


def cut_ceiling(vertices, faces, height, cell=1.0):
    """Faces without the ceiling of an underground scene: the down-facing ones and those whose centre is more than
    `height` m above the lowest vertex within one `cell` around it are dropped, so that the galleries are open from
    above. For a mesh with one level whose faces point into the free space."""
    v, f = np.asarray(vertices, dtype=float), np.asarray(faces)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    normal, centre = np.cross(b - a, c - a), (a + b + c) / 3.0
    origin = v[:, :2].min(axis=0)
    index = np.floor((v[:, :2] - origin) / cell).astype(int) + 1  # one empty cell around the scene
    low = np.full(index.max(axis=0) + 2, np.inf)
    np.minimum.at(low, (index[:, 0], index[:, 1]), v[:, 2])
    floor = low.copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            floor = np.minimum(floor, np.roll(low, (dx, dy), axis=(0, 1)))
    at = np.floor((centre[:, :2] - origin) / cell).astype(int) + 1
    ceiling = normal[:, 2] < -0.3 * np.linalg.norm(normal, axis=1)
    return f[~ceiling & (centre[:, 2] <= floor[at[:, 0], at[:, 1]] + height)]


def scene_mesh(src, dst, cell=0.25, scale=(1.0, 1.0, 1.0), cut=0.0):
    """A scene mesh (e.g. Gazebo's campus.dae, 400 MB) as one decimated .glb: geometry only, no textures.
    cut > 0: without its ceiling, walls up to `cut` m above the floor (cut_ceiling)."""
    import trimesh
    loaded = trimesh.load(src, force='mesh', process=False)
    vertices = np.asarray(loaded.vertices) * np.asarray(scale)
    faces = np.asarray(loaded.faces)
    if cut > 0.0:
        faces = cut_ceiling(vertices, faces, cut)
        used, faces = np.unique(faces, return_inverse=True)  # the dropped faces' vertices go too
        vertices, faces = vertices[used], faces.reshape(-1, 3)
    vertices, faces = cluster_vertices(vertices, faces, cell)
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)  # no colour: the viewer tints it
    with open(dst, 'wb') as f:
        f.write(mesh.export(file_type='glb'))
