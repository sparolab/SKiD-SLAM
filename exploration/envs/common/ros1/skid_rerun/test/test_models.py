"""URDF parsing and the mesh cache (skid_rerun.models)."""
import os
import shutil
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from skid_rerun import models  # noqa: E402

URDF = """<robot name="quad">
  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
  <link name="base"><visual><origin xyz="0 0 0.1"/><geometry><mesh filename="package://quad/meshes/base.dae"
    scale="0.001 0.001 0.001"/></geometry><material name="grey"/></visual></link>
  <link name="hip"><visual><geometry><box size="0.1 0.2 0.3"/></geometry></visual></link>
  <link name="thigh"><visual><geometry><cylinder radius="0.05" length="0.3"/></geometry></visual></link>
  <link name="lidar"/>
  <joint name="hip_joint" type="revolute"><parent link="base"/><child link="hip"/>
    <origin xyz="0.3 0.1 0" rpy="0 0 1.5707963"/></joint>
  <joint name="knee" type="revolute"><parent link="hip"/><child link="thigh"/></joint>
  <joint name="lidar_mount" type="fixed"><parent link="base"/><child link="lidar"/></joint>
</robot>"""


def test_urdf_tree_and_visuals():
    robot = models.Robot(URDF)
    assert robot.root == 'base'
    assert robot.chain('thigh') == ['base', 'hip', 'thigh']
    assert robot.entity_path('thigh') == 'hip/thigh' and robot.entity_path('base') == ''
    kinds = [(v.link, v.kind) for v in robot.visuals]
    assert kinds == [('base', 'mesh'), ('hip', 'box'), ('thigh', 'cylinder')]
    base = robot.visuals[0]
    assert base.mesh == 'package://quad/meshes/base.dae' and base.scale == (0.001, 0.001, 0.001)
    assert base.color == [0.5, 0.5, 0.5, 1.0] and np.allclose(base.origin[0], [0, 0, 0.1])
    hip_joint = robot.parent_joint['hip']
    assert hip_joint.kind == 'revolute' and np.allclose(hip_joint.origin[0], [0.3, 0.1, 0])
    assert [j.kind for j in robot.joints] == ['revolute', 'revolute', 'fixed']


def test_urdf_needs_one_root():
    try:
        models.Robot('<robot name="x"><link name="a"/><link name="b"/></robot>')
    except ValueError:
        return
    raise AssertionError('two roots accepted')


def test_resolve_uri():
    assert models.resolve_uri('package://quad/meshes/base.dae', lambda p: '/pkgs/' + p) == \
        '/pkgs/quad/meshes/base.dae'
    assert models.resolve_uri('file:///abs/m.stl', None) == '/abs/m.stl'
    assert models.resolve_uri('/abs/m.stl', None) == '/abs/m.stl'


def test_mesh_cache_converts_once_and_again_after_a_change():
    root = tempfile.mkdtemp()
    try:
        source = os.path.join(root, 'part.dae')
        with open(source, 'w') as f:
            f.write('first')
        calls = []

        def convert(src, dst, scale):
            calls.append((src, scale))
            with open(dst, 'w') as f:
                f.write('glb of ' + open(src).read())

        cache = models.MeshCache(os.path.join(root, 'cache'), convert)
        first = cache.glb(source, (0.001, 0.001, 0.001))
        assert first.endswith('.glb') and os.path.basename(first).startswith('part_')
        assert open(first).read() == 'glb of first'
        assert cache.glb(source, (0.001, 0.001, 0.001)) == first and len(calls) == 1
        # another scale is another entry
        assert cache.glb(source) != first and len(calls) == 2
        # a new cache object on the same directory reuses the files (another run)
        assert models.MeshCache(cache.directory, convert).glb(source, (0.001, 0.001, 0.001)) == first
        assert len(calls) == 2
        # a changed source is converted again
        with open(source, 'w') as f:
            f.write('second, longer')
        changed = cache.glb(source, (0.001, 0.001, 0.001))
        assert changed != first and open(changed).read() == 'glb of second, longer' and len(calls) == 3
        # the key does not depend on the directory (the same file is mounted elsewhere in a container)
        other = os.path.join(root, 'elsewhere')
        os.makedirs(other)
        shutil.copy2(source, os.path.join(other, 'part.dae'))
        assert cache.glb(os.path.join(other, 'part.dae'), (0.001, 0.001, 0.001)) == changed and len(calls) == 3
        # a .glb at scale 1 is used as it is; no partial files are left
        glb = os.path.join(root, 'ready.glb')
        open(glb, 'w').close()
        assert cache.glb(glb) == glb and len(calls) == 3
        assert not [n for n in os.listdir(cache.directory) if '.part' in n]
    finally:
        shutil.rmtree(root)


def test_failed_conversion_leaves_no_cache_entry():
    root = tempfile.mkdtemp()
    try:
        source = os.path.join(root, 'bad.dae')
        open(source, 'w').close()

        def convert(src, dst, scale):
            open(dst, 'w').close()
            raise RuntimeError('broken mesh')

        cache = models.MeshCache(os.path.join(root, 'cache'), convert)
        try:
            cache.glb(source)
        except RuntimeError:
            pass
        assert not [n for n in os.listdir(cache.directory) if n.endswith('.glb')]
    finally:
        shutil.rmtree(root)


def test_cluster_vertices_merges_close_vertices_and_drops_collapsed_faces():
    vertices = np.array([[0, 0, 0], [0.01, 0, 0], [1, 0, 0], [0, 1, 0], [1.01, 1.0, 0]], dtype=float)
    faces = np.array([[0, 2, 3], [1, 2, 3], [0, 1, 2], [2, 4, 3]])
    merged, out = models.cluster_vertices(vertices, faces, 0.5)
    assert len(merged) == 4
    # [0, 2, 3] and [1, 2, 3] become one face, [0, 1, 2] collapses
    assert len(out) == 2
    assert np.isclose(merged, [0.005, 0, 0]).all(axis=1).any()


def test_cut_ceiling_keeps_floor_and_lower_walls():
    # a 4 x 4 m room, 5 m high, faces pointing inwards, the floor rising by 1 m along x
    lo = [[0, 0, 0], [4, 0, 1], [4, 4, 1], [0, 4, 0]]
    hi = [[0, 0, 5], [4, 0, 6], [4, 4, 6], [0, 4, 5]]
    wall_low = [[0, 0, 0], [0, 1, 0], [0, 0, 1]]     # up to 1 m
    wall_high = [[0, 2, 4], [0, 3, 4], [0, 2, 5]]    # 4 m above the floor
    vertices = np.array(lo + hi + wall_low + wall_high, dtype=float)
    floor, ceiling = [[0, 1, 2], [0, 2, 3]], [[4, 6, 5], [4, 7, 6]]
    faces = np.array(floor + ceiling + [[8, 9, 10], [11, 12, 13]])
    # the room's floor has vertices only in its corners: 4 m cells
    out = models.cut_ceiling(vertices, faces, 2.5, cell=4.0)
    assert out.tolist() == floor + [[8, 9, 10]]
