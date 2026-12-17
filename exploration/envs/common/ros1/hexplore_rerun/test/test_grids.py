"""Grid maps and point clouds as arrays (hexplore_rerun.grids)."""
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from hexplore_rerun import grids  # noqa: E402


def test_layer_matrix_is_column_major():
    # 2 rows (x) x 3 columns (y), written column by column as grid_map does
    data = [0, 1, 10, 11, 20, 21]
    m = grids.layer_matrix(data, [3, 2])
    assert m.shape == (2, 3) and m[1, 2] == 21 and m[0, 1] == 10


def test_grid_cells_positions_and_circular_buffer():
    layer = np.arange(4, dtype=float).reshape(2, 2)
    xy, values = grids.grid_cells(1.0, 2.0, 2.0, (10.0, 20.0), (0, 0), layer)
    # cell (0, 0) at the +x/+y corner
    assert np.allclose(xy[0], [10.5, 20.5]) and values[0] == 0
    assert np.allclose(xy[3], [9.5, 19.5]) and values[3] == 3
    # buffer starting at (1, 0): storage row 1 is the first row of the map
    xy, values = grids.grid_cells(1.0, 2.0, 2.0, (10.0, 20.0), (1, 0), layer)
    assert np.allclose(xy[2], [10.5, 20.5]) and values[2] == 2


def test_classify_cute_cost_and_art_probability():
    cost = [0.0, 0.3, 0.35, 0.4, 0.9, float('nan')]
    assert grids.classify(cost, 'cute').tolist() == [0, 0, 1, 1, 2, -1]
    prob = [1.0, 0.7, 0.5, 0.2, float('nan')]
    assert grids.classify(prob, 'art').tolist() == [0, 0, 1, 2, -1]
    try:
        grids.classify(cost, 'other')
    except ValueError:
        return
    raise AssertionError('unknown kind accepted')


def test_voxel_downsample_and_voxel_set():
    points = np.array([[0.1, 0.1, 0.1], [0.2, 0.2, 0.2], [1.1, 0, 0], [np.nan, 0, 0]])
    out = grids.voxel_downsample(points, 1.0)
    assert len(out) == 2 and np.allclose(sorted(out.tolist())[0], [0.15, 0.15, 0.15])
    voxels = grids.VoxelSet(1.0)
    first = voxels.new(points)
    assert len(first) == 2 and np.allclose(sorted(first.tolist())[0], [0.5, 0.5, 0.5])
    assert len(voxels.new(points[:2])) == 0
    assert len(voxels.new([[5.0, 5.0, 5.0], [0.3, 0.3, 0.3]])) == 1


def test_cloud_xyz_reads_float_fields_at_their_offsets():
    # x, y, z float32 at 0, 4, 8, an intensity at 12, point step 16
    rows = [(1.0, 2.0, 3.0, 9.0), (4.0, 5.0, 6.0, 9.0), (float('nan'), 0.0, 0.0, 9.0)]
    data = b''.join(struct.pack('<4f', *r) for r in rows)
    fields = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7)]
    xyz = grids.cloud_xyz(fields, 16, data, 3)
    assert xyz.tolist() == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]
    assert grids.cloud_xyz([('x', 0, 7)], 16, data, 3).shape == (0, 3)


def test_height_map_highest_point_near_a_place():
    vertices = [[0.2, 0.2, 1.0], [5.5, 0.5, 12.0], [9.9, 9.9, 3.0], [0.4, 0.6, 2.0]]
    heights = grids.HeightMap(vertices, cell=1.0)
    assert heights.highest_near(0.5, 0.5, 0.4) == 2.0
    assert heights.highest_near(4.0, 0.5, 2.0) == 12.0
    assert heights.highest_near(9.5, 9.5, 0.2) == 3.0
    assert heights.highest_near(50.0, 50.0, 1.0) == -np.inf
