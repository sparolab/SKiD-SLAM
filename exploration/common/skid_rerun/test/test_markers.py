"""GBPlanner MarkerArray conversion and routing into the robot map (skid_rerun.markers)."""
import os
import sys
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from skid_rerun import markers as mk  # noqa: E402


def P(x, y, z):
    return NS(x=x, y=y, z=z)


def C(r, g, b, a=1.0):
    return NS(r=r, g=g, b=b, a=a)


def marker(typ, ns='', pts=(), color=C(1, 0, 0), colors=(), scale=0.2, pos=(0, 0, 0), quat=(0, 0, 0, 1),
           action=mk.ADD, text=''):
    pose = NS(position=P(*pos), orientation=NS(x=quat[0], y=quat[1], z=quat[2], w=quat[3]))
    return NS(type=typ, ns=ns, points=[P(*p) for p in pts], color=color, colors=list(colors),
              scale=NS(x=scale, y=scale, z=scale), pose=pose, action=action, text=text)


def test_line_list_and_strip():
    edges = marker(mk.LINE_LIST, 'edges', [(0, 0, 0), (1, 0, 0), (1, 0, 0), (1, 1, 0), (5, 5, 5)],
                   color=C(0, 1, 0), scale=0.1)
    path = marker(mk.LINE_STRIP, 'best_path', [(0, 0, 0), (1, 0, 0), (2, 0, 0)], scale=0.4)
    out = mk.convert([edges, path])
    assert set(out) == {'edges', 'best_path'}
    e = out['edges']
    assert len(e.strips) == 2 and np.allclose(e.strips[1], [[1, 0, 0], [1, 1, 0]])
    assert list(e.strip_colors[0]) == [0, 255, 0, 255] and e.strip_radii == [0.05, 0.05]
    assert len(out['best_path'].strips) == 1 and out['best_path'].strip_radii == [0.2]


def test_points_pose_and_per_point_colours():
    # SPHERE_LIST at a pose turned 90 deg about z, offset (10, 0, 0): (1, 0, 0) -> (10, 1, 0)
    s = 2 ** -0.5
    m = marker(mk.SPHERE_LIST, 'vertices', [(1, 0, 0), (0, 0, 1)], colors=[C(1, 1, 1), C(0, 0, 1)],
               pos=(10, 0, 0), quat=(0, 0, s, s), scale=0.6)
    out = mk.convert([m])['vertices']
    assert np.allclose(out.points, [[10, 1, 0], [10, 0, 1]])
    assert [list(c) for c in out.point_colors] == [[255, 255, 255, 255], [0, 0, 255, 255]]
    assert out.point_radii == [0.3, 0.3]


def test_text_dropped_deleteall_and_decimation():
    text = marker(mk.TEXT_VIEW_FACING, 'gain', pos=(1, 2, 3), text='12.5')
    assert mk.convert([text]) == {}
    assert mk.convert([marker(mk.LINE_LIST, action=mk.DELETEALL)]) is mk.CLEARED
    # DELETEALL followed by markers: only what follows
    out = mk.convert([marker(mk.LINE_LIST, action=mk.DELETEALL), marker(mk.SPHERE, 'v', pos=(1, 1, 1))])
    assert list(out) == ['v'] and np.allclose(out['v'].points, [[1, 1, 1]])
    many = marker(mk.LINE_LIST, 'edges', [(i, 0, 0) for i in range(2000)])
    assert len(mk.convert([many], max_segments=100)['edges'].strips) == 100


def test_route_frontiers_out_of_the_global_graph():
    graph = [marker(mk.LINE_LIST, 'edges', [(0, 0, 0), (1, 0, 0)]),
             marker(mk.SPHERE_LIST, 'vertices', [(0, 0, 0)]),
             marker(mk.SPHERE_LIST, 'frontier', [(4, 4, 0), (5, 5, 0)], scale=0.7),
             marker(mk.TEXT_VIEW_FACING, 'gain', pos=(4, 4, 0), text='3.2')]
    routed = mk.route('global_graph', mk.convert(graph))
    assert set(routed) == {'planner/global_graph/edges', 'planner/global_graph/vertices', 'frontiers/global_graph'}
    assert np.allclose(routed['frontiers/global_graph'].points, [[4, 4, 0], [5, 5, 0]])
    # the local graph keeps every namespace under planner/
    local = mk.route('local_graph', mk.convert([marker(mk.SPHERE_LIST, 'frontier', [(1, 1, 1)])]))
    assert set(local) == {'planner/local_graph/frontier'}
    assert mk.route('paths/local', mk.CLEARED) is mk.CLEARED
    assert mk.PLANNER_TOPICS['vis/planning_graph'] == 'local_graph'
