"""Simulation geofence (SKID_SCENE_FENCE): geometry of scene_fence.py, the scene file and the launch wiring.
Needs no ROS and no build."""
import math
import os
import random
import re
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
ENVS = os.path.join(PKG, '..', '..', 'envs')
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import scene_fence  # noqa: E402

SCENE = os.path.join(ENVS, 'gazebo', 'campus', 'ros1')
FENCE = yaml.safe_load(open(os.path.join(SCENE, 'config', 'scene_fence.yaml')))
KEEP_IN = [tuple(p) for p in FENCE['keep_in']]
# the spawn poses campus_three.launch gives its robots (x, y, yaw)
SPAWNS = {'robot1': (-20.0, -27.0, 0.0), 'robot2': (-45.975974, -1.004346, 3.052871), 'robot3': (5.756645, -1.666221, -2.825170)}
FOUR = yaml.safe_load(open(os.path.join(PKG, 'config', 'fleets', 'heterogeneous_four_campus.yaml')))
SPAWNS['robot4'] = tuple(float(FOUR['SKID_R4_' + k]) for k in ('X', 'Y', 'YAW'))   # no default in the launch file


def launch_text(name):
    folder = os.path.join(SCENE, 'launch') if name == 'campus_three.launch' else os.path.join(PKG, 'launch', 'include')
    return open(os.path.join(folder, name)).read()


def test_scene_polygon_is_convex_inside_the_mesh_outline_by_the_margin():
    outline = [tuple(p) for p in FENCE['outline']]
    assert scene_fence.is_convex_ccw(KEEP_IN) and scene_fence.is_convex_ccw(outline)
    for p in KEEP_IN:      # 10 m inside the outline, up to the rounding of the vertices to 1 m
        assert scene_fence.inside(outline, p, tol=FENCE['margin_m'] - 1.0)
    # the mesh ends at x = 131.9: the fence's east side is 10 m before it
    assert max(x for x, _ in KEEP_IN) == pytest.approx(131.9 - 10.0, abs=1.0)


def test_spawn_points_are_inside():
    for spawn in SPAWNS.values():
        assert scene_fence.inside(KEEP_IN, spawn[:2], tol=20.0)


def test_launch_spawn_defaults_are_the_ones_tested():
    text = launch_text('campus_three.launch')
    for n, (x, y, yaw) in ((1, SPAWNS['robot1']), (2, SPAWNS['robot2']), (3, SPAWNS['robot3'])):
        for key, value in (('X', x), ('Y', y), ('YAW', yaw)):
            found = re.search(r'optenv SKID_R%d_%s ([-0-9.]+)\)' % (n, key), text)
            assert found and float(found.group(1)) == pytest.approx(value)


def test_world_to_own_is_the_inverse_of_the_spawn_pose():
    x, y, yaw = SPAWNS['robot3']
    assert scene_fence.world_to_own((x, y), (x, y, yaw)) == pytest.approx((0.0, 0.0))
    ahead = (x + 5.0 * math.cos(yaw), y + 5.0 * math.sin(yaw))        # 5 m along the spawn heading
    assert scene_fence.world_to_own(ahead, (x, y, yaw)) == pytest.approx((5.0, 0.0))
    left = (x - 3.0 * math.sin(yaw), y + 3.0 * math.cos(yaw))         # 3 m to the left of it
    assert scene_fence.world_to_own(left, (x, y, yaw)) == pytest.approx((0.0, 3.0))


@pytest.mark.parametrize('robot', sorted(SPAWNS))
def test_areas_cover_exactly_the_outside(robot):
    """In the robot's own frame: a point is in one of the areas exactly when it is outside the keep-in polygon
    (checked within 250 m of the scene; the areas are 500 m deep)."""
    spawn = SPAWNS[robot]
    areas = scene_fence.fence_areas(KEEP_IN, spawn, 500.0)
    assert len(areas) == len(KEEP_IN)
    areas = [a if scene_fence.is_convex_ccw(a) else a[::-1] for a in areas]
    assert all(scene_fence.is_convex_ccw(a) for a in areas)
    rng = random.Random(7)
    for _ in range(20000):
        world = (rng.uniform(-460.0, 380.0), rng.uniform(-420.0, 390.0))
        own = scene_fence.world_to_own(world, spawn)
        in_area = any(scene_fence.inside(a, own) for a in areas)
        if scene_fence.inside(KEEP_IN, world, tol=1e-6):
            assert not in_area, world
        elif not scene_fence.inside(KEEP_IN, world, tol=-1e-6):
            assert in_area, world


def test_the_east_edge_is_closed_for_the_drone():
    """The drone left the mesh to the east (mesh edge x = 131.9). With the fence, everything east of x = 120 .. 122 is in an area."""
    spawn = SPAWNS['robot3']
    areas = [a if scene_fence.is_convex_ccw(a) else a[::-1] for a in scene_fence.fence_areas(KEEP_IN, spawn, 500.0)]
    for x, expected in ((119.0, False), (123.0, True), (131.9, True), (220.0, True)):
        own = scene_fence.world_to_own((x, 0.0), spawn)
        assert any(scene_fence.inside(a, own) for a in areas) is expected


def test_bad_input_is_refused():
    with pytest.raises(ValueError):
        scene_fence.outside_rectangles(KEEP_IN[::-1], 500.0)             # clockwise
    with pytest.raises(ValueError):
        scene_fence.outside_rectangles(KEEP_IN, 0.0)
    with pytest.raises(ValueError):
        scene_fence.fence_areas(KEEP_IN, (200.0, 0.0, 0.0), 500.0)       # spawned outside the fence


def test_node_reads_no_topic_and_publishes_only_the_planner_input():
    source = open(os.path.join(PKG, 'scripts', 'scene_fence.py')).read()
    assert 'Subscriber' not in source and 'tf' not in re.findall(r'^\s*(?:import|from)\s+(\w+)', source, re.M)
    assert re.findall(r"rospy\.Publisher\('([^']+)'", source) == ['gbplanner/untraversable_polygon']


def test_launch_wiring_is_behind_the_switch():
    root = ET.parse(os.path.join(SCENE, 'launch', 'campus_three.launch')).getroot()
    nodes = [n for n in root.iter('node') if n.get('type') == 'scene_fence.py']
    assert sorted(n.get('ns') for n in nodes) == ['robot1', 'robot2', 'robot3', 'robot4']
    groups = [g for g in root.iter('group') if any(n in list(g) for n in nodes)]
    assert len(groups) == 1 and groups[0].get('if') == '$(arg scene_fence)'
    arg = [a for a in root.iter('arg') if a.get('name') == 'scene_fence'][0]
    assert arg.get('value') == "$(eval optenv('SKID_SCENE_FENCE', 'off') == 'on')"
    for node in nodes:
        n = node.get('ns')[-1]
        params = {p.get('name'): p.get('value') for p in node.iter('param')}
        if n == '4':
            assert node.get('if') == '$(arg run4)'
            assert params == {'spawn_x': '$(env SKID_R4_X)', 'spawn_y': '$(env SKID_R4_Y)',
                              'spawn_yaw': '$(env SKID_R4_YAW)', 'frame': 'robot4/map'}
            continue
        assert params == {'spawn_x': '$(arg robot%s_x)' % n, 'spawn_y': '$(arg robot%s_y)' % n,
                          'spawn_yaw': '$(arg robot%s_yaw)' % n, 'frame': 'robot%s/map' % n}
    # the planners: the geofence check is switched on only by the same variable (or, as before, by SKID_NAV=art)
    for name in ('gbplanner.launch', 'gbplanner_aerial.launch'):
        root = ET.parse(os.path.join(PKG, 'launch', 'include', name)).getroot()
        conditions = [p.get('if') for p in root.iter('param') if p.get('name') == 'PlanningParams/geofence_checking_enable']
        assert conditions and all(c == '$(arg art)' or "optenv('SKID_SCENE_FENCE', 'off') == 'on'" in c for c in conditions)


def test_nothing_else_uses_the_fence():
    """Simulator knowledge stays with the planners: no other package names the fence or its option. The one exception, the
    region agreement (coop_node), has a switch of its own: test_region_fence_only_with_its_own_switch."""
    allowed = {os.path.normpath(os.path.join(PKG, p)) for p in (
        'scripts/scene_fence.py', 'test/test_scene_fence.py', 'test/test_fleet_four.py', 'launch/include/gbplanner.launch',
        'launch/include/gbplanner_aerial.launch', 'CMakeLists.txt')}
    allowed |= {os.path.normpath(os.path.join(SCENE, p)) for p in ('launch/campus_three.launch', 'config/scene_fence.yaml', 'CMakeLists.txt')}
    allowed |= {os.path.normpath(os.path.join(ENVS, 'hercules', 'ros1', p)) for p in ('launch/hercules_three.launch', 'config/fence_city.yaml')}
    allowed.add(os.path.normpath(os.path.join(PKG, '..', 'skid_coop', 'src', 'coop_node.cpp')))
    repo = os.path.normpath(os.path.join(ENVS, '..', '..'))
    allowed.add(os.path.join(repo, 'core', 'include', 'skid_slam', 'coop', 'params.hpp'))
    hits = []
    for top in ('core', 'ros1', 'ros2', 'exploration/envs', 'exploration/ros1', 'exploration/common'):
        for folder, dirs, files in os.walk(os.path.join(repo, top)):
            dirs[:] = [d for d in dirs if d not in ('.git', '__pycache__', 'thirdparty', 'generated')]
            for name in files:
                path = os.path.normpath(os.path.join(folder, name))
                if path in allowed or not name.endswith(('.py', '.cpp', '.hpp', '.h', '.launch', '.yaml', '.xml', '.txt')):
                    continue
                try:
                    text = open(path, errors='ignore').read()
                except OSError:
                    continue
                if 'scene_fence' in text or 'SKID_SCENE_FENCE' in text:
                    hits.append(os.path.relpath(path, repo))
    assert hits == []


def test_region_fence_only_with_its_own_switch():
    """coop_node gets the area only from the group of SKID_COOP_REGION_FENCE=on: with SKID_SCENE_FENCE alone the regions stay
    as they are."""
    root = ET.parse(os.path.join(ENVS, 'hercules', 'ros1', 'launch', 'hercules_three.launch')).getroot()
    groups = [g for g in root.iter('group') if any('coop_node' in (p.get('ns') or '') for p in g.findall('rosparam'))]
    assert len(groups) == 1 and groups[0].get('if') == "$(eval optenv('SKID_COOP_REGION_FENCE', 'off') == 'on')"
    assert [p.get('ns') for p in groups[0].findall('rosparam')] == ['/robot%d/coop_node' % n for n in (1, 2, 3)]
    named = [p for p in root.iter('param') if '/coop_node/fence_' in (p.get('name') or '')]
    assert len(named) == 9 and all(p in groups[0].findall('param') for p in named)


def test_robot4s_way_to_the_anchor_is_far_from_the_fence():
    """The added robot's start, the anchor and the straight line between them: more than 60 m inside every edge."""
    x, y, _ = SPAWNS['robot4']
    for k in range(11):
        p = (x + k / 10.0 * (4.0 - x), y + k / 10.0 * (-12.0 - y))
        assert scene_fence.inside(KEEP_IN, p, tol=60.0), p


# ---- city (HERCULES): a border with dents that a drone can fly over ------------------------------------------
CITY = yaml.safe_load(open(os.path.join(ENVS, 'hercules', 'ros1', 'config', 'fence_city.yaml')))
CITY_DRONE = (5.5, 30.5, 3.141593)


def _in_simple(polygon, p):
    odd = False
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        if (ay > p[1]) != (by > p[1]) and p[0] < ax + (p[1] - ay) / (by - ay) * (bx - ax):
            odd = not odd
    return odd


def _edge_distance(polygon, p):
    best = 1e9
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        l2 = (bx - ax) ** 2 + (by - ay) ** 2
        t = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / l2)) if l2 else 0.0
        best = min(best, math.hypot(p[0] - ax - t * (bx - ax), p[1] - ay - t * (by - ay)))
    return best


def test_city_allows_nothing_nearer_to_the_border_than_the_margin():
    areas = scene_fence.fence_areas(CITY['keep_in'], CITY_DRONE, 300.0, CITY['keep_out'])
    border = [tuple(p) for p in CITY['fence_area']]
    rng, allowed = random.Random(1), 0
    for _ in range(20000):
        p = (rng.uniform(-300, 100), rng.uniform(-130, 190))
        own = scene_fence.world_to_own(p, CITY_DRONE)
        if any(scene_fence.inside(a if scene_fence.is_convex_ccw(a) else a[::-1], own) for a in areas):
            continue
        allowed += 1
        assert _in_simple(border, p) and _edge_distance(border, p) >= CITY['margin_m'] - 0.05, p
    assert allowed > 3000


def test_city_refuses_a_start_in_a_dent():
    x = sum(p[0] for p in CITY['keep_out'][0]) / len(CITY['keep_out'][0])
    y = sum(p[1] for p in CITY['keep_out'][0]) / len(CITY['keep_out'][0])
    with pytest.raises(ValueError):
        scene_fence.fence_areas(CITY['keep_in'], (x, y, 0.0), 300.0, CITY['keep_out'])
