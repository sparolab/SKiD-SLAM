"""robot.launch: each robot's TF tree is ONE connected tree <robot>/map -> ... -> its sensor frames (run12_plan item 18).

The tree is built offline, as the running nodes would build it: the URDF from the platform's own robot_description
command (xacro, resolved with roslaunch's substitution code from robot.launch, its parts in include/robot/ and the
platform include),
robot_state_publisher's naming (tf_prefix <robot>; a link named "/x" keeps the name x), plus world_offset_adapter's
one dynamic edge <robot>/map -> base_frame. Checked per platform:
  * no frame has two parents (tf2 keeps only the last parent a frame got, so a second parent cuts the tree);
  * <robot>/map reaches <robot>/velodyne and every other sensor frame of the URDF;
  * the URDF transform base_frame -> <robot>/velodyne equals the adapter's sensor offset, so
    map -> velodyne through the tree is the odometry's sensor pose and not a pose next to it.
SKID_TF_TREE_FIX=on must pass for every platform; off (the behaviour before) is checked to still be the old tree
(Scout fine, ANYmal C 0.25 m off, aerial drone cut off), so the switch is what changes it.

Needs the workspace's packages on ROS_PACKAGE_PATH (xacro, skid_hardware, scout_description, livox_laser_simulation,
husky_description; skid_hardware/generated/anymal_c.urdf); a description that cannot be built fails the test.
No ROS master.

    python3 -m pytest -p no:cacheprovider -s test_robot_tf_tree.py   (in this folder)
"""
import math
import os
import shlex
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

sys.dont_write_bytecode = True
from roslaunch import substitution_args  # noqa: E402
resolve_args = substitution_args.resolve_args

HERE = os.path.dirname(os.path.realpath(__file__))
LAUNCH = os.path.join(HERE, '..', '..', 'launch', 'include', 'robot.launch')
PARTS = '$(find skid_exploration)/launch/include/robot/'   # robot.launch's own parts, read from this checkout
SENSOR_PREFIXES = ('velodyne', 'mid360', 'imu', 'lio_imu', 'livox')
TOL = 1e-3

# platform, robot, lidar_type, aerial
CASES = [
    ('scout', 'robot1', 'os1', False),
    ('anymal_c', 'robot2', 'avia', False),
    ('drone', 'robot3', 'mid360', True),
    ('husky', 'robot1', 'os1', False),
]  # Go1 is not in the fleet (and go1_description is not in the workspace): not checked
RUN_CASES = CASES[:3]  # the runs' fleet: Scout OS1, ANYmal C Avia, aerial drone Mid-360


# ------------------------------------------------------------------ launch resolution
class Env:
    def __init__(self, values):
        self.values, self.saved = values, None

    def __enter__(self):
        self.saved = dict(os.environ)
        for key in [k for k in os.environ if k.startswith('SKID_')]:
            del os.environ[key]
        os.environ.update(self.values)

    def __exit__(self, *exc):
        os.environ.clear()
        os.environ.update(self.saved)


def _resolve(text, args):
    return resolve_args(text, context={'arg': dict(args)})


def _true(text, args):
    value = _resolve(text, args).strip().lower()
    if value not in ('true', 'false', '1', '0'):
        raise ValueError('not a boolean: %r' % value)
    return value in ('true', '1')


def _active(element, args):
    if element.get('if') is not None and not _true(element.get('if'), args):
        return False
    if element.get('unless') is not None and _true(element.get('unless'), args):
        return False
    return True


def _walk(element, args, found):
    """Collects robot_description commands and world_offset_adapter params in the active branches."""
    for child in element:
        if child.tag == 'arg':
            continue
        try:
            if not _active(child, args):
                continue
        except Exception:  # noqa: BLE001 - a condition on an arg we did not resolve: not ours
            continue
        if child.tag == 'param' and child.get('name') == 'robot_description' and child.get('command'):
            found.setdefault('robot_description', _resolve(child.get('command'), args))
        elif child.tag == 'node' and child.get('type') == 'world_offset_adapter':
            for param in child.iter('param'):
                if _active(param, args):
                    found.setdefault('adapter', {})[param.get('name')] = _resolve(param.get('value'), args)
        elif child.tag == 'group':
            _walk(child, args, found)
        elif child.tag == 'include' and child.get('file', '').startswith(PARTS):
            # included with pass_all_args: the part sees every argument of robot.launch
            assert child.get('pass_all_args') == 'true'
            _walk_file(os.path.join(os.path.dirname(LAUNCH), 'robot', child.get('file')[len(PARTS):]), dict(args), found)
        elif child.tag == 'include' and ('skid_hardware' in child.get('file', '')):
            path = _resolve(child.get('file'), args)
            inner = {a.get('name'): _resolve(a.get('value'), args) for a in child.iter('arg')}
            _walk_file(path, inner, found)


def _walk_file(path, given, found):
    root = ET.parse(path).getroot()
    args = {}
    for element in root:
        if element.tag != 'arg':
            continue
        name = element.get('name')
        if name in given and element.get('value') is None:
            args[name] = given[name]
            continue
        text = element.get('value', element.get('default'))
        if text is None:
            continue
        try:
            args[name] = _resolve(text, args)
        except Exception:  # noqa: BLE001 - an arg that needs a package or variable not here; not used below
            pass
    _walk(root, args, found)
    return args


def launch_view(platform, robot, lidar_type, aerial, fix):
    env = {'SKID_TF_TREE_FIX': fix, 'SKID_DRONE_MODE': 'aerial' if aerial else 'planar', 'SKID_ANYMAL_CONTROLLER': 'tbai'}
    given = {'robot': robot, 'scenario': 'campus', 'log_dir': '/tmp', 'gazebo_seed': '1',
             'platform': platform, 'lidar_type': lidar_type}
    found = {}
    with Env(env):
        args = _walk_file(LAUNCH, given, found)
    return args, found


# ------------------------------------------------------------------ URDF tree
def _matrix(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
           [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
           [-sp, cp * sr, cp * cr]]
    return [rot[0] + [xyz[0]], rot[1] + [xyz[1]], rot[2] + [xyz[2]], [0.0, 0.0, 0.0, 1.0]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _floats(text, n=3):
    return [float(v) for v in (text or ' '.join(['0'] * n)).split()]


def _frame(robot, link):
    """robot_state_publisher with tf_prefix <robot>: "/x" stays x, any other name gets the prefix."""
    return link.lstrip('/') if link.startswith('/') else robot + '/' + link


def urdf_edges(command, robot):
    try:
        text = subprocess.run(shlex.split(command), check=True, capture_output=True, text=True, timeout=120).stdout
    except (OSError, subprocess.SubprocessError) as error:
        pytest.fail('description not buildable: %s' % str(error)[:200])
    root = ET.fromstring(text)
    edges, links = [], {_frame(robot, link.get('name')) for link in root.findall('link')}
    for joint in root.findall('joint'):
        parent = _frame(robot, joint.find('parent').get('link'))
        child = _frame(robot, joint.find('child').get('link'))
        origin = joint.find('origin')
        xyz = _floats(origin.get('xyz') if origin is not None else None)
        rpy = _floats(origin.get('rpy') if origin is not None else None)
        edges.append((parent, child, _matrix(xyz, rpy)))
    return edges, links


def tree(platform, robot, lidar_type, aerial, fix):
    args, found = launch_view(platform, robot, lidar_type, aerial, fix)
    assert 'robot_description' in found, 'no robot_description for %s' % platform
    adapter = found.get('adapter', {})
    base_frame = adapter.get('base_frame', robot + '/base_link')  # the adapter's own default
    sensor_frame = adapter.get('sensor_frame', robot + '/velodyne')
    offset = _matrix([float(adapter.get('sensor_offset_' + a, 0.0)) for a in 'xyz'],
                     [float(adapter.get('sensor_offset_' + a, 0.0)) for a in ('roll', 'pitch', 'yaw')])
    edges, links = urdf_edges(found['robot_description'], robot)
    edges.append((robot + '/map', base_frame, None))  # world_offset_adapter on /tf
    parents = {}
    for parent, child, transform in edges:
        parents.setdefault(child, []).append((parent, transform))
    return dict(args=args, base_frame=base_frame, sensor_frame=sensor_frame, offset=offset, parents=parents,
                links=links, map=robot + '/map')


def chain_to_map(view, frame):
    """map_from_frame through single parents, or (None, reason)."""
    transform, seen = None, []
    while frame != view['map']:
        seen.append(frame)
        entries = view['parents'].get(frame, [])
        if len(entries) != 1:
            return None, '%s has %d parents (%s) on the way %s' % (
                frame, len(entries), [p for p, _ in entries], ' <- '.join(seen))
        parent, step = entries[0]
        if step is not None:
            transform = step if transform is None else _mul(step, transform)
        frame = parent
        if frame in seen:
            return None, 'loop at %s' % frame
    return (transform or _matrix([0, 0, 0], [0, 0, 0])), None


def urdf_from(view, ancestor, frame):
    """ancestor_from_frame using URDF edges only."""
    transform = _matrix([0, 0, 0], [0, 0, 0])
    while frame != ancestor:
        urdf = [(p, t) for p, t in view['parents'].get(frame, []) if t is not None]
        if len(urdf) != 1:
            return None
        parent, step = urdf[0]
        transform, frame = _mul(step, transform), parent
    return transform


def _same(a, b):
    return all(abs(a[i][j] - b[i][j]) < TOL for i in range(3) for j in range(4))


def _problems(view):
    problems = []
    for frame, entries in sorted(view['parents'].items()):
        if len(entries) > 1:
            problems.append('%s has %d parents: %s' % (frame, len(entries), [p for p, _ in entries]))
    sensors = sorted(f for f in view['links']
                     if f.split('/', 1)[-1].startswith(SENSOR_PREFIXES) or f == view['sensor_frame'])
    assert view['sensor_frame'] in sensors
    for frame in sensors:
        _, reason = chain_to_map(view, frame)
        if reason:
            problems.append('map does not reach %s: %s' % (frame, reason))
    tf_offset = urdf_from(view, view['base_frame'], view['sensor_frame'])
    if tf_offset is None:
        problems.append('%s is not an URDF ancestor of %s' % (view['base_frame'], view['sensor_frame']))
    elif not _same(tf_offset, view['offset']):
        problems.append('URDF %s -> %s = %s but the adapter offset is %s' % (
            view['base_frame'], view['sensor_frame'], [round(tf_offset[i][3], 4) for i in range(3)],
            [round(view['offset'][i][3], 4) for i in range(3)]))
    return problems


@pytest.mark.parametrize('platform,robot,lidar_type,aerial', CASES, ids=[c[0] for c in CASES])
def test_one_connected_tree_with_the_fix(platform, robot, lidar_type, aerial):
    view = tree(platform, robot, lidar_type, aerial, 'on')
    problems = _problems(view)
    assert not problems, '\n'.join(['%s base_frame=%s' % (platform, view['base_frame'])] + problems)


def test_the_fix_names_the_frame_the_offset_is_measured_from():
    expected = {'scout': 'robot1/base_link', 'anymal_c': 'robot2/base', 'drone': 'robot3/drone_body'}
    for platform, robot, lidar_type, aerial in RUN_CASES:
        args, found = launch_view(platform, robot, lidar_type, aerial, 'on')
        assert found['adapter']['base_frame'] == expected[platform]
        args, found = launch_view(platform, robot, lidar_type, aerial, 'off')
        assert found['adapter']['base_frame'] == robot + '/base_link'


def test_off_keeps_the_old_tree():
    """The behaviour before (runs 10, 11 and a later smoke run): Scout fine, ANYmal C's map -> velodyne
    0.25 m behind / 0.038 m above the LiDAR, the aerial drone's map cut off from drone_body and every sensor."""
    scout = tree('scout', 'robot1', 'os1', False, 'off')
    assert not _problems(scout)
    anymal = tree('anymal_c', 'robot2', 'avia', False, 'off')
    assert any('robot2/base_link has 2 parents' in p for p in _problems(anymal))
    wrong = urdf_from(anymal, 'robot2/base_link', 'robot2/velodyne')
    error = [wrong[i][3] - anymal['offset'][i][3] for i in range(3)]
    assert abs(error[0] + 0.25) < TOL and abs(error[2] - 0.0377) < TOL, error
    drone = tree('drone', 'robot3', 'mid360', True, 'off')
    problems = _problems(drone)
    assert any('robot3/base_link has 2 parents' in p for p in problems)
    assert any('map does not reach robot3/velodyne' in p for p in problems)


if __name__ == '__main__':
    for case in CASES:
        for fix in ('off', 'on'):
            try:
                v = tree(*case, fix)
                print(case[0], fix, v['base_frame'], _problems(v) or 'OK')
            except BaseException as error:  # noqa: BLE001
                print(case[0], fix, 'ERROR', repr(error)[:300])
