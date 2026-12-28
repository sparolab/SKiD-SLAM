"""SKID_TBAI_RESTART_TF_GUARD: the robot's fixed frames as its robot_state_publisher names them, and when another
/tf_static publisher (a restarted tbai controller) has given one of them another parent (tbai_supervisor.py
StaticTfGuard). Needs rospy and tbai_ros_msgs to import the supervisor; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_tbai/test/test_tbai_tf_guard.py

tf_guard_ros_check.sh runs the same on a ROS master (robot_state_publisher, a stand-in for tbai, a listener).
"""
import math
import os
import sys

import pytest

sys.dont_write_bytecode = True
pytest.importorskip('rospy')
pytest.importorskip('tbai_ros_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import tbai_supervisor as sup  # noqa: E402

# the fixed joints of the ANYmal C URDF (anymal_c.urdf.xacro, sensor_namespace robot2) that matter here
URDF = """<robot name="anymal_c">
  <link name="base"/><link name="base_link"/><link name="/robot2/velodyne"/><link name="LF_SHANK"/><link name="LF_FOOT"/>
  <link name="LF_HIP"/>
  <joint name="skid_sensor_mount_joint" type="fixed"><parent link="base"/><child link="base_link"/>
    <origin xyz="0.25 0 -0.0377" rpy="0 0 0"/></joint>
  <joint name="velodyne_base_mount_joint" type="fixed"><parent link="base_link"/><child link="/robot2/velodyne"/>
    <origin xyz="0 0 0.4877" rpy="0 0.1 0"/></joint>
  <joint name="LF_shank_fixed_LF_FOOT" type="fixed"><parent link="LF_SHANK"/><child link="LF_FOOT"/>
    <origin xyz="0.1 -0.02 -0.3"/></joint>
  <joint name="LF_HAA" type="revolute"><parent link="base"/><child link="LF_HIP"/></joint>
</robot>"""


def test_frame_names_follow_robot_state_publisher():
    assert sup.resolve_frame('robot2', 'base_link') == 'robot2/base_link'
    assert sup.resolve_frame('/robot2', 'base_link') == 'robot2/base_link'
    assert sup.resolve_frame('robot2', '/robot2/velodyne') == 'robot2/velodyne'   # absolute: no prefix
    assert sup.resolve_frame('', '/robot2/velodyne') == 'robot2/velodyne'         # tbai (no prefix): the same frame
    assert sup.resolve_frame('', 'base_link') == 'base_link'


def test_fixed_set_of_the_robot_and_of_tbai_share_the_lidar_frame():
    own = sup.fixed_transforms(URDF, 'robot2')
    assert sorted(own) == ['robot2/LF_FOOT', 'robot2/base_link', 'robot2/velodyne']   # fixed joints only
    assert own['robot2/velodyne'][0] == 'robot2/base_link'
    assert own['robot2/base_link'][1] == (0.25, 0.0, -0.0377)
    q = own['robot2/velodyne'][2]
    assert q[1] == pytest.approx(math.sin(0.05)) and q[3] == pytest.approx(math.cos(0.05))
    tbai = sup.fixed_transforms(URDF, '')
    # what a restarted tbai controller publishes: the same child under a parent outside the robot's tree
    assert tbai['robot2/velodyne'][0] == 'base_link'
    assert set(own) & set(tbai) == {'robot2/velodyne'}


def test_rpy_matches_urdf_convention():
    for r, p, y in ((0.3, 0.0, 0.0), (0.0, -0.4, 0.0), (0.0, 0.0, 1.2), (0.2, -0.3, 0.7)):
        x, yq, z, w = sup.quaternion_rpy(r, p, y)
        assert x * x + yq * yq + z * z + w * w == pytest.approx(1.0)
        # back to roll, pitch, yaw (the supervisor's own rpy() of a quaternion)
        class Q:
            pass
        q = Q()
        q.x, q.y, q.z, q.w = x, yq, z, w
        assert sup.rpy(q) == pytest.approx((r, p, y))


def test_guard_sees_the_restart_and_its_own_republish():
    g = sup.StaticTfGuard(sup.fixed_transforms(URDF, 'robot2'))
    assert not g.seen_all()
    own = [(e[0], c) for c, e in sup.fixed_transforms(URDF, 'robot2').items()]
    tbai = [(e[0], c) for c, e in sup.fixed_transforms(URDF, '').items()]
    for parent, child in tbai + own:          # first start, the robot's own message received last: fine
        g.observe(parent, child)
    assert g.seen_all() and g.broken() == []
    for parent, child in tbai:                # tbai restarted: its latched message comes again
        g.observe(parent, child)
    assert g.broken() == [('robot2/velodyne', 'robot2/base_link', 'base_link')]
    for parent, child in own:                 # the guard's republished set
        g.observe('/' + parent, child)
    assert g.broken() == []


def test_frames_not_received_are_reported_without_a_parent():
    g = sup.StaticTfGuard(sup.fixed_transforms(URDF, 'robot2'))
    g.observe('robot2/base', 'robot2/base_link')
    assert ('robot2/velodyne', 'robot2/base_link', None) in g.broken()
    g.observe('base_link', 'LF_FOOT')         # tbai's own frames (no prefix) are not the robot's
    assert 'LF_FOOT' not in g.parent


def test_tbai_urdf_names_none_of_the_robots_frames():
    """The fix at the source: tbai's copy has no absolute link name, so its unprefixed fixed set (what tbai publishes)
    and the robot's own set share no child: one parent per robot2 frame on /tf_static, also after a restart."""
    t = sup.tbai_urdf(URDF)
    assert '"/robot2/velodyne"' not in t and t.count('"robot2_velodyne"') == 2    # the link and the joint's child
    tbai = sup.fixed_transforms(t, '')
    own = sup.fixed_transforms(URDF, 'robot2')
    assert set(tbai) & set(own) == set()
    assert tbai['robot2_velodyne'] == ('base_link', (0.0, 0.0, 0.4877), own['robot2/velodyne'][2])  # same joint
    g = sup.StaticTfGuard(own)
    for _ in range(2):                                   # start and restart, in either order
        for parent, child in [(e[0], c) for c, e in own.items()] + [(e[0], c) for c, e in tbai.items()]:
            g.observe(parent, child)
        assert g.broken() == []
    assert sup.tbai_urdf(t) == t                         # nothing absolute left
    assert sup.tbai_urdf('<robot><link name="base"/></robot>') == '<robot><link name="base"/></robot>'


def test_tbai_urdf_of_the_real_model_keeps_links_joints_and_inertia(tmp_path):
    xacro = pytest.importorskip('xacro')
    import subprocess
    here = os.path.dirname(os.path.realpath(__file__))
    src = os.path.join(here, '..', '..', 'skid_hardware', 'urdf', 'anymal_c.urdf.xacro')
    try:
        urdf = subprocess.run(['xacro', src, 'controller:=tbai', 'scout_wheels:=false', 'sensor_namespace:=robot2',
                               'lidar_type:=avia', 'enable_lio_imu:=True'], check=True, capture_output=True,
                              text=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip('xacro of anymal_c.urdf.xacro not available (needs the built workspace)')
    import xml.etree.ElementTree as ET
    a, b = ET.fromstring(urdf), ET.fromstring(sup.tbai_urdf(urdf))
    assert len(a.findall('link')) == len(b.findall('link')) and len(a.findall('joint')) == len(b.findall('joint'))
    for la, lb in zip(a.findall('link'), b.findall('link')):
        assert lb.get('name') == la.get('name').lstrip('/').replace('/', '_')
        assert ET.tostring(la.find('inertial') if la.find('inertial') is not None else ET.Element('x')) == \
            ET.tostring(lb.find('inertial') if lb.find('inertial') is not None else ET.Element('x'))
    assert not [l for l in b.findall('link') if l.get('name').startswith('/')]
    assert set(sup.fixed_transforms(sup.tbai_urdf(urdf), '')) & set(sup.fixed_transforms(urdf, 'robot2')) == set()
