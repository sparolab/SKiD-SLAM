"""SKID_ART_SLOPE_FIT and SKID_R<n>_ART_SLOPE_FIT reach ART's planner/slope/fit_method, each robot its own (art_nav.launch, loaded
with roslaunch's own XML loader; nothing is started). Needs the built workspace on ROS_PACKAGE_PATH."""
import os

import pytest

roslaunch = pytest.importorskip('roslaunch')
import roslaunch.config  # noqa: E402
import roslaunch.xmlloader  # noqa: E402

LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'launch', 'include', 'art_nav.launch')


def fit(monkeypatch, robot, platform, env):
    for k in [k for k in os.environ if k.endswith('ART_SLOPE_FIT')]:
        monkeypatch.delenv(k)
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    cfg = roslaunch.config.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader(resolve_anon=False).load(LAUNCH, cfg, verbose=False, argv=[
        'robot:=' + robot, 'platform:=' + platform, 'planner:=gbplanner', 'log_dir:=/tmp/slope_fit_test'])
    values = [p.value for k, p in cfg.params.items() if k.endswith('planner/slope/fit_method')]
    assert len(values) == 1
    return values[0]


@pytest.mark.parametrize('env,go2,anymal', [
    ({}, 'all', 'all'),
    ({'SKID_R2_ART_SLOPE_FIT': 'footprint'}, 'footprint', 'all'),
    ({'SKID_ART_SLOPE_FIT': 'footprint'}, 'footprint', 'footprint'),
    ({'SKID_ART_SLOPE_FIT': 'footprint', 'SKID_R4_ART_SLOPE_FIT': 'all'}, 'footprint', 'all'),
    ({'SKID_ART_SLOPE_FIT': '', 'SKID_R2_ART_SLOPE_FIT': ''}, 'all', 'all'),
])
def test_each_robot_its_own(monkeypatch, env, go2, anymal):
    assert fit(monkeypatch, 'robot2', 'hercules_go2', env) == go2
    assert fit(monkeypatch, 'robot4', 'anymal_c', env) == anymal
