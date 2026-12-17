"""Robot and group colours (hexplore_rerun.colors)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from hexplore_rerun import colors  # noqa: E402

ROBOTS = ['robot1', 'robot2', 'robot3']


def test_each_robot_has_its_own_colour():
    assert len({colors.robot_color(r) for r in ROBOTS}) == 3
    assert colors.GROUP_COLOR not in {colors.robot_color(r) for r in ROBOTS}


def test_no_group_before_two_robots_are_aligned():
    out = colors.map_colors(ROBOTS, lambda r: False)
    assert out == {r: colors.robot_color(r) for r in ROBOTS}
    # one robot alone is not a group
    out = colors.map_colors(ROBOTS, lambda r: r == 'robot1')
    assert out == {r: colors.robot_color(r) for r in ROBOTS}


def test_aligned_robots_share_the_group_colour_others_keep_theirs():
    out = colors.map_colors(ROBOTS, lambda r: r in ('robot1', 'robot2'))
    assert out['robot1'] == out['robot2'] == colors.GROUP_COLOR
    assert out['robot3'] == colors.robot_color('robot3')
    out = colors.map_colors(ROBOTS, lambda r: True)
    assert set(out.values()) == {colors.GROUP_COLOR}


def test_rviz_colour_string():
    assert colors.rviz((242, 140, 40)) == '242; 140; 40'
