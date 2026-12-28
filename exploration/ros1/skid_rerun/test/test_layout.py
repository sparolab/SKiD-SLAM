"""The blueprint builds for both layouts (skid_rerun.layout; needs rerun-sdk, skipped without it)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
pytest.importorskip('rerun')
from skid_rerun import layout  # noqa: E402

ROBOTS = ['robot1', 'robot2', 'robot3']


def test_layouts():
    platforms = {'robot1': 'scout', 'robot2': 'anymal_c', 'robot3': 'scout'}
    assert layout.blueprint(ROBOTS, platforms) is not None
    assert layout.blueprint(ROBOTS, platforms, 'tabs', 'robot2') is not None
    with pytest.raises(ValueError):
        layout.blueprint(ROBOTS, platforms, 'grid')
    assert 'planner/local_graph' not in layout.ANALYSIS and 'planner/volumetric_gains' in layout.ANALYSIS
    assert "robot2's estimate" in layout.team_name('robot2')
