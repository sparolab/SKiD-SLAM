#!/usr/bin/env python3
"""Every source file of our own packages that names a ground truth topic must be on the list below, with the reason why it may.
Exit 1 for a file that is not listed. The packages under thirdparty/ are not read; scripts/truth_subscribers.py sees them at run time."""
import os
import re
import sys

ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..'))
TOPIC = re.compile(r'gazebo/(model|link)_states|ground_truth/|/p3d')
C = 'ros1/'
ALLOWED = {
    C + 'skid_rf_sim/scripts/sionna_observation_node.py': 'radio simulation',
    C + 'skid_link_relay/src/skid_link_relay_node.cpp': 'radio simulation (link relay)',
    'common/skid_link_relay/include/skid_link_relay/positions.hpp': 'radio simulation (comment)',
    C + 'skid_rerun/scripts/skid_rerun_logger.py': 'display only',
    'scripts/run/scene_runs/gt_logger.py': 'scoring log',
    'envs/hercules/ros1/scripts/hercules_bridge_node.py': 'publishes it',
    'envs/hercules/ros1/scripts/truth_subscribers.py': 'the run-time check',
    C + 'skid_exploration/src/frames/world_offset_adapter.cpp': 'reads it only with local_origin/use_gazebo_velocity_gate, which is false in the launch (test_launch.py)',
    C + 'skid_exploration/scripts/odometry/gt_odom_bridge.py': 'odometry "gt" only, not started here (test_launch.py)',
    C + 'skid_exploration/scripts/spawn_three_official_scouts.py': 'Gazebo spawner, not started here',
    C + 'skid_exploration/scripts/art/anymal_crossing_driver.py': 'Gazebo test, not started here',
    C + 'skid_energy_model/src/gazebo_dynamics_state_provider.cpp': 'battery model, off (SKID_BATTERY) and only for the Scout',
    C + 'skid_tbai/scripts/twist_log.py': 'ANYmal log, not started here',
    C + 'skid_hardware/urdf/drone.urdf.xacro': 'Gazebo model, not used here',
}
found = set()
for top in ('ros1', 'common', 'envs/hercules', 'scripts/run/scene_runs'):
    for folder, dirs, files in os.walk(os.path.join(ROOT, top)):
        dirs[:] = [d for d in dirs if d not in ('test', '__pycache__', 'checks')]
        for f in files:
            if f.endswith(('.py', '.cpp', '.hpp', '.h', '.xacro')) and not f.startswith('test_'):
                p = os.path.join(folder, f)
                if TOPIC.search(open(p, errors='replace').read()):
                    found.add(os.path.relpath(p, ROOT))
bad = sorted(found - set(ALLOWED))
for p in sorted(found):
    print('%-5s %s: %s' % ('WRONG' if p in bad else 'ok', p, ALLOWED.get(p, 'names a ground truth topic and is not listed')))
sys.exit(bool(bad))
