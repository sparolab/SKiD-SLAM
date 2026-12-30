"""The report on the scans at the end of a run (scripts/run/scene_runs/scan_health.py)."""
import json
import os
import subprocess
import sys

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'scripts', 'run', 'scene_runs', 'scan_health.py')


def test_a_robot_that_registered_nothing_does_not_end_the_report(tmp_path):
    merge = tmp_path / 'skid_merge'
    merge.mkdir()
    asked = {'robot3': {'asked': 4, 'with_points': 4, 'points': 900}}
    # the merge node writes "guided" only once it has tried a registration
    for robot, more in (('robot1', {}), ('robot2', {'guided': {'robot2-robot3': {'checks': 3, 'with_points': 3}}})):
        (merge / ('events_%s.jsonl' % robot)).write_text(u'')
        (merge / ('scan_health_%s.json' % robot)).write_text(json.dumps(dict({'robot': robot, 'owners': asked, 'alarm': False}, **more)))
    done = subprocess.run([sys.executable, SCRIPT, str(tmp_path)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert done.returncode == 0, done.stderr
    assert 'robot1 (merge node)' in done.stdout and 'guided robot2-robot3' in done.stdout and 'ALARM' not in done.stdout
