#!/usr/bin/env python3
"""The fleet's humanoids for unreal/spawn_humanoids.py (scripts/run.sh): humanoids_json.py ENV_DIR ROBOT,ROBOT,... SPACING DX_DY_TURN
FILM="VIEW;VIEW" (unreal/MAREHumanoid's MareFilm.h): cameras that follow the robots."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..', 'sharp', 'fleet'))
from config import Robot  # noqa: E402

env, names, spacing, start = sys.argv[1], sys.argv[2].split(','), float(sys.argv[3]), [float(v) for v in sys.argv[4].split()]
robots = {n: Robot(env, n).get('model', {}) for n in names}
human = [n for n in dict.fromkeys(names) if robots[n].get('humanoid')]
if len(human) > 1:
    sys.exit('one kind of humanoid per run (they share the lidar settings): ' + ', '.join(human))
rovers = {robots[n].get('gnc_rover') for n in names}
if len(rovers) > 1:
    sys.exit('one rover type per level: ' + ', '.join(sorted(rovers)))
print(json.dumps({'film': [v.strip() for v in os.environ.get('FILM', '').split(';') if v.strip()], 'film_exposure': float(os.environ.get('FILM_EXPOSURE') or 0), 'spacing': spacing, 'start': start, 'lidar': robots[human[0]]['lidar'],
    **{k: robots[human[0]].get(k, d) for k, d in (('policy', 'policy.bin'), ('stand_mode', False), ('noslip_iterations', 0), ('record_control', False))}, 'members': [
    {'k': k, 'link_port': 3003 + 100 * (k - 1), 'lidar_port': 3007 + 100 * (k - 1)}
    for k, n in enumerate(names, 1) if n in human]}, indent=1))
