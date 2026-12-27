#!/usr/bin/env python3
"""map_facts.py MAP RF_CONFIG: start poses and anchor of a map as NAME=VALUE lines; exit 1 when the radio settings name another anchor."""
import json
import math
import sys

import yaml

m, rf = json.load(open(sys.argv[1])), yaml.safe_load(open(sys.argv[2]))
if [float(v) for v in m['anchor']] != [float(v) for v in rf['radios']['anchor_1']['fixed_position']]:
    sys.exit('the anchor of the map %s is not the one of the radio settings %s' % (m['anchor'], rf['radios']['anchor_1']['fixed_position']))
for name, (x, y, yaw) in m['starts'].items():
    n = name[5]
    print('SKID_R%s_X=%s\nSKID_R%s_Y=%s\nSKID_R%s_YAW=%.6f' % (n, x, n, y, n, math.radians(yaw)))
print('HERCULES_ANCHOR=%s,%s,%s' % tuple(m['anchor']))
