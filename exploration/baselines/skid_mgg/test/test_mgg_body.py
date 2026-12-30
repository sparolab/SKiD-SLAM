#!/usr/bin/env python3
"""footprint_body_length and _width (config/<platform>.yaml) are the body of the platform's navigation settings."""
import os

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
NAVIGATION = os.path.join(HERE, '../../../ros1/skid_hardware/config/navigation')


def body(platform):
    with open(os.path.join(HERE, '../config', platform + '.yaml')) as f:
        lines = [l for l in f if l.strip().startswith('footprint_body_')]   # the file has roslaunch's rad(...)
    return {k.strip(): float(v) for k, v in (l.split('#')[0].split(':') for l in lines)}


def test_body_is_the_vehicle_of_the_navigation():
    for platform in ('scout', 'anymal_c'):
        with open(os.path.join(NAVIGATION, platform + '.yaml')) as f:
            vehicle = yaml.safe_load(f)['localPlanner']
        assert body(platform) == {'footprint_body_length': vehicle['vehicleLength'], 'footprint_body_width': vehicle['vehicleWidth']}
