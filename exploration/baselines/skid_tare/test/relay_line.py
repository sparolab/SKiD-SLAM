#!/usr/bin/env python3
"""relay_line.py ROBOT_LAUNCH ROBOT TOPIC_END   prints, as a YAML list of one entry, the line of the environment's frame
relay (functional_frame_contract_relay in skid_exploration's include/robot.launch) whose input topic is
/<robot>/<TOPIC_END>, with the robot and its map frame filled in. For tests that send a planner's output through
that relay with the environment's own setting, not a copy of it."""
import re
import sys


def line(text, robot, topic_end):
    found = [l.strip() for l in text.splitlines()
             if l.strip().startswith('- {') and 'input_topic: /$(arg robot)/%s,' % topic_end in l]
    if len(found) != 1:
        raise ValueError('%d relay lines for %s' % (len(found), topic_end))
    return found[0][2:].replace('$(arg robot)', robot).replace('$(arg map_frame)', robot + '/map')


def expected_input_frame(text, topic_end='way_point_raw_frame_raw'):
    return re.search(r'expected_input_frame: *([^,}\s]+)', line(text, 'r', topic_end)).group(1)


if __name__ == '__main__':
    print('[%s]' % line(open(sys.argv[1]).read(), sys.argv[2], sys.argv[3]))
