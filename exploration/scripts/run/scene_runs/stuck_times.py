#!/usr/bin/env python3
"""The times a drone was stuck in a run (SKID_AERIAL_ESCAPE_BY_TIME=on; events stuck / stuck_end of <robot>_aerial_events.jsonl):
how long, where and why. A run that ended while a drone was stuck says so first. Prints nothing for a run without that switch.

  python3 stuck_times.py RUN_DIR
"""
import glob
import json
import os
import re
import sys


def field(reason, name):
    m = re.search(r'(?:^|;)%s=([^;]*)' % name, reason)
    return ' '.join(m[1].split()) if m else ''


def times(path):
    """(switch on, [[start, end or None, reason of the start]], stamp of the last line)"""
    on, out, last = False, [], None
    with open(path, errors='replace') as stream:
        for line in stream:
            try:
                e = json.loads(line)
            except ValueError:
                continue
            last = e['stamp']
            if e['event'] == 'escape_by_time_on':
                on = True
            elif e['event'] == 'stuck':
                out.append([e['stamp'], None, e['reason']])
            elif e['event'] == 'stuck_end' and out:
                out[-1][1] = e['stamp']
    return on, out, last


def report(run):
    end = None
    try:
        m = re.search(r'^last_sim_time_s=([0-9.]+)$', open(run + '/exit_reason.txt').read(), re.M)
        end = float(m[1]) if m else None
    except OSError:
        pass
    first, rest = [], []
    for path in sorted(glob.glob(run + '/robot*_aerial_events.jsonl')):
        robot = os.path.basename(path).split('_')[0]
        on, found, last = times(path)
        if not on:
            continue
        stop = max(x for x in (end, last, 0) if x is not None)
        for a, b, why in found:
            where = '%s at (%s), blocked %s m deep, %s attempts to leave refused, last: %s' % (
                robot, field(why, 'body'), field(why, 'depth'), field(why, 'attempts'), field(why, 'last_reason'))
            if b is None:
                first.append('THE RUN ENDED WHILE THE DRONE WAS STUCK, since %.0f s, for %.0f s: %s' % (a, stop - a, where))
            else:
                rest.append('stuck from %.0f to %.0f s (%.0f s): %s' % (a, b, b - a, where))
        rest.append('%s: stuck %d times, %.0f s in all' % (robot, len(found), sum((b or stop) - a for a, b, _ in found)))
    return first + rest


if __name__ == '__main__':
    print('\n'.join(report(sys.argv[1])))
