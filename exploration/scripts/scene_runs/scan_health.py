#!/usr/bin/env python3
"""Scan health of a run, per robot: the scans its merge asked for (own and each teammate's), how many came with
points, without (unavailable / empty), or timed out, and per pair how many guided checks had points on both sides.

Reads <run>/skid_merge/scan_health_<robot>.json (written by the merge node); for runs before it, falls back to the
worker events (scans asked, guided checks and their assembled points; answers per owner are not there).
Prints the table and a loud ALARM line when every scan came back empty or unavailable, or every guided check had
no points. Exit code 0 either way (a report, not a gate).

  python3 scan_health.py RUN_DIR
"""
import glob
import json
import os
import sys


def from_events(path):
    h = {'robot': os.path.basename(path)[len('events_'):-len('.jsonl')], 'owners': {}, 'guided': {}, 'source': 'events'}
    with open(path) as stream:
        for line in stream:
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get('event') == 'scans_wanted':
                for owner, _ in e.get('scans', []):
                    o = h['owners'].setdefault(owner, {})
                    o['asked'] = o.get('asked', 0) + 1
            elif e.get('event') == 'guided' and 'prior_check' in e:
                pts = e['prior_check'].get('points') or [0, 0]
                g = h['guided'].setdefault('%s-%s' % (e.get('target_robot_id'), e.get('source_robot_id')), {})
                g['checks'] = g.get('checks', 0) + 1
                g['with_points'] = g.get('with_points', 0) + int(len(pts) == 2 and pts[0] > 0 and pts[1] > 0)
    return h


def alarm(h):
    asked = sum(o.get('asked', 0) for o in h['owners'].values())
    checks = sum(g.get('checks', 0) for g in h['guided'].values())
    guided_with = sum(g.get('with_points', 0) for g in h['guided'].values())
    if h.get('source') == 'events':  # answers unknown: only the guided checks can raise it
        return checks >= 1 and guided_with == 0
    with_points = sum(o.get('with_points', 0) for o in h['owners'].values())
    return (asked >= 3 and with_points == 0) or (checks >= 1 and guided_with == 0)


def main():
    run = sys.argv[1]
    merge = os.path.join(run, 'skid_merge')
    healths = []
    for path in sorted(glob.glob(os.path.join(merge, 'events_robot*.jsonl'))):
        robot = os.path.basename(path)[len('events_'):-len('.jsonl')]
        node = os.path.join(merge, 'scan_health_%s.json' % robot)
        if os.path.exists(node):
            with open(node) as stream:
                h = json.load(stream)
            h['source'] = 'merge node'
        else:
            h = from_events(path)
        healths.append(h)
    if not healths:
        print('scan health: no merge output in %s' % merge)
        return 0
    loud = []
    for h in healths:
        print('%s (%s)' % (h['robot'], h['source']))
        for owner, o in sorted(h['owners'].items()):
            print('  scans of %-7s asked %4d  with points %4s  unavailable %4s  timed out %4s  points %s' % (
                owner, o.get('asked', 0), o.get('with_points', '-'), o.get('unavailable', '-'),
                o.get('timeouts', '-'), o.get('points', '-')))
        for pair, g in sorted(h['guided'].items()):
            print('  guided %-15s checks %3d  with points on both sides %3d' % (pair, g['checks'], g['with_points']))
        if not h['owners'] and not h['guided']:
            print('  nothing asked')
        if alarm(h):
            loud.append(h['robot'])
    if loud:
        print('!' * 78)
        print('SCAN HEALTH ALARM: %s: every scan / guided check came back without points' % ', '.join(loud))
        print('!' * 78)
    return 0


if __name__ == '__main__':
    sys.exit(main())
