#!/usr/bin/env python3
"""Scan health of a run, per robot: the scans its merge asked for (own and each teammate's), how many came with
points, without (unavailable / empty), or timed out, and per pair how many guided checks had points on both sides.

Reads <run>/skid_merge/scan_health_<robot>.json (written by the merge node). Without that file it falls back to the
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
            elif e.get('event') == 'guided_registration' or (e.get('event') == 'guided' and e.get('result') == 'prior_rejected'):
                # each check once: at its registration, or at the prior check that ended it (as RobotMerge::guidedPoints)
                pts = (e if e['event'] == 'guided_registration' else e.get('prior_check') or {}).get('points') or [0, 0]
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


def cache_records(run):
    """The keyframe nodes' scan cache record (official_keyframe_adapter "scan_cache_stats", last line per robot) and
    the merge nodes' own scan requests the keyframe node never answered, from <run>/ros_logs/*/rosout.log."""
    stats, unanswered = {}, {}
    for path in glob.glob(os.path.join(run, 'ros_logs', '*', 'rosout*.log')):
        with open(path, errors='replace') as stream:
            for line in stream:
                if 'scan_cache_stats {' in line:
                    try:
                        v = json.loads(line[line.index('scan_cache_stats {') + len('scan_cache_stats '):].split('] ')[0]
                                       .strip().split('}}')[0] + '}}')
                        stats[v['robot']] = v
                    except (ValueError, KeyError):
                        pass
                elif 'not answered by the keyframe node' in line and '[skid_merge ' in line:
                    robot = line.split('[skid_merge ', 1)[1].split(']', 1)[0]
                    unanswered[robot] = unanswered.get(robot, 0) + 1
    if not stats and not unanswered:
        return
    print('keyframe node scan cache (last record) / own scan requests never answered')
    for robot in sorted(set(stats) | set(unanswered)):
        v = stats.get(robot)
        if v:
            n = v['not_served']
            print('  %-7s put in %5d  evicted %5d (up to id %d)  cached %4d (%.0f MiB, oldest id %d)  served %5d  '
                  'not served: origin %d, not cached %d, identity %d  | never answered %d' % (
                      robot, v['inserts'], v['evictions'], v['evicted_upto_id'], v['cached'],
                      v['cached_bytes'] / 2 ** 20, v['oldest_cached_id'], v['served'], n['origin_not_initialized'],
                      n['not_cached'], n['identity_mismatch'], unanswered.get(robot, 0)))
        else:
            print('  %-7s no cache record  | never answered %d' % (robot, unanswered.get(robot, 0)))


def main():
    run = sys.argv[1]
    merge = os.path.join(run, 'skid_merge')
    healths = []
    for path in sorted(glob.glob(os.path.join(merge, 'events_robot*.jsonl'))):
        robot = os.path.basename(path)[len('events_'):-len('.jsonl')]
        node = os.path.join(merge, 'scan_health_%s.json' % robot)
        if os.path.exists(node):
            with open(node) as stream:
                h = {'owners': {}, 'guided': {}, **json.load(stream)}   # a robot without a registration has no such key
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
    cache_records(run)
    if loud:
        print('!' * 78)
        print('SCAN HEALTH ALARM: %s: every scan / guided check came back without points' % ', '.join(loud))
        print('!' * 78)
    return 0


if __name__ == '__main__':
    sys.exit(main())
