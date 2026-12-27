#!/usr/bin/env python3
"""compare_drone_lines.py REFERENCE.json WIDE.json: do odometry and registration of the drone get exactly the lines of the odometry tests
although the simulator casts 30 more? Exit 1 when not."""
import json
import sys

a, b = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
bad = 0


def must(ok, text):
    global bad
    bad += not ok
    print(('ok    ' if ok else 'FAIL  ') + text)


for ra, rb, name in (('/robot3/velodyne_points', '/robot3/odometry_lidar/points', 'LiDAR message for odometry, from the bridge'),
                     ('/robot3/fastlio/points', '/robot3/fastlio/points', 'LiDAR input of KISS-IMU, after the input gate'),
                     ('/robot3/fastlio/imu', '/robot3/fastlio/imu', 'IMU input of KISS-IMU, after the input gate')):
    A, B = a['rows'][ra], b['rows'][rb]
    start = max(A[0][0], B[0][0]); end = min(A[-1][0], B[-1][0])
    first_same = A[0][0] == B[0][0]
    A, B = ([r for r in R if start <= r[0] <= end] for R in (A, B))
    must(len(A) > 50 and A == B, '%s: %d and %d messages from %.3f to %.3f s, same stamps, order, point counts, fields and values: %s' % (name, len(A), len(B), start * 1e-9, end * 1e-9, A == B))
    if 'imu' in ra and not first_same:      # the gate opens on the first sample after the start signal, which comes from another program in the two passes
        print('note  %s: the stream starts at %.3f and %.3f s' % (name, a['rows'][ra][0][0] * 1e-9, b['rows'][rb][0][0] * 1e-9))
    else:
        must(first_same, '%s: the first message has the same stamp' % name)
points = {r[0]: r[2] for r in b['rows']['/robot3/fastlio/points']}
R = [r for r in b['registered'] if r[0] in points]
must(len(R) > 50 and all(r[1] == points[r[0]] for r in R), 'registered_scan: %d scans, each with the point count of the KISS-IMU input at the same stamp' % len(R))
must(min(r[2] for r in R) > -7.05, 'registered_scan: lowest line %.3f deg (tests: -7; added lines start at -8.5)' % min(r[2] for r in R))
wide = set(b['readers'].get('/robot3/velodyne_points', []))
must(wide == {'/robot3/aerial_navigation', '/robot3/gbplanner_aerial_scan'}, 'readers of the 70 lines: %s' % sorted(wide))
planner_side = {t for t, w in b['writers'].items() if set(w) & wide}
for node, want in (('/robot3/lio_core/kiss_imu', {'/robot3/fastlio/points', '/robot3/fastlio/imu'}), ('/robot3/official_keyframe_adapter', None), ('/robot3/skid_intra', None), ('/robot3/skid_merge', None)):
    reads = {t for t, n in b['readers'].items() if node in n} - {'/clock'}
    must(bool(reads), '%s runs and reads %s' % (node, sorted(reads)))
    must(not (reads & (planner_side | {'/robot3/velodyne_points'}) - {'/rosout', '/tf', '/tf_static'}), '%s reads nothing the flight layer or the planner scan publishes' % node)
    if want:
        must(reads == want, '%s reads nothing but its two inputs' % node)
sys.exit(bad > 0)
