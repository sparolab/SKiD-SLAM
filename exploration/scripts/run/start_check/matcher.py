#!/usr/bin/env python3
"""Part of check_start.sh: what the three merge nodes and their worker processes really use. Reads parameters and /proc only.

  matcher.py MATCHER INTRA REGISTRATION CONTRADICTION     (inlier|solid, inlier|solid, gicp|kiss, on|off)

Checks the matcher, the 30 m rule and its level in dBm from the scene's radio, the close-pair trigger, one scan view for all
robots with solid, and the registration program. Also checks that each robot's own loop closing can work: with inlier it needs
the tokens of the keyframe node; with solid as matcher and for its own loops, no tokens are made."""
import math, os, sys
import rospy
want, intra, reg, seen, bad = sys.argv[1], sys.argv[2], (sys.argv[3:] + [''])[0] or 'gicp', (sys.argv[4:] + [''])[0] or 'off', 0
def say(ok, text):
    global bad
    bad |= not ok; print(('ok   ' if ok else 'FAIL ') + text)
P = rospy.get_param('/'); R = ('robot1', 'robot2', 'robot3')
def find(d, key, path=''):   # every node of this robot that has the parameter
    o = []
    for k, v in d.items():
        if isinstance(v, dict): o += find(v, key, path + '/' + k)
        elif k == key: o.append((path, v))
    return o
solid = want == 'solid'
for r in R:
    m = [(p, v) for p, v in find(P[r], 'worker') if 'commergepp_worker' in str(v)]; say(len(m) == 1, '%s: one merge node with a worker (%s)' % (r, ', '.join(p for p, _ in m) or 'none'))
    if len(m) != 1: continue
    n = P[r]
    for k in m[0][0].strip('/').split('/'): n = n[k]
    say(n.get('matcher', 'inlier') == want, '%s: matcher %s' % (r, n.get('matcher', 'inlier (not set)'))); say(bool(n.get('join_close', False)) == solid, '%s: join only when close %s' % (r, n.get('join_close', 'off (not set)')))
    t = [n.get(k) for k in ('meet_before_join', 'meet_before_join_dbm', 'meet_before_join_hold_s', 'meet_before_join_retry_s')]; say(t == ([True, -48.0, 3.0, 30.0] if solid else [None] * 4), '%s: close-pair trigger, dBm, hold s, retry s: %s' % (r, t))
    a, own = P[r]['official_keyframe_adapter'], [v for p, v in find(P[r], 'descriptor') if p.endswith('/skid_intra')]; say(own == [intra], '%s: own loop closing with %s' % (r, own or 'nothing: no loop node'))
    q = P[r].get('skid_intra', {}); say(q.get('registration', 'gicp') == reg, '%s: own loops registered by %s, own thread %s, odometry step %s m %s deg, kernel %s' % (r, q.get('registration', 'gicp (not set)'), q.get('own_thread', False), q.get('odom_sigma_trans', 0.1), q.get('odom_sigma_rot_deg', 1.0), q.get('odom_cauchy', 'none')))
    if intra == 'solid': say(q.get('solid_scans', 1) == a.get('accumulate_scans', 1), '%s: scans per keyframe of its own loops %s, as the keyframe node %s' % (r, q.get('solid_scans', '1 (not set)'), a.get('accumulate_scans', '1 (not set)')))
    # with inlier the loop node silently drops every keyframe without tokens, so the keyframe node must make them; with solid on both, nobody needs them
    tokens = 'inlier' if 'inlier' in (want, intra) else 'solid'
    say(a.get('descriptor') == tokens, '%s: the keyframe node makes %s (needed: %s)' % (r, 'InLiER tokens' if a.get('descriptor') == 'inlier' else 'no InLiER tokens', tokens)); say((int(a.get('inlierpp_uplink_bits', -1)) >= 0) != solid, '%s: InLiER sent to the teammates: %s' % (r, a.get('inlierpp_uplink_bits', 'no')))
V = {r: {k: P[r]['official_keyframe_adapter'].get(k) for k in ('fov_up', 'fov_down', 'num_height', 'num_range', 'num_angle', 'min_range', 'max_range', 'voxel_size')} for r in R}
if solid: say(all(V[r] == dict(fov_up=2.0, fov_down=-24.8, num_height=32, num_range=40, num_angle=60, min_range=3.0, max_range=80.0, voxel_size=0.4) for r in R), 'one view for all three: %s' % V)
rf = P['sionna_observation']; f = float(rf['frequency_hz']); w = {k: v.get('tx_power_dbm') for k, v in rf['radios'].items()}; lv = lambda d: float(w['anchor_1']) + 20 * math.log10(299792458.0 / (4 * math.pi * d * f)); say(len(set(w.values())) == 1, 'all radios have the anchor\'s power: %s dBm at %.0f Hz' % (w, f)); say(abs(lv(30.0) + 57.64) < .02, '30 m here is %.2f dBm (wanted -57.64); -48 dBm is %.1f m' % (lv(30.0), 30 * 10 ** ((lv(30.0) + 48) / 20)))
E_, C_, K = [], [], 0
for p in filter(str.isdigit, os.listdir('/proc')):
    try: c = open('/proc/%s/cmdline' % p, 'rb').read().split(b'\0'); e = dict(x.split(b'=', 1) for x in open('/proc/%s/environ' % p, 'rb').read().split(b'\0') if b'=' in x)
    except OSError: continue
    if any(x.endswith(b'commergepp_worker.py') for x in c): E_.append((e.get(b'SKID_MATCHER', b'').decode(), e.get(b'SKID_JOIN_CLOSE', b'').decode(), e.get(b'SKID_KISS_REGISTER', b'').decode())); C_.append(e.get(b'SKID_CROSS_CONTRADICTION', b'').decode() or 'off')
    K += c[0].endswith(b'skid_kiss_register')
say(len(E_) == 3 and all((a == 'solid' and b == 'on' and os.access(k, os.X_OK)) if solid else (a in ('', 'inlier') and b in ('', 'off')) for a, b, k in E_), 'the workers themselves: %d, (matcher, join close, registration program) %s; registration processes now %d' % (len(E_), E_, K))
say(len(C_) == 3 and set(C_) == {seen}, 'the workers judge registrations by the points that were looked through: %s (wanted: %s)' % (C_, seen))
sys.exit(bad)
