"""The ROS-version-free part of the coop_node A/B replay: start the three nodes, step the clock along the timeline,
hand the link messages over, wait until the nodes are idle, compare the logs.

A driver (drive_ros1.py, drive_ros2.py) gives an adapter with:
  node_command(robot, params, log_dir) -> argv     start one coop_node
  set_clock(t_ns)                                  publish /clock
  publish(msg)                                     one timeline message (coop_timeline.py's tuples)
  take_link() -> [(src, name, payload)]            skid/out messages received since the last call
  give_link(dst, src, name, payload)               publish on /<dst>/skid/link/<src>/<name>
  spin(seconds)                                    process callbacks for this long (wall)
The nodes are judged idle when their CPU time (utime + stime of /proc/<pid>/stat, all threads) has not grown over
`quiet` consecutive polls and none of their threads waits on the disk (state D); the timeline only moves on then, so every input slot is processed before the next one and
the result does not depend on the machine's speed.
Idle does not show a message still on its way. An adapter that can tell also gives
  pending() -> [text]                              what the nodes have not taken yet ([] = every message sent so far
                                                   has been through its callback)
and the timeline then waits for that too (wait_taken); `late` lists every message that was still out when the nodes
already looked idle, i.e. where the idle test alone would have gone on too early.
"""
import json
import os
import subprocess
import time

from coop_timeline import NS, build, node_params, tick_slot

LINK_NAMES = ('coop_auction', 'coop_epoch', 'coop_terrain')
ROBOTS = ['robot1', 'robot2', 'robot3']
# every topic the drivers publish to (kind, depth): created before the nodes start, and the replay waits until the
# nodes have subscribed them, so that no first message is lost to a connection still being made
ROBOT_TOPICS = [('gbplanner/coop/known', 'cloud', 200), ('gbplanner/coop/team_known', 'cloud', 200),
                ('gbplanner/odometry', 'odom', 20), ('gbplanner/coop/self', 'odom', 5),
                ('gbplanner/coop/mate', 'odom', 20), ('gbplanner/coop/mate_frame', 'tf', 20),
                ('skid/map_merge/state', 'merge', 5), ('rf_arrival_hold', 'bool', 2), ('rssi_guidance_active', 'bool', 2)]
MATE_TOPICS = [('skid/link/%s/coop_self', 'odom', 20)] + [('skid/link/%%s/%s' % n, 'bytes', 50) for n in LINK_NAMES]


def topic_table(robots):
    out = []
    for r in robots:
        out += [('/%s/%s' % (r, t), k, d) for t, k, d in ROBOT_TOPICS]
        for m in robots:
            if m != r:
                out += [('/%s/%s' % (r, t % m), k, d) for t, k, d in MATE_TOPICS]
    return out


def cpu_ticks(pid):
    try:
        with open('/proc/%d/stat' % pid) as f:
            fields = f.read().rsplit(')', 1)[1].split()
        return int(fields[11]) + int(fields[12])
    except (OSError, IndexError, ValueError):
        return None


def in_disk_wait(pid):
    """True when a thread of the process is in uninterruptible sleep (state D: a write to a slow disk, for one). Such a
    thread uses no CPU time, so the CPU-time test alone would take the node for idle while it is still in a callback."""
    try:
        tasks = os.listdir('/proc/%d/task' % pid)
    except OSError:
        return False
    for t in tasks:
        try:
            with open('/proc/%d/task/%s/stat' % (pid, t)) as f:
                if f.read().rsplit(')', 1)[1].split()[0] == 'D':
                    return True
        except (OSError, IndexError):
            pass
    return False


def wait_idle(adapter, pids, poll=0.02, quiet=3, timeout=30.0):
    end = time.time() + timeout
    last, same = None, 0
    while time.time() < end:
        adapter.spin(poll)
        now = [cpu_ticks(p) for p in pids]
        if any(in_disk_wait(p) for p in pids):
            now = None  # not idle while a thread waits on the disk
        if now is not None and now == last:
            same += 1
            if same >= quiet:
                return True
        else:
            same = 0
        last = now
    return False


def wait_taken(adapter, pids, late, where, timeout=30.0):
    """Idle, and (adapter.pending) every message published so far taken by its node. False on a timeout."""
    ok = wait_idle(adapter, pids)
    pending = getattr(adapter, 'pending', None)
    if pending is None:
        return ok
    left = pending()
    if not left:
        return ok
    began = time.time()
    first = left
    while left and time.time() < began + timeout:
        adapter.spin(0.005)
        left = pending()
    late.append({'at': where, 'what': first, 'wait_s': round(time.time() - began, 3), 'taken': not left})
    return wait_idle(adapter, pids) and ok and not left


def run(adapter, run_dir, t0, t1, out_dir, extra_params=None, robots=ROBOTS, settle_s=4.0, log=print):
    os.makedirs(out_dir, exist_ok=True)
    t0_ns, steps = build(run_dir, robots, t0, t1)
    procs = []
    try:
        adapter.set_clock(t0_ns)
        table = topic_table(robots)
        adapter.prepare(table)
        adapter.spin(0.5)
        for r in robots:
            params = node_params(run_dir, r, extra_params)
            params.update(robot=r, mates=','.join(m for m in robots if m != r))
            argv = adapter.node_command(r, params, out_dir)
            log('start %s: %s' % (r, ' '.join(argv)))
            procs.append(subprocess.Popen(argv, stdout=open(os.path.join(out_dir, 'node_%s.out' % r), 'w'),
                                          stderr=subprocess.STDOUT))
        # the nodes see the clock at t0 while they start (their timers then run on the 0.2 s grid of t0)
        end = time.time() + settle_s
        while time.time() < end:
            adapter.set_clock(t0_ns)
            adapter.spin(0.1)
        end = time.time() + 30
        while time.time() < end and any(adapter.matched(t) == 0 for t, _, _ in table):
            adapter.set_clock(t0_ns)
            adapter.spin(0.1)
        unmatched = [t for t, _, _ in table if adapter.matched(t) == 0]
        log('topics without a subscriber (not subscribed by this configuration): %s' % unmatched)
        for p in procs:
            if p.poll() is not None:
                raise RuntimeError('a coop_node exited at start (see node_*.out)')
        pids = [p.pid for p in procs]
        waits, late = 0, []  # late: messages not yet taken when the nodes already looked idle
        for k, (t_ns, msgs) in enumerate(steps):
            where = round(t_ns / NS, 3)
            # tick slot: the timers fire; their skid/out messages are taken after the nodes are idle
            adapter.set_clock(tick_slot(t_ns))
            waits += not wait_taken(adapter, pids, late, where)
            # input slot: the link first (what the teammates sent at the tick), then the timeline
            # the nodes take /clock on its own subscription (ROS 1) or clock thread (ROS 2): let them settle on
            # the input-slot time before any input arrives, or a callback may still read the tick-slot time
            adapter.set_clock(t_ns)
            waits += not wait_taken(adapter, pids, late, where)
            # Messages of two topics that arrive together have no defined order in ROS 1 or ROS 2, and a node's
            # log (serial numbers, auction merges) follows the order it takes them in; a link message can also start
            # a round (~0.1 s of planning) that would race the slot's odometry on the second callback thread. So the
            # replay hands over each link message, then the timeline, with the teammates' team_known clouds one at a
            # time, and waits for the nodes in between.
            for src, name, payload in adapter.take_link():
                for dst in robots:
                    if dst != src:
                        adapter.give_link(dst, src, name, payload)
                waits += not wait_taken(adapter, pids, late, where)
            for i, m in enumerate(msgs):
                adapter.publish(m, t_ns)
                if m[0] == 'team_known' and i + 1 < len(msgs):
                    waits += not wait_taken(adapter, pids, late, where)
            waits += not wait_taken(adapter, pids, late, where)
            if k % 100 == 0:
                log('t %.2f (%d/%d)' % (t_ns / NS, k, len(steps)))
        return {'steps': len(steps), 'idle_timeouts': waits, 'unsubscribed_topics': unmatched,
                'taken_checked': hasattr(adapter, 'pending'), 'late': late}
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(2)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()


# ---- comparison ----------------------------------------------------------------------------------------------------
VOLATILE = {'plan_ms'}  # wall-clock timing inside an event


def _clean(e):
    if isinstance(e, dict):
        return {k: _clean(v) for k, v in e.items() if k not in VOLATILE}
    if isinstance(e, list):
        return [_clean(v) for v in e]
    return e


def load_log(path):
    out = []
    with open(path) as f:
        for line in f:
            out.append(_clean(json.loads(line)))
    return out


def compare(dir_a, dir_b, robots=ROBOTS, skip_start=False):
    """Per robot: equal lines, first difference. skip_start: ignore the start line (it lists the parameters).
    The start line's stamp is never compared: it is written while the node starts, before or after its first /clock
    (ROS 1 may already have the latched clock, ROS 2 reads 0 until its clock subscription delivers)."""
    res = {}
    for r in robots:
        a = load_log(os.path.join(dir_a, 'coop_cbba_%s.jsonl' % r))
        b = load_log(os.path.join(dir_b, 'coop_cbba_%s.jsonl' % r))
        if skip_start:
            a = [e for e in a if e['event'] != 'start']
            b = [e for e in b if e['event'] != 'start']
        for e in a + b:
            if e['event'] == 'start':
                e.pop('stamp_s', None)
        first = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), None)
        if first is None and len(a) != len(b):
            first = min(len(a), len(b))
        res[r] = {'lines_a': len(a), 'lines_b': len(b), 'equal': first is None,
                  'first_diff': None if first is None else {
                      'index': first, 'a': a[first] if first < len(a) else None,
                      'b': b[first] if first < len(b) else None}}
    return res
