#!/usr/bin/env python3
"""Who reads ground truth in the running system? Asks the ROS master for every subscriber of every topic that carries it.

  truth_subscribers.py [--log FILE] [--every S]     once, or every S wall seconds until the master is gone (each result a line of FILE)
Exit 1 when a node that is not on the list below reads such a topic, or when a node other than the bridge publishes one. A late or short
subscription between two looks is not seen; checks/truth_sources.py looks at the source for that."""
import argparse
import json
import os
import re
import sys
import time

TRUTH = re.compile(r'^/gazebo/(model|link)_states$|ground_truth|/p3d')
PUBLISHER = re.compile(r'^/hercules_bridge$')
READERS = {   # node name -> why it may
    r'^/sionna_observation$': 'radio simulation (RSSI)',
    r'^/skid_link_relay$': 'radio simulation (which messages get through)',
    r'^/gt_diag_logger(_\d+)*$': 'scoring log',
    r'^/skid_rerun[\w/]*$': 'display only',
}


def judge(publishers, subscribers):
    """rows of getSystemState -> (list of (topic, node, reason or None), list of wrong publishers)"""
    readers = [(t, n, next((w for p, w in READERS.items() if re.match(p, n)), None)) for t, nodes in subscribers if TRUTH.search(t) for n in nodes]
    writers = [(t, n) for t, nodes in publishers if TRUTH.search(t) for n in nodes if not PUBLISHER.match(n)]
    return sorted(readers), sorted(writers)


def main():
    a = argparse.ArgumentParser(); a.add_argument('--log'); a.add_argument('--every', type=float, default=0.0)
    a = a.parse_args()
    from xmlrpc.client import ServerProxy
    master, bad, known = ServerProxy(os.environ['ROS_MASTER_URI']), False, None
    while True:
        try:
            code, _, state = master.getSystemState('/truth_subscribers')
        except OSError:
            break
        readers, writers = judge(state[0], state[1])
        now_bad = bool(writers) or any(w is None for _, _, w in readers)
        bad |= now_bad
        if a.log:
            with open(a.log, 'a') as f:
                f.write(json.dumps(dict(wall_s=time.time(), ok=not now_bad, readers=readers, wrong_publishers=writers)) + '\n')
        if (readers, writers) != known:
            known = (readers, writers)
            for t, n, w in readers:
                print('%-5s %s <- %s  %s' % ('ok' if w else 'WRONG', t, n, w or 'must not read ground truth'))
            for t, n in writers:
                print('WRONG %s is published by %s' % (t, n))
            sys.stdout.flush()
        if not a.every:
            break
        time.sleep(a.every)
    sys.exit(bad)


if __name__ == '__main__':
    main()
