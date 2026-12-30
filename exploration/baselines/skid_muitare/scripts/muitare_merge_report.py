#!/usr/bin/env python3
"""muitare_merge_report.py <run folder or muitare_merge.jsonl>: what MUI-TARE's merge stage did in that run (counts
of sequences, scans, registrations; every ActiveMerge with its time and its end; times count from the log's first
line), and, given the run folder, the cells a robot's own navigation gave up on (every verdict, per robot and cell,
with what the planner and the navigation held then; times as the simulation's clock)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src'))
from skid_muitare import blocked_report  # noqa: E402
from skid_muitare.merge import report  # noqa: E402

if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    folder = path if os.path.isdir(path) else None
    if folder:
        path = os.path.join(path, 'muitare_merge.jsonl')
    print(report.text(report.summary(report.read(path))))
    if folder:
        print(blocked_report.text(blocked_report.summary(folder)))
