#!/usr/bin/env python3
"""Read registration evidence; never connect to ROS or start/control a robot.

One-shot: registration_watch.py RUN. Live: add --follow. The scene runner also
passes --output RUN/registration.log and owns the watcher's process lifetime.
"""
import argparse
from collections import Counter
import gzip
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import time


def number(value, digits=3):
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return '?'
    return str(int(value)) if digits == 0 else ('%.*f' % (digits, value))


def comparison_values(value, limit, digits=3):
    # A score just above .30 must not misleadingly print ".300 > .300".
    while (digits and digits < 12 and number(value) != '?' and number(limit) != '?' and
           value != limit and number(value, digits) == number(limit, digits)):
        digits += 1
    return number(value, digits), number(limit, digits)


def compare(label, value, limit, maximum=False, digits=3):
    actual, boundary = comparison_values(value, limit, digits)
    if number(value) == '?' or number(limit) == '?':
        return '%s=%s (limit %s)' % (label, actual, boundary)
    op = ('<=' if value <= limit else '>') if maximum else ('>=' if value >= limit else '<')
    return '%s=%s%s%s' % (label, actual, op, boundary)


def read_json(path):
    try:
        value = json.loads(path.read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def log_time(line, fallback):
    match = re.search(r'\[\d+\.\d+,\s*(\d+\.\d+)\]', line)
    return float(match[1]) if match else fallback


class LineTail:
    """Keep incomplete bytes until newline, including split UTF-8 / JSON writes."""
    def __init__(self, path):
        self.path, self.stream, self.identity = path, None, None
        self.buffer = b''

    def read(self):
        path = self.path if self.path.exists() else Path(str(self.path) + '.gz')
        try:
            stat = path.stat()
            identity = (stat.st_dev, stat.st_ino)
            truncated = self.stream and path.suffix != '.gz' and stat.st_size < self.stream.tell()
            if self.identity != identity or truncated:
                self.close()
                self.stream = gzip.open(path, 'rb') if path.suffix == '.gz' else path.open('rb')
                self.identity, self.buffer = identity, b''
            while True:
                block = self.stream.read(1024 * 1024)
                if not block:
                    break
                rows = (self.buffer + block).split(b'\n')
                self.buffer = rows.pop()
                for row in rows:
                    yield row.decode('utf-8', errors='replace')
        except FileNotFoundError:
            return

    def close(self):
        if self.stream:
            self.stream.close()
        self.stream = None


class RegistrationWatch:
    def __init__(self, run, write=print):
        self.run, self.write = Path(run), write
        self.events = LineTail(self.run / 'official_commerge/events.jsonl')
        self.launch = LineTail(self.run / 'launch.log')
        self.contract, self.requests, self.results, self.edges = {}, {}, {}, {}
        self.cancelled = set()
        self.last_selection, self.waits, self.history = {}, {}, {}
        self.last_summary, self.sim_s = -math.inf, 0.
        self.verified = False
        self.origin_reset_s = -math.inf
        self.warnings, self.map_rejections = set(), set()

    def line(self, stage, text, stamp=None):
        self.write('[registration %7ss] %-15s %s' % (number(self.sim_s if stamp is None else stamp, 1), stage, text))

    def pair(self, row):
        request = self.requests.get(row.get('request_id'), {})
        return '%s <- %s' % (row.get('target_robot_id', request.get('target_robot_id', '?')),
                             row.get('source_robot_id', request.get('source_robot_id', '?')))

    def wait(self, row, cause, text):
        pair = self.pair(row)
        previous, when = self.waits.get(pair, ('', -math.inf))
        stamp = row.get('simulation_stamp_s', self.sim_s)
        if previous != cause or stamp - when >= 30:
            self.line('waiting', pair + ' | ' + text, stamp)
            self.waits[pair] = (cause, stamp)

    def metrics(self, row):
        cfg = self.contract.get('acceptance', {})
        reason = row.get('reason', '')
        if reason == 'official_kiss_rejected_no_transform':
            return 'no initial transform; KISS inliers=not measured'
        if reason == 'insufficient_assembled_points':
            minimum = row.get('minimum_assembled_points', self.contract.get('minimum_assembled_points'))
            return 'too few points: ' + ', '.join(compare(side, row.get(side + '_point_count'), minimum, digits=0)
                                           for side in ('target', 'source'))
        values = [compare('KISS', row.get('KISS_inliers', row.get('upstream_kiss_inliers')),
                          cfg.get('minimum_kiss_inliers'), digits=0)]
        if reason == 'kiss_coarse_rejected':
            return 'too few correspondences: ' + values[0]
        for label, key, threshold, digits in (
                ('GICP forward', 'scout_forward_fitness', 'maximum_error_per_inlier', 3),
                ('GICP reverse', 'scout_reverse_fitness', 'maximum_error_per_inlier', 3),
                ('inverse m', 'inverse_translation_error_m', 'maximum_inverse_translation_error_m', 3),
                ('inverse rad', 'inverse_rotation_error_rad', 'maximum_inverse_rotation_error_rad', 3)):
            value, limit = row.get(key), cfg.get(threshold)
            if value is not None and (key.startswith('scout_') or not row.get('accepted')):
                values.append(compare(label, value, limit, maximum=True, digits=digits))
        if reason == 'gicp_consistency_rejected':
            for side in ('forward', 'reverse'):
                key = side + '_gicp_inliers'
                values.append(compare(side + ' inliers', row.get(key), cfg.get('minimum_gicp_inliers'), digits=0))
            if 'forward_converged' in row:
                values.append('converged (forward/reverse)=%d/%d' % (bool(row['forward_converged']), bool(row['reverse_converged'])))
            if row.get('failed_checks'):
                values.append('failed=' + ','.join(row['failed_checks']))
        if row.get('accepted') and row.get('accepted_by') == 'overlap':
            values.append('accepted by overlap rescue=%s/%s >= %s' % (
                number(row.get('coverage_target')), number(row.get('coverage_source')),
                number(cfg.get('overlap_rescue_min'))))
        return ' | '.join(values)

    def event(self, row):
        event = row.get('event')
        stamp = row.get('simulation_stamp_s', self.sim_s)
        if isinstance(stamp, (int, float)) and math.isfinite(stamp):
            self.sim_s = max(self.sim_s, stamp)
        if event == 'pipeline_contract':
            if self.contract:
                return
            self.contract = row
            cfg = row.get('acceptance', {})
            crop = row.get('submap_crop_xy_m', 0)
            self.line('settings', '%s > %s | minimum region=%s cells | KISS>=%s | GICP<=%s | submap=%s' % (
                row.get('affinity', '?'), number(row.get('threshold')), number(row.get('min_area'), 0),
                number(cfg.get('minimum_kiss_inliers'), 0), number(cfg.get('maximum_error_per_inlier')),
                '%s x %s m' % (number(crop, 1), number(crop, 1)) if crop else 'no XY limit'), stamp)
        elif event == 'descriptor_received':
            robot = row.get('robot_id', '?')
            self.history[robot] = max(self.history.get(robot, 0), row.get('keyframe_id', 0))
        elif event == 'origin_reset':
            self.edges.clear()
            self.verified = False
            self.origin_reset_s = stamp
            self.history.pop(row.get('robot_id'), None)
            self.line('origin changed', row.get('robot_id', '?') + ' | map connections shown so far are cleared', stamp)
        elif event == 'selection':
            self.last_selection = row
            if row.get('exchange_a') and row.get('exchange_b') and not row.get('selection_error'):
                return
            threshold = row.get('threshold', self.contract.get('threshold'))
            maximum, area = row.get('affinity_max'), row.get('max_region_area')
            minimum = row.get('min_area', self.contract.get('min_area'))
            if row.get('selection_error'):
                reason = row['selection_error']
                text = reason + ' | ' + compare('region candidates', row.get('max_region_candidates'),
                    row.get('maximum_region_candidates'), maximum=True, digits=0)
            elif maximum is not None and threshold is not None and maximum <= threshold:
                reason, text = 'affinity', 'no candidate: affinity maximum=%s <= %s' % (number(maximum), number(threshold))
            elif area is not None and minimum is not None and area < minimum:
                reason, text = 'area', 'region too small: bbox=%s < %s cells; affinity maximum=%s' % (
                    number(area, 0), number(minimum, 0), number(maximum))
            else:
                reason, text = 'selection', 'no candidate selected: affinity maximum=%s, limit>%s; minimum region=%s cells' % (
                    number(maximum), number(threshold), number(minimum, 0))
            self.wait(row, reason, text)
        elif event in ('unchanged_exchange_not_repeated', 'selection_unavailable'):
            merged = {**self.last_selection, **row}
            if event == 'selection_unavailable' and self.last_selection.get('selection_error'):
                return
            self.wait(merged, event, row.get('reason', 'the same scans were already tried; waiting for a new candidate'))
        elif event == 'selected_scan_exchange_started':
            rid = row['request_id']
            if rid in self.requests:
                return
            self.requests[rid] = row
            score, threshold = comparison_values(row.get('descriptor_similarity'),
                row.get('threshold', self.last_selection.get('threshold', self.contract.get('threshold'))))
            self.line('request', '#%s %s | affinity=%s (limit>%s) | scans=%s/%s' % (
                rid, self.pair(row), score, threshold,
                number(row.get('unique_scans_a'), 0), number(row.get('unique_scans_b'), 0)), stamp)
        elif event == 'registration_stopped_after_verified_map':
            rid = row.get('request_id')
            if rid is not None:
                self.cancelled.add(rid)
            pending = ' | pending #%s cancelled' % rid if rid is not None else ''
            self.line('stopped', 'the whole map is verified, no further registration' + pending, stamp)
        elif event in ('selected_scan_identity_rejected', 'selected_scan_payload_rejected'):
            points = row.get('point_count') if event == 'selected_scan_identity_rejected' else row.get('decoded_points')
            self.line('scan rejected', '#%s %s | %s keyframe=%s/%s | points=%s/%s bytes=%s/%s | %s' % (
                row.get('request_id', '?'), self.pair(row), row.get('robot_id', '?'),
                number(row.get('keyframe_id'), 0), number(row.get('expected_keyframe_id'), 0),
                number(points, 0), number(row.get('expected_point_count'), 0),
                number(row.get('payload_bytes'), 0), number(row.get('expected_payload_bytes'), 0),
                row.get('reason', event)), stamp)
        elif event in ('registration_result', 'attempt_failed'):
            rid = row['request_id']
            if rid in self.results:
                return
            details = read_json(self.run / 'official_commerge' / ('attempt_%s' % rid) / 'registration.json')
            # The event is authoritative: an origin may change AFTER the worker wrote its result.
            row = {**details, **row}
            if event == 'attempt_failed':
                row['accepted'] = False
            self.results[rid] = row
            crop = row.get('submap_crop_xy_m', 0)
            if crop:
                self.line('submap', '#%s %s | %s x %s m | points target=%s->%s source=%s->%s' % (
                    rid, self.pair(row), number(crop, 1), number(crop, 1),
                    number(row.get('target_points_before_crop'), 0), number(row.get('target_point_count'), 0),
                    number(row.get('source_points_before_crop'), 0), number(row.get('source_point_count'), 0)), stamp)
            if event == 'attempt_failed':
                started = self.requests.get(rid, {}).get('simulation_stamp_s')
                elapsed = row.get('request_wait_s', stamp - started if started is not None else None)
                text = '%s | received target=%s/%s source=%s/%s | waited=%ss (limit %ss)' % (
                    row.get('reason'), number(row.get('received_scans_a'), 0), number(row.get('expected_scans_a'), 0),
                    number(row.get('received_scans_b'), 0), number(row.get('expected_scans_b'), 0),
                    number(elapsed, 1), number(row.get('scan_wait_s', self.contract.get('scan_wait_s')), 1))
            else:
                text = self.metrics(row)
                if not row.get('accepted'):
                    text += ' | reason=' + row.get('reason', 'not recorded')
            self.line('accepted' if row.get('accepted') else 'rejected', '#%s %s | %s' % (rid, self.pair(row), text), stamp)

    def map_log(self, line):
        stamp = log_time(line, self.sim_s)
        accepted = re.search(r'Accepted Commerge map edge (\w+) <- (\w+) request=(\d+) confirmations=(\d+)', line)
        if accepted:
            if stamp < self.origin_reset_s:
                return  # Delayed stdout from an earlier local-origin epoch.
            a, b, rid, confirmations = accepted.groups()
            key = tuple(sorted((a, b)))
            if self.edges.get(key) != rid:
                self.edges[key] = rid
                self.line('connected', '#%s %s <- %s | map connection made (confirmations %s)' % (rid, a, b, confirmations), stamp)
        rejected = re.search(r'Rejected map-frame registration request=(\d+) reason=(\S+)', line)
        if rejected and rejected.groups() not in self.map_rejections:
            self.map_rejections.add(rejected.groups())
            rid, reason = rejected.groups()
            self.line('map rejected', '#%s %s | %s' % (rid, self.pair({'request_id': int(rid)}), reason), stamp)
        if 'Commerge map component invalidated for new session' in line:
            robot = re.search(r'robot=(\w+)', line)
            if robot:
                self.edges = {pair: rid for pair, rid in self.edges.items() if robot[1] not in pair}

    def summary(self, status=None, force=False):
        status = status or {}
        self.sim_s = max(self.sim_s, status.get('sim_s', 0))
        if status.get('verified_joint_map') and not self.verified and status.get('sim_s', 0) >= self.origin_reset_s:
            self.verified = True
            self.line('complete', 'the joint map of all robots is verified')
        if not force and self.sim_s - self.last_summary < 30:
            return
        self.last_summary = self.sim_s
        approved = sum(bool(r.get('accepted')) for r in self.results.values())
        groups = [{r} for r in self.contract.get('robot_ids', sorted(self.history))]
        for a, b in self.edges:
            connected = [g for g in groups if a in g or b in g]
            if connected:
                groups = [g for g in groups if g not in connected] + [set().union(*connected)]
        connected = ' / '.join('+'.join(sorted(g)) for g in sorted(groups, key=lambda g: sorted(g))) or 'unknown'
        pending = len(set(self.requests) - set(self.results) - self.cancelled)
        self.line('summary', 'requests=%d accepted=%d rejected=%d pending=%d | map connections=%s | whole team=%s' % (
            len(self.requests), approved, len(self.results) - approved, pending,
            connected, 'verified' if self.verified else 'not complete'))
        if not self.requests:
            counts = ', '.join('%s=%s' % (r, self.history.get(r, 0))
                               for r in self.contract.get('robot_ids', sorted(self.history)))
            self.line('input', 'latest keyframe id received: ' + (counts or 'waiting for the server log'))
        if force and self.results:
            reasons = Counter(r.get('reason', 'not recorded') for r in self.results.values() if not r.get('accepted'))
            if reasons:
                self.line('rejections', ', '.join('%s=%d' % item for item in reasons.most_common()))

    def poll(self, summarize=True):
        # Each stream keeps its own cursor. Reopen/append never republishes a request/result.
        pending = []
        for name, tail, consume in (('events.jsonl', self.events, None), ('launch.log', self.launch, self.map_log)):
            try:
                for line in tail.read():
                    if consume:
                        if 'Commerge map' in line or 'Rejected map-frame registration' in line:
                            pending.append((log_time(line, self.sim_s), len(pending), 'map',
                                            re.sub(r'\x1b\[[0-9;]*m', '', line)))
                    else:
                        try:
                            row = json.loads(line)
                            if isinstance(row, dict):
                                stamp = row.get('simulation_stamp_s', self.sim_s)
                                if number(stamp) == '?':
                                    raise ValueError('invalid timestamp')
                                pending.append((stamp, len(pending), 'event', row))
                        except (ValueError, KeyError, TypeError) as error:
                            if name not in self.warnings:
                                self.warnings.add(name)
                                self.line('log warning', '%s: incomplete or wrong record skipped (%s)' % (name, type(error).__name__))
            except OSError as error:
                if name not in self.warnings:
                    self.warnings.add(name)
                    self.line('log warning', '%s: %s' % (name, error))
        # Preserve event-time order when opening an old run or reading a burst.
        for _, _, kind, row in sorted(pending):
            try:
                self.event(row) if kind == 'event' else self.map_log(row)
            except (ValueError, KeyError, TypeError):
                if 'schema' not in self.warnings:
                    self.warnings.add('schema')
                    self.line('log warning', 'unsupported record skipped')
        if summarize:
            self.summary(read_json(self.run / 'cpp_controller_status.json'))

    def close(self):
        self.events.close()
        self.launch.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--follow', action='store_true')
    parser.add_argument('--output', type=Path, help='Also save concise lines here; default is stdout only')
    parser.add_argument('--parent-pid', type=int, help='Exit when this runner process disappears')
    args = parser.parse_args()
    if not args.run.is_dir():
        parser.error('Run directory does not exist: ' + str(args.run))
    stream = args.output.open('x') if args.output else None
    console = True
    def write(line):
        nonlocal console
        if stream:
            stream.write(line + '\n')
            stream.flush()
        if console:
            try:
                print(line, flush=True)
            except BrokenPipeError:
                console = False
                sys.stdout = open(os.devnull, 'w')
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    watch = RegistrationWatch(args.run, write)
    write('Registration log: %s (accepted: passed the geometric checks, connected: used in the map, complete: joint map verified)' % args.run.name)
    try:
        while True:
            watch.poll(summarize=args.follow)
            if not args.follow or stopping:
                break
            if args.parent_pid:
                try:
                    os.kill(args.parent_pid, 0)  # Liveness check only; sends no signal.
                except ProcessLookupError:
                    break
            time.sleep(.25)
        watch.poll(summarize=False)
        watch.summary(read_json(args.run / 'cpp_controller_status.json'), force=True)
    finally:
        watch.close()
        if stream:
            stream.close()


if __name__ == '__main__':
    main()
