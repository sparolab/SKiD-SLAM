"""Map and terrain parts that a radio link lost, with SKID_COOP_ASK_MISSING=on: did they come back, and what did it cost? A report beside the 14 lines.

Every robot numbers the parts it sends; a teammate that misses numbers asks for them when the link is up again, and gets the cells in pieces.
Read from: coop_known_<robot>.bin (a robot's own map announcements), link_log.csv and link_state.csv (what the link delivered), coop_view_<robot>.jsonl
(which numbers are missing), coop_cbba_<robot>.jsonl (time to plan an auction), process_memory.csv."""
import csv
import itertools
import math
import re
import struct
from collections import Counter, defaultdict, namedtuple

from records import Missing, row, whole

LINE = 'lost map parts'
ROS, HEAD, WHERE = 12, 8, 9     # bytes: of the ROS header in link_log.csv, of a number, of the place in a map announcement
CELL, PIECE = 16, 4096          # bytes of a cell, cells of a piece
STATUS = 16                     # bytes: a message of this size or less is a status, no part
HELD_S = 30                     # the relay drops a message this long after a link went down
GRACE_S = 15                    # a contact closes the gaps within this and 1 s for every piece

Part = namedtuple('Part', 'number t size delivered cells')


def announcements(path):
    """[(stamp, cells)] of one robot's own map, number n at place n - 1"""
    data, at, out = open(path, 'rb').read(), 0, []
    while at + 12 <= len(data):
        stamp, cells = struct.unpack_from('<dI', data, at)
        at += 12 + CELL * cells
        if at > len(data):
            break
        out.append((stamp, cells))
    return out


def link_log(run):
    """{(sender, receiver, topic): [(t, bytes, delivered)] by time}, the last time"""
    out, end = defaultdict(list), 0.
    for m in csv.reader(open(run.need('link_log.csv')).readlines()[1:]):
        if len(m) == 6:
            out[m[1], m[2], re.sub(r'_to_.*', '', m[3])].append((float(m[0]), int(m[4]) - ROS, m[5] == '1'))
            end = max(end, float(m[0]))
    for v in out.values():
        v.sort(key=lambda x: x[0])
    return out, end


def parts(messages, known):
    """(map parts, terrain parts) of one direction. Map parts are found by their size, in the order they were announced; the others are terrain"""
    maps, terrain = [], []
    for t, size, delivered in messages:
        if size <= STATUS:
            continue
        if len(maps) < len(known):
            stamp, cells = known[len(maps)]
            body = WHERE + CELL * cells + HEAD
            if size in (body + 4, body + 8) and -1 <= t - stamp <= 5:
                maps.append(Part(len(maps) + 1, t, size, delivered, cells))
                continue
        terrain.append(Part(len(terrain) + 1, t, size, delivered, max(0, size - HEAD - 4) // 5))
    return maps, terrain


def contacts(states, a, b, end):
    """[(from, to)] in which the link was up in both directions"""
    times = sorted({t for way in ((a, b), (b, a)) for t, _ in states[way]})
    up = lambda way, t: next((u for s, u in reversed(states[way]) if s <= t), False)
    out = []
    for t in times:
        both = up((a, b), t) and up((b, a), t)
        if both and (not out or out[-1][1] is not None):
            out.append([t, None])
        if not both and out and out[-1][1] is None:
            out[-1][1] = t
    return [(x, end if y is None else y) for x, y in out]


def pieces(found):
    return math.ceil(sum(p.cells for p in found) / PIECE)


def most(times, seconds):
    """the largest number of these times in any window"""
    first = n = 0
    for i, t in enumerate(times):
        while t - times[first] > seconds:
            first += 1
        n = max(n, i - first + 1)
    return n


def live_parts(run, options):
    if run.env.get('SKID_COOP_ASK_MISSING') != 'on':
        return [row(LINE, 'not shown', note='SKID_COOP_ASK_MISSING was off')]
    rows = []

    def check(ok, value, limit, note, came_up=True):      # came_up: was there anything yet that this row could have failed at?
        rows.append(row(LINE, 'no' if not ok else 'yes' if came_up or whole(run, options) else 'not shown', value, limit, note))
    known, view = {}, {}
    for r in run.robots:      # a missing record of one robot does not hide what the others' show
        try:
            known[r], view[r] = announcements(run.need('coop_known_%s.bin' % r)), run.jl('coop_view_%s.jsonl' % r, must=True)
        except Missing as e:
            known.pop(r, None)
            rows.append(row(LINE, 'not shown', '', '', '%s: %s' % (run.name[r], e)))
    robots = list(known)
    if len(robots) < 2:
        return rows
    log, end = link_log(run)
    if not log:
        raise Missing('anything in link_log.csv')
    states = defaultdict(list)
    for s in csv.DictReader(open(run.need('link_state.csv'))):
        states[s['src'], s['dst']].append((float(s['t']), s['up'] == '1'))
    pairs = list(itertools.permutations(robots, 2))      # (sender, receiver)
    name = lambda a, b: '%s to %s' % (run.name[a], run.name[b])

    # 1. the function was on, and its programs lived to the end
    check(all(log.get((a, b, 'coop_parts')) for a, b in pairs), '', '', 'every robot sent numbered parts to every other')
    check(not any(k[2] in ('coop_known', 'coop_terrain') for k in log), '', '', 'no map or terrain went without numbers')
    last = {r: [e for e in view[r] if e['event'] == 'parts'][-1:] for r in robots}
    check(all(last[r] and last[r][0]['stamp_s'] >= end - 10 for r in robots), ', '.join('%s %s' % (run.name[r], '%.0f s' % last[r][0]['stamp_s'] if last[r] else 'never') for r in robots), 'within 10 s of the end', 'coop_view wrote its last state')
    check(not any(e['event'] == 'no_parts_from' for r in robots for e in view[r]), '', '', 'no robot missed the numbers of one it heard')

    # 2. what was lost, and what came back
    total = Counter()
    for a, b in pairs:
        maps, terrain = parts(log[a, b, 'coop_parts'], known[a])
        late = [k for k, (t, _) in enumerate(known[a]) if k >= len(maps) and t < end - 35]
        check(not late, '%d map announcements' % len(maps) + (', not number %d of %.0f s' % (late[0] + 1, known[a][late[0]][0]) if late else ''), '', name(a, b) + ': all found on the link')

        def missing(part, stream):      # does b say, in its last state, that it has not got this part?
            s = (last[b][0]['mates'].get(a, {}) if last[b] else {}).get(stream)
            return not s or part.number > s['latest'] or any(x <= part.number <= y for x, y in s['missing'])
        lost, lost_terrain = [p for p in maps if not p.delivered], [p for p in terrain if not p.delivered]
        left, left_terrain = [p for p in lost if missing(p, 'map')], [p for p in lost_terrain if missing(p, 'terrain')]
        closed = [e['stamp_s'] for e in view[b] if e['event'] == 'gaps_closed' and e['mate'] == a]
        ups = contacts(states, a, b, end)
        cells = sum(p.cells for p in lost)
        back = cells - sum(p.cells for p in left)
        came = [m for m in log.get((a, b, 'coop_piece'), []) if m[2]]
        if back and not came:
            check(False, '', '', name(a, b) + ': numbers came back without a piece')

        # every contact that is long enough closes the gaps that were there when it began
        slow, seen = [], []
        for t0, t1 in ups:
            before = max([c for c in closed if c < t0], default=-1)
            gap, gap_terrain = ([p for p in q if before < p.t + HELD_S <= t0] for q in (lost, lost_terrain))
            if not gap and not gap_terrain:
                continue
            need = GRACE_S + pieces(gap) + pieces(gap_terrain)
            done = next((c for c in closed if c >= t0), None)
            if done is not None and done <= min(t1, t0 + need):
                seen.append('%.0f s: %d cells, %d terrain parts in %.1f of %d s' % (t0, sum(p.cells for p in gap), len(gap_terrain), done - t0, need))
            elif t1 - t0 < need:
                seen.append('%.0f s: ended after %.1f of %d s, could not have come' % (t0, t1 - t0, need))
            else:
                seen.append('%.0f s: NOT closed in %d s' % (t0, need))
                slow.append(t0)
        check(not slow, '; '.join(seen) or 'no gap at the start of a contact', '%d s and 1 s a piece' % GRACE_S, name(a, b) + ': gaps closed in every contact long enough', bool(seen))

        def could(part):      # was there a contact after the loss, long enough from then on for all that was missing at that moment?
            for t0, t1 in ups:
                begin = max(t0, part.t)
                before = max([c for c in closed if c < begin], default=-1)
                if t1 - begin >= GRACE_S + sum(pieces([p for p in q if before - HELD_S < p.t <= begin]) for q in (lost, lost_terrain)):
                    return True
            return False
        bad, bad_terrain = sum(p.cells for p in left if could(p)), sum(p.size for p in left_terrain if could(p))
        announced = sum(p.cells for p in maps)
        check(bad <= .001 * announced and bad_terrain <= .001 * max(1, sum(p.size for p in lost_terrain)),
              '%d cells, %d bytes of terrain' % (bad, bad_terrain), '%d cells' % (.001 * announced),
              '%s: missing at the end though it could have come. Announced %d cells, lost %d, came back %d, still missing %d; terrain parts lost %d, still missing %d; pieces %d' % (
                  name(a, b), announced, cells, back, cells - back, len(lost_terrain), len(left_terrain), len(came)), any(could(p) for p in lost + lost_terrain))
        total.update(announced=announced, lost=cells, back=back, bytes=sum(p.size for p in maps + terrain), lost_bytes=sum(p.size for p in lost + lost_terrain),
                     pieces=sum(m[1] for m in log.get((a, b, 'coop_piece'), [])), asked=sum(m[1] for m in log.get((a, b, 'coop_ask'), [])),
                     status=sum(m[1] for m in log[a, b, 'coop_parts'] if m[1] <= STATUS),
                     numbers=sum(p.size - WHERE - CELL * p.cells for p in maps) + (HEAD + 8) * len(terrain))

    # 3. bytes and pace
    check(total['pieces'] <= 1.10 * total['lost_bytes'], '%.3f MB for %.3f MB lost' % (total['pieces'] / 1e6, total['lost_bytes'] / 1e6), '1.10 x', 'sent again', total['pieces'] > 0)
    extra = total['numbers'] + total['status'] + total['asked']
    check(extra <= .02 * total['bytes'], '%.2f %% of %.2f MB map and terrain' % (100 * extra / max(1, total['bytes']), total['bytes'] / 1e6), '2 %', 'numbers, status and requests')
    pace = lambda topic, least: max(most([t for t, size, _ in log.get((a, b, topic), []) if size > least], 10.) for a, b in pairs)
    check(pace('coop_ask', 12) <= 11, '%d' % pace('coop_ask', 12), '11', 'requests of one robot to another in any 10 s', pace('coop_ask', 12) > 0)
    check(pace('coop_piece', -math.inf) <= 21, '%d' % pace('coop_piece', -math.inf), '21', 'pieces to one robot in any 10 s', pace('coop_piece', -math.inf) > 0)

    # 4. and 5. the planning of an auction, and the memory
    plans = [(e['data'].get('plan_ms') or 0, e['stamp_s'], run.name[r]) for r in robots for e in run.jl('coop_cbba_%s.jsonl' % r) if e['event'] == 'round']
    rows.append(row(LINE, 'not shown' if not plans else 'yes' if max(plans)[0] <= 5000 else 'no', '%.2f s at %.0f s, %s' % (max(plans)[0] / 1e3, *max(plans)[1:]) if plans else 'no auction', '5 s', 'the longest planning of an auction round'))
    memory = defaultdict(list)
    if run.has('process_memory.csv'):
        for m in csv.reader(open(run.path_to('process_memory.csv')).readlines()[1:]):
            if len(m) > 5 and m[2].endswith('/coop_view'):
                memory[m[2]].append(float(m[4]))
    grown = max([max(v) - v[0] for v in memory.values()], default=0)
    measured = len(memory) >= len(robots) and grown <= 32
    rows.append(row(LINE, 'yes' if measured else 'not shown', '%.1f MB, measured for %d of %d robots' % (grown, len(memory), len(robots)), '32 MB', 'memory kept for lost parts: the growth of coop_view, which holds more than these'))
    rows.append(row(LINE, 'yes' if total['back'] else 'not shown', '%d of %d lost cells came back, %d announced' % (total['back'], total['lost'], total['announced']), '', 'shown in this run'))
    return rows
