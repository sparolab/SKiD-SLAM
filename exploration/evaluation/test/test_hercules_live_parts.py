"""common/live_parts.py on a made-up link: each robot announces its map every 10 s; one link is down for a while, then the lost parts are asked for and come."""
import json
import struct

import pytest
from made_run import ROBOTS, Made

import records
from live_parts import live_parts

DOWN, UP, END = 200., 300., 600.
CELLS = 50


class Parts:
    def __init__(self, folder):
        self.made = Made(folder, end=END)
        self.made.add('scene_profile_env.txt', 'SKID_COOP_ASK_MISSING=on\n')
        self.end, self.never_up, self.length = END, False, 1000
        self.times = [float(t) for t in range(10, int(END) - 40, 10)]
        self.lost = [n for n, t in enumerate(self.times, 1) if DOWN <= t < UP]      # robot1 -> robot2 and back
        self.closed, self.missing, self.topic, self.pieces, self.plan = UP + 3, [], 'coop_parts', 1, 700.

    def rows(self):
        made, cut = self.made, lambda a, b: {a, b} == {'robot1', 'robot2'}
        log = []
        for a in ROBOTS:
            with open(made.path + '/coop_known_%s.bin' % a, 'wb') as f:
                f.write(b''.join(struct.pack('<dI', t, CELLS) + bytes(16 * CELLS) for t in self.times))
            for b in ROBOTS:
                if a == b:
                    continue
                size = 12 + 8 + 4 + 9 + 16 * CELLS
                log += [(t + .1, a, b, '%s_to_%s' % (self.topic, b), size, int(not (self.never_up or cut(a, b) and n in self.lost))) for n, t in enumerate(self.times, 1)]
                if cut(a, b) and self.pieces:
                    log += [(UP + 1, a, b, 'coop_ask_to_%s' % b, 60, 1)] + [(UP + 2 + .1 * k, a, b, 'coop_piece_to_%s' % b, 1000, 1) for k in range(self.pieces)]
            mates = {b: dict(map=dict(latest=len(self.times), missing=self.missing if self.never_up or cut(a, b) else []), terrain=dict(latest=0, missing=[])) for b in ROBOTS if b != a}
            view = [dict(event='gaps_closed', stamp_s=self.closed, mate=b) for b in ROBOTS if b != a and cut(a, b) and self.closed] + [dict(event='parts', stamp_s=self.end - 1, mates=mates)]
            made.write('coop_view_%s.jsonl' % a, ''.join(json.dumps(e) + '\n' for e in view))
            if self.plan:
                made.cbba[a][1]['data']['plan_ms'] = self.plan
        made.write('link_log.csv', 't,src,dst,name,bytes,delivered\n' + ''.join('%.1f,%s,%s,%s,%d,%d\n' % x for x in sorted(log)))
        made.write('link_state.csv', 't,src,dst,up,rssi_dbm\n' + ''.join('%g,%s,%s,%d,-60\n' % (t, a, b, up) for t, up in (((5, 0),) if self.never_up else ((5, 1), (DOWN, 0), (UP, 1))) for a in ROBOTS for b in ROBOTS if a != b and (t == 5 or cut(a, b))))
        made.write('process_memory.csv', 'wall_s,pid,name,rss_mb,anon_mb,file_mb\n' + ''.join('%d,%d,/%s/coop_view,30,%d,5\n' % (w, n, r, 20 + w) for w in (0, 9) for n, r in enumerate(ROBOTS)))
        return records.tried('lost map parts', live_parts, made.run(), dict(length_s=self.length))


@pytest.fixture
def parts(tmp_path):
    return Parts(tmp_path)


def missed(rows):
    return [r['note'] for r in rows if r['answer'] == 'no']


def test_lost_and_brought_back(parts):
    rows = parts.rows()
    assert not missed(rows) and [r['answer'] for r in rows if 'gaps closed' in r['note']].count('yes') == 2      # the other four links were never down
    assert [r['answer'] for r in rows if 'it could have come' in r['note']].count('yes') == 2
    assert rows[-1]['value'] == '%d of %d lost cells came back, %d announced' % (2 * CELLS * 10, 2 * CELLS * 10, 6 * CELLS * len(parts.times))
    assert any('9.0 MB' in r['value'] for r in rows)


def test_nothing_was_lost(parts):
    """in a run of full length that is good, and only the last row says that nothing was shown"""
    parts.lost, parts.pieces, parts.closed, parts.length = [], 0, None, END - 20
    answers = [r['answer'] for r in parts.rows()]
    assert set(answers[:-1]) == {'yes'} and answers[-1] == 'not shown'


def test_no_link_and_no_auction_yet(tmp_path):
    """100 s, no link was ever up: nothing could fail, and nothing that needs a contact is called good"""
    p = Parts(tmp_path)
    p.made = Made(tmp_path, end=100.)
    p.made.add('scene_profile_env.txt', 'SKID_COOP_ASK_MISSING=on\n')
    p.end, p.never_up, p.pieces, p.closed, p.plan, p.times = 100., True, 0, None, None, [10., 20., 30., 40., 50.]
    p.missing = [[1, 5]]
    for r in ROBOTS:
        p.made.cbba[r] = [dict(event='state', stamp_s=9., data={})]
    rows = p.rows()
    assert not missed(rows)
    for words in ('gaps closed', 'it could have come', 'sent again', 'requests of', 'pieces to', 'the longest planning', 'shown in this run'):
        assert {r['answer'] for r in rows if words in r['note']} == {'not shown'}, words


def test_never_brought_back(parts):
    parts.pieces, parts.closed, parts.missing = 0, None, [[parts.lost[0], parts.lost[-1]]]
    notes = missed(parts.rows())
    assert sum('gaps closed' in n for n in notes) == 2 and sum('it could have come' in n for n in notes) == 2 and len(notes) == 4


def test_brought_back_too_late(parts):
    parts.closed = UP + 60
    assert [n for n in missed(parts.rows()) if 'gaps closed' not in n] == []
    assert len(missed(parts.rows())) == 2


def test_sent_without_numbers(parts):
    parts.topic = 'coop_known'
    assert {'every robot sent numbered parts to every other', 'no map or terrain went without numbers'} <= set(missed(parts.rows()))


def test_too_many_pieces_and_a_slow_plan(parts):
    parts.pieces, parts.plan = 22, 5001.
    assert {'sent again', 'pieces to one robot in any 10 s', 'the longest planning of an auction round'} <= set(missed(parts.rows()))


def test_a_fault_beside_a_missing_record(parts):
    parts.topic = 'coop_known'
    parts.rows()
    parts.made.drop('coop_view_robot2.jsonl')
    assert 'no map or terrain went without numbers' in missed(records.tried('lost map parts', live_parts, parts.made.run(), {}))


def test_switched_off_or_a_record_missing(parts):
    parts.rows()
    parts.made.drop('coop_known_robot2.bin')
    run = parts.made.run()
    rows = records.tried('lost map parts', live_parts, run, {})
    assert rows[0]['answer'] == 'not shown' and 'coop_known_robot2.bin' in rows[0]['note'] and not missed(rows)
    run.env['SKID_COOP_ASK_MISSING'] = 'off'
    assert [r['answer'] for r in live_parts(run, {})] == ['not shown']
