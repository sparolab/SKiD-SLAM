import json

from skid_muitare.merge import report

PAIR = ['robot1', 'robot2']


def rows():
    return [
        {'t': 100.0, 'event': 'selection', 'pair': PAIR, 'length': 0, 'valid': False},
        {'t': 105.0, 'event': 'selection', 'pair': PAIR, 'length': 2, 'valid': False, 'reason': 'too_short'},
        {'t': 110.0, 'event': 'selection', 'pair': PAIR, 'length': 9, 'valid': True, 'reason': ''},
        {'t': 111.0, 'event': 'registration', 'pair': PAIR, 'accepted': True, 'reason': 'inner_connection_below_threshold'},
        {'t': 111.0, 'event': 'active_merge_assigned', 'pair': PAIR, 'agent': 'robot2', 'w': 0.033, 'length': 9},
        {'t': 150.0, 'event': 'state', 'pair': PAIR, 'agent': 'robot2', 'state': 'ACTIVE_MERGE'},
        {'t': 270.5, 'event': 'active_merge_finished', 'pair': PAIR, 'agent': 'robot2', 'state': 'INVALID',
         'reason': 'verification_gain_below_threshold'},
        {'t': 300.0, 'event': 'selection', 'pair': PAIR, 'length': 21, 'valid': True, 'reason': ''},
        {'t': 301.0, 'event': 'registration', 'pair': PAIR, 'accepted': False, 'reason': 'registration_rejected'},
        {'t': 310.0, 'event': 'selection', 'pair': PAIR, 'length': 21, 'valid': True, 'reason': ''},
        {'t': 311.0, 'event': 'registration', 'pair': PAIR, 'accepted': True, 'reason': 'inner_connection_reached'},
        {'t': 311.0, 'event': 'submap_merge', 'pair': PAIR},
        {'t': 311.0, 'event': 'submap_merge', 'pair': PAIR, 'w': 0.533, 'length': 21},
        {'t': 312.0, 'event': 'active_merge_assigned', 'pair': ['robot1', 'robot3'], 'agent': 'robot3', 'w': 0.1, 'length': 12},
        {'t': 315.0, 'event': 'counts', 'scans_asked': 61, 'scans_here': 60, 'scans_missing': 1, 'link_scan_bytes': 152544,
         'select_s': 3.5, 'select_max_s': 0.9, 'register_calls': 3, 'register_failures': 0},
    ]


def test_summary_counts_sequences_registrations_and_every_active_merge():
    s = report.summary(rows())
    assert s['selections'] == 5 and s['sequences'] == 4
    assert dict(s['lengths']) == {2: 1, 9: 1, 21: 2} and dict(s['sequences_not_valid']) == {'too_short': 1}
    assert dict(s['registrations']) == {'accepted: inner_connection_below_threshold': 1, 'refused: registration_rejected': 1,
                                        'accepted: inner_connection_reached': 1}
    first, second = s['active_merges']
    assert first['agent'] == 'robot2' and first['start_s'] == 11.0 and first['extending_from_s'] == 50.0
    assert first['seconds'] == 159.5 and first['end'] == 'budget of Eq. 3'
    assert second['agent'] == 'robot3' and second['end'] == 'still on at the end of the log' and second['seconds'] is None
    assert s['merges'] == [{'pair': PAIR, 'at_s': 211.0, 'w': 0.533, 'length': 21}]
    assert s['counts']['scans_missing'] == 1


def test_text_and_a_log_cut_at_the_end(tmp_path):
    path = tmp_path / 'muitare_merge.jsonl'
    path.write_text('\n'.join(json.dumps(r) for r in rows()) + '\n{"t": 316.0, "event": "sel')
    text = report.text(report.summary(report.read(str(path))))
    assert 'ActiveMerge: 2' in text and 'for 160 s: budget of Eq. 3' in text and 'not ended' in text
    assert 'merge robot1 - robot2 at 211 s: w 0.533, 21 keyframes' in text
    assert 'scans asked / here / missing: 61 / 60 / 1' in text
    assert 'no merge' in report.text(report.summary([]))
