"""Line 1: every pair of robots exchanged messages, in both directions, while their radio link was up."""
import csv
import itertools

from records import row, whole


def links(run, options):
    states = list(csv.DictReader(open(run.need('link_state.csv'))))
    messages = [m for m in csv.DictReader(open(run.need('link_log.csv'))) if m['delivered'] == '1']
    rows = []
    for a, b in itertools.combinations(run.robots, 2):
        up = next((float(s['t']) for s in states if {s['src'], s['dst']} == {a, b} and s['up'] == '1'), None)
        sent = [[float(m['t']) for m in messages if (m['src'], m['dst']) == way] for way in ((a, b), (b, a))]
        ok = up is not None and all(sent)
        # the relay holds a message while the link is down and logs it at the time it was sent, so none counts as earlier than the link
        value = 'first link %.1f s, first delivered %s s, %d / %d messages' % (
            up, ' / '.join('%.1f' % max(t[0], up) for t in sent), len(sent[0]), len(sent[1])) if ok else 'no link' if up is None else 'link, but no messages in both directions'
        rows.append(row(1, 'yes' if ok else 'no' if whole(run, options) else 'not shown', value, 'both directions', '%s-%s' % (run.name[a], run.name[b])))
    return rows
