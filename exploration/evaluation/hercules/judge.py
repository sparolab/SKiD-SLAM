"""Which program decides which line in town and city. ../common/records.py says what a row is."""
import json

import corrected
import frames
import health
import links
import live_parts
import registrations
import simulator
import standing
import team
from border import border
from contact import contact
from drone_report import drone_report
from records import row, tried
from relative_error import relative_error


def gathering(run, options):
    return team.judge(run, options, json.load(open(options.get('map') or run.need('map.json')))['anchor'][:2])


def judge(run, options):
    rows = []
    for line, part in ((1, links.links), ((2, 5, 6), gathering), (3, registrations.judge), (4, frames.first_auction_frame), (7, health.dead), (7, health.falls),
                       (7, simulator.samples), (7, simulator.readers), (7, simulator.floor), (8, simulator.delay), (9, frames.common_frame), ('9, beside', relative_error),
                       (10, contact), (11, corrected.judge), ((12, 13), standing.judge)):
        rows += tried(line, part, run, options)
    rows += tried(14, border, run, options) if run.scene == 'city' else [row(14, '', note='no border in this scene')]
    for line, part in (('robots', simulator.overlaps), ('drone, sees itself', simulator.near_points), ('drone', drone_report), (live_parts.LINE, live_parts.live_parts)):
        rows += tried(line, part, run, options)
    return rows
