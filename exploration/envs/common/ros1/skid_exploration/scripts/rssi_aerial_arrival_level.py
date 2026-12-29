#!/usr/bin/env python3
"""Arrival level of a flying robot (SKID_RSSI_GBPLANNER=true on a drone with SKID_R<n>_PLANNER=gbplanner).

The arrival judge (tare_planner rf_arrival_state.h, unchanged, inside rssi_planner_inlet_node) compares the
received level with two thresholds (SKID_ARRIVAL_DBM, SKID_TOUCH_DBM). A level is a 3D distance to the anchor's
antenna; the thresholds were set for robots on the ground, for which they are two horizontal distances. A drone
that flies higher above the anchor's antenna than the touch distance never reaches the touch level, and at any
height its two distances are shorter than a ground robot's.

This node gives the judge the level a ground robot's antenna would receive at the drone's horizontal position, so
that every robot arrives at the same horizontal distances. With the free-space decay the guidance already assumes
(level = P0 - 20 log10 d):

    d    = 10 ^ ((P0 - level) / 20)                      3D distance to the anchor's antenna, from the level
    dh   = (height above ground + antenna above body) - anchor antenna above ground      the drone's own height
    r^2  = max(0, d^2 - dh^2)                            horizontal distance
    out  = P0 - 10 log10(max(r^2 + dh_ref^2, d_min^2))   level at the reference antenna height at that distance

Information used: the received level; the drone's height above the ground it has measured under itself (the
flight backend's status; the last measured ground height while the ground below is not observed; with
SKID_DRONE_NEARBY_GROUND=on the ground around it, never the roof of a car that it is above); and the radio
set-up every robot is configured with: transmit power and frequency (P0, the level at 1 m), the mounting height
of the anchor's antenna above its floor, the antenna heights of the robots. The anchor's position is not used
and not read. Assumed: free space, and the ground under the drone at the height of the anchor's floor.

  in   /<robot>/rf_arrival_sample         (rf_arrival_sample_v1, from rssi_gradient_exploration)
       /<robot>/aerial/status             (skid_aerial_navigation/AerialStatus)
  out  /<robot>/rf_arrival_sample_level   the same samples with rssi_dbm replaced (measured_rssi_dbm keeps the
                                          measurement); a sample is passed on unchanged while no height is known,
                                          and when it is not a level of the configured anchor (rssi_source_id)
  log  <log_dir>/<robot>_rf_arrival_level.jsonl
"""
import json
import math
import os

import rospy
from skid_aerial_navigation.msg import AerialStatus
from std_msgs.msg import String


def equivalent_level(level, p0, dh, dh_ref, d_min):
    """(level a receiver dh_ref below/above the anchor's antenna gets at the same horizontal distance, that
    horizontal distance, the 3D distance of the measurement)."""
    d = 10.0 ** ((p0 - level) / 20.0)
    r2 = max(0.0, d * d - dh * dh)
    return p0 - 10.0 * math.log10(max(r2 + dh_ref * dh_ref, d_min * d_min)), math.sqrt(r2), d


class ArrivalLevel:
    def __init__(self):
        gp = rospy.get_param
        self.robot = gp('~robot')
        source = self.source = gp('~rssi_source_id', 'anchor_1')
        radio = gp('~radio_config_ns', '/sionna_observation').rstrip('/')
        # The radio set-up: explicit parameters, else the RF configuration every robot's radio is described by.
        frequency = float(gp('~frequency_hz', gp(radio + '/frequency_hz')))
        tx_power = float(gp('~tx_power_dbm', gp(radio + '/radios/%s/tx_power_dbm' % source)))
        self.anchor_height = float(gp('~anchor_antenna_height_m',
                                      gp(radio + '/radios/%s/installation/height_above_floor_m' % source)))
        self.antenna_above_body = float(gp('~antenna_above_body_m',
                                           gp(radio + '/radios/%s/base_to_antenna_xyz' % self.robot)[2]))
        self.reference_height = float(gp('~reference_antenna_height_m'))   # a ground robot's antenna above ground
        self.d_min = float(gp('~distance_min_m', gp(radio + '/distance_min_m', 1.0)))
        self.p0 = tx_power + 20.0 * (math.log10(299792458.0) - math.log10(4.0 * math.pi) - math.log10(frequency))
        self.dh_ref = self.anchor_height - self.reference_height
        self.status_age = float(gp('~status_max_age_s', 2.0))
        self.ground = None        # last measured ground height under the body, <robot>/map
        self.body_z = None
        self.status_stamp = None
        self.ground_fresh = False
        self.count = self.passed = 0
        self.log = None
        log_dir = gp('~log_dir', '')
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                self.log = open(os.path.join(log_dir, '%s_rf_arrival_level.jsonl' % self.robot), 'a', buffering=1)
            except OSError as error:
                rospy.logerr('rssi_aerial_arrival_level: no log (%s)', error)
        ns = '/' + self.robot
        self.pub = rospy.Publisher(ns + '/rf_arrival_sample_level', String, queue_size=64)
        rospy.Subscriber(ns + '/aerial/status', AerialStatus, self.on_status, queue_size=5)
        rospy.Subscriber(ns + '/rf_arrival_sample', String, self.on_sample, queue_size=512)
        self.write({'event': 'started', 'p0_dbm': round(self.p0, 3), 'anchor_antenna_height_m': self.anchor_height,
                    'antenna_above_body_m': self.antenna_above_body,
                    'reference_antenna_height_m': self.reference_height,
                    'reference_height_difference_m': round(self.dh_ref, 3), 'distance_min_m': self.d_min})
        rospy.loginfo('%s: arrival level at the reference antenna height: P0 %.2f dBm, anchor antenna %.2f m, '
                      'reference antenna %.2f m above ground', self.robot, self.p0, self.anchor_height,
                      self.reference_height)

    def write(self, row):
        if self.log is None:
            return
        row['robot'], row['sim_s'] = self.robot, round(rospy.get_time(), 3)
        try:
            self.log.write(json.dumps(row) + '\n')
        except (OSError, ValueError):
            pass

    def on_status(self, msg):
        z = msg.body_position.z
        if not math.isfinite(z):
            return
        self.body_z, self.status_stamp = z, msg.header.stamp
        known, ground = (msg.range_known, msg.range_ground) if msg.nearby_ground else (msg.ground_known, msg.ground_height)
        self.ground_fresh = bool(known) and math.isfinite(ground)
        if self.ground_fresh:
            self.ground = ground

    def on_sample(self, msg):
        try:
            sample = json.loads(msg.data)
            level = float(sample['rssi_dbm'])
        except (ValueError, KeyError, TypeError):
            return
        self.count += 1
        now = rospy.Time.now()
        # Only the level of the anchor this node knows the mounting height of; another source's level passes as it is.
        known = self.ground is not None and self.status_stamp is not None and math.isfinite(level) and \
            abs((now - self.status_stamp).to_sec()) <= self.status_age and \
            sample.get('rf_source_id', self.source) == self.source
        row = {'event': 'sample', 'stamp_s': sample.get('source_stamp_s'), 'measured_dbm': round(level, 3)}
        if known:
            agl = self.body_z - self.ground
            dh = agl + self.antenna_above_body - self.anchor_height
            out, r, d = equivalent_level(level, self.p0, dh, self.dh_ref, self.d_min)
            sample['measured_rssi_dbm'] = level
            sample['rssi_dbm'] = out
            sample['height_difference_m'] = dh
            row.update(level_dbm=round(out, 3), agl_m=round(agl, 3), height_difference_m=round(dh, 3),
                       distance_m=round(d, 3), horizontal_m=round(r, 3), ground_measured_now=self.ground_fresh)
        else:
            self.passed += 1
            row.update(level_dbm=round(level, 3) if math.isfinite(level) else None, agl_m=None)
        self.pub.publish(String(data=json.dumps(sample, separators=(',', ':'))))
        self.write(row)


if __name__ == '__main__':
    rospy.init_node('rssi_aerial_arrival_level')
    ArrivalLevel()
    rospy.spin()
