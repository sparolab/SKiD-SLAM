#!/usr/bin/env python3

import math
import unittest

from hexplore_rf_sim.ipc_contract import (
    ContractError, LatestSnapshotBuffer, SimulationClockGuard, antenna_pose,
    encoded_size, expected_directed_links, quaternion_from_rpy,
    quaternion_to_sionna_orientation, validate_snapshot)


def snapshot(radios=None):
    if radios is None:
        radios = [{
            "id": radio_id,
            "position": [float(index), 0.0, 1.0],
            "orientation": [0.0, 0.0, 0.0],
            "tx_power_dbm": 20.0,
        } for index, radio_id in enumerate(
            ("base", "robot1", "robot2", "robot3"))]
    return {
        "type": "snapshot", "protocol_version": 1,
        "run_id": 1, "snapshot_id": 1, "source_stamp_sec": 2.0,
        "capture_wall_monotonic_ns": 100, "radios": radios,
    }


class IpcContractTest(unittest.TestCase):
    def test_directed_links_exclude_self_and_keep_direction(self):
        links = expected_directed_links()
        self.assertEqual(len(links), 12)
        self.assertIn(("base", "robot1"), links)
        self.assertIn(("robot1", "base"), links)
        self.assertNotIn(("robot1", "robot1"), links)

    def test_antenna_offset_uses_gazebo_body_orientation(self):
        position, orientation = antenna_pose(
            [10.0, 20.0, 1.0], quaternion_from_rpy(0.0, 0.0, math.pi / 2),
            [1.0, 0.0, 0.8], [0.0, 0.0, 0.0])
        self.assertAlmostEqual(position[0], 10.0, places=9)
        self.assertAlmostEqual(position[1], 21.0, places=9)
        self.assertAlmostEqual(position[2], 1.8, places=9)
        self.assertAlmostEqual(orientation[0], math.pi / 2, places=9)

    def test_sionna_orientation_is_zyx_euler(self):
        orientation = quaternion_to_sionna_orientation(
            quaternion_from_rpy(0.2, -0.3, 0.4))
        self.assertAlmostEqual(orientation[0], 0.4, places=9)
        self.assertAlmostEqual(orientation[1], -0.3, places=9)
        self.assertAlmostEqual(orientation[2], 0.2, places=9)

    def test_latest_buffer_drops_only_superseded_pending_value(self):
        buffer = LatestSnapshotBuffer()
        self.assertFalse(buffer.put({"snapshot_id": 1}))
        self.assertTrue(buffer.put({"snapshot_id": 2}))
        self.assertEqual(buffer.pop()["snapshot_id"], 2)
        self.assertIsNone(buffer.pop())

    def test_simulation_clock_distinguishes_pause_and_reset(self):
        guard = SimulationClockGuard()
        self.assertEqual(guard.observe(100), ("FIRST", 1))
        self.assertEqual(guard.observe(100), ("REPEAT", 1))
        self.assertEqual(guard.observe(101), ("ADVANCE", 1))
        self.assertEqual(guard.observe(2), ("RESET", 2))

    def test_valid_snapshot_and_size(self):
        value = snapshot()
        self.assertIs(validate_snapshot(
            value, bounds=([-1.0, -1.0, -1.0], [4.0, 1.0, 2.0]),
            max_ipc_bytes=4096), value)
        self.assertLess(encoded_size(value), 4096)

    def test_duplicate_robot_and_nonfinite_pose_are_rejected(self):
        duplicate = snapshot()
        duplicate["radios"][3]["id"] = "robot2"
        with self.assertRaises(ContractError):
            validate_snapshot(duplicate)
        invalid = snapshot()
        invalid["radios"][1]["position"][0] = float("nan")
        with self.assertRaises(ContractError):
            validate_snapshot(invalid)

    def test_out_of_scene_and_oversize_are_rejected(self):
        outside = snapshot()
        outside["radios"][1]["position"][0] = 100.0
        with self.assertRaises(ContractError):
            validate_snapshot(outside, bounds=([-1, -1, -1], [4, 1, 2]))
        with self.assertRaises(ContractError):
            validate_snapshot(snapshot(), max_ipc_bytes=32)


if __name__ == "__main__":
    unittest.main()
