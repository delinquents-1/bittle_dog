import copy
import csv
from pathlib import Path
import tempfile
import unittest

from pose_io import read_pose_points, pose_document
from servo_debugger import load_joints


class PoseTests(unittest.TestCase):
    def setUp(self):
        self.mapping = load_joints()
        self.rows = [dict(time="2026-12-19T20:00:00+08:00", mode="hardware", connector=f"H{n}",
                          joint=self.mapping[n]["joint"], gpio=str(self.mapping[n]["gpio"]),
                          commanded_pulse_us=str(800+n*100), measured_angle_deg="", note="") for n in range(1,9)]
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "points.csv"

    def read(self, rows):
        with self.path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return read_pose_points(self.path, self.mapping)

    def test_hardware_points_sort_by_policy_and_leave_angles_unknown(self):
        points = self.read(self.rows[::-1])
        doc = pose_document(points, "points.csv")
        self.assertEqual([p["connector"] for p in doc["policy_order"]], ["H7","H8","H3","H6","H1","H5","H4","H2"])
        self.assertTrue(all(p["measured_angle_deg"] is None for p in doc["policy_order"]))
        self.assertFalse(doc["angle_mapping_calibrated"])
        self.assertFalse(doc["whole_robot_load_test_verified"])

    def test_missing_duplicate_demo_mismatch_and_invalid_values_rejected(self):
        bad_cases = [self.rows[:-1], self.rows + [self.rows[0]]]
        for field, value in [("mode","demo"),("gpio","99"),("joint","FR_hip"),
                             ("connector","H9"),("commanded_pulse_us","5000"),
                             ("commanded_pulse_us","1500.5"),("measured_angle_deg","nan"),
                             ("time","2026-12-19T20:00:00")]:
            rows = copy.deepcopy(self.rows)
            rows[0][field] = value
            bad_cases.append(rows)
        for rows in bad_cases:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                self.read(rows)


if __name__ == "__main__":
    unittest.main()
