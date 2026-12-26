"""Known history-from-current transformations. No live ROS graph or dataset required."""

import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import score_loops as loops


def yaw(deg):
    a = np.deg2rad(deg) * .5
    return (0., 0., np.sin(a), np.cos(a))


class LoopScoreTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.ref = self.folder / "reference.tum"
        self.attempts = self.folder / "attempts.csv"
        self.header = ("history_stamp", "current_stamp", "reason", *loops.POSE_FIELDS)
        self.trajectory([[100., 0, 0, 0, *yaw(0)], [100.1, 2, 0, 0, *yaw(0)],
                         [100.2, 4, 0, 0, *yaw(0)]])

    def trajectory(self, rows):
        np.savetxt(self.ref, rows, fmt="%.9f")

    def evaluate(self, *rows, calibration=None):
        with self.attempts.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(self.header)
            writer.writerows(rows)
        return loops.score(self.ref, self.attempts, calibration)

    def test_history_coordinate_frame_and_quaternion_sign(self):
        self.trajectory([[100., 1, 2, 0, *yaw(90)], [100.1, 1, 4, 0, *yaw(180)]])
        result = self.evaluate([100., 100.1, "accepted", 2, 0, 0, *yaw(-270)],
                               [100., 100.1, "rejected"])
        self.assertEqual(result["attempts"], 2)
        self.assertEqual(result["accepted"], 1)
        self.assertEqual(result["false_loops"], 0)
        self.assertAlmostEqual(result["translation_rmse_m"], 0., places=7)
        self.assertAlmostEqual(result["rotation_max_deg"], 0., places=6)

    def test_error_statistics_and_center_distance_are_distinct(self):
        result = self.evaluate([100., 100.05, "accepted", 2., 0, 0, *yaw(0)],
                               [100., 100.1, "accepted", 4., 0, 0, *yaw(0)],
                               [100., 100.15, "accepted", 3., 0, 0, *yaw(30)],
                               [100., 100.2, "accepted", 4., 0, 0, *yaw(0)])
        self.assertEqual(result["within_3m"], 3)
        self.assertEqual(result["translation_over_1m"], 1)
        self.assertEqual(result["rotation_over_10deg"], 1)
        self.assertEqual(result["false_loops"], 2)
        self.assertAlmostEqual(result["translation_rmse_m"], np.sqrt(5. / 4.))
        self.assertAlmostEqual(result["translation_median_m"], .5)
        self.assertAlmostEqual(result["translation_max_m"], 2.)
        self.assertAlmostEqual(result["rotation_rmse_deg"], 15.)
        self.assertAlmostEqual(result["rotation_median_deg"], 0.)
        self.assertAlmostEqual(result["rotation_max_deg"], 30.)

    def test_coverage_excludes_partial_pairs_without_extrapolation(self):
        before = ["99.999999999", "100.050000000", "accepted", 0., 0, 0, *yaw(0)]
        after = ["100.000000000", "100.200000001", "accepted", 0., 0, 0, *yaw(0)]
        valid = [100., 100.1, "accepted", 2., 0, 0, *yaw(0)]
        result = self.evaluate(before, valid, after)
        self.assertEqual(result["coverage"], "partial")
        self.assertEqual(result["scored"], 1)
        self.assertEqual(result["uncovered"], 2)
        self.assertEqual(result["false_loops"], 0)
        self.assertEqual(result["translation_rmse_m"], 0.)
        for outcome, rows in (("none", [before, after]), ("no_accepted", [])):
            result = self.evaluate(*rows)
            self.assertEqual(result["coverage"], outcome)
            self.assertIsNone(result["rotation_max_deg"])
            self.assertIsNone(result["translation_rmse_m"])
            self.assertIsNone(result["false_loops"])
            json.dumps(result, allow_nan=False)

    def test_gate_ecef_to_enu_and_two_sensor_mountings(self):
        # At the equator and zero longitude, east is the ECEF +Y axis.
        self.trajectory([[100., 6378137., 0, 0, *yaw(0)], [100.1, 6378137., 2, 0, *yaw(90)]])
        rig = self.folder / "calibration.yaml"
        # T_XH is a 90 degree yaw with +1 m offset along Xsens X.
        rig.write_text("""
ground_truth:
  positions: ECEF
  T_L_S: [[1,0,0,2],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
imu:
  T_L_S: [[0,-1,0,3],[1,0,0,0],[0,0,1,0],[0,0,0,1]]
""")
        result = self.evaluate([100., 100.1, "accepted", 1., -1., 0., *yaw(90)], calibration=rig)
        self.assertTrue(result["ecef_to_enu"])
        self.assertAlmostEqual(result["translation_max_m"], 0.)
        self.assertAlmostEqual(result["rotation_max_deg"], 0.)

    def test_hawkins_interpolation_at_epoch_with_one_ns_outside(self):
        self.ref = self.folder / "ground_truth_path.csv"
        header = "timestamp,p_w_b_x,p_w_b_y,p_w_b_z,q_w_b_x,q_w_b_y,q_w_b_z,q_w_b_w"
        with self.ref.open("w") as f:
            print(header, file=f)
            for i in range(1385):
                print(f"{1700000000000000000 + i * 201700000},{i},0,0,0,0,0,1", file=f)
        result = self.evaluate(["1699999999.999999999", "1700000000.100850000",
                                "accepted", .5, 0., 0., *yaw(0)],
                               ["1700000000.000000000", "1700000000.100850000",
                                "accepted", .5, 0., 0., *yaw(0)])
        self.assertEqual(result["uncovered"], 1)
        self.assertEqual(result["scored"], 1)
        self.assertEqual(result["translation_max_m"], 0.)

    def test_invalid_accepted_measurements_fail(self):
        for row in ([100.1, 100., "accepted", 1, 0, 0, *yaw(0)],
                    [100., 100.1, "accepted", 1, 0, 0, 0, 0, 0, 0],
                    [100., 100.1, "accepted", np.nan, 0, 0, *yaw(0)]):
            with self.assertRaises(ValueError):
                self.evaluate(row)


if __name__ == "__main__":
    unittest.main()
