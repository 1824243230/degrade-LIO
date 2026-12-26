"""Synthetic checks for the Hawkins trajectory scorer. No ROS or dataset required."""

from pathlib import Path
import sys
import unittest

import numpy as np

# catkin runs nosetests from the build directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import score_hawkins as score


class RelativePoseTest(unittest.TestCase):
    def setUp(self):
        self.times = 100 * score.NS + np.arange(1385, dtype=np.int64) * 201_700_000
        self.seconds = (self.times - self.times[0]) / score.NS
        self.identity = np.tile([0., 0., 0., 1.], (len(self.times), 1))

    def evaluate(self, truth, measured, quat):
        reference = self.times, truth, self.identity
        estimate = self.times, measured, quat
        return next(score.compare(reference, [("synthetic", estimate)]))

    def test_windows_and_no_revisits(self):
        truth = np.zeros((len(self.times), 3))
        truth[:, 0] = self.seconds
        metrics = self.evaluate(truth, 1.1 * truth, self.identity)
        for seconds, frames in [(1, 5), (5, 25), (20, 99), (60, 297)]:
            self.assertAlmostEqual(metrics[f"rpe_{seconds}s_rmse_m"], .1 * frames * .2017)
        self.assertAlmostEqual(metrics["axis_95_125_rmse_m"], .1 * 99 * .2017)
        self.assertEqual(metrics["revisit_pairs"], 0)
        self.assertIsNone(metrics["revisit_rpe_rmse_m"])
        self.assertIsNone(metrics["revisit_rpe_rot_rmse_deg"])

    def test_rotation_drift_and_shortest_arc(self):
        truth = np.zeros((len(self.times), 3))
        truth[:, 0] = np.minimum(self.seconds, self.seconds[-1] - self.seconds)
        # Four degrees per second exceeds 180 degrees in the longest window.
        half = np.radians(4. * self.seconds) / 2
        yaw = self.identity.copy()
        yaw[:, 2], yaw[:, 3] = np.sin(half), np.cos(half)
        yaw[::2] *= -1  # Both quaternion signs describe the same rotation.
        metrics = self.evaluate(truth, truth, yaw)
        for seconds, frames in [(1, 5), (5, 25), (20, 99), (60, 297)]:
            angle = 4. * frames * .2017
            expected = min(angle, 360. - angle)
            self.assertAlmostEqual(metrics[f"rpe_{seconds}s_rot_rmse_deg"], expected)
        i, j = score.revisit_pairs(self.times, truth)
        angles = (4. * (self.seconds[j] - self.seconds[i]) + 180.) % 360. - 180.
        self.assertAlmostEqual(metrics["revisit_rpe_rot_rmse_deg"], np.sqrt(np.mean(angles**2)))

    def test_noncommuting_world_rotation(self):
        truth = np.zeros((len(self.times), 3))
        truth[:, 0] = self.seconds
        measured = np.zeros_like(truth)
        measured[:, 1] = self.seconds
        # A fixed world yaw of 90 degrees left-multiplies a changing body roll.
        s, c = np.sin(.1 * self.seconds), np.cos(.1 * self.seconds)
        roll = self.identity.copy()
        roll[:, 0], roll[:, 3] = s, c
        rotated = np.column_stack((s, s, c, c)) / np.sqrt(2.)
        reference = self.times, truth, roll
        estimate = self.times, measured, rotated
        metrics = next(score.compare(reference, [("rotated", estimate)]))
        for seconds in (1, 5, 20, 60):
            self.assertAlmostEqual(metrics[f"rpe_{seconds}s_rot_rmse_deg"], 0.)

    def test_rigid_change_of_world_frame(self):
        truth = np.zeros((len(self.times), 3))
        truth[:, 0] = np.minimum(self.seconds, self.seconds[-1] - self.seconds)
        measured = np.tile([5., -3., 1.], (len(self.times), 1))
        measured[:, 1] += truth[:, 0]
        yaw90 = np.tile([0., 0., 1., 1.], (len(self.times), 1)) / np.sqrt(2.)
        metrics = self.evaluate(truth, measured, yaw90)
        self.assertGreater(metrics["revisit_pairs"], 0)
        self.assertAlmostEqual(metrics["revisit_rpe_rmse_m"], 0.)
        self.assertAlmostEqual(metrics["rpe_60s_rmse_m"], 0.)
        # Revisit selection must be independent of the estimated drift.
        measured[:, 2] += .1 * self.seconds
        drift = self.evaluate(truth, measured, yaw90)
        self.assertEqual(metrics["revisit_pairs"], drift["revisit_pairs"])
        self.assertGreater(drift["revisit_rpe_rmse_m"], 3.)

    def test_reciprocal_neighbours_and_inclusive_limits(self):
        times = np.array([0, 1, 30, 31, 65, 95], dtype=np.int64) * score.NS
        points = np.zeros((len(times), 3))
        points[:, 0] = [0., .05, .5, .125, 10., 11.]
        # 0 chooses 3, but 3 prefers 1. Pair (4, 5) lies on both limits.
        i, j = score.revisit_pairs(times, points)
        np.testing.assert_array_equal(i, [1, 4])
        np.testing.assert_array_equal(j, [3, 5])


if __name__ == "__main__":
    unittest.main()
