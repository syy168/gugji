#!/usr/bin/env python3

import unittest

from trajectory_smoothing import smooth_joint_samples


class TrajectorySmoothingTests(unittest.TestCase):
    def test_constant_trajectory_is_unchanged(self):
        samples = [[10.0, -20.0] for _ in range(20)]
        smoothed, report = smooth_joint_samples(samples)
        self.assertEqual(smoothed, samples)
        self.assertAlmostEqual(report["max_correction_deg"], 0.0)

    def test_edges_are_locked(self):
        samples = [[float(i), float(i * i % 7)] for i in range(20)]
        smoothed, _ = smooth_joint_samples(samples, locked_edge_frames=5)
        self.assertEqual(smoothed[:5], samples[:5])
        self.assertEqual(smoothed[-5:], samples[-5:])

    def test_correction_is_limited(self):
        samples = [[0.0] for _ in range(20)]
        samples[10] = [10.0]
        smoothed, report = smooth_joint_samples(
            samples, max_correction_deg=0.3)
        self.assertAlmostEqual(smoothed[10][0], 9.7)
        self.assertLessEqual(report["max_correction_deg"], 0.3)

    def test_input_is_not_modified(self):
        samples = [[float(i % 3)] for i in range(20)]
        snapshot = [list(frame) for frame in samples]
        smooth_joint_samples(samples)
        self.assertEqual(samples, snapshot)


if __name__ == "__main__":
    unittest.main()
