from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rdc_control.kinematics import forward_kinematics, inverse_kinematics, jacobian
from rdc_control.trajectory import l_shaped_trajectory, min_jerk_scalar


class KinematicsTests(unittest.TestCase):
    def test_forward_kinematics_known_postures(self) -> None:
        np.testing.assert_allclose(forward_kinematics(0.0, 0.0), [2.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(forward_kinematics(-math.pi / 2.0, math.pi / 2.0), [1.0, 1.0], atol=1e-9)

    def test_inverse_kinematics_round_trip_elbow_down(self) -> None:
        q = np.array([-0.75, -0.85])
        point = forward_kinematics(q[0], q[1])
        solved = inverse_kinematics(point[0], point[1], elbow="down")
        np.testing.assert_allclose(solved, q, atol=1e-8)

    def test_jacobian_matches_finite_difference(self) -> None:
        q = np.array([-0.7, -0.4])
        dq = np.array([0.3, -0.2])
        eps = 1e-6
        analytical = jacobian(q[0], q[1]) @ dq
        numerical = (
            forward_kinematics(*(q + eps * dq)) - forward_kinematics(*(q - eps * dq))
        ) / (2.0 * eps)
        np.testing.assert_allclose(analytical, numerical, rtol=1e-6, atol=1e-6)


class TrajectoryTests(unittest.TestCase):
    def test_min_jerk_boundary_conditions(self) -> None:
        self.assertEqual(min_jerk_scalar(0.0, 0.0, 1.0, 2.0, 5.0), (2.0, 0.0))
        self.assertEqual(min_jerk_scalar(1.0, 0.0, 1.0, 2.0, 5.0), (5.0, 0.0))

    def test_l_shaped_trajectory_final_point(self) -> None:
        position, velocity = l_shaped_trajectory(30.0)
        np.testing.assert_allclose(position, [1.072, 0.50], atol=1e-12)
        np.testing.assert_allclose(velocity, [0.0, 0.0], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
