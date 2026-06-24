from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rdc_control import (
    ControllerState,
    RobotParameters,
    forward_kinematics,
    global_anti_deadlock_controller,
    l_shaped_trajectory,
)


class ControllerTests(unittest.TestCase):
    def test_controller_output_is_finite(self) -> None:
        params = RobotParameters()
        state = ControllerState()
        q = np.array([-0.7, -0.8])
        qd = np.array([0.01, -0.02])
        theta = np.array([-0.75, -0.7])
        thetadot = np.array([0.0, 0.0])
        p_des, v_des = l_shaped_trajectory(5.0)
        ee_current = forward_kinematics(q[0], q[1])

        output = global_anti_deadlock_controller(
            5.0,
            q,
            qd,
            theta,
            thetadot,
            p_des,
            v_des,
            ee_current,
            params=params,
            state=state,
        )

        self.assertEqual(output.tau_cmd.shape, (2,))
        self.assertEqual(output.theta_des.shape, (2,))
        self.assertTrue(np.all(np.isfinite(output.tau_cmd)))
        self.assertTrue(np.all(np.abs(output.delta_des) <= 6.0))

    def test_integrator_resets_before_line_phase(self) -> None:
        state = ControllerState(int_z=0.5)
        q = np.array([-0.7, -0.8])
        p_des, v_des = l_shaped_trajectory(3.0)
        ee_current = forward_kinematics(q[0], q[1])

        global_anti_deadlock_controller(
            3.0,
            q,
            np.zeros(2),
            q,
            np.zeros(2),
            p_des,
            v_des,
            ee_current,
            state=state,
        )

        self.assertEqual(state.int_z, 0.0)


if __name__ == "__main__":
    unittest.main()
