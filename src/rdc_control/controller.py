"""Final SEA collaborative controller for the wall-interaction task."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import inverse_kinematics, jacobian


@dataclass(frozen=True)
class RobotParameters:
    """Core model parameters used by the controller."""

    l1: float = 1.0
    l2: float = 1.0
    k1: float = 30.5
    k2: float = 10.01
    torque_limit: float = 200.0


@dataclass(frozen=True)
class ControllerGains:
    """Tuned gains from the final controller iteration."""

    kp_joint: tuple[float, float] = (200.0, 200.0)
    kd_joint: tuple[float, float] = (25.0, 25.0)
    posture_clip: float = 120.0
    contact_start: float = 2.8
    line_start: float = 4.5
    normal_bias: float = 12.0
    kp_z: float = 100.0
    ki_z: float = 80.0
    integral_clip: float = 1.0
    integral_dt: float = 0.001
    deflection_clip: float = 6.0
    kp_motor: tuple[float, float] = (120.0, 120.0)
    kd_motor: tuple[float, float] = (1.5, 1.5)


@dataclass
class ControllerState:
    """Integrator state for the z-axis contact-tracking correction."""

    int_z: float = 0.0

    def reset(self) -> None:
        self.int_z = 0.0


@dataclass(frozen=True)
class ControllerOutput:
    """Structured controller output for simulation and analysis."""

    tau_cmd: np.ndarray
    q_des: np.ndarray
    qd_des: np.ndarray
    theta_des: np.ndarray
    delta_des: np.ndarray
    tau_rigid: np.ndarray
    tau_posture: np.ndarray
    tau_cart: np.ndarray


def gravity_torque(q1: float, q2: float) -> np.ndarray:
    """Return the gravity compensation vector used in the coursework model."""

    return np.array(
        [
            -9.81 * (2.65 * np.cos(q1) + 0.75 * np.cos(q1 + q2)),
            -9.81 * (0.75 * np.cos(q1 + q2)),
        ],
        dtype=float,
    )


def global_anti_deadlock_controller(
    t: float,
    q: np.ndarray,
    qd: np.ndarray,
    theta: np.ndarray,
    thetadot: np.ndarray,
    p_des: np.ndarray,
    v_des: np.ndarray,
    ee_current: np.ndarray,
    params: RobotParameters | None = None,
    gains: ControllerGains | None = None,
    state: ControllerState | None = None,
) -> ControllerOutput:
    """Compute the final controller command.

    The controller combines joint posture regulation, Cartesian interaction
    control, gravity compensation, SEA deflection feedforward, and a damped
    motor layer.
    """

    params = params or RobotParameters()
    gains = gains or ControllerGains()
    state = state or ControllerState()

    q = np.asarray(q, dtype=float)
    qd = np.asarray(qd, dtype=float)
    theta = np.asarray(theta, dtype=float)
    thetadot = np.asarray(thetadot, dtype=float)
    p_des = np.asarray(p_des, dtype=float)
    v_des = np.asarray(v_des, dtype=float)
    ee_current = np.asarray(ee_current, dtype=float)

    q_des = inverse_kinematics(p_des[0], p_des[1], params.l1, params.l2, elbow="down")
    j_des = jacobian(q_des[0], q_des[1], params.l1, params.l2)
    det_j = float(np.linalg.det(j_des))
    qd_des = np.linalg.solve(j_des, v_des) if abs(det_j) > 1e-3 else np.zeros(2)

    kp_joint = np.array(gains.kp_joint, dtype=float)
    kd_joint = np.array(gains.kd_joint, dtype=float)
    tau_posture = kp_joint * (q_des - q) + kd_joint * (qd_des - qd)
    tau_posture = np.clip(tau_posture, -gains.posture_clip, gains.posture_clip)

    force_push = gains.normal_bias if t > gains.contact_start else 0.0
    p_err = p_des - ee_current
    force_z = gains.kp_z * p_err[1]
    if t > gains.line_start:
        state.int_z += p_err[1] * gains.integral_dt
        state.int_z = float(np.clip(state.int_z, -gains.integral_clip, gains.integral_clip))
        force_z += gains.ki_z * state.int_z
    else:
        state.reset()

    j_actual = jacobian(q[0], q[1], params.l1, params.l2)
    tau_cart = j_actual.T @ np.array([force_push, force_z], dtype=float)

    tau_rigid = tau_posture + tau_cart + gravity_torque(q[0], q[1])
    delta_des = np.array([tau_rigid[0] / params.k1, tau_rigid[1] / params.k2], dtype=float)
    delta_des = np.clip(delta_des, -gains.deflection_clip, gains.deflection_clip)
    theta_des = q + delta_des

    kp_motor = np.array(gains.kp_motor, dtype=float)
    kd_motor = np.array(gains.kd_motor, dtype=float)
    tau_cmd = kp_motor * (theta_des - theta) + kd_motor * (qd_des - thetadot) + tau_rigid

    return ControllerOutput(
        tau_cmd=tau_cmd,
        q_des=q_des,
        qd_des=qd_des,
        theta_des=theta_des,
        delta_des=delta_des,
        tau_rigid=tau_rigid,
        tau_posture=tau_posture,
        tau_cart=tau_cart,
    )
