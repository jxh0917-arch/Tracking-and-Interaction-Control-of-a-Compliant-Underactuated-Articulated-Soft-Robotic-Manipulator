"""Planar 2-DoF manipulator kinematics."""

from __future__ import annotations

import numpy as np


def forward_kinematics(q1: float, q2: float, l1: float = 1.0, l2: float = 1.0) -> np.ndarray:
    """Return end-effector position ``[x, z]`` from link joint angles."""

    x = l1 * np.cos(q1) + l2 * np.cos(q1 + q2)
    z = -l1 * np.sin(q1) - l2 * np.sin(q1 + q2)
    return np.array([x, z], dtype=float)


def jacobian(q1: float, q2: float, l1: float = 1.0, l2: float = 1.0) -> np.ndarray:
    """Return the Cartesian velocity Jacobian for ``[x, z]``."""

    return np.array(
        [
            [-l1 * np.sin(q1) - l2 * np.sin(q1 + q2), -l2 * np.sin(q1 + q2)],
            [-l1 * np.cos(q1) - l2 * np.cos(q1 + q2), -l2 * np.cos(q1 + q2)],
        ],
        dtype=float,
    )


def inverse_kinematics(
    x: float,
    z: float,
    l1: float = 1.0,
    l2: float = 1.0,
    elbow: str = "down",
) -> np.ndarray:
    """Solve inverse kinematics for the 2-link arm.

    ``elbow="down"`` uses the negative root for q2. This is the posture used by
    the final controller to avoid the fully extended singular branch.
    """

    distance_sq = np.clip(x**2 + z**2, 0.0, (l1 + l2) ** 2 - 1e-6)
    cos_q2 = np.clip((distance_sq - l1**2 - l2**2) / (2.0 * l1 * l2), -1.0, 1.0)

    if elbow == "down":
        q2 = -np.arccos(cos_q2)
    elif elbow == "up":
        q2 = np.arccos(cos_q2)
    else:
        raise ValueError("elbow must be either 'down' or 'up'")

    q1 = np.arctan2(-z, x) - np.arctan2(l2 * np.sin(q2), l1 + l2 * cos_q2)
    return np.array([q1, q2], dtype=float)
