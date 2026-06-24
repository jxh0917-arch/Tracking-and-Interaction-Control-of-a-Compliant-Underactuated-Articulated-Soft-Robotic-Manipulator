"""Trajectory generation for the wall-interaction task."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrajectoryConfig:
    """Timing and waypoint configuration for the L-shaped Cartesian task."""

    p0: tuple[float, float] = (0.34202, 1.93969)
    x_contact: float = 1.072
    z_contact: float = 1.65
    z_end: float = 0.50
    approach_end: float = 3.0
    dwell_end: float = 4.5
    line_end: float = 19.0


def min_jerk_scalar(
    t: float,
    t0: float,
    tf: float,
    p_start: float,
    p_end: float,
) -> tuple[float, float]:
    """Return minimum-jerk scalar position and velocity."""

    if t <= t0:
        return float(p_start), 0.0
    if t >= tf:
        return float(p_end), 0.0

    tau = (t - t0) / (tf - t0)
    tau3 = tau**3
    tau4 = tau**4
    tau5 = tau**5
    position = p_start + (p_end - p_start) * (10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5)
    velocity = (p_end - p_start) / (tf - t0) * (30.0 * tau**2 - 60.0 * tau3 + 30.0 * tau4)
    return float(position), float(velocity)


def l_shaped_trajectory(t: float, config: TrajectoryConfig | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Return desired Cartesian position and velocity for the wall-drawing task."""

    cfg = config or TrajectoryConfig()
    p0 = np.array(cfg.p0, dtype=float)
    p1 = np.array([cfg.x_contact, cfg.z_contact], dtype=float)
    p2 = np.array([cfg.x_contact, cfg.z_end], dtype=float)

    if t < cfg.approach_end:
        x, vx = min_jerk_scalar(t, 0.0, cfg.approach_end, p0[0], p1[0])
        z, vz = min_jerk_scalar(t, 0.0, cfg.approach_end, p0[1], p1[1])
    elif t < cfg.dwell_end:
        x, vx = p1[0], 0.0
        z, vz = p1[1], 0.0
    elif t < cfg.line_end:
        x, vx = p1[0], 0.0
        z, vz = min_jerk_scalar(t, cfg.dwell_end, cfg.line_end, p1[1], p2[1])
    else:
        x, vx = p2[0], 0.0
        z, vz = p2[1], 0.0

    return np.array([x, z], dtype=float), np.array([vx, vz], dtype=float)
