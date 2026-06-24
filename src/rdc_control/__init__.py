"""Control utilities for the RDC articulated-soft robot project."""

from .controller import (
    ControllerGains,
    ControllerOutput,
    ControllerState,
    RobotParameters,
    global_anti_deadlock_controller,
    gravity_torque,
)
from .kinematics import forward_kinematics, inverse_kinematics, jacobian
from .trajectory import TrajectoryConfig, l_shaped_trajectory

__all__ = [
    "ControllerGains",
    "ControllerOutput",
    "ControllerState",
    "RobotParameters",
    "TrajectoryConfig",
    "forward_kinematics",
    "global_anti_deadlock_controller",
    "gravity_torque",
    "inverse_kinematics",
    "jacobian",
    "l_shaped_trajectory",
]

__version__ = "0.1.0"
