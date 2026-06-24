# Methodology

## System Model

The plant is a 2-DoF planar articulated-soft manipulator with flexible joints. Link coordinates are denoted by `q`, motor coordinates by `theta`, and the elastic deflection by `delta = q - theta` in the simulation convention. The controller uses the provided Drake model for plant dynamics and applies motor torques through two actuated motor joints.

The link-side behaviour is interpreted through the standard manipulator equation:

```text
M(q) qdd + C(q, qd) qd + g(q) = tau
```

The flexible-joint extension introduces series elastic actuation, where link motion is driven indirectly through spring torques rather than direct link torques.

## Cartesian Kinematics

Forward kinematics map joint angles to end-effector position:

```text
x = l1 cos(q1) + l2 cos(q1 + q2)
z = -l1 sin(q1) - l2 sin(q1 + q2)
```

The Jacobian maps joint velocity to Cartesian velocity:

```text
xdot = J(q) qdot
```

The final implementation uses the elbow-down inverse-kinematics branch. This avoids the near-fully-extended posture where the Jacobian becomes ill-conditioned and the controller can demand unrealistic joint velocities.

## Trajectory Design

The reference trajectory is an L-shaped path:

1. Smooth minimum-jerk approach to the wall.
2. Short dwell phase for contact stabilization.
3. Minimum-jerk vertical line drawing while maintaining contact.

Minimum-jerk interpolation reduces high-frequency excitation of the flexible joints.

## Controller Design

The final controller combines four layers:

1. Joint posture regulation to keep the links close to the desired inverse-kinematic configuration.
2. Cartesian interaction control, including a constant normal bias force for contact retention and z-axis integral correction for friction-induced tracking error.
3. Gravity compensation based on the current link posture.
4. SEA motor-side mapping, where desired rigid torque is converted into desired spring deflection and then tracked by a damped motor controller.

This layered design was chosen after earlier controller iterations showed contact loss, singularity-induced deadlock, and oscillatory behaviour.

## Stability Argument

The rigid-joint part follows the usual PD plus gravity-compensation structure. With a positive definite inertia matrix and positive definite proportional and derivative gains, a Lyapunov function consisting of kinetic energy plus quadratic position error gives a non-positive derivative.

The Cartesian impedance term is locally stable away from Jacobian singularities when the Jacobian is full rank and the impedance gains are positive. The flexible-joint motor layer adds damping and SEA feedforward, which improves local behaviour by reducing high-frequency oscillation and tracking the spring deflection needed to realize the desired rigid-side torque.

## Reported Performance

The final reported Drake simulation achieved:

- Mean Cartesian tracking error: approximately 0.018 m.
- Maximum Cartesian tracking error: approximately 0.035 m.
- Final steady-state position error: approximately 0.015 m.
- Continuous wall contact through the vertical line-drawing phase.
- Motor torques within the +/-200 Nm torque limit.

## Limitations and Future Work

The reported robustness checks are based on simulation parameter variation. Future extensions could add adaptive parameter estimation, model predictive control for force and trajectory trade-offs, and hardware validation on a physical compliant manipulator.
