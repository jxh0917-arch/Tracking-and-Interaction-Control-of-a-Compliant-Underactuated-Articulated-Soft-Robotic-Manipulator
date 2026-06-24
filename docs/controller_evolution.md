# Controller Evolution

This document summarizes the controller development path from the initial switched controller to the final SEA collaborative controller. The aim is to make the design rationale inspectable rather than presenting the final gains as an isolated result.

## Design Objective

The controller must satisfy two coupled objectives:

1. Track a Cartesian L-shaped trajectory with the end-effector.
2. Maintain stable contact with a moving wall while drawing a vertical line.

The main failure modes observed during development were kinematic singularity, wall contact loss, torque saturation, and flexible-joint oscillation.

## Version 1: Switched Joint-Cartesian Impedance Control

The first controller used a phase-based strategy:

- Joint-space PD control during the approach phase.
- Cartesian impedance control during the contact and line-drawing phase.
- Gravity compensation and motor damping for basic stabilization.
- Smooth interpolation between joint and Cartesian controllers near the wall.

Representative gains:

```text
Kp_joint = [60, 60]
Kd_joint = [8, 8]
Kp_cart  = diag(30, 525.06)
Kd_cart  = diag(0, 48.10)
Ki_z     = 661.97
```

The design improved tracking after contact, but it still showed mode-switching transients and sensitivity to singular configurations. Contact could become fragile when the end-effector did not maintain enough normal force against the wall.

## Version 2: Feedforward Gravity Decoupling

The second controller focused on torque smoothness and joint tracking. Gravity compensation was computed from desired joint coordinates rather than noisy measured coordinates:

```text
tau_rigid = Kp_link (q_des - q) + Kd_link (qd_des - qd) + g(q_des)
theta_des = q_des + g(q_des) / k
```

Representative gains:

```text
Kp_link = [120, 80]
Kd_link = [20, 10]
Kv_motor = [0.05, 0.05]
```

This improved feedforward consistency and reduced oscillatory torque behaviour. However, it remained primarily a joint-space controller. It did not directly solve the wall-interaction problem because normal-force regulation and contact-retention logic were still weak.

## Version 3: Global Anti-Deadlock SEA Collaborative Controller

The final controller integrates posture, Cartesian interaction, and SEA motor-side control:

```text
tau_posture = Kp_j (q_des - q) + Kd_j (qd_des - qd)
tau_cart    = J(q)^T [F_push, F_z]^T
tau_rigid   = tau_posture + tau_cart + g(q)
delta_des   = tau_rigid / k
theta_des   = q + delta_des
tau_cmd     = Kp_m (theta_des - theta) + Kd_m (qd_des - thetadot) + tau_rigid
```

Key design changes:

- Negative-root inverse kinematics selects the elbow-down branch and avoids the fully extended singular posture.
- Joint posture PD keeps the link configuration close to the desired inverse-kinematic solution.
- A constant normal bias force maintains contact during wall drawing.
- Z-axis integral correction counters friction-induced vertical tracking error.
- SEA feedforward maps desired rigid-side torque into spring deflection.
- Motor-side damping suppresses flexible-joint oscillation.

Representative gains:

```text
Kp_j = [200, 200]
Kd_j = [25, 25]
F_push = 12 N after contact approach
Kp_z = 100
Ki_z = 80
Kp_m = [120, 120]
Kd_m = [1.5, 1.5]
```

## Comparative Summary

| Version | Main Idea | Strength | Remaining Limitation |
| --- | --- | --- | --- |
| v1 | Switched joint-space and Cartesian impedance control | Establishes trajectory and contact phases | Switching transients, fragile contact, singularity risk |
| v2 | Desired-state gravity feedforward and motor damping | Smoother torque and better joint tracking | Weak direct interaction control |
| v3 | Integrated posture, Cartesian contact, and SEA feedforward | Stable contact, singularity avoidance, bounded torque | Requires Drake validation for each parameter change |

## Suggested Ablation Experiments

The final controller can be studied by disabling one mechanism at a time:

- Replace elbow-down inverse kinematics with the positive-root branch.
- Set `normal_bias = 0`.
- Set `ki_z = 0`.
- Replace SEA feedforward mapping with `theta_des = q_des`.

Expected outcome: contact loss and larger trajectory error should appear first when normal bias or SEA mapping is removed, while singularity-related deadlock should become more likely when the inverse-kinematic branch is changed.
