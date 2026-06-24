# Coursework Requirements Summary

This summary is derived from the provided coursework brief and introductory slides. The original brief is not redistributed here.

## Task

Design and simulate nonlinear model-based controllers for a 2-DoF underactuated articulated-soft robotic manipulator in Drake. The controller must make the end-effector draw a vertical line on a moving wall while maintaining stable contact.

## Required Technical Coverage

- Dynamical modelling of the articulated-soft manipulator.
- Joint-space and Cartesian-space control design.
- Conversion between joint coordinates and Cartesian end-effector coordinates.
- Analytical stability validation, for example through Lyapunov analysis or eigenvalue analysis.
- Simulation evidence for set-point regulation, trajectory tracking, and interaction control.
- Identification of unstable operating regions and mitigation strategies.
- Robustness testing under parameter variation.
- Discussion of parameter changes that could improve control performance.

## Submission Context

The original coursework specified a 10-page report and Python scripts containing both controller logic and the Drake model. The repository therefore keeps both the report and a runnable code workflow.
