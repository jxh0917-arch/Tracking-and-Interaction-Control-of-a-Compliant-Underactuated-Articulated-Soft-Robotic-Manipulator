# Tracking and Interaction Control of a Compliant Underactuated Articulated-Soft Robotic Manipulator

[![CI](https://github.com/jxh0917-arch/Tracking-and-Interaction-Control-of-a-Compliant-Underactuated-Articulated-Soft-Robotic-Manipulator/actions/workflows/ci.yml/badge.svg)](https://github.com/jxh0917-arch/Tracking-and-Interaction-Control-of-a-Compliant-Underactuated-Articulated-Soft-Robotic-Manipulator/actions/workflows/ci.yml)

This repository documents my control design work for a 2-DoF compliant, underactuated articulated-soft robotic manipulator. The task is to track a Cartesian trajectory while maintaining stable physical interaction with a moving wall, using a Drake simulation model with flexible joints and series elastic actuation.

The final controller combines joint-space posture control, Cartesian impedance interaction control, gravity compensation, singularity-aware inverse kinematics, and motor-side damping for series elastic actuator control.

## Project Highlights

- Nonlinear model-based control for a flexible-joint 2-DoF manipulator.
- Minimum-jerk L-shaped trajectory planning for approach, contact stabilization, and vertical line drawing.
- Negative-root inverse kinematics to avoid the singular posture that caused tracking deadlock.
- Cartesian normal-force bias and z-axis integral correction to maintain wall contact without pushing the wall away.
- SEA feedforward mapping from desired rigid torque to motor-side spring deflection.
- Reproducible Python project layout with GitHub Actions for the model-independent control modules.

## Repository Structure

```text
.
|-- .github/workflows/
|   `-- ci.yml
|-- artifacts/
|   |-- figures/
|   `-- tables/
|-- docs/
|   |-- 7CCEMRDC_control_report.pdf
|   |-- controller_evolution.md
|   |-- coursework_requirements_summary.md
|   `-- methodology.md
|-- results/
|   |-- README.md
|   `-- metrics_template.csv
|-- scripts/
|   |-- generate_results_table.py
|   `-- run_simulation.py
|-- src/
|   `-- rdc_control/
|       |-- controller.py
|       |-- kinematics.py
|       |-- plotting.py
|       |-- simulator_setup.py
|       `-- trajectory.py
|-- tests/
|   |-- test_controller.py
|   `-- test_kinematics.py
|-- requirements-drake.txt
|-- requirements.txt
`-- pyproject.toml
```

## Method Summary

The manipulator is treated as a flexible-joint system with link coordinates `q` and motor coordinates `theta`. The controller estimates the desired link posture from Cartesian trajectory references, applies joint-space posture regulation, maps Cartesian impedance forces through the Jacobian transpose, and converts the resulting rigid-side torque into a desired SEA spring deflection.

The final controller is:

```text
tau_posture = Kp_j (q_des - q) + Kd_j (qd_des - qd)
tau_cart    = J(q)^T [F_push, F_z]^T
tau_rigid   = tau_posture + tau_cart + gravity(q)
delta_des   = tau_rigid / k
theta_des   = q + delta_des
tau_cmd     = Kp_m (theta_des - theta) + Kd_m (qd_des - thetadot) + tau_rigid
```

The associated report is available at [docs/7CCEMRDC_control_report.pdf](docs/7CCEMRDC_control_report.pdf). The design iteration path is summarized in [docs/controller_evolution.md](docs/controller_evolution.md).

## Running the Code

Create an environment and install the lightweight analysis dependencies:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

For the full Drake simulation, install Drake/PyDrake following the official route for your operating system. On platforms where the pip package is supported, the optional file may be used:

```powershell
pip install -r requirements-drake.txt
```

Run the model-independent tests:

```powershell
python -m unittest
```

Run the Drake simulation:

```powershell
python scripts/run_simulation.py
```

For unattended runs that save plots without waiting for a final key press:

```powershell
python scripts/run_simulation.py --no-pause --summary
```

Generated plots are written to `artifacts/control_results.png`.

## Results Workflow

The repository includes a reusable metrics schema in [results/metrics_template.csv](results/metrics_template.csv). After adding new simulation or ablation runs, generate a Markdown comparison table with:

```powershell
python scripts/generate_results_table.py --input results/metrics_template.csv --output artifacts/tables/controller_comparison.md
```

Figures should be stored under `artifacts/figures/`, and generated comparison tables under `artifacts/tables/`. The results directory explains the expected metric fields and figure naming convention.

## Reported Performance

![Final controller simulation results](artifacts/figures/final_controller_results.png)

Figure: final-controller simulation results extracted from the submitted report.

The final controller maintained wall contact through the line-drawing phase and achieved average Cartesian tracking error of approximately 0.018 m in the reported simulation, with maximum error around 0.035 m and final steady-state error around 0.015 m. Torque commands remained within the +/-200 Nm actuation limit.

## Notes

The official coursework brief is not redistributed in this repository. A concise requirements summary is provided in `docs/coursework_requirements_summary.md` for reproducibility context.
