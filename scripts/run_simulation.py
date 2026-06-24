"""Run the Drake simulation for the final RDC controller."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC = REPO_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from rdc_control import (  # noqa: E402
    ControllerState,
    RobotParameters,
    forward_kinematics,
    global_anti_deadlock_controller,
    l_shaped_trajectory,
)
from rdc_control.plotting import plot_results  # noqa: E402
from rdc_control.simulator_setup import setup_simulator  # noqa: E402


def compute_wall_force(setup_data: dict, wall_position: float, wall_velocity: float) -> float:
    """Match the supplied coursework wall-force model without changing wall parameters."""

    wall_drive = -setup_data["wall_k"] * wall_position - setup_data["wall_damping_extra"] * wall_velocity
    normal_force = max(setup_data["wall_fric_normal"], setup_data["wall_k"] * wall_position)
    fric_static = setup_data["wall_mu_static"] * normal_force
    fric_coulomb = setup_data["wall_mu_coulomb"] * normal_force

    if abs(wall_velocity) < setup_data["wall_v_stiction"] and abs(wall_drive) < fric_static:
        wall_fric = -wall_drive
    else:
        wall_fric = -fric_coulomb * np.sign(wall_velocity)

    return float(wall_drive + wall_fric)


def run(total_time: float, dt_vis: float, print_summary: bool) -> None:
    setup_data = setup_simulator()
    sim = setup_data["sim"]
    plant = setup_data["plant"]
    plant_context = setup_data["plant_context"]
    j_motor1 = setup_data["j_motor1"]
    j_motor2 = setup_data["j_motor2"]
    j_spring1 = setup_data["j_spring1"]
    j_spring2 = setup_data["j_spring2"]
    j_wall = setup_data["j_wall"]

    params = RobotParameters(
        l1=setup_data["l1"],
        l2=setup_data["l2"],
        k1=setup_data["k1"],
        k2=setup_data["k2"],
        torque_limit=setup_data["torque_limit"],
    )
    controller_state = ControllerState()

    time_log, q_log, q_des_log, qd_log, qd_des_log = [], [], [], [], []
    qdd_log, qdd_des_log, delta_log, delta_des_log = [], [], [], []
    theta_log, theta_des_log, thetadot_log, thetadot_des_log = [], [], [], []
    ee_log, ee_des_log, tau_log, tau_link_log, contact_log = [], [], [], [], []

    sim.set_target_realtime_rate(1.0)
    t = 0.0

    print("\n" + "=" * 60)
    print("Running final controller simulation")
    print("=" * 60)

    while t < total_time:
        theta = np.array(
            [j_motor1.get_angle(plant_context), j_motor2.get_angle(plant_context)],
            dtype=float,
        )
        thetadot = np.array(
            [j_motor1.get_angular_rate(plant_context), j_motor2.get_angular_rate(plant_context)],
            dtype=float,
        )
        spring_delta = np.array(
            [j_spring1.get_angle(plant_context), j_spring2.get_angle(plant_context)],
            dtype=float,
        )
        spring_deltad = np.array(
            [j_spring1.get_angular_rate(plant_context), j_spring2.get_angular_rate(plant_context)],
            dtype=float,
        )
        wall_position = j_wall.get_translation(plant_context)
        wall_velocity = j_wall.get_translation_rate(plant_context)
        wall_force = compute_wall_force(setup_data, wall_position, wall_velocity)

        q = theta + spring_delta
        qd = thetadot + spring_deltad
        ee_current = forward_kinematics(q[0], q[1], params.l1, params.l2)
        p_des, v_des = l_shaped_trajectory(t)

        control = global_anti_deadlock_controller(
            t=t,
            q=q,
            qd=qd,
            theta=theta,
            thetadot=thetadot,
            p_des=p_des,
            v_des=v_des,
            ee_current=ee_current,
            params=params,
            state=controller_state,
        )
        tau = np.clip(control.tau_cmd, -params.torque_limit, params.torque_limit)

        plant.get_actuation_input_port().FixValue(plant_context, [tau[0], tau[1], wall_force])
        sim.AdvanceTo(t)
        t += dt_vis

        q_wall_pos = j_wall.get_translation(plant_context)
        wall_surface_x_nominal = (setup_data["wall_x"] + q_wall_pos) - setup_data["wall_thickness"] / 2.0
        dist_to_wall = wall_surface_x_nominal - ee_current[0]
        if dist_to_wall <= 0.016:
            contact_log.append(ee_current.copy())

        time_log.append(t)
        q_log.append(q.copy())
        q_des_log.append(control.q_des.copy())
        qdd_actual = (qd - qd_log[-1]) / dt_vis if qd_log else np.zeros(2)
        qd_log.append(qd.copy())
        qd_des_log.append(control.qd_des.copy())
        qdd_log.append(qdd_actual)
        qdd_des_log.append(np.zeros(2))
        delta_log.append(spring_delta.copy())
        delta_des_log.append(control.delta_des.copy())
        theta_log.append(theta.copy())
        theta_des_log.append(control.theta_des.copy())
        thetadot_log.append(thetadot.copy())
        thetadot_des_log.append(control.qd_des.copy())
        ee_log.append(ee_current.copy())
        ee_des_log.append(p_des.copy())
        tau_log.append(tau.copy())
        tau_link_log.append(np.array([params.k1 * spring_delta[0], params.k2 * spring_delta[1]]))

    q_final = q_log[-1]
    ee_final = forward_kinematics(q_final[0], q_final[1], params.l1, params.l2)
    des_final = np.array(ee_des_log[-1])

    if print_summary:
        print("\n" + "=" * 60)
        print("Simulation complete")
        print("=" * 60)
        print(f"Final joint angles: phi1={q_final[0]:.4f} rad, phi2={q_final[1]:.4f} rad")
        print(f"Final EE position:  x={ee_final[0]:.4f} m, z={ee_final[1]:.4f} m")
        print(f"Target EE position: x={des_final[0]:.4f} m, z={des_final[1]:.4f} m")
        print(f"Position error:     {np.linalg.norm(ee_final - des_final):.4f} m")

    plot_results(
        time_log,
        q_log,
        q_des_log,
        qd_log,
        qd_des_log,
        qdd_log,
        qdd_des_log,
        delta_log,
        delta_des_log,
        theta_log,
        theta_des_log,
        thetadot_log,
        thetadot_des_log,
        ee_log,
        ee_des_log,
        tau_log,
        tau_link_log,
        contact_log,
        print_summary=print_summary,
        output_path=REPO_ROOT / "artifacts" / "control_results.png",
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--time", type=float, default=20.0, help="Simulation horizon in seconds.")
    parser.add_argument("--dt", type=float, default=0.001, help="Visualization/logging step.")
    parser.add_argument("--summary", action="store_true", help="Print final simulation metrics.")
    parser.add_argument("--no-pause", action="store_true", help="Exit immediately after plotting.")
    args = parser.parse_args()

    run(total_time=args.time, dt_vis=args.dt, print_summary=args.summary)

    if not args.no_pause:
        print("\n" + "=" * 60)
        print("MeshCat visualization is running...")
        print("=" * 60)
        input("\nPress Enter to quit...")


if __name__ == "__main__":
    main()
