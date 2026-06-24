"""Plotting utilities for simulation logs."""

from __future__ import annotations

from pathlib import Path

import numpy as np


def _downsample_indices(length: int, max_points: int = 5000) -> np.ndarray:
    if length <= max_points:
        return np.arange(length)
    return np.unique(np.linspace(0, length - 1, max_points).astype(int))


def plot_results(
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
    print_summary: bool = False,
    output_path: str | Path = "artifacts/control_results.png",
) -> Path | None:
    """Render the standard coursework result figure."""

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("Matplotlib is not available; skipping plots")
        return None

    time_array = np.array(time_log)
    q_array = np.array(q_log)
    q_des_array = np.array(q_des_log)
    qd_array = np.array(qd_log)
    qd_des_array = np.array(qd_des_log)
    qdd_array = np.array(qdd_log)
    qdd_des_array = np.array(qdd_des_log)
    delta_array = np.array(delta_log)
    delta_des_array = np.array(delta_des_log)
    theta_array = np.array(theta_log)
    theta_des_array = np.array(theta_des_log)
    thetadot_array = np.array(thetadot_log)
    thetadot_des_array = np.array(thetadot_des_log)
    ee_array = np.array(ee_log)
    ee_des_array = np.array(ee_des_log)
    tau_array = np.array(tau_log)
    tau_link_array = np.array(tau_link_log)

    idx = _downsample_indices(len(time_array))
    time_array = time_array[idx]
    q_array = q_array[idx]
    q_des_array = q_des_array[idx]
    qd_array = qd_array[idx]
    qd_des_array = qd_des_array[idx]
    qdd_array = qdd_array[idx]
    qdd_des_array = qdd_des_array[idx]
    delta_array = delta_array[idx]
    delta_des_array = delta_des_array[idx]
    theta_array = theta_array[idx]
    theta_des_array = theta_des_array[idx]
    thetadot_array = thetadot_array[idx]
    thetadot_des_array = thetadot_des_array[idx]
    tau_array = tau_array[idx]
    tau_link_array = tau_link_array[idx]

    contact_array = np.array(contact_log) if contact_log else np.empty((0, 2))
    if len(contact_array) > 0:
        contact_array = contact_array[_downsample_indices(len(contact_array), max_points=2000)]

    fig = plt.figure(figsize=(14, 18))
    fig.suptitle("2-DoF Planar Manipulator Results", fontsize=14, fontweight="bold")
    gs = fig.add_gridspec(5, 2)

    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(ee_array[:, 0], ee_array[:, 1], "b-", linewidth=2, label="Actual trajectory")
    if len(contact_array) > 0:
        ax1.plot(
            contact_array[:, 0],
            contact_array[:, 1],
            marker="o",
            color="purple",
            linestyle="None",
            markersize=3,
            label="Wall contact",
        )
    ax1.plot(ee_des_array[:, 0], ee_des_array[:, 1], "r--", linewidth=1.5, label="Desired trajectory")
    ax1.plot(ee_array[0, 0], ee_array[0, 1], "go", markersize=10, label="Start")
    ax1.plot(ee_array[-1, 0], ee_array[-1, 1], "rs", markersize=10, label="End")
    ax1.plot(ee_des_array[-1, 0], ee_des_array[-1, 1], "k*", markersize=15, label="Desired final")
    ax1.set_xlabel("X position (m)")
    ax1.set_ylabel("Z position (m)")
    ax1.set_title("XZ plane", fontweight="bold")
    ax1.legend(loc="best")
    ax1.grid(True, alpha=0.3)
    ax1.axis("equal")

    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(time_array, tau_array[:, 0], "b-", linewidth=2, label="tau1 motor")
    ax2.plot(time_array, tau_array[:, 1], "r-", linewidth=2, label="tau2 motor")
    ax2.plot(time_array, tau_link_array[:, 0], "b--", linewidth=1.5, label="tau link1")
    ax2.plot(time_array, tau_link_array[:, 1], "r--", linewidth=1.5, label="tau link2")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Torque (N*m)")
    ax2.set_title("Joint torques", fontweight="bold")
    ax2.legend(loc="best")
    ax2.grid(True, alpha=0.3)

    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(time_array, q_array[:, 0], "b-", linewidth=2, label="q1 actual")
    ax3.plot(time_array, q_des_array[:, 0], "b--", linewidth=1.5, label="q1 desired")
    ax3.plot(time_array, theta_array[:, 0], "r-", linewidth=1.5, label="theta1 motor")
    ax3.plot(time_array, theta_des_array[:, 0], "r--", linewidth=1.5, label="theta1 desired")
    ax3.set_ylabel("q1 (rad)")
    ax3.set_title("Joint 1 angle", fontweight="bold")
    ax3.legend(loc="best")
    ax3.grid(True, alpha=0.3)

    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(time_array, q_array[:, 1], "b-", linewidth=2, label="q2 actual")
    ax4.plot(time_array, q_des_array[:, 1], "b--", linewidth=1.5, label="q2 desired")
    ax4.plot(time_array, theta_array[:, 1], "r-", linewidth=1.5, label="theta2 motor")
    ax4.plot(time_array, theta_des_array[:, 1], "r--", linewidth=1.5, label="theta2 desired")
    ax4.set_ylabel("q2 (rad)")
    ax4.set_title("Joint 2 angle", fontweight="bold")
    ax4.legend(loc="best")
    ax4.grid(True, alpha=0.3)

    ax5 = fig.add_subplot(gs[2, 0])
    ax5.plot(time_array, qd_array[:, 0], "b-", linewidth=2, label="qd1 actual")
    ax5.plot(time_array, qd_des_array[:, 0], "b--", linewidth=1.5, label="qd1 desired")
    ax5.plot(time_array, thetadot_array[:, 0], "r-", linewidth=1.5, label="thetadot1 motor")
    ax5.plot(time_array, thetadot_des_array[:, 0], "r--", linewidth=1.5, label="thetadot1 desired")
    ax5.set_xlabel("Time (s)")
    ax5.set_ylabel("qd1 (rad/s)")
    ax5.set_title("Joint 1 velocity", fontweight="bold")
    ax5.legend(loc="best")
    ax5.grid(True, alpha=0.3)

    ax6 = fig.add_subplot(gs[2, 1])
    ax6.plot(time_array, qd_array[:, 1], "b-", linewidth=2, label="qd2 actual")
    ax6.plot(time_array, qd_des_array[:, 1], "b--", linewidth=1.5, label="qd2 desired")
    ax6.plot(time_array, thetadot_array[:, 1], "r-", linewidth=1.5, label="thetadot2 motor")
    ax6.plot(time_array, thetadot_des_array[:, 1], "r--", linewidth=1.5, label="thetadot2 desired")
    ax6.set_xlabel("Time (s)")
    ax6.set_ylabel("qd2 (rad/s)")
    ax6.set_title("Joint 2 velocity", fontweight="bold")
    ax6.legend(loc="best")
    ax6.grid(True, alpha=0.3)

    ax7 = fig.add_subplot(gs[3, 0])
    ax7.plot(time_array, delta_array[:, 0], "b-", linewidth=2, label="delta1 actual")
    ax7.plot(time_array, delta_des_array[:, 0], "r--", linewidth=1.5, label="delta1 desired")
    ax7.set_xlabel("Time (s)")
    ax7.set_ylabel("delta1 (rad)")
    ax7.set_title("Joint 1 deflection", fontweight="bold")
    ax7.legend(loc="best")
    ax7.grid(True, alpha=0.3)

    ax8 = fig.add_subplot(gs[3, 1])
    ax8.plot(time_array, delta_array[:, 1], "b-", linewidth=2, label="delta2 actual")
    ax8.plot(time_array, delta_des_array[:, 1], "r--", linewidth=1.5, label="delta2 desired")
    ax8.set_xlabel("Time (s)")
    ax8.set_ylabel("delta2 (rad)")
    ax8.set_title("Joint 2 deflection", fontweight="bold")
    ax8.legend(loc="best")
    ax8.grid(True, alpha=0.3)

    ax9 = fig.add_subplot(gs[4, 0])
    if len(contact_array) > 0:
        ax9.plot(contact_array[:, 0], contact_array[:, 1], "r.", markersize=2, label="Contact points")
        if len(contact_array) > 10:
            weights = np.repeat(0.1, 10)
            x_smooth = np.convolve(contact_array[:, 0], weights, "valid")
            z_smooth = np.convolve(contact_array[:, 1], weights, "valid")
            ax9.plot(x_smooth, z_smooth, "k-", linewidth=1.5, label="Smoothed path")
        ax9.set_xlabel("Contact x (m)")
        ax9.set_ylabel("Height z (m)")
        ax9.legend(loc="best")
    else:
        ax9.text(0.5, 0.5, "No contact detected", ha="center", va="center")
    ax9.set_title("Wall contact profile", fontweight="bold")
    ax9.grid(True, alpha=0.3)

    fig.tight_layout()
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)

    if print_summary:
        ee_errors = np.linalg.norm(ee_array - ee_des_array, axis=1)
        print(f"Plots saved to {output}")
        print(f"EE tracking error mean:  {np.mean(ee_errors):.4f} m")
        print(f"EE tracking error max:   {np.max(ee_errors):.4f} m")
        print(f"EE tracking error final: {ee_errors[-1]:.4f} m")

    return output
