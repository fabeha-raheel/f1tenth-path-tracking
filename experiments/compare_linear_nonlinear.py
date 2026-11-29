"""Compare the linear (Rajamani) and nonlinear dynamic bicycle models.

Applies the same steering step to both models at a constant forward speed and
plots the lateral velocity and yaw rate. A small step stays in the linear region
(the models agree); a large step shows where the small-angle approximations
start to differ. The right column sweeps the steering angle and compares the
steady-state responses of both models.

Run from the repository root:

    python3 experiments/compare_linear_nonlinear.py
    python3 experiments/compare_linear_nonlinear.py --speed 3.0 --steps 0.05 0.3 --out comparison.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

# Make `tracking_core` importable when running this file directly.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracking_core.models.dynamic_bicycle import (  # noqa: E402
    DynamicBicycleModel,
    DynamicBicycleParams,
)
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle  # noqa: E402

MU = 1.0489  # f1tenth_gym friction coefficient


def simulate(speed: float, delta: float, duration: float, dt: float = 0.001):
    """Steering step `delta` [rad] at t = 0.1 s; returns time and both model responses."""
    params = DynamicBicycleParams.f1tenth_gym_defaults()
    lin = DynamicBicycleModel(params)
    nonlin = NonlinearDynamicBicycle(params, mu=MU)

    A, B = lin.vehicle_frame_matrices(speed)
    Ad, Bd = lin.discretize(A, B, dt)

    n = int(duration / dt)
    t = np.arange(n) * dt
    x_lin = np.zeros(4)                                # [y, vy, psi, r]
    x_nl = np.array([0.0, 0.0, 0.0, speed, 0.0, 0.0])  # [X, Y, psi, vx, vy, r]
    out = {k: np.zeros(n) for k in ("vy_lin", "r_lin", "vy_nl", "r_nl")}

    for k in range(n):
        u = delta if t[k] >= 0.1 else 0.0
        out["vy_lin"][k], out["r_lin"][k] = x_lin[1], x_lin[3]
        out["vy_nl"][k], out["r_nl"][k] = x_nl[4], x_nl[5]

        x_lin = Ad @ x_lin + Bd[:, 0] * u
        # Nonlinear model: hold vx constant (as the linear model assumes) by cancelling
        # the longitudinal dynamics (tire drag, vy*r) plus a small correction term
        ax = -nonlin.derivatives(x_nl, u, 0.0)[3] + 5.0 * (speed - x_nl[3])
        x_nl = nonlin.step(x_nl, u, ax, dt)
    return t, out


def steady_state(speed: float, deltas):
    """Steady-state lateral velocity and yaw rate of both models for each steering angle."""
    params = DynamicBicycleParams.f1tenth_gym_defaults()
    A, B = DynamicBicycleModel(params).vehicle_frame_matrices(speed)
    idx = [1, 3]  # vy, r subsystem: 0 = A_s x + B_s delta  ->  x = -A_s^-1 B_s delta
    gain = -np.linalg.solve(A[np.ix_(idx, idx)], B[idx, 0])
    lin = np.outer(deltas, gain)
    nl = np.array([[simulate(speed, d, 1.5)[1][k][-1] for k in ("vy_nl", "r_nl")] for d in deltas])
    return lin, nl


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, default=3.0, help="forward speed [m/s]")
    ap.add_argument("--steps", type=float, nargs="+", default=[0.05, 0.3], help="steering steps [rad]")
    ap.add_argument("--duration", type=float, default=1.5, help="simulation time [s]")
    ap.add_argument("--out", default="linear_vs_nonlinear.png", help="output figure")
    args = ap.parse_args()

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(len(args.steps), 3, figsize=(13, 3.6 * len(args.steps)), squeeze=False)
    for row, delta in enumerate(args.steps):
        t, o = simulate(args.speed, delta, args.duration)
        r_err = abs(o["r_lin"][-1] - o["r_nl"][-1]) / max(abs(o["r_nl"][-1]), 1e-9)
        print(f"step {delta:.3f} rad at {args.speed} m/s: steady yaw rate linear {o['r_lin'][-1]:.3f}, "
              f"nonlinear {o['r_nl'][-1]:.3f} rad/s ({100 * r_err:.1f} % difference)")
        panels = (
            (axs[row, 0], "vy", "lateral velocity $v_y$ [m/s]", t),
            (axs[row, 1], "r", "yaw rate $r$ [rad/s]", t),
        )
        for ax, key, label, x in panels:
            ax.plot(x, o[f"{key}_nl"], lw=2, label="nonlinear")
            ax.plot(x, o[f"{key}_lin"], "--", lw=1.6, label="linear")
            ax.set_xlabel("time [s]")
            ax.set_ylabel(label)
            ax.grid(True, alpha=0.3)
            ax.legend(fontsize=8)
        axs[row, 0].set_title(f"steering step $\\delta$ = {delta} rad ({np.degrees(delta):.0f}°)", loc="left")
    # Right column: steady-state response over the steering range
    deltas = np.linspace(0.0, 0.4, 17)
    lin_ss, nl_ss = steady_state(args.speed, deltas)
    for ax, j, label in ((axs[0, 2], 1, "steady-state yaw rate [rad/s]"), (axs[-1, 2], 0, "steady-state $v_y$ [m/s]")):
        ax.plot(deltas, nl_ss[:, j], lw=2, label="nonlinear")
        ax.plot(deltas, lin_ss[:, j], "--", lw=1.6, label="linear")
        ax.set_xlabel("steering angle $\\delta$ [rad]")
        ax.set_ylabel(label)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    axs[0, 2].set_title("steady state vs steering angle", loc="left")
    for ax in axs[1:-1, 2]:
        ax.axis("off")

    fig.suptitle(f"Linear vs nonlinear dynamic bicycle model, $v_x$ = {args.speed} m/s")
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print(f"figure saved to {args.out}")


if __name__ == "__main__":
    main()
