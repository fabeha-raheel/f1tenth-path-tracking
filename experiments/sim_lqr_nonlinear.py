"""Test the LQR controller on the nonlinear dynamic bicycle model (no ROS).

The controller is designed on Rajamani's linear error model and runs at the
controller rate; the nonlinear plant is integrated with a smaller time step.
A simple proportional speed controller keeps vx near the target speed.

Run from the repository root, for example:

    python experiments/sim_lqr_nonlinear.py --path figure8 --speed 2.0
    python experiments/sim_lqr_nonlinear.py --path circle --radius 2.0 --show
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

# Make `tracking_core` importable when running this file directly.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracking_core.controllers.lqr import LQRController  # noqa: E402
from tracking_core.models.dynamic_bicycle import (  # noqa: E402
    DynamicBicycleModel,
    DynamicBicycleParams,
)
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle  # noqa: E402
from tracking_core.planning import path_generators  # noqa: E402
from tracking_core.planning.reference_path import ReferencePath  # noqa: E402

MAX_STEER = 0.4189  # [rad], f1tenth_gym steering limit
MU = 1.0489         # f1tenth_gym friction coefficient


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--path", choices=["circle", "figure8", "straight"], default="figure8")
    ap.add_argument("--path-file", help="CSV waypoint file (overrides --path)")
    ap.add_argument("--radius", type=float, default=1.5, help="circle / figure-eight radius [m]")
    ap.add_argument("--speed", type=float, default=2.0, help="target speed [m/s]")
    ap.add_argument("--duration", type=float, default=20.0, help="simulation time [s]")
    ap.add_argument("--dt", type=float, default=0.02, help="controller sample time [s]")
    ap.add_argument("--q", type=float, nargs=4, default=[10.0, 0.0, 1.0, 0.0], help="diag(Q)")
    ap.add_argument("--r", type=float, default=1.0, help="R (steering weight)")
    ap.add_argument("--e1-init", type=float, default=0.3, help="initial lateral offset [m]")
    ap.add_argument("--no-feedforward", action="store_true", help="disable the feedforward term")
    ap.add_argument("--out", default="lqr_nonlinear_sim.png", help="output figure file")
    ap.add_argument("--show", action="store_true", help="also show the figure in a window")
    return ap.parse_args()


def main():
    args = parse_args()

    # Reference path
    if args.path_file:
        path = ReferencePath.from_csv(args.path_file)
    else:
        gen = {
            "circle": lambda: path_generators.circle(args.radius),
            "figure8": lambda: path_generators.figure_eight(args.radius),
            "straight": lambda: path_generators.straight(args.speed * args.duration + 5.0),
        }[args.path]
        x, y, closed = gen()
        path = ReferencePath(x, y, closed=closed)
    path.reset_search(0)  # start tracking from the beginning of the path

    # Model, plant and controller
    params = DynamicBicycleParams.f1tenth_gym_defaults()
    model = DynamicBicycleModel(params)
    plant = NonlinearDynamicBicycle(params, mu=MU, max_steer=MAX_STEER)
    ctrl = LQRController(model, Q=np.diag(args.q), R=args.r, dt=args.dt, max_steer=MAX_STEER)

    # Initial state: on the path start, shifted to the left by e1_init, at target speed
    yaw0 = path.yaw[0]
    state = np.array(
        [
            path.x[0] - args.e1_init * np.sin(yaw0),
            path.y[0] + args.e1_init * np.cos(yaw0),
            yaw0,
            args.speed,
            0.0,
            0.0,
        ]
    )

    sim_dt = 0.001
    substeps = max(int(round(args.dt / sim_dt)), 1)
    n_steps = int(args.duration / args.dt)
    k_speed = 2.0  # proportional speed gain [1/s]

    log = {k: [] for k in ("t", "X", "Y", "vx", "e1", "e2", "delta")}
    for k in range(n_steps):
        X, Y, psi, vx, vy, r = state
        err = path.tracking_error(X, Y, psi, vx, vy, r)
        if not path.closed and err.s >= path.length - 0.1:
            break  # reached the end of an open path

        kappa = 0.0 if args.no_feedforward else err.kappa
        if args.no_feedforward:
            K = ctrl.compute_gain(vx)
            delta = float(np.clip(-(K @ err.as_array())[0], -MAX_STEER, MAX_STEER))
        else:
            delta = ctrl.compute_steering(err.as_array(), vx, kappa)
        ax = k_speed * (args.speed - vx)

        for _ in range(substeps):
            state = plant.step(state, delta, ax, sim_dt)

        log["t"].append(k * args.dt)
        log["X"].append(X)
        log["Y"].append(Y)
        log["vx"].append(vx)
        log["e1"].append(err.e1)
        log["e2"].append(err.e2)
        log["delta"].append(delta)

    log = {k: np.asarray(v) for k, v in log.items()}

    # Metrics (skip the first 2 s, or the first half of a short run, so the
    # initial offset does not dominate)
    t_skip = min(2.0, 0.5 * log["t"][-1])
    steady = log["t"] >= t_skip
    e1, e2, delta = log["e1"][steady], log["e2"][steady], log["delta"]
    print(f"Path: {args.path_file or args.path}, speed {args.speed} m/s, dt {args.dt} s")
    print(f"  RMS e1 (t >= {t_skip:.1f} s): {np.sqrt(np.mean(e1**2)):.4f} m   max |e1|: {np.max(np.abs(e1)):.4f} m")
    print(f"  RMS e2 (t >= {t_skip:.1f} s): {np.sqrt(np.mean(e2**2)):.4f} rad")
    print(f"  steering saturated {100 * np.mean(np.abs(delta) >= MAX_STEER - 1e-6):.1f}% of the time")

    plot(path, log, args)


def plot(path, log, args):
    import matplotlib

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(2, 2, figsize=(11, 8))
    ax = axs[0, 0]
    ax.plot(path.x, path.y, "k--", lw=1, label="reference")
    ax.plot(log["X"], log["Y"], lw=1.5, label="vehicle (CG)")
    ax.set_aspect("equal")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.legend()
    ax.set_title("Trajectory")

    for ax, key, label in (
        (axs[0, 1], "e1", "lateral error e1 [m]"),
        (axs[1, 0], "e2", "heading error e2 [rad]"),
        (axs[1, 1], "delta", "steering angle [rad]"),
    ):
        ax.plot(log["t"], log[key])
        ax.set_xlabel("time [s]")
        ax.set_ylabel(label)
        ax.grid(True, alpha=0.3)
    axs[1, 1].axhline(MAX_STEER, color="r", ls=":", lw=1)
    axs[1, 1].axhline(-MAX_STEER, color="r", ls=":", lw=1)

    fig.suptitle(f"LQR on nonlinear bicycle: {args.path_file or args.path}, v = {args.speed} m/s")
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print(f"  figure saved to {args.out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
