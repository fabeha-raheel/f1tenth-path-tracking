"""Simulate and compare path-tracking controllers on the nonlinear model (no ROS).

Runs one or more controllers (LQR, LQG, pure pursuit) on the same path,
starting from the same initial offset, using the nonlinear dynamic bicycle
model as the "real car". Prints the common metrics (docs Section 2.5) and saves
a comparison figure. With --noise, the controllers receive noisy measurements
(pose and gyro), as on the car; the metrics always use the true CG errors.

The controllers use the same settings as the ROS nodes (config/*.yaml
defaults); the main ones can be changed with the options below.

Run from the repository root, for example:

    python3 experiments/sim_path_tracking.py                                  # LQR, LQG, pure pursuit
    python3 experiments/sim_path_tracking.py --controllers pure_pursuit --path circle --radius 1.0
    python3 experiments/sim_path_tracking.py --path-file paths/figure8_r1.0m.csv --speed 1.5 --show
    python3 experiments/sim_path_tracking.py --controllers lqr lqg --noise --out lqr_vs_lqg.png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

# Make `tracking_core` importable when running this file directly.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracking_core.controllers.lqg import LQGController  # noqa: E402
from tracking_core.controllers.lqr import LQRController  # noqa: E402
from tracking_core.controllers.pure_pursuit import PurePursuitController  # noqa: E402
from tracking_core.controllers.stanley import StanleyController  # noqa: E402
from tracking_core.models.dynamic_bicycle import (  # noqa: E402
    DynamicBicycleModel,
    DynamicBicycleParams,
)
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle  # noqa: E402
from tracking_core.planning import path_generators  # noqa: E402
from tracking_core.planning.reference_path import ReferencePath  # noqa: E402

MU = 1.0489  # f1tenth_gym friction coefficient
CONTROLLERS = ("lqr", "lqg", "pure_pursuit", "stanley")  # stanley: optional, not covered in the docs
DEFAULT_CONTROLLERS = ["lqr", "lqg", "pure_pursuit"]
LABELS = {"lqr": "LQR", "lqg": "LQG", "pure_pursuit": "Pure pursuit", "stanley": "Stanley"}
# Measurement noise of --noise (standard deviations): position [m], heading [rad], gyro yaw rate [rad/s]
NOISE_STD = (0.005, 0.005, 0.03)


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=DEFAULT_CONTROLLERS)
    ap.add_argument("--path", choices=["circle", "figure8", "straight"], default="figure8")
    ap.add_argument("--path-file", help="CSV waypoint file (overrides --path; start-relative files from paths/)")
    ap.add_argument("--radius", type=float, default=1.5, help="circle / figure-eight radius [m]")
    ap.add_argument("--speed", type=float, default=1.0, help="target speed [m/s]")
    ap.add_argument("--laps", type=int, default=1, help="laps of a closed path")
    ap.add_argument("--dt", type=float, default=0.02, help="controller sample time [s]")
    ap.add_argument("--max-steer", type=float, default=0.4189, help="steering limit [rad]")
    ap.add_argument("--e1-init", type=float, default=0.3, help="initial lateral offset of the CG [m]")
    ap.add_argument("--lqr-q", type=float, nargs=4, default=[10.0, 0.0, 1.0, 0.0], help="LQR diag(Q)")
    ap.add_argument("--lqr-r", type=float, default=1.0, help="LQR R")
    ap.add_argument("--lqg-w", type=float, nargs=4, default=[1e-6, 1e-3, 1e-6, 1e-2], help="LQG diag(W)")
    ap.add_argument("--lqg-v", type=float, nargs=3, default=[1e-4, 1e-4, 2.5e-3], help="LQG diag(V)")
    ap.add_argument("--noise", action="store_true",
                    help="noisy measurements: position 5 mm, heading 0.005 rad, gyro 0.03 rad/s (std. dev.)")
    ap.add_argument("--seed", type=int, default=0, help="random seed of the measurement noise")
    ap.add_argument("--pp-lookahead", type=float, default=0.8, help="pure pursuit lookahead [m]")
    ap.add_argument("--pp-gain", type=float, default=0.0, help="pure pursuit lookahead gain [s]")
    ap.add_argument("--stanley-k", type=float, default=2.0, help="Stanley cross-track gain [1/s]")
    ap.add_argument("--stanley-ksoft", type=float, default=1.0, help="Stanley softening speed [m/s]")
    ap.add_argument("--out", default="path_tracking_comparison.png", help="output figure")
    ap.add_argument("--show", action="store_true", help="also show the figure in a window")
    return ap.parse_args()


def make_path(args) -> tuple[np.ndarray, np.ndarray, bool | None, str]:
    if args.path_file:
        from tracking_core.planning.reference_path import load_waypoints, looks_closed

        x, y = load_waypoints(args.path_file)
        return x, y, looks_closed(x, y), Path(args.path_file).stem
    if args.path == "circle":
        x, y, closed = path_generators.circle(args.radius)
    elif args.path == "figure8":
        x, y, closed = path_generators.figure_eight(args.radius)
    else:
        x, y, closed = path_generators.straight(10.0)
    return x, y, closed, args.path


def make_controller(name, args, params):
    L = params.lf + params.lr
    if name == "lqr":
        return LQRController(
            DynamicBicycleModel(params), np.diag(args.lqr_q), args.lqr_r, args.dt, max_steer=args.max_steer
        )
    if name == "lqg":
        return LQGController(
            DynamicBicycleModel(params), np.diag(args.lqr_q), args.lqr_r, args.dt,
            W=np.diag(args.lqg_w), V=np.diag(args.lqg_v), max_steer=args.max_steer,
        )
    if name == "pure_pursuit":
        return PurePursuitController(L, lookahead=args.pp_lookahead, lookahead_gain=args.pp_gain,
                                     max_steer=args.max_steer)
    return StanleyController(L, k=args.stanley_k, k_soft=args.stanley_ksoft, max_steer=args.max_steer)


def simulate(name, args, x, y, closed):
    """Closed-loop run of one controller; returns the log as a dict of arrays."""
    params = DynamicBicycleParams.f1tenth_gym_defaults()
    plant = NonlinearDynamicBicycle(params, mu=MU, max_steer=args.max_steer)
    ctrl = make_controller(name, args, params)
    metric_path = ReferencePath(x, y, closed=closed)   # CG errors (common metric)
    ctrl_path = ReferencePath(x, y, closed=closed)     # errors / path seen by the controller (measured)
    metric_path.reset_search(0)
    ctrl_path.reset_search(0)

    yaw0 = metric_path.yaw[0]
    state = np.array([
        metric_path.x[0] - args.e1_init * math.sin(yaw0),
        metric_path.y[0] + args.e1_init * math.cos(yaw0),
        yaw0, args.speed, 0.0, 0.0,
    ])
    goal = args.laps * metric_path.length if closed else metric_path.length - 0.2
    sim_dt, substeps = 0.001, max(int(round(args.dt / 0.001)), 1)
    log = {k: [] for k in ("t", "X", "Y", "e1", "e2", "delta", "vx")}
    progress, s_prev, t = 0.0, None, 0.0
    rng = np.random.default_rng(args.seed)
    while t < 120.0:
        X, Y, psi, vx, vy, r = state
        err = metric_path.tracking_error(X, Y, psi, vx, vy, r)
        if s_prev is not None:
            ds = err.s - s_prev
            if closed and abs(ds) > 0.5 * metric_path.length:
                ds -= math.copysign(metric_path.length, ds)
            progress += ds
        s_prev = err.s
        if (closed and progress >= goal) or (not closed and err.s >= goal):
            break
        # measurements (the true state, plus noise with --noise)
        Xm, Ym, psim, rm = X, Y, psi, r
        if args.noise:
            sp, sh, sg = NOISE_STD
            Xm, Ym = X + rng.normal(0, sp), Y + rng.normal(0, sp)
            psim, rm = psi + rng.normal(0, sh), r + rng.normal(0, sg)
        if name in ("lqr", "lqg"):
            m = ctrl_path.tracking_error(Xm, Ym, psim, vx, vy, rm)
            if name == "lqr":
                delta = ctrl.compute_steering(m.as_array(), vx, m.kappa)
            else:  # LQG measures e1, e2 and e2_dot = r - kappa vx (gyro); e1_dot is estimated
                delta = ctrl.compute(m.e1, m.e2, m.e2_dot, vx, m.kappa).delta
        else:  # geometric controllers use the rear-axle pose
            xr, yr = Xm - params.lr * math.cos(psim), Ym - params.lr * math.sin(psim)
            delta = ctrl.compute_steering(ctrl_path, xr, yr, psim, vx)
        ax = 2.0 * (args.speed - vx)
        for _ in range(substeps):
            state = plant.step(state, delta, ax, sim_dt)
        for k, v in (("t", t), ("X", X), ("Y", Y), ("e1", err.e1), ("e2", err.e2), ("delta", delta), ("vx", vx)):
            log[k].append(v)
        t += args.dt
    return {k: np.asarray(v) for k, v in log.items()}, metric_path


def metrics(log, max_steer):
    settle = log["t"] >= min(2.0, 0.5 * log["t"][-1])  # skip the initial-offset transient
    e1, e2 = log["e1"][settle], log["e2"][settle]
    return {
        "RMS e1 [cm]": 100 * np.sqrt(np.mean(e1**2)),
        "max |e1| [cm]": 100 * np.max(np.abs(e1)),
        "RMS e2 [rad]": np.sqrt(np.mean(e2**2)),
        "saturated [%]": 100 * np.mean(np.abs(log["delta"]) >= max_steer - 1e-6),
        "time [s]": log["t"][-1],
    }


def main():
    args = parse_args()
    x, y, closed, path_name = make_path(args)
    results = {}
    for name in args.controllers:
        results[name] = simulate(name, args, x, y, closed)

    print(f"Path: {path_name} ({'closed, %d lap(s)' % args.laps if closed else 'open'}), "
          f"speed {args.speed} m/s, initial offset {args.e1_init} m, "
          f"{'with' if args.noise else 'no'} measurement noise  (metrics after the first 2 s)")
    header = ["controller", "RMS e1 [cm]", "max |e1| [cm]", "RMS e2 [rad]", "saturated [%]", "time [s]"]
    print("  " + " | ".join(f"{h:>13s}" for h in header))
    for name, (log, _) in results.items():
        m = metrics(log, args.max_steer)
        print("  " + " | ".join([f"{LABELS[name]:>13s}"] + [f"{m[h]:13.3f}" for h in header[1:]]))

    import matplotlib

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec

    fig = plt.figure(figsize=(14, 8))
    gs = GridSpec(3, 2, figure=fig, width_ratios=[1.1, 1.0], hspace=0.4)
    ax_xy = fig.add_subplot(gs[:, 0])
    path = next(iter(results.values()))[1]
    ax_xy.plot(path.x, path.y, "k--", lw=1.2, label="reference")
    axes = [fig.add_subplot(gs[i, 1]) for i in range(3)]
    for name, (log, _) in results.items():
        ax_xy.plot(log["X"], log["Y"], lw=1.6, label=LABELS[name])
        for a, key in zip(axes, ("e1", "e2", "delta")):
            a.plot(log["t"], log[key], lw=1.2, label=LABELS[name])
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.set_xlabel("X [m]")
    ax_xy.set_ylabel("Y [m]")
    ax_xy.set_title("Trajectory (CG)")
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend(fontsize=9)
    for a, label in zip(axes, ("lateral error e1 [m]", "heading error e2 [rad]", "steering [rad]")):
        a.set_ylabel(label)
        a.grid(True, alpha=0.3)
    axes[2].axhline(args.max_steer, color="r", ls=":", lw=1)
    axes[2].axhline(-args.max_steer, color="r", ls=":", lw=1)
    axes[2].set_xlabel("time [s]")
    axes[0].legend(fontsize=8)
    fig.suptitle(f"Path tracking on the nonlinear model: {path_name}, v = {args.speed} m/s")
    fig.savefig(args.out, dpi=150, bbox_inches="tight")
    print(f"figure saved to {args.out}")
    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
