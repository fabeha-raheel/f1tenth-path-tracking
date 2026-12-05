"""Generate comparison tables (CSV) and figures (PNG) from experiment results.

Give it one or more folders that contain experiment runs (for example a whole
campaign folder from the experiments/run_*_tests.py scripts, or several of them). It finds
every run (``*_metrics.json`` + ``*_data.csv``), recomputes the metrics from the
logged data with the same code as the ROS nodes, and writes:

    <out>/tables/
        runs_overview.csv           one row per run: controller, path, speed, status, folder
        metrics_all_runs.csv        all metrics of every run, for the full run and every lap (SI units)
        comparison_<segment>.csv    main metrics per path / speed / controller (cm, deg) for the chosen segment
        table_<metric>.csv          one metric as path+speed x controller table (ready for the report)
        lqg_vs_lqr_<segment>.csv    change of LQG relative to LQR [%] (negative = LQG better)
        lqg_estimation.csv          Kalman filter statistics of the LQG runs
    <out>/figures/
        metrics_vs_speed.png        overview: RMS / max lateral error, RMS heading error, steering rate vs speed
        rms_e1_vs_speed.png, max_e1_vs_speed.png, rms_e2_vs_speed.png,
        steering_rate_vs_speed.png, speed_tracking.png
        trajectories_<Path>.png     reference and actual trajectories (all controllers, one panel per speed)
        lateral_error_<Path>.png, heading_error_<Path>.png, steering_<Path>.png, speed_<Path>.png
                                    time series vs distance along the path (laps), one panel per speed
        lqg_estimation_<Path>.png   LQG: measured vs estimated states, one panel per speed
    <out>/README.md                 list of the generated files

Usage:

    python3 experiments/comparative_results_generation.py results/final_report
    python3 experiments/comparative_results_generation.py results/final_report --speeds 1.0 2.0 --segment lap1 \\
        --out results/final_report/comparison_lap1
    python3 experiments/comparative_results_generation.py results/final_report/DBM_LQR results/final_report/DBM_LQG \\
        --out results/final_report/comparison --segment lap2

The segment used for the tables and the metric figures is set with --segment:
``last`` (last completed lap, default: excludes the start-up lap from standstill),
``full`` (whole run), or ``lapN`` (e.g. lap1, lap2). With ``lapN`` or ``last``, the
trajectory and time-series figures also show only that lap. ``--speeds`` and
``--controllers`` select which runs are used.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2_ws" / "src" / "tracking_ros"))
from tracking_ros.run_logger import compute_metrics, steering_range  # noqa: E402  (no ROS dependency)

# Fixed identity per controller (color + line style + marker): never depends on what is plotted.
# Colors: validated categorical palette (slots 1-4); line style and marker add a second encoding.
STYLE = {
    "lqr": dict(label="DBM + LQR", color="#257de0", ls="-", marker="o"),
    "lqg": dict(label="DBM + LQG", color="#f47230", ls="--", marker="s"),
    "pure_pursuit": dict(label="KBM + Pure pursuit", color="#00b894", ls="-.", marker="^"),
    "stanley": dict(label="KBM + Stanley", color="#f2a600", ls=":", marker="D"),
}
ORDER = list(STYLE)
REF_COLOR, TEXT, GRID = "#6b6b6b", "#1f1f1f", "#e3e3e3"
PATH_LABEL = {"circle": "Circle", "figure8": "Figure8"}

# Report metrics: key -> (column name in the comparison tables, scale, axis label)
REPORT_METRICS = {
    "rms_e1_m": ("rms_e1_cm", 100.0, "RMS lateral error e1 [cm]"),
    "max_abs_e1_m": ("max_e1_cm", 100.0, "max |e1| [cm]"),
    "rms_e2_rad": ("rms_e2_deg", 180 / math.pi, "RMS heading error e2 [deg]"),
    "max_abs_e2_rad": ("max_e2_deg", 180 / math.pi, "max |e2| [deg]"),
    "rms_delta_rad": ("rms_steering_deg", 180 / math.pi, "RMS steering [deg]"),
    "rms_delta_rate_rad_s": ("rms_steering_rate_deg_s", 180 / math.pi, "RMS steering rate [deg/s]"),
    "steering_saturation_pct": ("steering_saturation_pct", 1.0, "steering saturated [%]"),
    "mean_vx_mps": ("mean_speed_mps", 1.0, "mean measured speed [m/s]"),
    "rms_speed_error_mps": ("rms_speed_error_mps", 1.0, "RMS speed error [m/s]"),
    "duration_s": ("duration_s", 1.0, "duration [s]"),
}


# ----------------------------------------------------------------------
# Loading
# ----------------------------------------------------------------------
class Run:
    def __init__(self, metrics_file: Path):
        self.folder = metrics_file.parent
        self.prefix = metrics_file.name[: -len("metrics.json")]
        meta = json.loads(metrics_file.read_text())["metadata"]
        self.meta = meta
        self.name = meta.get("run_name", self.folder.name)
        self.controller = meta.get("controller", "?")
        pname = str(meta.get("path_name", ""))
        self.path = "figure8" if pname.startswith("figure8") else ("circle" if pname.startswith("circle") else pname)
        self.speed = float(meta.get("target_speed_mps", float("nan")))
        self.status = meta.get("run_ended", "")
        self.date = meta.get("date", "")
        self.laps = int(meta.get("laps", 1))
        self.dt = float(meta.get("dt", 0.02))
        self.max_steer = meta.get("steering_limits_rad") or meta.get("max_steer_rad")  # [min, max] or symmetric
        self.path_length = float(meta.get("path_length_m", 0.0))
        self.closed = bool(meta.get("path_closed", True))
        self.data = self._load_csv(self.folder / f"{self.prefix}data.csv")
        ref = self._load_csv(self.folder / f"{self.prefix}reference_path.csv")
        self.ref = ref
        self.metrics = compute_metrics(self.data, self.path_length, self.closed, self.laps,
                                       self.speed, self.max_steer, self.dt)

    @staticmethod
    def _load_csv(f: Path) -> dict:
        with f.open() as fh:
            header = fh.readline().strip().split(",")
        arr = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
        return {h: arr[:, i] for i, h in enumerate(header)}

    def segment(self, seg: str) -> dict | None:
        laps = [m for m in (self.metrics.get("laps") or [])]
        if seg == "full" or not laps:
            return self.metrics.get("full_run")
        if seg == "last":
            done = [m for m in laps if m]
            n = self.metrics.get("laps_completed", len(done))
            return laps[n - 1] if n >= 1 and laps[n - 1] else (done[-1] if done else None)
        if seg.startswith("lap"):
            i = int(seg[3:]) - 1
            return laps[i] if 0 <= i < len(laps) else None
        raise ValueError(f"unknown segment {seg}")

    def lap_index(self, seg: str) -> int | None:
        """0-based lap of a segment ('last' -> last completed lap), None for the full run."""
        if seg == "full":
            return None
        if seg == "last":
            n = int(self.metrics.get("laps_completed", 0) or 0)
            return n - 1 if n >= 1 else None
        return int(seg[3:]) - 1

    def mask(self, seg: str = "full"):
        """Rows of the data while driving (speed command > 0), limited to the segment's lap."""
        d = self.data
        m = d["speed_cmd"] > 0
        k = self.lap_index(seg)
        if k is not None and self.closed and self.path_length > 0:
            lap = d["progress"] / self.path_length
            m = m & (lap >= k) & (lap <= k + 1)
        return m

    def local_frame(self, seg: str = "full"):
        """Trajectory and reference in the path's start frame (x along the start heading)."""
        x0, y0, yaw0 = self.ref["x"][0], self.ref["y"][0], self.ref["yaw"][0]
        c, s = math.cos(-yaw0), math.sin(-yaw0)

        def tf(x, y):
            dx, dy = x - x0, y - y0
            return c * dx - s * dy, s * dx + c * dy

        m = self.mask(seg)
        return tf(self.ref["x"], self.ref["y"]), tf(self.data["x_cg"][m], self.data["y_cg"][m])


def find_runs(folders: list[Path], speeds=None, controllers=None) -> list[Run]:
    runs, seen = [], {}
    for folder in folders:
        for f in sorted(Path(folder).rglob("*_metrics.json")):
            if "_previous_attempts" in f.parts:
                continue
            try:
                r = Run(f)
            except Exception as exc:  # incomplete / corrupt run folder
                print(f"  skipping {f.parent}: {exc}")
                continue
            if speeds and not any(abs(r.speed - v) < 1e-6 for v in speeds):
                continue
            if controllers and r.controller not in controllers:
                continue
            key = (r.controller, r.path, round(r.speed, 3))
            if key in seen:  # same experiment found twice: keep the newer run
                old = seen[key]
                keep, drop = (r, old) if r.date >= old.date else (old, r)
                print(f"  duplicate {key}: using {keep.folder} (not {drop.folder})")
                runs[runs.index(old)] = keep
                seen[key] = keep
                continue
            seen[key] = r
            runs.append(r)
    runs.sort(key=lambda r: (ORDER.index(r.controller) if r.controller in ORDER else 99, r.path, r.speed))
    return runs


# ----------------------------------------------------------------------
# Tables
# ----------------------------------------------------------------------
def write_csv(file: Path, header: list[str], rows: list[list]) -> None:
    file.parent.mkdir(parents=True, exist_ok=True)
    with file.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for row in rows:
            w.writerow(["" if v is None else (f"{v:.6g}" if isinstance(v, float) else v) for v in row])


def make_tables(runs: list[Run], out: Path, seg: str) -> list[str]:
    tdir = out / "tables"
    files = []
    write_csv(tdir / "runs_overview.csv",
              ["run_name", "controller", "path", "speed_mps", "status", "laps_completed", "date", "folder"],
              [[r.name, r.controller, r.path, r.speed, r.status, r.metrics.get("laps_completed", ""), r.date,
                str(r.folder)] for r in runs])
    files.append("tables/runs_overview.csv")

    keys = list(REPORT_METRICS)
    rows = []
    for r in runs:
        segs = [("full", r.metrics.get("full_run"))] + [(f"lap{i + 1}", m) for i, m in enumerate(r.metrics.get("laps") or [])]
        for name, m in segs:
            if m:
                rows.append([r.name, r.controller, r.path, r.speed, name] + [m.get(k) for k in keys])
    write_csv(tdir / "metrics_all_runs.csv", ["run_name", "controller", "path", "speed_mps", "segment"] + keys, rows)
    files.append("tables/metrics_all_runs.csv")

    cols = [REPORT_METRICS[k][0] for k in keys]
    rows = []
    for r in runs:
        m = r.segment(seg)
        rows.append([r.path, r.speed, r.controller] +
                    [(m.get(k) * REPORT_METRICS[k][1] if m and m.get(k) is not None else None) for k in keys])
    write_csv(tdir / f"comparison_{seg}.csv", ["path", "speed_mps", "controller"] + cols, rows)
    files.append(f"tables/comparison_{seg}.csv")

    controllers = [c for c in ORDER if any(r.controller == c for r in runs)]
    index = defaultdict(dict)
    for r in runs:
        index[(r.path, r.speed)][r.controller] = r
    for k in ("rms_e1_m", "max_abs_e1_m", "rms_e2_rad", "rms_delta_rate_rad_s", "steering_saturation_pct",
              "rms_speed_error_mps"):
        col, scale, _ = REPORT_METRICS[k]
        rows = []
        for (p, v), byc in sorted(index.items()):
            row = [p, v]
            for c in controllers:
                m = byc[c].segment(seg) if c in byc else None
                row.append(m.get(k) * scale if m and m.get(k) is not None else None)
            rows.append(row)
        write_csv(tdir / f"table_{col}.csv", ["path", "speed_mps"] + [STYLE[c]["label"] for c in controllers], rows)
        files.append(f"tables/table_{col}.csv")

    if "lqr" in controllers and "lqg" in controllers:
        rows = []
        for (p, v), byc in sorted(index.items()):
            if "lqr" in byc and "lqg" in byc:
                a, b = byc["lqr"].segment(seg), byc["lqg"].segment(seg)
                row = [p, v]
                for k in ("rms_e1_m", "max_abs_e1_m", "rms_e2_rad", "rms_delta_rate_rad_s"):
                    row.append(100 * (b[k] - a[k]) / a[k] if a and b and a.get(k) else None)
                rows.append(row)
        write_csv(tdir / f"lqg_vs_lqr_{seg}.csv",
                  ["path", "speed_mps", "rms_e1_change_pct", "max_e1_change_pct", "rms_e2_change_pct",
                   "rms_steering_rate_change_pct"], rows)
        files.append(f"tables/lqg_vs_lqr_{seg}.csv")

    lqg = [r for r in runs if r.controller == "lqg" and "e1_hat" in r.data]
    if lqg:
        rows = []
        for r in lqg:
            d = r.data
            mask = (d["speed_cmd"] > 0) & np.isfinite(d["e1_hat"])
            rms = lambda a: float(np.sqrt(np.nanmean(a[mask] ** 2)))  # noqa: E731
            rows.append([r.name, r.path, r.speed,
                         rms(d["innov_e1"]) * 100, rms(d["innov_e2"]) * 180 / math.pi,
                         rms(d["innov_e2_dot"]) if "innov_e2_dot" in d else None,
                         rms(d["e1_hat"] - d["e1_meas"]) * 100,
                         rms(d["e1_dot_hat"]), rms(d["e1_dot"]),
                         rms(d["e1_dot"] - d["e1_dot_hat"]),
                         rms(d["r_imu"] - d["yaw_rate"]) if "r_imu" in d else None])
        write_csv(tdir / "lqg_estimation.csv",
                  ["run_name", "path", "speed_mps", "rms_innovation_e1_cm", "rms_innovation_e2_deg",
                   "rms_innovation_e2_dot_rad_s", "rms_e1_hat_minus_meas_cm", "rms_e1_dot_hat_m_s",
                   "rms_e1_dot_odometry_m_s", "rms_e1_dot_odometry_minus_hat_m_s", "rms_imu_minus_odom_yaw_rate_rad_s"],
                  rows)
        files.append("tables/lqg_estimation.csv")
    return files


# ----------------------------------------------------------------------
# Figures
# ----------------------------------------------------------------------
def setup_mpl():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({
        "figure.dpi": 150, "savefig.dpi": 200, "font.size": 10, "axes.titlesize": 11,
        "axes.edgecolor": "#9c9c9c", "axes.labelcolor": TEXT, "xtick.color": TEXT, "ytick.color": TEXT,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
        "lines.linewidth": 2.0, "lines.markersize": 7, "legend.frameon": False,
        "axes.spines.top": False, "axes.spines.right": False,
    })
    return plt


def metric_vs_speed(plt, runs, seg, keys, file, title):
    paths = [p for p in PATH_LABEL if any(r.path == p for r in runs)]
    fig, axs = plt.subplots(len(keys), len(paths), figsize=(5.2 * len(paths), 3.3 * len(keys)), squeeze=False)
    for j, p in enumerate(paths):
        for i, k in enumerate(keys):
            ax = axs[i, j]
            _, scale, label = REPORT_METRICS[k]
            for c in ORDER:
                sel = sorted([r for r in runs if r.controller == c and r.path == p], key=lambda r: r.speed)
                pts = [(r.speed, r.segment(seg).get(k) * scale) for r in sel if r.segment(seg) and r.segment(seg).get(k) is not None]
                if pts:
                    st = STYLE[c]
                    ax.plot(*zip(*pts), color=st["color"], ls=st["ls"], marker=st["marker"], label=st["label"])
            ax.set_xlabel("target speed [m/s]")
            ax.set_ylabel(label)
            ax.set_ylim(bottom=0)
            if i == 0:
                ax.set_title(PATH_LABEL.get(p, p))
    handles, labels = axs[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=len(labels), bbox_to_anchor=(0.5, 1.0))
    fig.suptitle(title, y=1.04)
    fig.tight_layout()
    fig.savefig(file, bbox_inches="tight")
    plt.close(fig)


def per_speed_panels(plt, runs, path, file, title, draw, ylabel=None, equal=False):
    sel = [r for r in runs if r.path == path]
    speeds = sorted({r.speed for r in sel})
    if not speeds:
        return False
    n = len(speeds)
    ncol = min(n, 4)
    nrow = math.ceil(n / ncol)
    fig, axs = plt.subplots(nrow, ncol, figsize=(4.4 * ncol, (4.4 if equal else 3.0) * nrow), squeeze=False)
    for idx, v in enumerate(speeds):
        ax = axs[idx // ncol, idx % ncol]
        for c in ORDER:
            for r in sel:
                if r.controller == c and r.speed == v:
                    draw(ax, r, STYLE[c])
        ax.set_title(f"{v:.1f} m/s")
        if equal:
            ax.set_aspect("equal", adjustable="datalim")
        if ylabel:
            ax.set_ylabel(ylabel)
    for idx in range(n, nrow * ncol):
        axs[idx // ncol, idx % ncol].axis("off")
    handles, labels = [], []
    for ax in axs.ravel():
        for h, lab in zip(*ax.get_legend_handles_labels()):
            if lab not in labels:
                handles.append(h)
                labels.append(lab)
    fig.legend(handles, labels, loc="upper center", ncol=len(labels), bbox_to_anchor=(0.5, 1.0))
    fig.suptitle(title, y=1.05)
    fig.tight_layout()
    fig.savefig(file, bbox_inches="tight")
    plt.close(fig)
    return True


def lap_axis(r, seg="full"):
    d = r.data
    m = r.mask(seg)
    x = d["progress"][m] / r.path_length if r.path_length > 0 else d["t"][m]
    return m, x


def make_figures(runs: list[Run], out: Path, seg: str) -> list[str]:
    plt = setup_mpl()
    fdir = out / "figures"
    fdir.mkdir(parents=True, exist_ok=True)
    files = []
    seg_txt = {"last": "last lap", "full": "full run"}.get(seg, seg.replace("lap", "lap "))
    seg_note = "" if seg == "full" else f", {seg_txt}"

    metric_vs_speed(plt, runs, seg, ["rms_e1_m", "max_abs_e1_m", "rms_e2_rad", "rms_delta_rate_rad_s"],
                    fdir / "metrics_vs_speed.png", f"Tracking performance vs speed ({seg_txt})")
    files.append("figures/metrics_vs_speed.png")
    for k, name in (("rms_e1_m", "rms_e1_vs_speed"), ("max_abs_e1_m", "max_e1_vs_speed"),
                    ("rms_e2_rad", "rms_e2_vs_speed"), ("rms_delta_rate_rad_s", "steering_rate_vs_speed"),
                    ("mean_vx_mps", "speed_tracking")):
        metric_vs_speed(plt, runs, seg, [k], fdir / f"{name}.png", f"{REPORT_METRICS[k][2]} ({seg_txt})")
        files.append(f"figures/{name}.png")

    for p in [p for p in PATH_LABEL if any(r.path == p for r in runs)]:
        P = PATH_LABEL[p]
        drawn_ref = set()

        def traj(ax, r, st):
            (rx, ry), (x, y) = r.local_frame(seg)
            if id(ax) not in drawn_ref:
                ax.plot(rx, ry, color=REF_COLOR, ls=(0, (4, 3)), lw=1.4, label="reference")
                drawn_ref.add(id(ax))
            ax.plot(x, y, color=st["color"], ls=st["ls"], lw=1.6, label=st["label"])
            ax.set_xlabel("x [m]")
            ax.set_ylabel("y [m]")
        if per_speed_panels(plt, runs, p, fdir / f"trajectories_{P}.png",
                            f"{P}: reference vs actual trajectory (CG, start frame{seg_note})", traj, equal=True):
            files.append(f"figures/trajectories_{P}.png")

        for key, fname, ylabel, scale in (("e1", "lateral_error", "e1 [cm]", 100.0),
                                          ("e2", "heading_error", "e2 [deg]", 180 / math.pi),
                                          ("delta", "steering", "steering [deg]", 180 / math.pi),
                                          ("vx", "speed", "speed [m/s]", 1.0)):
            def ts(ax, r, st, key=key, scale=scale):
                m, x = lap_axis(r, seg)
                ax.plot(x, r.data[key][m] * scale, color=st["color"], ls=st["ls"], lw=1.3, label=st["label"])
                lo, hi = steering_range(r.max_steer)
                if key == "delta" and hi is not None:
                    for lim in (lo, hi):
                        ax.axhline(lim * scale, color=REF_COLOR, ls=":", lw=1)
                if key == "vx":
                    ax.axhline(r.speed, color=REF_COLOR, ls=(0, (4, 3)), lw=1.2)
                ax.set_xlabel("distance along the path [laps]")
            if per_speed_panels(plt, runs, p, fdir / f"{fname}_{P}.png",
                                f"{P}: {ylabel.split(' [')[0]} vs distance along the path{seg_note}", ts, ylabel=ylabel):
                files.append(f"figures/{fname}_{P}.png")

        lqg = [r for r in runs if r.controller == "lqg" and r.path == p and "e1_hat" in r.data]
        if lqg:
            fig, axs = plt.subplots(3, len(lqg), figsize=(4.4 * len(lqg), 8.0), squeeze=False)
            for j, r in enumerate(sorted(lqg, key=lambda r: r.speed)):
                m, x = lap_axis(r, seg)
                d = r.data
                rows = [("e1 [cm]", [("e1_meas", "measured", 100, "#9c9c9c", "-"), ("e1_hat", "estimated", 100, STYLE["lqg"]["color"], "-")]),
                        ("ė1 [m/s]", [("e1_dot", "odometry (vy = 0)", 1, "#9c9c9c", "-"), ("e1_dot_hat", "estimated", 1, STYLE["lqg"]["color"], "-")]),
                        ("ė2 [rad/s]", [("e2_dot_meas", "measured (IMU)", 1, "#9c9c9c", "-"), ("e2_dot_hat", "estimated", 1, STYLE["lqg"]["color"], "-")])]
                for i, (lab, series) in enumerate(rows):
                    ax = axs[i, j]
                    for key, name, sc, col, ls in series:
                        if key in d:
                            ax.plot(x, d[key][m] * sc, color=col, ls=ls, lw=1.1 if col == "#9c9c9c" else 1.6, label=name)
                    if j == 0:
                        ax.set_ylabel(lab)
                    if i == 0:
                        ax.set_title(f"{r.speed:.1f} m/s")
                    if i == 2:
                        ax.set_xlabel("distance along the path [laps]")
                    ax.legend(fontsize=8, loc="upper right")
            fig.suptitle(f"{P}: LQG measured vs estimated states{seg_note}", y=1.01)
            fig.tight_layout()
            fig.savefig(fdir / f"lqg_estimation_{P}.png", bbox_inches="tight")
            plt.close(fig)
            files.append(f"figures/lqg_estimation_{P}.png")
    return files


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="+", help="folders containing experiment runs (searched recursively)")
    ap.add_argument("--out", help="output folder (default: <first folder>/comparison)")
    ap.add_argument("--segment", default="last", help="last (default), full, or lapN (e.g. lap2)")
    ap.add_argument("--speeds", nargs="+", type=float, help="use only runs at these target speeds [m/s]")
    ap.add_argument("--controllers", nargs="+", choices=ORDER, help="use only these controllers")
    args = ap.parse_args()
    if args.segment not in ("last", "full") and not (args.segment.startswith("lap") and args.segment[3:].isdigit()):
        ap.error("--segment must be last, full or lapN")

    folders = [Path(f).expanduser().resolve() for f in args.folders]
    out = Path(args.out).expanduser().resolve() if args.out else folders[0] / "comparison"
    runs = find_runs(folders, args.speeds, args.controllers)
    if not runs:
        sys.exit("No runs found (looking for *_metrics.json files).")
    print(f"Found {len(runs)} runs:")
    for r in runs:
        print(f"  {r.name:34s} {r.controller:12s} {r.path:8s} {r.speed:4.1f} m/s  {r.status}")
    not_done = [r.name for r in runs if r.status != "completed"]
    if not_done:
        print(f"  note: not completed (included anyway): {', '.join(not_done)}")

    files = make_tables(runs, out, args.segment) + make_figures(runs, out, args.segment)
    lines = ["# Comparative results", "", f"Generated from {len(runs)} runs in:", ""]
    lines += [f"- `{f}`" for f in folders]
    sel = []
    if args.speeds:
        sel.append("speeds " + ", ".join(f"{v:g}" for v in args.speeds) + " m/s")
    if args.controllers:
        sel.append("controllers " + ", ".join(args.controllers))
    lines += ["", f"Tables and figures use the segment **{args.segment}**"
              + (f" ({'; '.join(sel)})" if sel else "") + ".", "", "## Files", ""]
    lines += [f"- [`{f}`]({f})" for f in files]
    (out / "README.md").write_text("\n".join(lines) + "\n")
    print(f"\nWrote {len(files)} files to {out}")


if __name__ == "__main__":
    main()
