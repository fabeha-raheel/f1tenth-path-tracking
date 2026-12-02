"""Record a path-tracking run and save data, model, metrics and plots afterwards.

Each run is saved in its own folder. With a run name (e.g. from the experiment
campaign runner) every file is prefixed with it, e.g. for
``DBM_LQR_Circle_Vx_1.0mps``:

    <run>_data.csv            logged odometry, errors, commands and controller signals (one row per step)
    <run>_reference_path.csv  the reference path that was tracked
    <run>_model.json          model and controller design (A, B, gains, ...) at the target speed
    <run>_metrics.json        experiment metadata and metrics (machine readable; used by
                              experiments/comparative_results_generation.py)
    <run>_summary.md          description, settings and metrics (human readable)
    <run>_trajectory.png      reference vs actual trajectory, errors, steering, speed
    (+ controller-specific plots, e.g. <run>_estimation.png for the LQG)

Without a run name, the folder is ``<YYYYmmdd-HHMMSS>_<name>`` and the files have no prefix.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

# Columns logged by every controller (controllers may add more)
BASE_COLUMNS = (
    "t",                        # time since the start of the run [s]
    "x", "y", "yaw",            # odometry pose (pose frame origin) [m, m, rad]
    "vx", "vy", "yaw_rate",     # odometry twist [m/s, m/s, rad/s]
    "x_cg", "y_cg",             # CG position used for the errors [m]
    "s", "progress",            # arc length on the path, distance travelled along it [m]
    "e1", "e1_dot", "e2", "e2_dot", "kappa",  # CG tracking errors (from odometry) and path curvature
    "delta", "speed_cmd",       # commands sent to the car [rad, m/s]
)


def to_jsonable(obj):
    """Convert numpy arrays / numbers (also complex) in nested dicts to JSON types."""
    if isinstance(obj, dict):
        return {str(k): to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_jsonable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return to_jsonable(obj.tolist())
    if isinstance(obj, (complex, np.complexfloating)):
        return {"re": float(np.real(obj)), "im": float(np.imag(obj))}
    if isinstance(obj, np.generic):
        return obj.item()
    return obj


def steering_range(limit) -> tuple[float | None, float | None]:
    """(min, max) steering [rad] from a symmetric limit or a [min, max] pair (None: unknown)."""
    if limit is None or limit == "":
        return None, None
    if isinstance(limit, (list, tuple)):
        return float(limit[0]), float(limit[1])
    return -float(limit), float(limit)


def compute_metrics(col: dict, path_length: float, closed: bool, laps: int,
                    target_speed: float, max_steer: float | None, dt: float) -> dict:
    """Metrics of a run (numbers). Excludes the final stopping phase (speed command 0)."""
    t, e1, e2, delta, vx = col["t"], col["e1"], col["e2"], col["delta"], col["vx"]
    moving = col["speed_cmd"] > 0
    if not np.any(moving):
        moving = np.ones_like(e1, dtype=bool)

    def block(mask):
        if not np.any(mask):
            return None
        d = delta[mask]
        ddelta = np.diff(d) / dt if d.size > 1 else np.array([0.0])
        m = {
            "duration_s": float(t[mask][-1] - t[mask][0]),
            "rms_e1_m": float(np.sqrt(np.mean(e1[mask] ** 2))),
            "max_abs_e1_m": float(np.max(np.abs(e1[mask]))),
            "mean_e1_m": float(np.mean(e1[mask])),
            "rms_e2_rad": float(np.sqrt(np.mean(e2[mask] ** 2))),
            "max_abs_e2_rad": float(np.max(np.abs(e2[mask]))),
            "rms_delta_rad": float(np.sqrt(np.mean(d ** 2))),
            "max_abs_delta_rad": float(np.max(np.abs(d))),
            "rms_delta_rate_rad_s": float(np.sqrt(np.mean(ddelta ** 2))),
            "mean_vx_mps": float(np.mean(vx[mask])),
            "rms_speed_error_mps": float(np.sqrt(np.mean((vx[mask] - target_speed) ** 2))),
        }
        lo, hi = steering_range(max_steer)
        if hi is not None:
            m["steering_saturation_pct"] = float(100 * np.mean((d >= hi - 1e-6) | (d <= lo + 1e-6)))
        return m

    metrics = {"full_run": block(moving)}
    if closed and path_length > 0:
        laps_metrics = []
        for i in range(laps):
            mask = moving & (col["progress"] >= i * path_length) & (col["progress"] < (i + 1) * path_length)
            laps_metrics.append(block(mask))
        metrics["laps"] = laps_metrics
        metrics["laps_completed"] = int(min(laps, np.floor(col["progress"].max() / path_length + 1e-3)))
    return metrics


class RunLogger:
    def __init__(self) -> None:
        self.columns: list[str] | None = None
        self.rows: list[list[float]] = []

    def log(self, **values: float) -> None:
        """Log one step. The columns are fixed by the first call (base columns first)."""
        if self.columns is None:
            extra = [k for k in values if k not in BASE_COLUMNS]
            self.columns = list(BASE_COLUMNS) + extra
        self.rows.append([float(values.get(c, np.nan)) for c in self.columns])

    def __len__(self) -> int:
        return len(self.rows)

    def data(self) -> dict:
        arr = np.array(self.rows)
        return {c: arr[:, i] for i, c in enumerate(self.columns)}

    def save(self, out_dir: str | Path, prefix: str, path, info: dict, metadata: dict,
             model: dict | None = None, extra_plots=None) -> Path:
        """Write the run folder and return its path.

        Args:
            out_dir:     Run folder (created if needed).
            prefix:      File name prefix (e.g. "DBM_LQR_Circle_Vx_1.0mps_"), or "".
            path:        The ReferencePath that was tracked.
            info:        Settings shown in the summary (display strings).
            metadata:    Experiment metadata stored in the metrics file (controller,
                         path, speed, laps, ...; numbers / strings).
            model:       Model and controller design to store as JSON.
            extra_plots: Optional callable ``f(col, out_dir, prefix, info) -> list[str]``
                         that saves controller-specific plots and returns their file names.
        """
        out = Path(out_dir).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        col = self.data()

        np.savetxt(out / f"{prefix}data.csv", np.array(self.rows), delimiter=",",
                   header=",".join(self.columns), comments="", fmt="%.6f")
        np.savetxt(out / f"{prefix}reference_path.csv",
                   np.column_stack([path.x, path.y, path.yaw, path.kappa]),
                   delimiter=",", header="x,y,yaw,kappa", comments="", fmt="%.6f")
        if model is not None:
            (out / f"{prefix}model.json").write_text(json.dumps(to_jsonable(model), indent=2))

        metrics = compute_metrics(col, path.length, path.closed, int(metadata.get("laps", 1)),
                                  float(metadata.get("target_speed_mps", 0.0)),
                                  info.get("max_steer"), float(metadata.get("dt", 0.02)))
        (out / f"{prefix}metrics.json").write_text(
            json.dumps(to_jsonable({"metadata": metadata, "metrics": metrics}), indent=2))

        files = []
        try:
            self._plot(out / f"{prefix}trajectory.png", path, col, info)
            files.append((f"{prefix}trajectory.png",
                          "reference vs actual trajectory, errors, steering and speed (grey: stopping phase)"))
            if extra_plots is not None:
                for name, desc in extra_plots(col, out, prefix, info):
                    files.append((name, desc))
        except Exception as exc:  # e.g. matplotlib missing: keep the data anyway
            files.append(("(plots)", f"plot failed: {exc}"))

        self._write_summary(out / f"{prefix}summary.md", info, metrics, files, prefix, model is not None)
        return out

    # ------------------------------------------------------------------
    @staticmethod
    def _fmt_block(m: dict | None) -> dict:
        if not m:
            return {}
        out = {
            "Duration": f"{m['duration_s']:.2f} s",
            "RMS lateral error e1": f"{m['rms_e1_m'] * 100:.2f} cm",
            "Max \\|e1\\|": f"{m['max_abs_e1_m'] * 100:.2f} cm",
            "RMS heading error e2": f"{m['rms_e2_rad']:.4f} rad",
            "Max \\|e2\\|": f"{m['max_abs_e2_rad']:.4f} rad",
            "RMS steering": f"{m['rms_delta_rad']:.4f} rad",
            "RMS steering rate": f"{m['rms_delta_rate_rad_s']:.3f} rad/s",
            "Mean speed (measured)": f"{m['mean_vx_mps']:.2f} m/s",
            "RMS speed error": f"{m['rms_speed_error_mps']:.3f} m/s",
        }
        if "steering_saturation_pct" in m:
            out["Steering saturated"] = f"{m['steering_saturation_pct']:.1f} % of the time"
        return out

    def _write_summary(self, filename: Path, info: dict, metrics: dict, files, prefix: str, has_model: bool) -> None:
        lines = [f"# Run: {info.get('Run name', '')}", ""]
        lines += [f"**Description:** {info.get('Description') or '(none)'}", ""]
        lines += ["## Settings", "", "| Setting | Value |", "|---|---|"]
        lines += [f"| {k} | {v} |" for k, v in info.items()
                  if k not in ("Run name", "Description", "max_steer", "Pose frame")]
        blocks = [("Full run", metrics.get("full_run"))]
        blocks += [(f"Lap {i + 1}", m) for i, m in enumerate(metrics.get("laps", []))]
        header = [name for name, m in blocks if m]
        rows = {}
        for name, m in blocks:
            for k, v in self._fmt_block(m).items():
                rows.setdefault(k, {})[name] = v
        lines += ["", "## Results", "", "| Metric | " + " | ".join(header) + " |",
                  "|---|" + "---|" * len(header)]
        lines += [f"| {k} | " + " | ".join(v.get(h, "") for h in header) + " |" for k, v in rows.items()]
        if "laps_completed" in metrics:
            lines += ["", f"Laps completed: {metrics['laps_completed']}"]
        lines += ["", "## Files", ""]
        lines += [f"- `{name}`: {desc}" for name, desc in files]
        lines += [f"- `{prefix}data.csv`: one row per control step; columns: " + ", ".join(self.columns)]
        lines += [f"- `{prefix}reference_path.csv`: x, y, yaw, kappa of the reference path"]
        lines += [f"- `{prefix}metrics.json`: experiment metadata and metrics"]
        if has_model:
            lines += [f"- `{prefix}model.json`: model and controller design at the target speed"]
        filename.write_text("\n".join(lines) + "\n")

    @staticmethod
    def _plot(filename: Path, path, col, info: dict) -> None:
        import matplotlib

        matplotlib.use("Agg")  # no display needed (works on the car over SSH)
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec

        fig = plt.figure(figsize=(14, 10))
        gs = GridSpec(5, 2, figure=fig, width_ratios=[1.15, 1.0], hspace=0.5, wspace=0.25)

        ax = fig.add_subplot(gs[:, 0])
        ax.plot(path.x, path.y, "k--", lw=1.2, label="reference (commanded)")
        gyro = "x_odom" in col
        ax.plot(col["x_cg"], col["y_cg"], color="tab:blue", lw=1.8,
                label="actual (wheel speed + gyro, CG)" if gyro else "actual (odometry, CG)")
        if gyro:  # the VESC odometry pose (steering-based heading), for comparison
            ax.plot(col["x_odom"], col["y_odom"], color="tab:gray", lw=1.0, ls=":",
                    label="VESC odometry (rear axle)")
        ax.plot(col["x_cg"][0], col["y_cg"][0], "go", ms=8, label="start")
        ax.plot(col["x_cg"][-1], col["y_cg"][-1], "rs", ms=8, label="end")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel(f"x [m] ({info.get('Pose frame', '')} frame)")
        ax.set_ylabel("y [m]")
        ax.set_title("Trajectory")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=9)

        t = col["t"]
        stopped = np.flatnonzero(col["speed_cmd"] <= 0)
        moving_idx = np.flatnonzero(col["speed_cmd"] > 0)
        t_stop = t[stopped[stopped > moving_idx[0]][0]] if moving_idx.size and np.any(stopped > moving_idx[0]) else None

        def shade(a):
            if t_stop is not None:
                a.axvspan(t_stop, t[-1], color="0.85", lw=0, label="stopping")

        lo, hi = steering_range(info.get("max_steer"))
        panels = [
            ("e1", "lateral error e1 [m]"),
            ("e2", "heading error e2 [rad]"),
            ("delta", "steering [rad]"),
        ]
        for row, (key, label) in enumerate(panels):
            a = fig.add_subplot(gs[row, 1])
            shade(a)
            a.plot(t, col[key], lw=1.2)
            if key == "delta" and hi is not None:
                a.axhline(hi, color="r", ls=":", lw=1)
                a.axhline(lo, color="r", ls=":", lw=1)
            a.set_ylabel(label)
            a.grid(True, alpha=0.3)
        a = fig.add_subplot(gs[3, 1])
        shade(a)
        a.plot(t, col["speed_cmd"], "k--", lw=1, label="commanded")
        a.plot(t, col["vx"], lw=1.2, label="measured")
        a.set_ylabel("speed [m/s]")
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="lower right")
        a = fig.add_subplot(gs[4, 1])
        shade(a)
        a.plot(t, col["yaw_rate"], lw=1.2, label="odometry")
        if "r_imu" in col:
            a.plot(t, col["r_imu"], lw=1.0, alpha=0.8, label="IMU")
        a.plot(t, col["kappa"] * col["vx"], "k--", lw=1, label="desired (κ·vx)")
        a.set_ylabel("yaw rate [rad/s]")
        a.set_xlabel("time [s]")
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="lower right")

        title = f"{info.get('Controller', '')} run: {info.get('Run name', '')}"
        if info.get("Description"):
            title += f"\n{info['Description']}"
        fig.suptitle(title)
        fig.savefig(filename, dpi=150, bbox_inches="tight")
        plt.close(fig)
