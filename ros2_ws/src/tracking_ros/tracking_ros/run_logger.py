"""Record a path-tracking run and save data, a summary and plots afterwards.

Each run is saved in its own folder ``<results_dir>/<YYYYmmdd-HHMMSS>_<name>/``:

    summary.md          description, settings and error metrics of the run
    trajectory.png      reference vs actual trajectory, errors, steering, speed
    data.csv            logged odometry, tracking errors and commands (one row per control step)
    reference_path.csv  the reference path that was tracked
"""

from __future__ import annotations

import datetime
from pathlib import Path

import numpy as np

FIELDS = (
    "t",          # time since the start of the run [s]
    "x", "y", "yaw",            # odometry pose (pose frame origin) [m, m, rad]
    "vx", "vy", "yaw_rate",     # odometry twist [m/s, m/s, rad/s]
    "x_cg", "y_cg",             # CG position used for tracking [m]
    "s", "progress",            # arc length on the path, distance travelled along it [m]
    "e1", "e1_dot", "e2", "e2_dot", "kappa",  # tracking errors and path curvature
    "delta", "speed_cmd",       # commands sent to the car [rad, m/s]
)


class RunLogger:
    def __init__(self) -> None:
        self.rows: list[list[float]] = []

    def log(self, **values: float) -> None:
        self.rows.append([float(values[f]) for f in FIELDS])

    def __len__(self) -> int:
        return len(self.rows)

    def save(self, results_dir: str | Path, name: str, path, info: dict) -> Path:
        """Write the run folder and return its path.

        Args:
            results_dir: Parent folder for all runs.
            name:        Short run name (e.g. the path file name).
            path:        The ReferencePath that was tracked.
            info:        Settings shown in the summary (ordered dict-like).
        """
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        out = Path(results_dir).expanduser() / f"{stamp}_{name}"
        out.mkdir(parents=True, exist_ok=True)

        data = np.array(self.rows)
        np.savetxt(out / "data.csv", data, delimiter=",", header=",".join(FIELDS), comments="", fmt="%.6f")
        np.savetxt(
            out / "reference_path.csv",
            np.column_stack([path.x, path.y, path.yaw, path.kappa]),
            delimiter=",", header="x,y,yaw,kappa", comments="", fmt="%.6f",
        )

        col = {f: data[:, i] for i, f in enumerate(FIELDS)}
        metrics = self._metrics(col, info.get("max_steer"))

        plot_note = "reference vs actual trajectory, errors, steering and speed (grey: stopping phase)"
        try:
            self._plot(out / "trajectory.png", path, col, info)
        except Exception as exc:  # e.g. matplotlib not installed: keep the data anyway
            plot_note = f"(plot failed: {exc})"

        self._write_summary(out / "summary.md", info, metrics, plot_note)
        return out

    # ------------------------------------------------------------------
    @staticmethod
    def _metrics(col, max_steer) -> dict:
        e1, e2, delta = col["e1"], col["e2"], col["delta"]
        moving = col["speed_cmd"] > 0  # exclude the final stopping phase
        if not np.any(moving):
            moving = np.ones_like(e1, dtype=bool)
        dist = np.sum(np.hypot(np.diff(col["x_cg"]), np.diff(col["y_cg"])))
        m = {
            "Duration": f"{col['t'][-1]:.2f} s",
            "Distance travelled (odometry)": f"{dist:.2f} m",
            "RMS lateral error e1": f"{np.sqrt(np.mean(e1[moving] ** 2)):.4f} m",
            "Max \\|e1\\|": f"{np.max(np.abs(e1[moving])):.4f} m",
            "RMS heading error e2": f"{np.sqrt(np.mean(e2[moving] ** 2)):.4f} rad",
            "Max \\|e2\\|": f"{np.max(np.abs(e2[moving])):.4f} rad",
            "Mean speed (measured, while driving)": f"{np.mean(col['vx'][moving]):.2f} m/s",
        }
        if max_steer:
            sat = np.mean(np.abs(delta[moving]) >= float(max_steer) - 1e-6)
            m["Steering saturated"] = f"{100 * sat:.1f} % of the time"
        return m

    @staticmethod
    def _write_summary(filename: Path, info: dict, metrics: dict, plot_note: str) -> None:
        lines = [f"# Run: {info.get('Run name', '')}", ""]
        lines += [f"**Description:** {info.get('Description') or '(none)'}", ""]
        lines += ["## Settings", "", "| Setting | Value |", "|---|---|"]
        lines += [f"| {k} | {v} |" for k, v in info.items() if k not in ("Run name", "Description", "max_steer", "Pose frame")]
        lines += ["", "## Results", "", "| Metric | Value |", "|---|---|"]
        lines += [f"| {k} | {v} |" for k, v in metrics.items()]
        lines += [
            "",
            "## Files",
            "",
            f"- `trajectory.png`: {plot_note}",
            "- `data.csv`: one row per control step; columns: " + ", ".join(FIELDS),
            "- `reference_path.csv`: x, y, yaw, kappa of the reference path",
            "",
        ]
        filename.write_text("\n".join(lines))

    @staticmethod
    def _plot(filename: Path, path, col, info: dict) -> None:
        import matplotlib

        matplotlib.use("Agg")  # no display needed (works on the car over SSH)
        import matplotlib.pyplot as plt
        from matplotlib.gridspec import GridSpec

        fig = plt.figure(figsize=(14, 8.5))
        gs = GridSpec(4, 2, figure=fig, width_ratios=[1.15, 1.0], hspace=0.45, wspace=0.25)

        ax = fig.add_subplot(gs[:, 0])
        ax.plot(path.x, path.y, "k--", lw=1.2, label="reference (commanded)")
        ax.plot(col["x_cg"], col["y_cg"], color="tab:blue", lw=1.8, label="actual (odometry, CG)")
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
        t_stop = t[stopped[0]] if stopped.size and stopped[0] > 0 else None

        def shade(a):
            if t_stop is not None:
                a.axvspan(t_stop, t[-1], color="0.85", lw=0, label="stopping")

        panels = [
            ("e1", "lateral error e1 [m]", None),
            ("e2", "heading error e2 [rad]", None),
            ("delta", "steering [rad]", info.get("max_steer")),
        ]
        for row, (key, label, limit) in enumerate(panels):
            a = fig.add_subplot(gs[row, 1])
            shade(a)
            a.plot(t, col[key], lw=1.2)
            if limit:
                a.axhline(float(limit), color="r", ls=":", lw=1)
                a.axhline(-float(limit), color="r", ls=":", lw=1)
            a.set_ylabel(label)
            a.grid(True, alpha=0.3)
        a = fig.add_subplot(gs[3, 1])
        shade(a)
        a.plot(t, col["speed_cmd"], "k--", lw=1, label="commanded")
        a.plot(t, col["vx"], lw=1.2, label="measured")
        a.set_ylabel("speed [m/s]")
        a.set_xlabel("time [s]")
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, loc="lower right")

        title = f"{info.get('Controller', '')} run: {info.get('Run name', '')}"
        if info.get("Description"):
            title += f"\n{info['Description']}"
        fig.suptitle(title)
        fig.savefig(filename, dpi=150, bbox_inches="tight")
        plt.close(fig)
