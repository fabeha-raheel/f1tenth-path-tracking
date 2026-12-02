"""Run a campaign of path-tracking experiments on the car (or in the ROS 2 simulator).

Each experiment is one launch of a controller node (tracking.launch.py) that
drives a test path for a number of laps at a fixed speed and saves its results.
The runner goes through the experiments in order. Before each one it waits
until you have placed the car on the start mark and typed y; after the run it
reports the result and waits for y again. It keeps a log, so a campaign can be
stopped and resumed at any time.

For the final-report campaign, use the two wrappers, which run the circle and
the figure-8 experiments separately (different start positions):

    python3 experiments/run_circle_tests.py
    python3 experiments/run_figure8_tests.py

Default campaign (final report): dynamic-bicycle-model controllers LQR and LQG,
on a 1.0 m circle and a 1.0 m figure eight, at 1.0, 1.5 and 2.0 m/s,
2 laps each (12 experiments), in this order:

    DBM_LQR  Circle   1.0, 1.5, 2.0 m/s
    DBM_LQR  Figure8  1.0, 1.5, 2.0 m/s
    DBM_LQG  Circle   1.0, 1.5, 2.0 m/s
    DBM_LQG  Figure8  1.0, 1.5, 2.0 m/s

(0.5 m/s is not used: on carpet the car does not drive reliably that slowly.)

Results layout:

    results/<campaign>/
        campaign.json                         settings of the campaign (and of every session)
        campaign_log.csv                      one line per attempt (status, metrics)
        DBM_LQR/Circle/DBM_LQR_Circle_Vx_1.0mps/DBM_LQR_Circle_Vx_1.0mps_data.csv, ...
        DBM_LQG/Figure8/DBM_LQG_Figure8_Vx_2.0mps/...
        _previous_attempts/                   earlier attempts of re-run experiments

Usage (on the car, ROS 2 sourced, car drivers running in another terminal):

    python3 experiments/run_campaign.py --campaign final_report            # run / resume
    python3 experiments/run_campaign.py --campaign final_report --list     # show progress
    python3 experiments/run_campaign.py --campaign final_report --only DBM_LQG_Circle_Vx_1.5mps --redo
    python3 experiments/run_campaign.py --campaign sim_check --platform sim --yes   # simulator, no prompts
    python3 experiments/run_campaign.py --campaign final_report --dry-run  # print the launch commands only

Pure pursuit and Stanley (kinematic-model baselines) can be added with
``--controllers lqr lqg pure_pursuit stanley``.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

# controller key -> (model tag, controller tag)
CONTROLLERS = {
    "lqr": ("DBM", "LQR"),
    "lqg": ("DBM", "LQG"),
    "pure_pursuit": ("KBM", "PurePursuit"),
    "stanley": ("KBM", "Stanley"),
}
PATHS = {"circle": "Circle", "figure8": "Figure8"}


@dataclass
class Experiment:
    index: int
    controller: str
    path: str
    speed: float
    radius: float
    laps: int

    @property
    def group(self) -> str:          # e.g. DBM_LQR
        model, ctrl = CONTROLLERS[self.controller]
        return f"{model}_{ctrl}"

    @property
    def path_tag(self) -> str:       # e.g. Circle
        return PATHS[self.path]

    @property
    def name(self) -> str:           # e.g. DBM_LQR_Circle_Vx_1.0mps
        return f"{self.group}_{self.path_tag}_Vx_{self.speed:.1f}mps"

    def results_dir(self, root: Path) -> Path:   # parent folder of the run folder
        return root / self.group / self.path_tag

    def run_dir(self, root: Path) -> Path:
        return self.results_dir(root) / self.name

    def path_file(self) -> Path:
        stem = "circle" if self.path == "circle" else "figure8"
        return REPO / "paths" / f"{stem}_r{self.radius:.1f}m.csv"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--campaign", required=True, help="campaign name (folder under --results-root)")
    ap.add_argument("--results-root", default=str(REPO / "results"), help="parent folder of the campaign")
    ap.add_argument("--platform", choices=["car", "sim"], default="car")
    ap.add_argument("--controllers", nargs="+", choices=list(CONTROLLERS), default=["lqr", "lqg"])
    ap.add_argument("--paths", nargs="+", choices=list(PATHS), default=["circle", "figure8"])
    ap.add_argument("--speeds", nargs="+", type=float, default=[1.0, 1.5, 2.0], help="[m/s]")
    ap.add_argument("--radius", type=float, default=1.0, help="circle / figure-eight radius [m]")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--only", nargs="+", default=None, help="run only these experiment names")
    ap.add_argument("--redo", action="store_true", help="re-run experiments that are already completed")
    ap.add_argument("--list", action="store_true", help="show the experiments and their status, then exit")
    ap.add_argument("--dry-run", action="store_true", help="print the launch commands without running them")
    ap.add_argument("--yes", action="store_true", help="do not ask before each experiment (e.g. in the simulator)")
    ap.add_argument("--note", default="", help="text added to every run description (e.g. floor type, battery)")
    return ap.parse_args(argv)


def build_experiments(args) -> list[Experiment]:
    exps, i = [], 1
    for c in args.controllers:
        for p in args.paths:
            for v in args.speeds:
                exps.append(Experiment(i, c, p, v, args.radius, args.laps))
                i += 1
    return exps


def run_status(exp: Experiment, root: Path) -> tuple[str, dict | None]:
    """'completed', 'incomplete' (saved but not completed) or 'pending'."""
    mfile = exp.run_dir(root) / f"{exp.name}_metrics.json"
    if not mfile.exists():
        return "pending", None
    try:
        data = json.loads(mfile.read_text())
    except (OSError, json.JSONDecodeError):
        return "incomplete", None
    ended = data.get("metadata", {}).get("run_ended", "")
    return ("completed" if ended == "completed" else "incomplete"), data


def lap_metric(data: dict | None, key: str, lap: int = -1) -> float | None:
    """A metric of the given lap (default: last lap), or of the full run for open paths."""
    if not data:
        return None
    m = data.get("metrics", {})
    laps = m.get("laps") or []
    block = laps[lap] if laps and laps[lap] else m.get("full_run")
    return block.get(key) if block else None


def launch_command(exp: Experiment, args, root: Path) -> list[str]:
    desc = f"{exp.name}, {args.platform}, {exp.laps} laps"
    if args.note:
        desc += f", {args.note}"
    return [
        "ros2", "launch", "tracking_ros", "tracking.launch.py",
        f"controller:={exp.controller}",
        f"platform:={args.platform}",
        f"path_file:={exp.path_file()}",
        "path_relative:=true",
        f"laps:={exp.laps}",
        f"target_speed:={exp.speed}",
        f"results_dir:={exp.results_dir(root)}",
        f"run_name:={exp.name}",
        f"description:={desc}",
    ]


def append_log(root: Path, exp: Experiment, status: str, duration: float, data: dict | None) -> None:
    log = root / "campaign_log.csv"
    new = not log.exists()
    with log.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["timestamp", "experiment", "controller", "path", "speed_mps", "status",
                        "wall_time_s", "laps_completed", "last_lap_rms_e1_cm", "last_lap_max_e1_cm",
                        "last_lap_rms_e2_rad", "folder"])
        rms = lap_metric(data, "rms_e1_m")
        mx = lap_metric(data, "max_abs_e1_m")
        e2 = lap_metric(data, "rms_e2_rad")
        laps_done = data.get("metrics", {}).get("laps_completed", "") if data else ""
        w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), exp.name, exp.controller,
                    exp.path, exp.speed, status, f"{duration:.1f}", laps_done,
                    f"{rms * 100:.2f}" if rms is not None else "", f"{mx * 100:.2f}" if mx is not None else "",
                    f"{e2:.4f}" if e2 is not None else "", exp.run_dir(root).relative_to(root)])


def ensure_path_file(exp: Experiment) -> None:
    f = exp.path_file()
    if f.exists():
        return
    print(f"  generating {f.name} ...")
    subprocess.run([sys.executable, str(REPO / "paths" / "generate_path.py"), exp.path,
                    "--radius", str(exp.radius), "--out", str(f)], check=True)


def archive_previous(exp: Experiment, root: Path) -> None:
    run_dir = exp.run_dir(root)
    if run_dir.exists():
        dest = root / "_previous_attempts" / f"{exp.name}_{datetime.datetime.now().strftime('%Y%m%d-%H%M%S')}"
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(run_dir), str(dest))
        print(f"  previous attempt moved to {dest.relative_to(root)}")


def space_note(exp: Experiment) -> str:
    R = exp.radius
    if exp.path == "circle":
        return f"circle centre {R:.1f} m to the car's LEFT; free area about {2 * R + 1:.0f} m x {2 * R + 1:.0f} m"
    return (f"left loop first (centre {R:.1f} m to the LEFT), then right loop; "
            f"free area about {2 * R + 1:.0f} m (along the car) x {4 * R + 1:.0f} m (sideways)")


def print_table(exps, root) -> None:
    print(f"\n{'#':>3}  {'experiment':32s} {'status':11s} {'last-lap RMS e1':>16s}")
    for e in exps:
        st, data = run_status(e, root)
        rms = lap_metric(data, "rms_e1_m")
        print(f"{e.index:3d}  {e.name:32s} {st:11s} {(f'{rms * 100:.2f} cm' if rms is not None else '-'):>16s}")
    done = sum(run_status(e, root)[0] == "completed" for e in exps)
    print(f"\n{done}/{len(exps)} completed. Results in {root}\n")


def ask(prompt: str, options: str) -> str:
    """Ask until one of the option keys is typed (Enter alone does nothing)."""
    while True:
        try:
            ans = input(prompt).strip().lower()
        except EOFError:
            return "q"
        if ans and ans in options:
            return ans
        print(f"  (type one of: {', '.join(options)})")


def run_experiment(e: Experiment, args, root: Path) -> str:
    """Launch one experiment, wait until it ends, log and report it. Returns its status."""
    ensure_path_file(e)
    if e.run_dir(root).exists():
        archive_previous(e, root)
    print(f"\n  >>> RUNNING {e.name}  (hold RB on the joystick to drive; release RB to stop; "
          "Ctrl+C aborts the run)\n")
    t0 = time.time()
    proc = subprocess.Popen(launch_command(e, args, root))
    try:
        proc.wait()
    except KeyboardInterrupt:  # Ctrl+C also reaches the launch; wait until it has saved the data
        print("\n  Interrupted, waiting for the node to save its data...")
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.send_signal(signal.SIGINT)
            proc.wait()
    status, data = run_status(e, root)
    append_log(root, e, status, time.time() - t0, data)
    rms = lap_metric(data, "rms_e1_m")
    mx = lap_metric(data, "max_abs_e1_m")
    print(f"\n  <<< {e.name}: {status.upper()}"
          + (f" | last-lap RMS e1 {rms * 100:.2f} cm, max {mx * 100:.2f} cm" if rms is not None else "")
          + f"\n      saved in {e.run_dir(root).relative_to(root)}")
    if status != "completed":
        print("      Not completed: press r at the next prompt to repeat it.")
    return status


def describe(e: Experiment, n_total: int) -> None:
    print("=" * 78)
    print(f"NEXT: experiment {e.index}/{n_total}: {e.name}")
    print(f"  {CONTROLLERS[e.controller][1]} | {e.path_tag} R={e.radius} m | {e.speed} m/s | {e.laps} laps")
    print(f"  {space_note(e)}")


def main(argv=None, intro: str | None = None):
    args = parse_args(argv)
    root = Path(args.results_root).expanduser().resolve() / args.campaign
    exps = build_experiments(args)
    if args.only:
        unknown = set(args.only) - {e.name for e in exps}
        if unknown:
            sys.exit(f"Unknown experiment name(s): {', '.join(sorted(unknown))}")
        exps = [e for e in exps if e.name in args.only]

    if args.list:
        print_table(exps, root)
        return

    if not args.dry_run and shutil.which("ros2") is None:
        sys.exit("ros2 not found: source ROS 2 and the workspace first "
                 "(source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash)")

    if not args.dry_run:
        root.mkdir(parents=True, exist_ok=True)
    settings = {k: v for k, v in vars(args).items() if k not in ("list", "dry_run", "only", "redo", "yes")}
    settings["created"] = datetime.datetime.now().isoformat(timespec="seconds")
    try:
        settings["git_commit"] = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"],
                                                capture_output=True, text=True).stdout.strip()
    except OSError:
        pass
    if not args.dry_run:  # first settings at the top level, plus a list of all sessions
        cj = root / "campaign.json"
        data = json.loads(cj.read_text()) if cj.exists() else dict(settings)
        data.setdefault("sessions", []).append(settings)
        cj.write_text(json.dumps(data, indent=2))

    print_table(exps, root)
    todo = [e for e in exps if args.redo or run_status(e, root)[0] != "completed"]
    if not todo:
        print("All experiments are completed (use --redo to run them again).")
        return

    if args.dry_run:
        for e in todo:
            describe(e, len(exps))
            print("  " + " ".join(f"'{c}'" if " " in c else c for c in launch_command(e, args, root)))
        return

    if intro and not args.yes:
        print(intro)

    i, last, prev_path = 0, None, None
    while i < len(todo):
        e = todo[i]
        if prev_path is not None and e.path != prev_path and not args.yes:
            bar = "!" * 72
            print(f"\n{bar}\n  NEW PATH: {PATHS[e.path].upper()}. Move the car to the {PATHS[e.path].upper()} "
                  f"start mark.\n{bar}")
        prev_path = e.path
        describe(e, len(exps))
        if args.yes:
            run_experiment(e, args, root)
            i += 1
            continue
        keys = "ysq" + ("r" if last else "")
        prompt = "  Car on the start mark and ready?  y = START this experiment"
        if last:
            prompt += f", r = repeat previous ({last.name})"
        prompt += ", s = skip it, q = quit: "
        ans = ask(prompt, keys)
        if ans == "q":
            break
        if ans == "s":
            print(f"  skipped {e.name} (it stays pending; run the script again later to do it)")
            i += 1
            continue
        if ans == "r":
            run_experiment(last, args, root)
            continue
        run_experiment(e, args, root)
        last = e
        i += 1
    print_table(exps, root)


if __name__ == "__main__":
    main()
