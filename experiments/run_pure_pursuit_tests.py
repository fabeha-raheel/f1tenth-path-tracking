"""Run the PURE PURSUIT baseline experiments (kinematic bicycle model) and compare them
with the LQR and LQG runs.

Experiments (2 laps each, 1.0 m paths), in this order:

    1. KBM_PurePursuit_Circle_Vx_1.0mps ... _2.0mps     (circle start mark; 1.0, 1.5, 2.0 m/s)
    2. KBM_PurePursuit_Figure8_Vx_1.0mps ... _2.0mps    (figure-8 start mark)

Use the SAME start marks as for the LQR / LQG tests. The script tells you when
to move the car from the circle mark to the figure-8 mark. Before every
experiment, put the car on the mark and type y; the car drives 2 laps (hold RB),
stops, and the results are saved.

At each prompt: y = start the next experiment, r = repeat the previous one,
s = skip the next one, q = quit. Run the script again to resume: completed
experiments are skipped.

Results: results/final_report/KBM_PurePursuit/Circle/... and .../Figure8/...

When it finishes, the script generates the comparison of pure pursuit with the
LQR and LQG runs of the same campaign (not re-run): LAP 2, at the campaign's speeds
(--speeds), in <campaign>/comparison_pure_pursuit_lap2/ (tables/*.csv, figures/*.png).
The same comparison can be made at any time with:

    python3 experiments/comparative_results_generation.py results/final_report \\
        --segment lap2 --out results/final_report/comparison_pure_pursuit_lap2

Usage (car drivers running in another terminal, ROS 2 and the workspace sourced):

    python3 experiments/run_pure_pursuit_tests.py
    python3 experiments/run_pure_pursuit_tests.py --list                 # progress
    python3 experiments/run_pure_pursuit_tests.py --paths figure8        # only the figure-8 tests
    python3 experiments/run_pure_pursuit_tests.py --only KBM_PurePursuit_Circle_Vx_2.0mps --redo

Other options can be added (see --help; e.g. --note, --laps). The pure pursuit
gains are in ros2_ws/src/tracking_ros/config/pure_pursuit.yaml.
"""

import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from campaign import main, parse_args  # noqa: E402

INTRO = """
PURE PURSUIT BASELINE TESTS (1.0 m circle and figure-8, 2 laps per experiment)

  Use the same start marks as for the LQR / LQG tests:
  - Circle: the circle's centre is 1.0 m to the LEFT of the car (circle start mark).
  - Figure-8: the car starts at the crossing point and drives the LEFT loop first
    (figure-8 start mark).
  The circle experiments run first; the script tells you when to move to the figure-8 mark.
"""

DEFAULTS = ["--campaign", "final_report", "--controllers", "pure_pursuit", "--speeds", "1.0", "1.5", "2.0"]
COMPARE_SEGMENT = "lap2"   # the start from standstill (lap 1) is excluded, as in docs Section 5.3

if __name__ == "__main__":
    argv = DEFAULTS + sys.argv[1:]  # user options come last, so they override the defaults
    main(argv, intro=INTRO)

    args = parse_args(argv)
    if args.list or args.dry_run:
        sys.exit(0)
    root = Path(args.results_root) / args.campaign
    out = root / f"comparison_pure_pursuit_{COMPARE_SEGMENT}"
    speeds = [f"{v:g}" for v in args.speeds]
    print(f"\nComparing pure pursuit with LQR and LQG ({COMPARE_SEGMENT}, {', '.join(speeds)} m/s) ...")
    subprocess.run([sys.executable, str(HERE / "comparative_results_generation.py"), str(root),
                    "--speeds", *speeds, "--segment", COMPARE_SEGMENT,
                    "--controllers", "lqr", "lqg", "pure_pursuit", "--out", str(out)], check=False)
