"""Run all CIRCLE experiments of the final-report campaign.

Experiments (2 laps each, 1.0 m circle), in this order:

    1. DBM_LQR_Circle_Vx_0.5mps    5. DBM_LQG_Circle_Vx_0.5mps
    2. DBM_LQR_Circle_Vx_1.0mps    6. DBM_LQG_Circle_Vx_1.0mps
    3. DBM_LQR_Circle_Vx_1.5mps    7. DBM_LQG_Circle_Vx_1.5mps
    4. DBM_LQR_Circle_Vx_2.0mps    8. DBM_LQG_Circle_Vx_2.0mps

Procedure: mark the car's start position and heading on the ground. Before
every experiment, put the car on the mark and type y; the car drives 2 laps
(hold RB), stops, and the results are saved. Pick the car up, put it back on
the mark, type y for the next experiment, and so on.

At each prompt: y = start the next experiment, r = repeat the previous one,
s = skip the next one, q = quit. Run the script again to resume: completed
experiments are skipped.

Results: results/final_report/DBM_LQR/Circle/... and results/final_report/DBM_LQG/Circle/...

Usage (car drivers running in another terminal, ROS 2 and the workspace sourced):

    python3 experiments/run_circle_tests.py
    python3 experiments/run_circle_tests.py --list                      # progress
    python3 experiments/run_circle_tests.py --only DBM_LQG_Circle_Vx_1.5mps --redo
    python3 experiments/run_circle_tests.py --campaign sim_check --platform sim --yes

Any option of run_campaign.py can be added (e.g. --note, --campaign, --speeds).
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_campaign import main  # noqa: E402

INTRO = """
CIRCLE TESTS (1.0 m circle, turning LEFT, 2 laps per experiment)

  Start position: the circle's centre is 1.0 m to the LEFT of the car's start position.
  Free area needed: about 3 m x 3 m, i.e. 0.5 m of margin around the 2 m circle.
  Mark the start position AND heading on the ground (e.g. tape at the rear axle and
  a line along the car), so the car can be put back exactly before every experiment.
"""

DEFAULTS = ["--campaign", "final_report", "--paths", "circle", "--controllers", "lqr", "lqg"]

if __name__ == "__main__":
    user = sys.argv[1:]
    if "--paths" in user:
        sys.exit("run_circle_tests.py always runs the circle paths; use run_campaign.py for other paths")
    # user options come last, so they override the defaults (e.g. --campaign, --controllers)
    main(DEFAULTS + user, intro=INTRO)
