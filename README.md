# F1TENTH Path Tracking Control

Path tracking control for the F1TENTH autonomous racing platform: LQR and LQG on the dynamic bicycle model, with pure pursuit (kinematic model) as the baseline, tested in simulation and on hardware.

> 🚧 Work in progress: developed as part of a Linear Systems Control course project.

## Documentation

Detailed documentation (vehicle modelling, problem formulation, controller design, testing and results) is in [`docs/`](docs/README.md) and on the **[documentation website](https://fabeha-raheel.github.io/f1tenth-path-tracking/)**:

1. [F1TENTH Vehicle Modelling](docs/01_vehicle_modelling.md)
    - 1.1 [Kinematic Bicycle Model](docs/01_1_kinematic_bicycle_model.md)
    - 1.2 [Dynamic Bicycle Model](docs/01_2_dynamic_bicycle_model.md)
    - 1.3 [Linearization and Discretization](docs/01_3_linearization_discretization.md)
    - 1.4 [Implemented Model Parameters](docs/01_4_model_parameters.md)
2. [Path Tracking Problem Formulation](docs/02_problem_formulation.md)
    - 2.1 [The Path Tracking Problem](docs/02_1_path_tracking_problem.md)
    - 2.2 [Error Dynamics](docs/02_2_error_dynamics.md)
    - 2.3 [Linearization and Discretization](docs/02_3_linearization_discretization.md)
    - 2.4 [Properties of the Error Model](docs/02_4_error_model_properties.md)
    - 2.5 [Performance Metrics](docs/02_5_performance_metrics.md)
3. [Path Tracking Control Approaches](docs/03_control_approaches.md)
    - 3.1 [Pure Pursuit (Baseline)](docs/03_1_pure_pursuit.md)
    - 3.2 [LQR Controller](docs/03_2_lqr.md)
    - 3.3 [LQG Controller](docs/03_3_lqg.md)
4. [Simulation Setup and Testing](docs/04_simulation.md)
    - 4.1 [Standalone Simulation](docs/04_1_standalone_simulation.md)
    - 4.2 [ROS 2 Simulation](docs/04_2_ros2_simulation.md)
    - 4.3 [MATLAB Simulation](docs/04_3_matlab_simulation.md)
5. [Hardware Testing and Experimentation](docs/05_hardware.md)
    - 5.1 [Platform Setup](docs/05_1_platform_setup.md)
    - 5.2 [Motor Testing and Calibration](docs/05_2_motor_testing_calibration.md)
    - 5.3 [Hardware Experiments and Results](docs/05_3_experiments_results.md)
    - 5.4 [Hardware Issues and Challenges](docs/05_4_hardware_issues.md)

## Repository Structure

```
f1tenth-path-tracking/
├── tracking_core/              # ROS-independent core library
│   ├── models/                 # Vehicle models (linear & nonlinear dynamic bicycle)
│   ├── controllers/            # Path tracking controllers (LQR, ...)
│   └── planning/               # Reference paths and tracking errors
├── docs/                       # Documentation (modelling, control design, results)
├── experiments/                # Standalone simulation and analysis scripts
├── matlab/                     # MATLAB analysis and simulation (docs Section 4.3)
├── paths/                      # Test path CSV files + generator script
├── results/                    # Saved run results (created by the ROS node)
└── ros2_ws/src/
    └── tracking_ros/           # ROS 2 package wrapping the core library
```

## Controllers

| Controller | Status | Core library | ROS 2 node |
|---|---|---|---|
| LQR on the dynamic bicycle model (DBM): discrete, gain-scheduled, curvature feedforward | ✅ Implemented | `tracking_core/controllers/lqr.py` | `lqr_node` |
| LQG on the DBM: Kalman filter (odometry + IMU gyro) + LQR | ✅ Implemented | `tracking_core/controllers/lqg.py` | `lqg_node` |
| Pure pursuit (F1TENTH Lab 5), kinematic model (KBM) baseline | ✅ Implemented | `tracking_core/controllers/pure_pursuit.py` | `pure_pursuit_node` |

**Final-report experiments:** run them with the `experiments/run_*_tests.py` scripts (Section 6) and generate the comparison tables and figures with `experiments/comparative_results_generation.py` (Section 7).

---

## 1. Installation

Tested setup: **Ubuntu 24.04** with **ROS 2 Jazzy**. The standalone simulation (Section 2) only needs Python.

### 1.1 Clone the repository

```bash
git clone https://github.com/fabeha-raheel/f1tenth-path-tracking.git ~/f1tenth-path-tracking
```

### 1.2 Python dependencies

On Ubuntu 24.04, install them with apt (a plain `pip install` into the system Python is blocked):

```bash
sudo apt install python3-numpy python3-scipy python3-matplotlib
```

Alternatively, inside a virtual environment: `pip install -r requirements.txt`.

### 1.3 ROS 2 dependencies

```bash
sudo apt install ros-jazzy-ackermann-msgs ros-jazzy-visualization-msgs ros-jazzy-sensor-msgs
```

### 1.4 Make `tracking_core` importable

The ROS 2 nodes import `tracking_core` directly from this repository. Add the repository to `PYTHONPATH` (do this on both the workstation and the car):

```bash
echo 'export PYTHONPATH=$PYTHONPATH:$HOME/f1tenth-path-tracking' >> ~/.bashrc
source ~/.bashrc
```

Check it (no output means success):

```bash
python3 -c "import tracking_core.controllers.lqr"
```

### 1.5 Build the ROS 2 package

```bash
cd ~/f1tenth-path-tracking/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Check that the nodes are available:

```bash
ros2 pkg executables tracking_ros   # should list: lqg_node, lqr_node, pure_pursuit_node, ...
```

> Source `ros2_ws/install/setup.bash` in every new terminal that runs a node.

---

## 2. Standalone Simulation (no ROS)

Runs the controllers on the **nonlinear** dynamic bicycle model (`tracking_core/models/nonlinear_bicycle.py`), which acts as the "real car". Run from the repository root.

**Compare controllers** (`experiments/sim_path_tracking.py`): runs LQR, LQG and/or pure pursuit on the same path, prints the metrics and saves a comparison figure (details in [docs Section 4.1](docs/04_1_standalone_simulation.md)):

```bash
cd ~/f1tenth-path-tracking
python3 experiments/sim_path_tracking.py                                   # all three, figure eight, 1 m/s
python3 experiments/sim_path_tracking.py --path circle --radius 1.0 --speed 1.5
python3 experiments/sim_path_tracking.py --path-file paths/figure8_r1.0m.csv --speed 2.0 --laps 2 --max-steer 0.36 --noise
python3 experiments/sim_path_tracking.py --controllers pure_pursuit --pp-lookahead 0.5
```

Main options: `--controllers` (any of `lqr lqg pure_pursuit`), `--path` / `--path-file`, `--radius`, `--speed`, `--laps`, `--e1-init`, `--max-steer`, `--noise` (sensor noise), the controller settings `--lqr-q`, `--lqr-r`, `--lqg-w`, `--lqg-v`, `--pp-lookahead`, `--pp-gain`, and `--out` / `--show`. Run with `--help` for the full list.

**LQR only** (`experiments/sim_lqr_nonlinear.py`), with the option to switch off the feedforward:

```bash
python3 experiments/sim_lqr_nonlinear.py --path figure8 --speed 2.0 --show
```

Expected result: the lateral error `e1` converges from the initial 0.3 m offset to about 1 mm RMS.

Options of `sim_lqr_nonlinear.py`:

| Option | Description | Default |
|---|---|---|
| `--path {circle,figure8,straight}` | Synthetic reference path | `figure8` |
| `--path-file FILE` | CSV waypoint file (x, y in the first two columns) | – |
| `--radius R` | Circle / figure-eight radius [m] | `1.5` |
| `--speed V` | Target speed [m/s] | `2.0` |
| `--duration T` | Simulation time [s] | `20` |
| `--dt DT` | Controller sample time [s] | `0.02` |
| `--q Q1 Q2 Q3 Q4` | LQR state weights diag(Q) for `[e1, ė1, e2, ė2]` | `10 0 1 0` |
| `--r R` | LQR steering weight | `1.0` |
| `--e1-init E` | Initial lateral offset [m] | `0.3` |
| `--no-feedforward` | Disable the curvature feedforward term | off |
| `--out FILE` | Output figure | `lqr_nonlinear_sim.png` |
| `--show` | Open the figure in a window | off |

More examples:

```bash
# Effect of the feedforward term (expect a larger steady-state lateral error)
python3 experiments/sim_lqr_nonlinear.py --path figure8 --no-feedforward

# Faster driving on a larger circle
python3 experiments/sim_lqr_nonlinear.py --path circle --radius 3.0 --speed 4.0

# Different LQR weights
python3 experiments/sim_lqr_nonlinear.py --q 50 0 5 0 --r 2.0

# A test path file (see Section 2.1)
python3 experiments/sim_lqr_nonlinear.py --path-file paths/circle_r1.0m.csv --speed 1.0
```

### 2.1 Test Path Files

The `paths/` folder contains ready-made test paths for simulation and hardware. Each path starts at (0, 0) heading along +x, in the **car's start frame** (x forward, y left). With `path_relative:=true` (Section 4.3), the ROS node places the path at the car's pose when it starts, so the car can stand anywhere.

| File | Path |
|---|---|
| `straight_1.0m.csv`, `straight_2.0m.csv`, `straight_3.0m.csv`, `straight_5.0m.csv` | Straight line of 1, 2, 3, 5 m (the car stops at the end) |
| `circle_r1.0m.csv`, `circle_r1.5m.csv`, `circle_r2.0m.csv` | Circle of radius 1.0, 1.5, 2.0 m, turning left |
| `figure8_r1.0m.csv`, `figure8_r1.5m.csv` | Figure eight with loops of radius 1.0, 1.5 m, left loop first |

Generate other sizes with `paths/generate_path.py`:

```bash
python3 paths/generate_path.py straight --length 4          # -> paths/straight_4.0m.csv
python3 paths/generate_path.py circle --radius 2.5          # -> paths/circle_r2.5m.csv
python3 paths/generate_path.py circle --radius 1.0 --clockwise   # turns right -> paths/circle_r1.0m_cw.csv
python3 paths/generate_path.py figure8 --radius 2.0         # -> paths/figure8_r2.0m.csv
python3 paths/generate_path.py straight --length 2.5 --out ~/my_line.csv   # custom output file
python3 paths/generate_path.py all                          # regenerate the standard set above
```

Options: `--length` (straight, m), `--radius` (circle / figure eight, m), `--clockwise` (circle), `--ds` (point spacing, default 0.05 m), `--out` (output file).

**File format:** one `x,y` pair in metres per line; lines starting with `#` are comments. Closed paths repeat the first point at the end, which is how they are recognised as loops (`path_closed: auto`). Open paths (straight lines) make the car stop at the end.

> 🛑 **Space needed on hardware:** a circle of radius R needs about 2R + 1 m in each direction from its centre, which lies R to the **left** of the car's start position. A figure eight needs about 2R + 1 m to each side of the start position and 4R + 1 m in total width. For a straight line, leave at least 1–2 m of braking room after the end.

---

## 3. ROS 2 Simulation (f1tenth_gym_ros)

### 3.1 Install the simulator

Use the `dev-jazzy` branch of [`f1tenth_gym_ros`](https://github.com/f1tenth/f1tenth_gym_ros). The complete step-by-step installation (including `f1tenth_gym` in a virtual environment) and tests on the Levine track are in [docs Section 4.2](docs/04_2_ros2_simulation.md). It starts with:

```bash
mkdir -p ~/sim_ws/src && cd ~/sim_ws/src
git clone -b dev-jazzy https://github.com/f1tenth/f1tenth_gym_ros.git
```

### 3.2 Pre-test checks

- [ ] The simulator launches and the car can be driven with keyboard teleop.
- [ ] `ros2 topic list` shows `/ego_racecar/odom` and `/drive`.
- [ ] `ros2 topic info /drive` shows type `ackermann_msgs/msg/AckermannDriveStamped`.
- [ ] While turning, `ros2 topic echo /ego_racecar/odom --field twist.twist` shows a non-zero `angular.z`.
- [ ] The odometry `header.frame_id` is `map` (otherwise change `path_frame` in `config/sim.yaml`).
- [ ] The simulator pose is at the rear axle (`base_link`), so `cg_offset: 0.17145` in `config/sim.yaml`. Use 0 only for a simulator that publishes the CG pose.
- [ ] The map has enough free space around the start pose for the synthetic path (default: 1.5 m radius circle), or use a track centerline CSV (Section 3.4).

### 3.3 Run

Terminal 1: simulator

```bash
source ~/sim_ws/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Terminal 2: a controller node (synthetic path from `config/sim.yaml`, placed at the car's start pose). Choose `controller:=lqr`, `lqg` or `pure_pursuit`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit platform:=sim
```

In RViz, add a **Path** display on `/<controller>/path` (e.g. `/pure_pursuit/path`) to see the reference path. Pure pursuit also publishes its goal point as a **Marker** on `/pure_pursuit/goal`.

> `ros2 launch tracking_ros lqr.launch.py ...` still works as a shortcut for `tracking.launch.py controller:=lqr ...`.

### 3.4 Follow a track centerline

Use a CSV with x, y (map frame) in the first two columns, e.g. a centerline from the [F1TENTH racetracks](https://github.com/f1tenth/f1tenth_racetracks) repository that matches the simulator map:

```bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=sim path_file:=/absolute/path/to/centerline.csv
```

> ⚠️ The path direction must match the car's heading at the start pose, otherwise the car will try to turn around.

The test paths from `paths/` (Section 2.1) also work in the simulator, placed at the car's start pose:

```bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=sim \
    path_file:=$HOME/f1tenth-path-tracking/paths/figure8_r1.5m.csv path_relative:=true
```

### 3.5 Change the test scenario

Parameters come from two files in `ros2_ws/src/tracking_ros/config/` (with `--symlink-install`, no rebuild is needed; just relaunch):

- the **platform** file, `sim.yaml` or `car.yaml`: topics, path, speed, steering limit, vehicle parameters (shared by all controllers);
- the **controller** file, `lqr.yaml`, `lqg.yaml` or `pure_pursuit.yaml`: controller gains.

| Parameter | Description |
|---|---|
| `path_type` | `circle`, `figure8` or `straight` (used when no `path_file` is given) |
| `path_radius`, `path_length` | Size of the synthetic path [m] |
| `path_closed` | `auto` (loop if the path ends at its start), `true` or `false` |
| `target_speed` | Constant speed command [m/s] |
| `control_rate` | Controller rate [Hz] |
| `max_steer` | Steering limit [rad] |
| `cg_offset` | Distance from the pose frame origin forward to the CG [m] |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | Vehicle parameters (cornering stiffness per tire) |

| Controller file | Parameters |
|---|---|
| `lqr.yaml` | `q_diag` (diag(Q) for `[e1, ė1, e2, ė2]`), `r`, `min_speed` (gain scheduling) |
| `lqg.yaml` | LQR weights as above, Kalman filter `w_diag`, `v_diag`, `settle_time`. The IMU settings (`use_imu`, `imu_topic`, `imu_msg_type`, `imu_yaw_rate_sign`, `imu_yaw_rate_scale`, `imu_max_yaw_rate`, `imu_calibrate_bias`), `heading_source` and the servo range (`steering_to_servo_gain/offset`, `servo_min/max`) are in `car.yaml` / `sim.yaml` |
| `pure_pursuit.yaml` | `lookahead` [m], `lookahead_gain` [s], `lookahead_min`, `lookahead_max` [m] |

---

## 4. Hardware Testing (F1TENTH / Roboracer car)

The same nodes run on the car with `config/car.yaml`. It uses only topics from the `f1tenth_system` driver stack, so **no map or localization is needed**:

| Signal | Topic | Source |
|---|---|---|
| Pose | `/odom` + `/sensors/imu` | Dead-reckoned in the node from the wheel speed and the IMU gyro (`heading_source: imu`), frame `odom` |
| Velocities | `/odom` | VESC wheel odometry (`vx`; `vy` is not measured) |
| Yaw rate | `/sensors/imu` | VESC IMU gyro (`vesc_msgs/VescImuStamped`, deg/s) |
| Drive command | `/drive` | `ackermann_mux` autonomous input |

The test paths in `paths/` are placed at the car's start pose, so dead reckoning is enough to follow them; keep runs short (a few metres, one or two laps). The heading comes from the gyro because the VESC odometry heading is computed from the *commanded* steering angle and was 10–18 % off on our car, which made the figure-8 fail (docs Section 5.1).

### 4.1 Setup on the car

Repeat Section 1 on the car's computer (clone, Python dependencies, `PYTHONPATH`, build). The car stack is [`f1tenth_system`](https://github.com/f1tenth/f1tenth_system) (`jazzy-devel` branch).

### 4.2 Pre-test checklist

**Safety**
- [ ] Battery charged; you know how to cut power quickly.
- [ ] Deadman switch works: holding **RB** (Logitech F710) lets autonomous commands through, releasing it stops the car. Test before every session.
- [ ] Open test area of at least ~5 m × 5 m, no people inside.

**Calibration** (wheels off the ground)
- [ ] Positive steering command turns the wheels **left**.
- [ ] Commanded steering angle matches the actual wheel angle; wheels are straight at 0 (servo offset).
- [ ] `max_steer` in `config/car.yaml` matches the real mechanical limit (0.36 rad is a placeholder).
- [ ] The servo values in `config/car.yaml` (`steering_to_servo_gain`, `steering_to_servo_offset`, `servo_min`, `servo_max`) are copied from the car's `f1tenth_stack/config/vesc.yaml`. The node then keeps the steering inside the servo range (startup message `Steering limits: [...]`), so the VESC driver never clips it.
- [ ] A 1.0 m/s command gives ~1 m/s (time the car over a measured distance; checks `speed_to_erpm_gain`).
- [ ] On `/odom`, `twist.linear.x` is positive when driving forward and `twist.angular.z` is positive in left turns.

**Vehicle parameters**
- [ ] Mass `m` measured with the battery installed.
- [ ] `lf`, `lr` measured (e.g. from axle weights: `lr = L · W_front / W_total`).
- [ ] `base_link` is at the rear axle, so `cg_offset` = `lr`.
- [ ] Cornering stiffness `c_af`, `c_ar` and inertia `iz` updated if identified (defaults come from `f1tenth_gym`).

**Odometry and timing**
- [ ] `ros2 topic echo /odom --once` shows `header.frame_id: odom`.
- [ ] Pushing the car forward by hand by ~1 m increases `pose.pose.position.x` on `/odom` by ~1 m.
- [ ] `ros2 topic hz /odom` shows a steady rate (the node runs at 50 Hz and uses the latest message).
- [ ] `ros2 topic info /drive` shows `ackermann_mux` as a subscriber.

**IMU (LQG only)** — set the results in `config/lqg.yaml`
- [ ] `ros2 topic echo /sensors/imu --field imu.angular_velocity.z` shows data (`vesc_msgs/VescImuStamped` from the VESC driver; `imu_topic`, `imu_msg_type: vesc`).
- [ ] Turning the car **left** by hand gives a **positive** value; otherwise set `imu_yaw_rate_sign: -1.0`.
- [ ] Units: the VESC driver publishes **deg/s** (on `/sensors/imu` and `/sensors/imu/raw`), so `imu_yaw_rate_scale: 0.0174533` (π/180). Driving the 1 m circle at 1 m/s gives about 57 on the topic (= 1 rad/s). If the run stops with "gyro ... above imu_max_yaw_rate" or "gyro bias ... implausibly large", the scale is wrong.
- [ ] At standstill the value is close to 0 (the remaining bias is calibrated automatically during the 1 s settling phase before each LQG run).
- [ ] During a run, `ros2 topic hz /drive` stays at about 50 Hz.

### 4.3 Run

Terminal 1: car drivers (VESC, LiDAR, joystick, mux)

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

Terminal 2: a controller node with a test path from `paths/` (Section 2.1). **Place the car first**: the path is placed at the car's pose when the node starts. Choose `controller:=lqr`, `lqg` or `pure_pursuit`:

```bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit platform:=car \
    path_file:=$HOME/f1tenth-path-tracking/paths/straight_3.0m.csv path_relative:=true
```

Then hold **RB** on the joystick to let the car drive. Release RB to stop at any time.

**Each launch is one run.** The run ends at the end of a straight path, or after `laps` laps of a circle or figure eight. The node then commands zero speed for `stop_duration` (1 s), saves the results (Section 5) and exits, which also ends the launch. To run another test, reposition the car and launch again. Pressing Ctrl+C during a run stops it early; the data recorded so far is still saved.

Example with two laps and a note for the results summary:

```bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=car \
    path_file:=$HOME/f1tenth-path-tracking/paths/circle_r1.5m.csv path_relative:=true \
    laps:=2 description:="bench test, wheels off ground, 1 m/s"
```

Without `path_file`, the node uses the synthetic `path_type` path from `config/car.yaml`, also placed at the car's start pose.

| Launch argument | Description | Default |
|---|---|---|
| `controller` | `lqr`, `lqg` or `pure_pursuit` | `lqr` |
| `platform` | `sim` or `car` (selects `config/<platform>.yaml`) | `sim` |
| `path_file` | CSV waypoint file (absolute path) | empty: synthetic path |
| `path_relative` | `true`: file is in the car's start frame (files in `paths/`); `false`: file is in the map frame (e.g. a track centerline) | `false` |
| `laps` | Laps of a closed path (circle, figure eight) per run | `1` |
| `description` | Short note saved in the run's `summary.md` and plot title | empty |
| `target_speed` | Speed [m/s] for this run | empty: `target_speed` from the config |
| `run_name` | Run folder name and file prefix | empty: `<time>_<controller>_<path>` |
| `results_dir` | Parent folder of the run | empty: `results/` |

To see the path in RViz, set the fixed frame to `odom` and add a **Path** display on `/<controller>/path` (and a **Marker** on `/pure_pursuit/goal` for pure pursuit).

> **Later: map-based localization.** For longer runs or track centerlines in the map frame, a localization package is needed, e.g. the F1TENTH [`particle_filter`](https://github.com/f1tenth/particle_filter). It is **not** part of `f1tenth_system` and is installed separately (it has `foxy-devel` and `humble-devel` branches, needs `range_libc` and a map of the test area). Once its pose output is running, set `pose_topic` to that topic (e.g. `/pf/pose/odom`, check with `ros2 topic list`) and `path_frame: map` in `config/car.yaml`. Keep `velocity_topic: /odom`.

### 4.4 Recommended test progression

Use the files in `paths/` with `path_relative:=true`, and set `target_speed` in `config/car.yaml`:

1. Wheels off the ground: check the steering reacts sensibly to moving the car by hand.
2. `straight_1.0m.csv`, then `straight_3.0m.csv` at `target_speed: 1.0` (on carpet, 0.5 m/s is too slow to drive reliably).
3. `circle_r2.0m.csv`, then `circle_r1.5m.csv` at 1.0 m/s.
4. `figure8_r1.5m.csv` at 1.0 m/s.
5. Tighter paths (`circle_r1.0m.csv`, `figure8_r1.0m.csv`) and higher speeds, increased gradually.

> Tight paths at higher speeds need more steering. If the steering command keeps hitting `max_steer` (the 6th value of `/<controller>/errors`), the path is too tight for that speed.

---

## 5. Recording and Inspecting Results

### 5.1 Saved run results

After every run (completed or stopped with Ctrl+C), the controller node logs the odometry, tracking errors, commands and controller signals of the whole run and saves them in a new folder (`results/<YYYYmmdd-HHMMSS>_<controller>_<path name>/`, or `<results_dir>/<run_name>/` with every file prefixed by the run name, as in the experiment campaign):

```
<run>/
├── <run>_summary.md          # description, settings, metrics for the full run and for each lap
├── <run>_trajectory.png      # reference (commanded) vs actual trajectory, e1, e2, steering, speed, yaw rate
├── <run>_estimation.png      # LQG only: measured vs estimated states, Kalman filter innovations
├── <run>_data.csv            # one row per control step (50 Hz)
├── <run>_model.json          # model and design at the target speed: A, B1, B2, Ad, B1d, B2d, Q, R, P, K, poles
│                             #   (LQG also: C, W, V, steady-state Kalman gain L, estimator poles, gyro bias)
├── <run>_metrics.json        # experiment metadata + metrics (used by the comparison script)
└── <run>_reference_path.csv  # the reference path that was tracked (x, y, yaw, kappa)
```

Without a run name the files have no prefix.

The `results/` folder is created in the repository root (change it with `results_dir` in the config). `data.csv` columns:

| Column | Description |
|---|---|
| `t` | Time since the start of the run [s] |
| `x`, `y`, `yaw` | Pose used by the controller (`base_link`, rear axle on the car; with `heading_source: imu` dead-reckoned from wheel speed + gyro) [m, m, rad] |
| `vx`, `vy`, `yaw_rate` | Odometry velocities (`yaw_rate`: the VESC's kinematic value) [m/s, m/s, rad/s] |
| `r_imu` | Gyro yaw rate, bias removed (NaN if not plausible) [rad/s] (when the IMU is used) |
| `x_odom`, `y_odom`, `yaw_odom` | VESC odometry pose, for comparison (with `heading_source: imu`) |
| `x_cg`, `y_cg` | CG position [m] (the errors are always those of the CG, for every controller) |
| `s`, `progress` | Arc length on the path, distance travelled along the path [m] |
| `e1`, `e1_dot`, `e2`, `e2_dot`, `kappa` | Tracking errors and path curvature |
| `delta`, `speed_cmd` | Steering [rad] and speed [m/s] commands |
| LQR / LQG: `K1`..`K4`, `delta_fb`, `delta_ff` | Gain used at this step (gain scheduling), feedback and feedforward steering |
| LQG: `e1_meas`, `e2_meas`, `e2_dot_meas` | Measurements used by the Kalman filter (gyro bias removed) |
| LQG: `e1_hat`, `e1_dot_hat`, `e2_hat`, `e2_dot_hat` | Estimated error state |
| LQG: `innov_e1`, `innov_e2`, `innov_e2_dot`, `P11`..`P44` | Innovations and estimate variances |
| Pure pursuit: `lookahead`, `goal_x`, `goal_y`, `goal_y_local`, `kappa_pursuit` | Controller diagnostics |

In the plot, the grey band marks the stopping phase after the run, when the steering is held at zero and the errors are no longer controlled. The metrics in `summary.md` exclude that phase.

> On the bench (wheels off the ground) the "actual" trajectory is what the wheel odometry *thinks* the car did, so it mainly checks the software and the commands, not the real path following.

Copy a run folder to your computer, e.g.:

```bash
scp -r <user>@<car-ip>:~/f1tenth-path-tracking/results/<run folder> .
```

### 5.2 Live topics and rosbags

Each controller node publishes `/<controller>/errors` (`/lqr/errors`, `/lqg/errors`, `/pure_pursuit/errors`; `std_msgs/Float64MultiArray`) with:

```
[e1, e1_dot, e2, e2_dot, kappa, delta, vx]
```

`e1`: lateral error [m]; `e2`: heading error [rad]; `kappa`: path curvature [1/m]; `delta`: steering command [rad]; `vx`: speed [m/s].

Watch the errors live:

```bash
ros2 topic echo /pure_pursuit/errors
```

Record every run (note the configuration used for each bag):

```bash
# Simulation (here: pure pursuit)
ros2 bag record -o pp_sim_run1 /pure_pursuit/errors /pure_pursuit/path /pure_pursuit/goal /ego_racecar/odom /drive

# Hardware (here: LQR)
ros2 bag record -o lqr_car_run1 /lqr/errors /lqr/path /odom /drive
```

> Bag files are excluded by `.gitignore`. Share large recordings via GitHub Releases.

**Sign conventions:** `e1 > 0` when the car is left of the path, `kappa > 0` for left turns, positive steering turns left. With the car left of the path, the steering command should be negative.

---

## 6. Experiment Campaign (final report)

The final-report test matrix is **LQR and LQG** on the dynamic bicycle model and the **pure pursuit** baseline, at **1.0, 1.5 and 2.0 m/s**, **2 laps** each, on a **1.0 m circle** and a **1.0 m figure-8**. The final campaign (after the steering calibration) is in `results/after_calibration/` (run with `--campaign after_calibration`); the earlier runs before the calibration are in `results/final_report/` (docs Section 5.3). The circle and figure-8 tests need different start positions, so each has its own script:

| Script | Experiments (in this order) |
|---|---|
| `experiments/run_circle_tests.py` | `DBM_LQR_Circle_Vx_1.0mps` … `_2.0mps`, then `DBM_LQG_Circle_Vx_1.0mps` … `_2.0mps` (6) |
| `experiments/run_figure8_tests.py` | `DBM_LQR_Figure8_Vx_1.0mps` … `_2.0mps`, then `DBM_LQG_Figure8_Vx_1.0mps` … `_2.0mps` (6) |

> 0.5 m/s is not used: on carpet the car does not drive reliably that slowly. Speeds above about 2 m/s are not feasible on a 1.0 m radius: the lateral acceleration $v^2/R$ exceeds the tire friction (about 1 g) above ~3 m/s, and the car cannot reach 5–7 m/s within the test area (see docs Section 5.3).

Before starting: do the pre-test checklist (Section 4.2, including the IMU checks), start the car drivers (`ros2 launch f1tenth_stack bringup_launch.py`), and in a second terminal:

```bash
cd ~/f1tenth-path-tracking
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
python3 experiments/run_circle_tests.py
```

**Procedure** (the same for both scripts):

1. Mark the car's start position **and heading** on the ground. Circle: the centre is 1.0 m to the car's left, free area about 3 m × 3 m. Figure-8: the car starts at the crossing point and drives the left loop first; free area about 3 m along the car × 5 m sideways.
2. Put the car on the mark and type **y** (then Enter): the first experiment starts. Hold **RB** to drive; the car drives 2 laps, stops, and the results are saved.
3. Pick up the car, put it back on the mark, and type **y** for the next experiment. Repeat until all 6 are done.

At each prompt: **y** = start the next experiment, **r** = repeat the previous one (its earlier attempt is kept in `_previous_attempts/`), **s** = skip the next one, **q** = quit. Enter alone does nothing. Ctrl+C aborts a running experiment (its data is saved and it is offered again).

**Resume** any time with the same command: completed experiments are skipped. Then run the figure-8 tests from their own start mark:

```bash
python3 experiments/run_figure8_tests.py
```

Both scripts save into the same campaign folder (`results/final_report/`).

```bash
python3 experiments/run_circle_tests.py --list                                     # progress
python3 experiments/run_circle_tests.py --only DBM_LQG_Circle_Vx_1.5mps --redo     # repeat one experiment
python3 experiments/run_figure8_tests.py --note "lab floor, battery 2"             # note in every run
python3 experiments/run_circle_tests.py --campaign sim_check --platform sim --yes  # simulator, no prompts
```

**Pure pursuit baseline** (kinematic model): circle and figure-8 at 1.0, 1.5 and 2.0 m/s, 2 laps each, from the same start marks (the script says when to move to the figure-8 mark). When it finishes, it compares pure pursuit with the recorded LQR and LQG runs of the same campaign (lap 2, all speeds; LQR and LQG are not re-run) in `<campaign>/comparison_pure_pursuit_lap2/`:

```bash
python3 experiments/run_pure_pursuit_tests.py
```

All three scripts share the campaign logic in `experiments/campaign.py` (not run directly). To print the launch commands without running anything:

```bash
python3 experiments/run_circle_tests.py --dry-run --yes
```

Other options: `--speeds`, `--paths`, `--radius`, `--laps`, `--results-root`. Results are organized as:

```
results/final_report/
├── campaign.json                 # campaign settings (+ git commit)
├── campaign_log.csv              # one line per attempt: status, laps, last-lap RMS / max e1, RMS e2
├── DBM_LQR/
│   ├── Circle/DBM_LQR_Circle_Vx_1.0mps/DBM_LQR_Circle_Vx_1.0mps_data.csv (+ _model.json, _trajectory.png, ...)
│   └── Figure8/...
├── DBM_LQG/
│   ├── Circle/...                # LQG runs also contain _estimation.png
│   └── Figure8/...
├── KBM_PurePursuit/Circle/..., KBM_PurePursuit/Figure8/...
└── _previous_attempts/           # earlier attempts of repeated experiments
```

## 7. Comparative Results (tables and figures for the report)

After the experiments, generate the comparison tables (CSV) and figures (PNG):

```bash
python3 experiments/comparative_results_generation.py results/final_report
# several folders, a chosen output folder and segment:
python3 experiments/comparative_results_generation.py results/final_report/DBM_LQR results/final_report/DBM_LQG \
    --out results/final_report/comparison --segment last
# lap 2, all speeds, LQR / LQG / pure pursuit (the comparison used in docs Section 5.3):
python3 experiments/comparative_results_generation.py results/after_calibration --segment lap2 \
    --out results/after_calibration/comparison_lap2
```

It searches the given folders for runs, recomputes all metrics from the logged data and writes to `<out>/` (default `<first folder>/comparison/`):

| Output | Content |
|---|---|
| `tables/runs_overview.csv` | Every run found: controller, path, speed, status, folder |
| `tables/metrics_all_runs.csv` | All metrics of every run, full run and each lap (SI units) |
| `tables/comparison_<segment>.csv` | Main metrics per path / speed / controller (cm, deg) |
| `tables/table_<metric>.csv` | One metric as a path+speed × controller table (RMS / max e1, RMS e2, steering rate, saturation, speed error) |
| `tables/lqg_vs_lqr_<segment>.csv` | Change of LQG relative to LQR [%] (negative = LQG better) |
| `tables/lqg_estimation.csv` | Kalman filter statistics: innovations, estimate vs measurement, ė1 estimate vs odometry |
| `figures/metrics_vs_speed.png` (+ one figure per metric) | RMS / max lateral error, RMS heading error, steering rate, speed tracking vs speed |
| `figures/trajectories_<Path>.png` | Reference vs actual trajectories of all controllers, one panel per speed |
| `figures/lateral_error_<Path>.png`, `heading_error_…`, `steering_…`, `speed_…` | Time series vs distance along the path |
| `figures/lqg_estimation_<Path>.png` | LQG measured vs estimated states per speed |

`--segment` selects the lap used for the tables and the figures: `last` (default: the last lap, without the start from standstill), `full`, or `lap1`, `lap2`, …. `--speeds` and `--controllers` select which runs are included (e.g. `--speeds 1.0 1.5 2.0` leaves out the old 0.5 m/s runs).

---

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
