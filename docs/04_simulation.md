# 4. Simulation Setup and Testing

The controllers are tested in simulation at two levels before running on the car:

| Level | Plant | What it tests | Tools |
|---|---|---|---|
| **1. Standalone simulation** | Nonlinear dynamic bicycle model ([Section 1.2.4](01_vehicle_modelling.md#124-nonlinear-equations-of-motion)) | Controller algorithms and tuning, quickly and repeatably | Python scripts in `experiments/` |
| **2. ROS 2 simulation** | `f1tenth_gym` (via `f1tenth_gym_ros`) | The complete ROS 2 nodes, with the same topics, launch files and run logic as on the car | `tracking_ros` package |

Installation is described in the [README](https://github.com/fabeha-raheel/f1tenth-path-tracking#1-installation).

**Contents**

- [4.1 Standalone Simulation](#41-standalone-simulation)
- [4.2 ROS 2 Simulation](#42-ros-2-simulation)
- [4.3 Test Procedure](#43-test-procedure)

---

## 4.1 Standalone Simulation

### Setup

| Component | Implementation |
|---|---|
| Plant ("real car") | `NonlinearDynamicBicycle` with linear tires, friction limit $\mu = 1.0489$, steering limit $\delta_{\max}$ |
| Integration | RK4, 1 ms time step |
| Controller | Runs at 50 Hz; the steering command is held constant between controller steps (zero-order hold) |
| Speed | Proportional speed controller to the target speed |
| Initial condition | On the start of the path, offset 0.3 m to the left, at the target speed |
| Metrics | CG errors $e_1$, $e_2$ ([Section 2.6](02_problem_formulation.md#26-performance-metrics)), after an initial 2 s settling period |
| Vehicle parameters | f1tenth_gym values ([Section 1.3](01_vehicle_modelling.md#13-f1tenth-model-parameters)) |

The geometric controllers receive the **rear-axle** pose and the LQR receives the CG error state, exactly as in the ROS nodes.

### Scripts

All scripts are run from the repository root; use `--help` for every option.

| Script | Purpose |
|---|---|
| `experiments/sim_path_tracking.py` | Runs any of LQR, pure pursuit and Stanley on the same path; prints the metrics and saves a comparison figure |
| `experiments/sim_lqr_nonlinear.py` | LQR only, with the option to switch off the curvature feedforward |
| `experiments/compare_linear_nonlinear.py` | Linear vs nonlinear model comparison ([Section 1.2.8](01_vehicle_modelling.md#128-validation-linear-vs-nonlinear-model)) |
| `paths/generate_path.py` | Generates test paths (straight lines, circles, figure eights of any size) |

```bash
# All three controllers on a figure eight at 1 m/s (Figure 3.2)
python3 experiments/sim_path_tracking.py --out docs/figures/controller_comparison_figure8.png

# One of the hardware test paths, at the test speed
python3 experiments/sim_path_tracking.py --path-file paths/circle_r1.0m.csv --speed 1.0

# Tuning: pure pursuit lookahead, Stanley gain, LQR weights
python3 experiments/sim_path_tracking.py --controllers pure_pursuit --pp-lookahead 0.6
python3 experiments/sim_path_tracking.py --controllers stanley --stanley-k 4
python3 experiments/sim_path_tracking.py --controllers lqr --lqr-q 20 0 2 0 --lqr-r 1

# Effect of the LQR feedforward
python3 experiments/sim_lqr_nonlinear.py --path figure8 --speed 2.0 --no-feedforward
```

Example output:

```
Path: figure8 (closed, 1 lap(s)), speed 1.0 m/s, initial offset 0.3 m  (metrics after the first 2 s)
     controller |   RMS e1 [cm] | max |e1| [cm] |  RMS e2 [rad] | saturated [%] |      time [s]
            LQR |         0.151 |         0.692 |         0.102 |         0.745 |        18.780
   Pure pursuit |         2.788 |         8.329 |         0.111 |         0.000 |        18.900
        Stanley |         1.622 |         5.889 |         0.107 |         0.000 |        18.460
```

**Limitations of the standalone simulation.** It has no sensor noise, no actuator dynamics (the steering servo and the motor react instantly) and no communication delay, and the "car" has exactly the parameters the LQR assumes. It therefore shows the best-case behaviour of each controller. The ROS 2 simulation and the car add these effects.

---

## 4.2 ROS 2 Simulation

### Software

| Component | Version / source |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Simulator | [`f1tenth_gym_ros`](https://github.com/f1tenth/f1tenth_gym_ros), `dev-jazzy` branch (with `f1tenth_gym`) |
| Controllers | `tracking_ros` package (this repository) |

### Architecture

```mermaid
flowchart LR
    gym["f1tenth_gym_ros<br/>(gym_bridge)"] -- "/ego_racecar/odom<br/>nav_msgs/Odometry" --> node["controller node<br/>lqr_node / lqg_node / pure_pursuit_node / stanley_node"]
    node -- "/drive<br/>AckermannDriveStamped" --> gym
    node -- "path, errors, goal markers" --> rviz["RViz / rosbag"]
    node -- "results folder" --> files["summary.md, trajectory.png,<br/>data.csv"]
```

All controller nodes are built on the same base node (`path_tracking_node.py`). It loads the path, converts the odometry to the CG and rear-axle poses, computes the CG tracking errors, runs the control loop at 50 Hz, and handles the run: one run per launch, then stop, save the results and exit.

### Configuration

Parameters are loaded in three layers (`launch/tracking.launch.py`), each overriding the previous:

1. **Platform file** `config/sim.yaml`: topics (`/ego_racecar/odom`, `/drive`), frame (`map`), synthetic path, target speed, steering limit (0.4189 rad), vehicle parameters, `cg_offset` (0: the simulator pose is assumed to be at the CG). `f1tenth_gym_ros` publishes no IMU, so `use_imu: false`: in simulation the LQG filter uses $e_1$ and $e_2$ from the odometry only.
2. **Controller file** `config/lqr.yaml`, `config/lqg.yaml`, `config/pure_pursuit.yaml` or `config/stanley.yaml`: controller gains (Section 3).
3. **Launch arguments**: `controller`, `platform`, `path_file`, `path_relative`, `laps`, `description`.

### Running

Terminal 1, the simulator:

```bash
source /opt/ros/jazzy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Terminal 2, a controller:

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash

# Synthetic circle (config/sim.yaml) at the car's start pose
ros2 launch tracking_ros tracking.launch.py controller:=pure_pursuit

# A test path from paths/, placed at the car's start pose, two laps
ros2 launch tracking_ros tracking.launch.py controller:=stanley \
    path_file:=$HOME/f1tenth-path-tracking/paths/figure8_r1.5m.csv path_relative:=true laps:=2

# A track centerline in the map frame (e.g. from the F1TENTH racetracks repository)
ros2 launch tracking_ros tracking.launch.py controller:=lqr path_file:=/absolute/path/to/centerline.csv
```

| Launch argument | Description | Default |
|---|---|---|
| `controller` | `lqr`, `lqg`, `pure_pursuit` or `stanley` | `lqr` |
| `platform` | `sim` or `car` | `sim` |
| `path_file` | CSV waypoint file (absolute path) | empty: synthetic `path_type` |
| `path_relative` | `true` for start-frame files (`paths/`), `false` for map-frame files | `false` |
| `laps` | Laps of a closed path per run | `1` |
| `description` | Note saved with the results | empty |

**RViz:** set the fixed frame to `map` and add a *Path* display on `/<controller>/path`. For pure pursuit, also add a *Marker* display on `/pure_pursuit/goal` to see the lookahead point.

### Checks before trusting the results

- [ ] `/ego_racecar/odom` has `header.frame_id: map`, and its twist contains a non-zero `angular.z` when turning.
- [ ] The simulator pose is at the CG (`cg_offset: 0`). If it is at the rear axle, set `cg_offset: 0.17145` in `config/sim.yaml`.
- [ ] The map has enough free space for the path at the start pose (a circle of radius $R$ needs about $2R + 1$ m), or a centerline CSV that matches the map is used.
- [ ] `ros2 topic hz /drive` shows about 50 Hz.

---

## 4.3 Test Procedure

The final-report experiments compare **LQR and LQG** on the dynamic bicycle model under identical conditions:

| Factor | Values |
|---|---|
| Controllers | DBM + LQR, DBM + LQG (pure pursuit and Stanley optional, as kinematic-model baselines) |
| Paths | `circle_r1.0m`, `figure8_r1.0m` |
| Speeds | 1.0, 1.5, 2.0 m/s |
| Laps | 2 per experiment (the last lap is used for the comparison, without the start from standstill) |

The same campaign that runs on the car ([Section 5.6](05_hardware.md#56-test-procedure)) runs in the ROS 2 simulator without prompts. This is a useful dress rehearsal that checks the whole pipeline before the hardware session:

```bash
python3 experiments/run_circle_tests.py --campaign sim_check --platform sim --yes
python3 experiments/run_figure8_tests.py --campaign sim_check --platform sim --yes
python3 experiments/comparative_results_generation.py results/sim_check
```

The standalone simulation reproduces the same test matrix much faster (Section 3.4.5 shows its LQR vs LQG results).

---

**Previous:** [3. Path Tracking Control Approaches](03_control_approaches.md) · **Next:** [5. Hardware Setup and Testing](05_hardware.md)
