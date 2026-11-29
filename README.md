# F1TENTH Path Tracking Control

Path tracking controllers (LQR, LQG, MPC, MPPI, and others) for the F1TENTH autonomous racing platform, tested both in simulation and on hardware.

> 🚧 Work in progress: developed as part of a Linear Systems Control course project.

## Repository Structure

```
f1tenth-path-tracking/
├── tracking_core/              # ROS-independent core library
│   ├── models/                 # Vehicle models (linear & nonlinear dynamic bicycle)
│   ├── controllers/            # Path tracking controllers (LQR, ...)
│   └── planning/               # Reference paths and tracking errors
├── experiments/                # Standalone simulation scripts
└── ros2_ws/src/
    └── tracking_ros/           # ROS 2 package wrapping the core library
```

## Controllers

| Controller | Status | Core library | ROS 2 node |
|---|---|---|---|
| LQR (discrete, gain-scheduled, with curvature feedforward) | ✅ Implemented | `tracking_core/controllers/lqr.py` | `lqr_node` |
| LQG | ⏳ Planned | | |
| MPC | ⏳ Planned | | |
| MPPI | ⏳ Planned | | |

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
sudo apt install ros-jazzy-ackermann-msgs
```

### 1.3 Make `tracking_core` importable

The ROS 2 node imports `tracking_core` directly from this repository. Add the repository to `PYTHONPATH` (do this on both the workstation and the car):

```bash
echo 'export PYTHONPATH=$PYTHONPATH:$HOME/f1tenth-path-tracking' >> ~/.bashrc
source ~/.bashrc
```

Check it (no output means success):

```bash
python3 -c "import tracking_core.controllers.lqr"
```

### 1.4 Build the ROS 2 package

```bash
cd ~/f1tenth-path-tracking/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Check that the node is available:

```bash
ros2 pkg executables tracking_ros   # should list: tracking_ros lqr_node
```

> Source `ros2_ws/install/setup.bash` in every new terminal that runs the node.

---

## 2. Standalone Simulation (no ROS)

Runs the LQR controller on the **nonlinear** dynamic bicycle model (`tracking_core/models/nonlinear_bicycle.py`), while the controller itself is designed on Rajamani's linear model. Run from the repository root:

```bash
cd ~/f1tenth-path-tracking
python3 experiments/sim_lqr_nonlinear.py --path figure8 --speed 2.0 --show
```

Expected result: the lateral error `e1` converges from the initial 0.3 m offset to about 1 mm RMS.

Useful options:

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
```

---

## 3. ROS 2 Simulation (f1tenth_gym_ros)

### 3.1 Install the simulator

Use the `dev-jazzy` branch of [`f1tenth_gym_ros`](https://github.com/f1tenth/f1tenth_gym_ros) and follow the installation instructions in that branch's README (it also installs `f1tenth_gym`):

```bash
mkdir -p ~/sim_ws/src && cd ~/sim_ws/src
git clone -b dev-jazzy https://github.com/f1tenth/f1tenth_gym_ros.git
```

### 3.2 Pre-test checks

- [ ] The simulator launches and the car can be driven with keyboard teleop.
- [ ] `ros2 topic list` shows `/ego_racecar/odom` and `/drive`.
- [ ] `ros2 topic info /drive` shows type `ackermann_msgs/msg/AckermannDriveStamped`.
- [ ] While turning, `ros2 topic echo /ego_racecar/odom --field twist.twist` shows a non-zero `angular.z`.
- [ ] The odometry `header.frame_id` is `map` (otherwise change `path_frame` in `config/lqr_sim.yaml`).
- [ ] Check whether the simulator pose is at the CG or the rear axle. If it is the rear axle, set `cg_offset: 0.17145` in `config/lqr_sim.yaml`.
- [ ] The map has enough free space around the start pose for the synthetic path (default: 1.5 m radius circle), or use a track centerline CSV (Section 3.4).

### 3.3 Run

Terminal 1: simulator

```bash
source /opt/ros/jazzy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Terminal 2: LQR node (synthetic path from `config/lqr_sim.yaml`, placed at the car's start pose)

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros lqr.launch.py platform:=sim
```

In RViz, add a **Path** display on the `/lqr/path` topic to see the reference path.

### 3.4 Follow a track centerline

Use a CSV with x, y (map frame) in the first two columns, e.g. a centerline from the [F1TENTH racetracks](https://github.com/f1tenth/f1tenth_racetracks) repository that matches the simulator map:

```bash
ros2 launch tracking_ros lqr.launch.py platform:=sim path_file:=/absolute/path/to/centerline.csv
```

> ⚠️ The path direction must match the car's heading at the start pose, otherwise the car will try to turn around.

### 3.5 Change the test scenario

Edit `ros2_ws/src/tracking_ros/config/lqr_sim.yaml` (with `--symlink-install`, no rebuild is needed; just relaunch):

| Parameter | Description |
|---|---|
| `path_type` | `circle`, `figure8` or `straight` (used when no `path_file` is given) |
| `path_radius`, `path_length` | Size of the synthetic path [m] |
| `target_speed` | Constant speed command [m/s] |
| `control_rate` | Controller rate [Hz] |
| `q_diag`, `r` | LQR weights |
| `max_steer`, `min_speed` | Steering limit [rad], minimum speed used for gain scheduling [m/s] |
| `cg_offset` | Distance from the pose frame origin forward to the CG [m] |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | Vehicle parameters (cornering stiffness per tire) |

---

## 4. Hardware Testing (F1TENTH / Roboracer car)

The same node runs on the car with `config/lqr_car.yaml`. It uses:

| Signal | Topic | Source |
|---|---|---|
| Pose | `/pf/pose/odom` | Particle filter localization |
| Velocities | `/odom` | VESC wheel odometry (`vy` is not measured) |
| Drive command | `/drive` | `ackermann_mux` autonomous input |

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
- [ ] `max_steer` in `config/lqr_car.yaml` matches the real mechanical limit (0.36 rad is a placeholder).
- [ ] A 1.0 m/s command gives ~1 m/s (time the car over a measured distance; checks `speed_to_erpm_gain`).
- [ ] On `/odom`, `twist.linear.x` is positive when driving forward and `twist.angular.z` is positive in left turns.

**Vehicle parameters**
- [ ] Mass `m` measured with the battery installed.
- [ ] `lf`, `lr` measured (e.g. from axle weights: `lr = L · W_front / W_total`).
- [ ] `base_link` is at the rear axle, so `cg_offset` = `lr`.
- [ ] Cornering stiffness `c_af`, `c_ar` and inertia `iz` updated if identified (defaults come from `f1tenth_gym`).

**Localization and timing**
- [ ] The particle filter is running and converged in RViz, and `/pf/pose/odom` is publishing.
- [ ] `ros2 topic info /drive` shows `ackermann_mux` as a subscriber.
- [ ] During a run, `ros2 topic hz /drive` stays at about 50 Hz.

### 4.3 Run

Terminal 1: car drivers (VESC, LiDAR, joystick, mux)

```bash
ros2 launch f1tenth_stack bringup_launch.py
```

Terminal 2: localization (particle filter, with your map loaded)

```bash
ros2 launch particle_filter localize_launch.py
```

Terminal 3: LQR node. **Place the car first**: the synthetic path is created at the car's pose when the node starts.

```bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros lqr.launch.py platform:=car
```

Then hold **RB** on the joystick to let the car drive. Release RB to stop.

> **Open-space test without a map:** set `pose_topic: /odom` in `config/lqr_car.yaml` and skip Terminal 2. The pose then comes from wheel odometry and drifts over time, so keep the runs short.

### 4.4 Recommended test progression

1. Wheels off the ground: check the steering reacts sensibly to moving the car by hand.
2. `path_type: straight`, `path_length: 3.0`, `target_speed: 0.5`, then 1.0 m/s.
3. `path_type: circle`, `path_radius: 1.5`, `target_speed: 1.0`.
4. `path_type: figure8`.
5. Increase the speed gradually, or follow a track centerline with `path_file:=...`.

---

## 5. Recording and Inspecting Results

The node publishes `/lqr/errors` (`std_msgs/Float64MultiArray`) with:

```
[e1, e1_dot, e2, e2_dot, kappa, delta, vx]
```

`e1`: lateral error [m]; `e2`: heading error [rad]; `kappa`: path curvature [1/m]; `delta`: steering command [rad]; `vx`: speed [m/s].

Watch the errors live:

```bash
ros2 topic echo /lqr/errors
```

Record every run (note the configuration used for each bag):

```bash
# Simulation
ros2 bag record -o lqr_sim_run1 /lqr/errors /lqr/path /ego_racecar/odom /drive

# Hardware
ros2 bag record -o lqr_car_run1 /lqr/errors /lqr/path /pf/pose/odom /odom /drive
```

> Bag files are excluded by `.gitignore`. Share large recordings via GitHub Releases.

**Sign conventions:** `e1 > 0` when the car is left of the path, `kappa > 0` for left turns, positive steering turns left. With the car left of the path, the steering command should be negative.

---

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
