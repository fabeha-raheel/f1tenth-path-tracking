# 4.2 ROS 2 Simulation

The ROS 2 simulation runs the **same controller nodes as the car** in the F1TENTH Gym simulator. Only the platform file changes (`config/sim.yaml` instead of `config/car.yaml`). Use it to test the complete software (topics, frames, timing, run logic and saved results) before a hardware session, and to test the controllers on F1TENTH race tracks such as **Levine**.

| Component | Version |
|---|---|
| OS | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Simulator | [`f1tenth_gym_ros`](https://github.com/f1tenth/f1tenth_gym_ros/tree/dev-jazzy), `dev-jazzy` branch, with [`f1tenth_gym`](https://github.com/f1tenth/f1tenth_gym) (`dev-jax` branch) |
| Controllers | `tracking_ros` package of this repository |

The steps below install everything from scratch. Skip the steps that are already done on your computer.

## Step 1: Install ROS 2 Jazzy

Follow the official guide for Ubuntu 24.04 (deb packages), https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html. In short:

```bash
sudo apt install software-properties-common curl
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade
sudo apt install ros-jazzy-desktop ros-dev-tools
```

Initialize `rosdep` (once per computer):

```bash
sudo rosdep init
rosdep update
```

Check the installation:

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
```

## Step 2: Install the simulator

The simulator is installed in its own workspace, `~/sim_ws`. The F1TENTH Gym needs newer Python packages (for example NumPy 2) than Ubuntu provides, so it is installed in a Python **virtual environment** that can also see the ROS 2 packages (`--system-site-packages`).

System packages:

```bash
sudo apt update
sudo apt install -y git python3-venv python3-pip \
    libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-randr0 \
    libxcb-render-util0 libxcb-xinerama0 libxkbcommon-x11-0 \
    libgl1 libegl1 libopengl0 libgl1-mesa-dri
```

Workspace and virtual environment:

```bash
mkdir -p ~/sim_ws/src
python3 -m venv --system-site-packages ~/sim_ws/.venv
source ~/sim_ws/.venv/bin/activate
python3 -m pip install -U pip
```

Download the ROS 2 bridge and the gym, and install the gym into the virtual environment:

```bash
cd ~/sim_ws/src
git clone -b dev-jazzy https://github.com/f1tenth/f1tenth_gym_ros.git
cd ~/sim_ws/src/f1tenth_gym_ros
git clone -b dev-jax https://github.com/f1tenth/f1tenth_gym.git
pip install -e ~/sim_ws/src/f1tenth_gym_ros/f1tenth_gym
pip install -U coverage
```

Check the gym (it should print `ok` and a NumPy 2.x version):

```bash
python -c "import numpy, rclpy, f1tenth_gym.envs; print('ok, numpy', numpy.__version__)"
```

Install the ROS 2 dependencies and build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/sim_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build --symlink-install
```

These commands follow the README of the `dev-jazzy` branch. If they fail, check that README for changes.

## Step 3: Test the simulator

Start the simulator. The virtual environment must be active in this terminal:

```bash
source ~/sim_ws/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

The default map is **Levine**, a hallway loop of a building at the University of Pennsylvania. The car starts at $(x, y) = (-12, 0)$ m, heading along $+x$. Foxglove opens in the browser to show the simulation; import the layout `~/sim_ws/src/f1tenth_gym_ros/config/foxglove/gym_bridge_foxglove.json` to see the map and the car. RViz can be used instead with `config/rviz/gym_bridge.rviz`.

Drive the car with the keyboard, in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keys: `i` forward, `u` / `o` forward and turn, `,` backward, `k` stop. Close the teleop before starting a controller, so that only one node commands the car.

Check the topics that the controllers use:

```bash
ros2 topic list                                   # /ego_racecar/odom and /drive must be listed
ros2 topic info /drive                            # type: ackermann_msgs/msg/AckermannDriveStamped
ros2 topic echo /ego_racecar/odom --field header  # frame_id: map
```

## Step 4: Build the controller package

In a **new terminal, without the virtual environment** (the controller nodes use the system NumPy and SciPy), build `tracking_ros` as described in the [README, Section 1](https://github.com/fabeha-raheel/f1tenth-path-tracking#1-installation):

```bash
sudo apt install python3-numpy python3-scipy python3-matplotlib \
    ros-jazzy-ackermann-msgs ros-jazzy-visualization-msgs ros-jazzy-sensor-msgs
echo 'export PYTHONPATH=$PYTHONPATH:$HOME/f1tenth-path-tracking' >> ~/.bashrc
source ~/.bashrc
cd ~/f1tenth-path-tracking/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg executables tracking_ros   # lists lqg_node, lqr_node, pure_pursuit_node, ...
```

## Step 5: Check the simulator settings

The controller nodes read the platform settings from `ros2_ws/src/tracking_ros/config/sim.yaml`. The important ones:

| Parameter | Value | Why |
|---|---|---|
| `pose_topic`, `velocity_topic` | `/ego_racecar/odom` | Odometry of the simulated car |
| `drive_topic` | `/drive` | Steering and speed commands |
| `path_frame` | `map` | Frame of the odometry and of map-frame paths |
| `cg_offset` | 0.17145 m ($l_r$) | The simulator publishes the pose of `base_link`, the **rear axle**. The node moves it forward by $l_r$ to the CG ([Section 2.1](02_1_path_tracking_problem.md)). |
| `max_steer` | 0.4189 rad | Steering limit of the simulated car |
| `use_imu` | `false` | The simulator publishes no IMU, so the LQG uses only $e_1$ and $e_2$ ([Section 3.3](03_3_lqg.md)). |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | f1tenth_gym values | Vehicle parameters for the LQR and LQG design ([Section 1.4](01_4_model_parameters.md)) |

With `--symlink-install`, changes to the YAML files take effect at the next launch, without rebuilding.

## Step 6: Run a controller on the Levine track

The simulator comes with the centerline of the Levine track (`maps/levine_centerline.csv`, 61.8 m, counter-clockwise), in the map frame. Give it to the controller as the reference path.

Terminal 1, the simulator (as in Step 3):

```bash
source ~/sim_ws/.venv/bin/activate
source /opt/ros/jazzy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Terminal 2, a controller (no virtual environment):

```bash
source /opt/ros/jazzy/setup.bash
source ~/f1tenth-path-tracking/ros2_ws/install/setup.bash
ros2 launch tracking_ros tracking.launch.py controller:=lqr platform:=sim \
    path_file:=$HOME/sim_ws/src/f1tenth_gym_ros/maps/levine_centerline.csv \
    target_speed:=2.0 laps:=1 description:="Levine, LQR, 2 m/s"
```

Use `controller:=lqg` or `controller:=pure_pursuit` for the other controllers. What happens:

1. The node loads the path and waits for the first odometry message. The car starts about 0.27 m to the left of the centerline; the controller steers it onto the line.
2. The car drives one lap (`laps:=1`) at the target speed, then stops.
3. The node saves the results and exits, which ends the launch.

To see the path in Foxglove, add the topic `/lqr/path` (or `/lqg/path`, `/pure_pursuit/path`) to the 3D panel. Pure pursuit also publishes its goal point on `/pure_pursuit/goal`. Watch the errors live with:

```bash
ros2 topic echo /lqr/errors   # [e1, e1_dot, e2, e2_dot, kappa, delta, vx]
```

The results are saved in a new folder `~/f1tenth-path-tracking/results/<date-time>_<controller>_<path>/`: `summary.md` (settings and metrics, per lap), `trajectory.png` (path, trajectory, errors and steering), `data.csv` (every control step) and, for the LQG, `estimation.png`. See the [README, Section 5](https://github.com/fabeha-raheel/f1tenth-path-tracking#5-recording-and-inspecting-results).

> The path direction must match the car's heading. The Levine centerline runs counter-clockwise, the same direction as the default start pose. If the car tries to turn around, the path is reversed.

## Step 7: Test on other tracks

**Spielberg** (a scaled Formula 1 track, 343 m) also comes with the simulator. Set the map and a start pose on the centerline in `~/sim_ws/src/f1tenth_gym_ros/config/sim.yaml`:

```yaml
map_path: 'maps/Spielberg'
sx: 0.0
sy: 0.0
stheta: -2.88
```

Rebuild the simulator workspace (`cd ~/sim_ws && colcon build --symlink-install`), launch the simulator, then the controller with `path_file:=$HOME/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_centerline.csv`.

**Other tracks.** The [F1TENTH racetracks](https://github.com/f1tenth/f1tenth_racetracks) repository has maps and centerlines of many scaled race tracks. For any of them:

1. Pass the map with `map_path:=/absolute/path/to/<track>_map.yaml` when launching the simulator.
2. Set `sx`, `sy`, `stheta` to the first point of the centerline and its direction (the angle from the first to the second point).
3. Pass the centerline CSV to the controller with `path_file:=` (map frame, so `path_relative` stays `false`).

**Circle and figure-eight test paths.** The test paths of the car (`paths/`) need open space around the start pose, which the Levine hallways do not have. Use the empty map:

```bash
# Terminal 1
ros2 launch f1tenth_gym_ros gym_bridge_launch.py map_path:=maps/blank

# Terminal 2: the path is placed at the car's start pose (path_relative:=true)
ros2 launch tracking_ros tracking.launch.py controller:=lqg platform:=sim \
    path_file:=$HOME/f1tenth-path-tracking/paths/figure8_r1.0m.csv path_relative:=true \
    target_speed:=1.5 laps:=2
```

## Step 8: Rehearse the hardware experiments

The scripts that run the experiments on the car ([Section 5.3](05_3_experiments_results.md)) can run the same test matrix in the simulator, without prompts. With the simulator running on the empty map (Step 7):

```bash
python3 experiments/run_circle_tests.py --campaign sim_check --platform sim --yes
python3 experiments/run_figure8_tests.py --campaign sim_check --platform sim --yes
python3 experiments/comparative_results_generation.py results/sim_check
```

This checks the whole pipeline, from launching each run to the comparison tables, before the hardware session. The car is not moved between the runs; every path is placed at the car's pose when the run starts.

## Reference: architecture and launch arguments

```mermaid
flowchart LR
    gym["f1tenth_gym_ros<br/>(gym_bridge)"] -- "/ego_racecar/odom<br/>nav_msgs/Odometry" --> node["controller node<br/>lqr_node / lqg_node / pure_pursuit_node"]
    node -- "/drive<br/>AckermannDriveStamped" --> gym
    node -- "path, errors, goal marker" --> viz["Foxglove / RViz / rosbag"]
    node -- "results folder" --> files["summary.md, trajectory.png,<br/>data.csv"]
```

Parameters are loaded in three layers, each overriding the previous one: the platform file (`config/sim.yaml`), the controller file (`config/lqr.yaml`, `config/lqg.yaml` or `config/pure_pursuit.yaml`), and the launch arguments.

| Launch argument | Description | Default |
|---|---|---|
| `controller` | `lqr`, `lqg` or `pure_pursuit` | `lqr` |
| `platform` | `sim` or `car` | `sim` |
| `path_file` | CSV path file (absolute path) | empty: synthetic path from `sim.yaml` |
| `path_relative` | `true`: the path is in the car's start frame (files in `paths/`); `false`: map frame (track centerlines) | `false` |
| `target_speed` | Speed [m/s] | from `sim.yaml` (1.0) |
| `laps` | Laps of a closed path per run | `1` |
| `description` | Note saved with the results | empty |

## Troubleshooting

| Problem | Cause and fix |
|---|---|
| The controller node fails with a NumPy or SciPy import error | The virtual environment is active in the controller's terminal. Open a new terminal without it. |
| The car turns around at the start | The path runs in the opposite direction to the car's heading. Change `stheta` by 180° or reverse the path. |
| A large constant lateral error | `cg_offset` is wrong (0.17145 m for this simulator), or the path is in the wrong frame (`path_relative`). |
| The car hits a wall on the Levine map | A circle or figure-eight path does not fit in the hallway. Use the centerline, or the empty map (`map_path:=maps/blank`). |
| Nothing happens after launching the controller | The simulator is not running, or the topics differ: check `ros2 topic list`. |
| Foxglove: "Bind Error" | Another simulator is still running and holds the Foxglove port. Stop it: only one simulator can run at a time. |

---

**Previous:** [4.1 Standalone Simulation](04_1_standalone_simulation.md) · **Next:** [4.3 MATLAB Simulation](04_3_matlab_simulation.md)
