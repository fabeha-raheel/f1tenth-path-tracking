# 4. Simulation Setup and Testing

Every controller is tested in simulation before it runs on the car. This section describes the three simulation tools in this repository: what each one tests, how to set it up, and how to use it.

| Tool | Plant ("the car") | What it tests | Language |
|---|---|---|---|
| **[4.1 Standalone simulation](04_1_standalone_simulation.md)** | Nonlinear dynamic bicycle model ([Section 1.2](01_2_dynamic_bicycle_model.md)) | The models and the controller algorithms: fast, repeatable, no ROS 2 needed | Python (`experiments/`) |
| **[4.2 ROS 2 simulation](04_2_ros2_simulation.md)** | F1TENTH Gym simulator (`f1tenth_gym_ros`) | The complete ROS 2 nodes, with the same topics, launch files and results as on the car, on F1TENTH tracks such as Levine | ROS 2 Jazzy |
| **[4.3 MATLAB simulation](04_3_matlab_simulation.md)** | Nonlinear dynamic bicycle model, re-implemented in MATLAB | Linear analysis (poles, gains, stability margins) and a nonlinear simulation study of the three controllers | MATLAB |

## Contents

- **[4. Simulation Setup and Testing](04_simulation.md)** (this page): overview of the simulation tools.
    - **[4.1 Standalone Simulation](04_1_standalone_simulation.md)**: verify the vehicle models and the controllers in Python.
    - **[4.2 ROS 2 Simulation](04_2_ros2_simulation.md)**: install the F1TENTH simulator step by step and test the controller nodes on the Levine track.
    - **[4.3 MATLAB Simulation](04_3_matlab_simulation.md)**: analyse the error model, the LQR and the LQG, and simulate them on the nonlinear model.

## Which tool to use

Use the tools in this order. Each one adds effects that the previous one leaves out:

1. **Standalone (Python):** check that a model or controller change works, and tune the controller. A run takes a few seconds.
2. **MATLAB:** analyse the linear design (poles, gains, margins) and produce the figures and tables for a report.
3. **ROS 2:** check the full software (topics, frames, timing, run logic) before a hardware session. The simulator has its own vehicle model, independent of this repository.

All three use the same vehicle parameters ([Section 1.4](01_4_model_parameters.md)), the same controller settings ([Section 3](03_control_approaches.md)) and the same metrics ([Section 2.5](02_5_performance_metrics.md)). Their results can therefore be compared directly.

**What simulation does not show.** None of the simulators models the steering servo delay, the motor's speed control, floor slip, or the car's real tire properties. They show how the controllers behave when the model is (almost) right. The hardware tests in [Section 5](05_hardware.md) show the rest.

## References

1. F1TENTH Gym ROS 2 bridge, `dev-jazzy` branch, https://github.com/f1tenth/f1tenth_gym_ros/tree/dev-jazzy
2. F1TENTH Gym simulator, https://github.com/f1tenth/f1tenth_gym
3. ROS 2 Jazzy installation, https://docs.ros.org/en/jazzy/Installation.html
4. F1TENTH racetracks (maps and centerlines of scaled race tracks), https://github.com/f1tenth/f1tenth_racetracks
5. MathWorks, Control System Toolbox documentation (`ss`, `c2d`, `dlqr`, `ctrb`, `obsv`), https://www.mathworks.com/help/control/

---

**Previous:** [3.3 LQG Controller](03_3_lqg.md) · **Next:** [4.1 Standalone Simulation](04_1_standalone_simulation.md)
