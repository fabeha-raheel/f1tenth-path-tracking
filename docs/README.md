# Documentation

Documentation of the F1TENTH path-tracking control project: vehicle modelling, problem formulation, controller design, simulation and hardware testing, and results.

For installation and the commands to run the simulations and hardware tests, see the [main README](https://github.com/fabeha-raheel/f1tenth-path-tracking#readme).

## Contents

| Section | Status |
|---|---|
| [1. F1TENTH Vehicle Modelling](01_vehicle_modelling.md) | ✅ Kinematic and dynamic bicycle models |
| &nbsp;&nbsp;&nbsp;&nbsp;[1.1 Kinematic Bicycle Model](01_1_kinematic_bicycle_model.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[1.2 Dynamic Bicycle Model](01_2_dynamic_bicycle_model.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[1.3 Linearization and Discretization](01_3_linearization_discretization.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[1.4 Implemented Model Parameters](01_4_model_parameters.md) | ✅ |
| [2. Path Tracking Problem Formulation](02_problem_formulation.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[2.1 The Path Tracking Problem](02_1_path_tracking_problem.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[2.2 Error Dynamics](02_2_error_dynamics.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[2.3 Linearization and Discretization](02_3_linearization_discretization.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[2.4 Properties of the Error Model](02_4_error_model_properties.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[2.5 Performance Metrics](02_5_performance_metrics.md) | ✅ |
| [3. Path Tracking Control Approaches](03_control_approaches.md) | ✅ Pure pursuit (baseline), LQR, LQG |
| &nbsp;&nbsp;&nbsp;&nbsp;[3.1 Pure Pursuit (Baseline)](03_1_pure_pursuit.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[3.2 LQR Controller](03_2_lqr.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[3.3 LQG Controller](03_3_lqg.md) | ✅ |
| [4. Simulation Setup and Testing](04_simulation.md) | ✅ Python, ROS 2 and MATLAB simulation |
| &nbsp;&nbsp;&nbsp;&nbsp;[4.1 Standalone Simulation](04_1_standalone_simulation.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[4.2 ROS 2 Simulation](04_2_ros2_simulation.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[4.3 MATLAB Simulation](04_3_matlab_simulation.md) | ✅ |
| [5. Hardware Testing and Experimentation](05_hardware.md) | ✅ LQR and LQG on the car |
| &nbsp;&nbsp;&nbsp;&nbsp;[5.1 Platform Setup](05_1_platform_setup.md) | ✅ (photos to be added) |
| &nbsp;&nbsp;&nbsp;&nbsp;[5.2 Motor Testing and Calibration](05_2_motor_testing_calibration.md) | ✅ |
| &nbsp;&nbsp;&nbsp;&nbsp;[5.3 Hardware Experiments and Results](05_3_experiments_results.md) | ✅ (pure pursuit results pending) |
| &nbsp;&nbsp;&nbsp;&nbsp;[5.4 Hardware Issues and Challenges](05_4_hardware_issues.md) | ✅ |
| 6. Results and Discussion | ⏳ Planned |
| 7. Hardware-related Challenges, Tips & Lessons Learned | ✅ In [Section 5.4](05_4_hardware_issues.md) |

## Notation and conventions

- Coordinate frames follow ROS REP 103: $x$ forward, $y$ left, $z$ up; angles are positive counter-clockwise.
- A positive steering angle $\delta$ turns the car to the left.
- SI units throughout (m, s, rad, kg, N).

Figures are in [`figures/`](figures/). Equations are written in LaTeX and rendered by GitHub.
