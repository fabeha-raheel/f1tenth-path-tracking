# 1. F1TENTH Vehicle Modelling

A vehicle model predicts how the car moves for a given steering angle and speed. The path-tracking controllers in this repository are designed with these models, and the simulator uses them to test the controllers before they run on the car.

All vehicle models are in the `tracking_core/models/` package:

```text
tracking_core/models/
├── kinematic_bicycle.py   # kinematic bicycle model (geometry only, no tire forces)
├── dynamic_bicycle.py     # linear dynamic bicycle model (Rajamani), used to design LQR and LQG
└── nonlinear_bicycle.py   # nonlinear dynamic bicycle model, used as the simulated "plant"
```

The package is plain Python with NumPy and SciPy only. It does not depend on ROS 2, so the models can be imported in scripts, notebooks and unit tests.

## Contents

Section 1 is split into the following pages:

- **[1. F1TENTH Vehicle Modelling](01_vehicle_modelling.md)** (this page): the `models` package and an overview of the three models.
    - **[1.1 Kinematic Bicycle Model](01_1_kinematic_bicycle_model.md)**: the geometric model used by pure pursuit. Diagram, equations of motion, state-space form and usage.
    - **[1.2 Dynamic Bicycle Model](01_2_dynamic_bicycle_model.md)**: the model with tire forces, used to simulate the car. Assumptions, tire forces, equations of motion, state-space form and usage.
    - **[1.3 Linearization and Discretization](01_3_linearization_discretization.md)**: the linear, discrete-time model used to design the LQR and LQG controllers.
    - **[1.4 Implemented Model Parameters](01_4_model_parameters.md)**: parameter values of the F1TENTH car, derived quantities, and how to measure the parameters of your own car.

If you are new to vehicle modelling, read the pages in this order.

## Overview of the models

All three models are **bicycle (single-track) models**: the two front wheels are lumped into one front wheel and the two rear wheels into one rear wheel. They differ in whether tire forces are modelled and whether the equations are linearized.

| Model (file) | What it models | Pros | Cons | Used in this repository for | Literature |
|---|---|---|---|---|---|
| **Kinematic bicycle** (`kinematic_bicycle.py`), [Section 1.1](01_1_kinematic_bicycle_model.md) | Motion from the steering geometry alone; the wheels roll without slip. | Simple: few states and one geometric parameter (wheelbase $L$). No tire parameters to identify. Valid down to zero speed. | Ignores tire slip, mass and inertia. Overestimates how fast the car turns at high speed or high lateral acceleration. | Pure pursuit and Stanley (geometric controllers); the baseline. | Rajamani [1, Sec. 2.2]; Kong et al. [4]; Polack et al. [5] |
| **Linear dynamic bicycle** (`dynamic_bicycle.py`), [Section 1.3](01_3_linearization_discretization.md) | Lateral and yaw dynamics with a linear tire model, linearized at a constant forward speed $v_x$. | Linear state-space model $(A, B)$ for a given speed, so LQR and Kalman filter (LQG) design apply directly. Includes tire slip. | Valid only for small angles and slip, below the friction limit. Speed is a fixed parameter, so the model is recomputed when the speed changes. Undefined at $v_x = 0$. | Design of the LQR and LQG controllers ([Sections 2](02_problem_formulation.md) and [3](03_control_approaches.md)). | Rajamani [1, Ch. 2]; Kong et al. [4] |
| **Nonlinear dynamic bicycle** (`nonlinear_bicycle.py`), [Section 1.2](01_2_dynamic_bicycle_model.md) | Full planar motion: position, heading, longitudinal and lateral velocity and yaw rate, with nonlinear kinematics and saturated tire forces. | Most realistic of the three. Captures large angles and the friction limit. | Needs mass, inertia and tire parameters. Nonlinear, so not used directly for linear controller design. Inaccurate at very low speed. | The simulated car ("plant") on which all controllers are tested. | Rajamani [1, Ch. 2]; CommonRoad single-track model [3]; f1tenth_gym [2] |

In short, the controllers are **designed** on the linear dynamic model and **tested** on the nonlinear dynamic model (in simulation) and on the real car. The baseline controller, pure pursuit, is based on the kinematic model.

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Section 2.2 (kinematic model), Chapter 2 (lateral vehicle dynamics), Chapter 3 (steady-state cornering).
2. F1TENTH Gym simulator, https://github.com/f1tenth/f1tenth_gym
3. M. Althoff, M. Koschi, and S. Manzinger, "CommonRoad: Composable benchmarks for motion planning on roads," *IEEE Intelligent Vehicles Symposium*, 2017. Vehicle models documentation: https://gitlab.lrz.de/tum-cps/commonroad-vehicle-models
4. J. Kong, M. Pfeiffer, G. Schildbach, and F. Borrelli, "Kinematic and dynamic vehicle models for autonomous driving control design," *IEEE Intelligent Vehicles Symposium (IV)*, 2015, pp. 1094–1099.
5. P. Polack, F. Altché, B. d'Andréa-Novel, and A. de La Fortelle, "The kinematic bicycle model: A consistent model for planning feasible trajectories for autonomous vehicles?," *IEEE Intelligent Vehicles Symposium (IV)*, 2017, pp. 812–818.

---

**Previous:** [Documentation home](README.md) · **Next:** [1.1 Kinematic Bicycle Model](01_1_kinematic_bicycle_model.md)
