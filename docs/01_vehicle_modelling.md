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

**Contents**

- [Overview of the models](#overview-of-the-models)
- [1.1 Kinematic Bicycle Model](#11-kinematic-bicycle-model)
- [1.2 Dynamic Bicycle Model](#12-dynamic-bicycle-model)
  - [1.2.1 Linearization and Discretization](#121-linearization-and-discretization)
  - [1.2.2 Implementation and Usage](#122-implementation-and-usage)
- [1.3 F1TENTH Model Parameters](01_model_parameters.md) (separate page)
- [References](#references)

### Overview of the models

All three models are **bicycle (single-track) models**: the two front wheels are lumped into one front wheel and the two rear wheels into one rear wheel. They differ in whether tire forces are modelled and whether the equations are linearized.

| Model (file) | What it models | Pros | Cons | Used in this repository for | Literature |
|---|---|---|---|---|---|
| **Kinematic bicycle** (`kinematic_bicycle.py`) | Motion from the steering geometry alone; the wheels roll without slip. | Simple: few states and one geometric parameter (wheelbase $L$). No tire parameters to identify. Valid down to zero speed. | Ignores tire slip, mass and inertia. Overestimates how fast the car turns at high speed or high lateral acceleration. | Pure pursuit and Stanley (geometric controllers); the baseline. | Rajamani [1, Sec. 2.2]; Kong et al. [4]; Polack et al. [5] |
| **Linear dynamic bicycle** (`dynamic_bicycle.py`) | Lateral and yaw dynamics with a linear tire model, linearized at a constant forward speed $v_x$. | Linear state-space model $(A, B)$ for a given speed, so LQR and Kalman filter (LQG) design apply directly. Includes tire slip. | Valid only for small angles and slip, below the friction limit. Speed is a fixed parameter, so the model is recomputed when the speed changes. Undefined at $v_x = 0$. | Design of the LQR and LQG controllers ([Sections 2](02_problem_formulation.md) and [3](03_control_approaches.md)). | Rajamani [1, Ch. 2]; Kong et al. [4] |
| **Nonlinear dynamic bicycle** (`nonlinear_bicycle.py`) | Full planar motion: position, heading, longitudinal and lateral velocity and yaw rate, with nonlinear kinematics and saturated tire forces. | Most realistic of the three. Captures large angles and the friction limit. | Needs mass, inertia and tire parameters. Nonlinear, so not used directly for linear controller design. Inaccurate at very low speed. | The simulated car ("plant") on which all controllers are tested. | Rajamani [1, Ch. 2]; CommonRoad single-track model [3]; f1tenth_gym [2] |

In short, the controllers are **designed** on the linear dynamic model and **tested** on the nonlinear dynamic model (in simulation) and on the real car. The baseline controller, pure pursuit, is based on the kinematic model.

---

## 1.1 Kinematic Bicycle Model

The kinematic bicycle model describes the motion of the car using only its geometry [1, Sec. 2.2]. It assumes that each wheel moves in the direction it points (no tire slip), which holds at low speed and low lateral acceleration.

<p align="center">
  <img src="figures/kinematic_bicycle_model.svg" alt="Kinematic bicycle model" width="700">
</p>
<p align="center"><em>Figure 1.1: Kinematic bicycle model. ICR: instantaneous center of rotation. CG: center of gravity.</em></p>

| Symbol | Description | Unit |
|---|---|---|
| $X, Y$ | Position of the rear-axle center in the global frame | m |
| $\psi$ | Heading angle, measured counter-clockwise from the $X$ axis | rad |
| $v$ | Speed of the rear-axle center | m/s |
| $\delta$ | Front steering angle (positive = left) | rad |
| $a$ | Longitudinal acceleration | m/s² |
| $l_r, l_f$ | Distance from the CG to the rear / front axle | m |
| $L = l_f + l_r$ | Wheelbase | m |
| $R$ | Turning radius of the rear axle | m |
| $\beta$ | Sideslip angle at the CG (only for the CG reference point) | rad |

Because the wheels do not slip, the car rotates about the **instantaneous center of rotation (ICR)**: the point where the rear axle line meets the line perpendicular to the front wheel. From Figure 1.1, the rear axle moves on a circle of radius $R = L/\tan\delta$.

**Equations of motion.** The reference point is the rear-axle center, which is the `base_link` frame of the F1TENTH car:

```math
\dot X = v\cos\psi, \qquad
\dot Y = v\sin\psi, \qquad
\dot\psi = \frac{v\tan\delta}{L}, \qquad
\dot v = a
```

The heading equation follows from $\dot\psi = v/R$. Equivalently, the path curvature is $\kappa = \tan\delta / L$, so the steering angle needed to follow a path of curvature $\kappa$ is $\delta = \arctan(L\kappa)$. Pure pursuit uses this relation ([Section 3](03_control_approaches.md)).

**State-space representation.** With state $\mathbf{x} = [X, Y, \psi, v]^\top$ and input $\mathbf{u} = [\delta, a]^\top$, the model is the nonlinear state equation

```math
\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u}) =
\begin{bmatrix}
v\cos\psi \\
v\sin\psi \\
\dfrac{v\tan\delta}{L} \\
a
\end{bmatrix}.
```

Linearizing about an operating point $(\psi_0, v_0, \delta_0)$ gives $\Delta\dot{\mathbf{x}} = A \Delta\mathbf{x} + B \Delta\mathbf{u}$ with

```math
A =
\begin{bmatrix}
0 & 0 & -v_0\sin\psi_0 & \cos\psi_0 \\
0 & 0 & v_0\cos\psi_0 & \sin\psi_0 \\
0 & 0 & 0 & \dfrac{\tan\delta_0}{L} \\
0 & 0 & 0 & 0
\end{bmatrix},
\qquad
B =
\begin{bmatrix}
0 & 0 \\
0 & 0 \\
\dfrac{v_0}{L\cos^2\delta_0} & 0 \\
0 & 1
\end{bmatrix}.
```

**CG reference point (optional).** If the position of the CG is needed instead of the rear axle, the CG moves at the sideslip angle $\beta = \arctan(l_r\tan\delta / L)$ to the heading:

```math
\dot X = v\cos(\psi + \beta), \qquad
\dot Y = v\sin(\psi + \beta), \qquad
\dot\psi = \frac{v\cos\beta\tan\delta}{L}, \qquad
\dot v = a
```

where $v$ is now the speed of the CG.

**Implementation and usage.** The model is in `tracking_core/models/kinematic_bicycle.py`:

| Name | Description |
|---|---|
| `KinematicBicycleParams(wheelbase, lr, max_steer)` | Geometry of the car. `f1tenth_gym_defaults()` returns $L = 0.33$ m, $l_r = 0.17145$ m and $\delta_{\max} = 0.4189$ rad. |
| `KinematicBicycleModel(params, reference="rear")` | The model. `reference` is `"rear"` (rear axle, default) or `"cg"`. |
| `.derivatives(state, delta, a)` | Returns $\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u})$. The steering is clipped to $\pm\delta_{\max}$. |
| `.step(state, delta, a, dt)` | Integrates one time step with 4th-order Runge-Kutta. |
| `.linearize(v, delta0, psi0)` | Returns the matrices $(A, B)$ above (rear reference only). |
| `steering_from_curvature(kappa, L)`, `curvature_from_steering(delta, L)` | $\delta = \arctan(L\kappa)$ and $\kappa = \tan\delta / L$. |

Example: simulate the car for 2 s at 1 m/s with a constant steering angle, and compute the steering needed for a 1 m radius circle.

```python
import numpy as np
from tracking_core.models.kinematic_bicycle import (
    KinematicBicycleModel, KinematicBicycleParams, steering_from_curvature)

params = KinematicBicycleParams.f1tenth_gym_defaults()
model = KinematicBicycleModel(params, reference="rear")

x = np.array([0.0, 0.0, 0.0, 1.0])            # [X, Y, psi, v]
for _ in range(100):                          # 100 steps of 20 ms = 2 s
    x = model.step(x, delta=0.2, a=0.0, dt=0.02)
print(x)

delta = steering_from_curvature(1.0, params.wheelbase)   # 1 m radius: kappa = 1 1/m
A, B = model.linearize(v=1.0, delta0=delta)
```

The pure pursuit controller (`tracking_core/controllers/pure_pursuit.py`) uses `steering_from_curvature` to convert its target curvature into a steering angle.

---

## 1.2 Dynamic Bicycle Model

The dynamic bicycle model adds forces to the kinematic model. It describes the lateral and yaw motion of the car, including **tire slip**, which becomes important as the speed and lateral acceleration increase. It follows Rajamani [1, Ch. 2]. This repository uses the model in two forms:

- the **nonlinear model** (`nonlinear_bicycle.py`), which simulates the car, and
- the **linear model** (`dynamic_bicycle.py`), which is used to design the LQR and LQG controllers ([Section 1.2.1](#121-linearization-and-discretization)).

**Modelling assumptions.**

1. **Planar motion:** the car moves on a flat surface. Roll, pitch and vertical motion are neglected.
2. **Single-track:** the two front wheels are lumped into one front wheel, and the two rear wheels into one rear wheel.
3. **Front-wheel steering** with steering angle $\delta$. The rear wheels are not steered.
4. **Linear tires:** the lateral force of each tire is proportional to its slip angle. This holds for small slip angles, below the friction limit.
5. **Static axle loads:** no load transfer between the axles or between the left and right wheels.
6. **No aerodynamic drag or rolling resistance.** The motor is represented by a longitudinal acceleration input $a_x$.

<p align="center">
  <img src="figures/dynamic_bicycle_model.svg" alt="Dynamic bicycle model" width="760">
</p>
<p align="center"><em>Figure 1.2: Dynamic bicycle model. CG: center of gravity. Angles are exaggerated for clarity.</em></p>

**Notation.** Two frames are used. The **global frame** $(X, Y)$ is fixed to the ground (`odom` or `map` in ROS). The **body frame** is attached to the CG, with $x$ pointing forward and $y$ to the left (ROS REP 103). Angles, the yaw rate and the steering angle are positive counter-clockwise (to the left).

| Symbol | Description | Unit |
|---|---|---|
| $X, Y$ | Position of the CG in the global frame | m |
| $\psi$ | Heading (yaw) angle, measured counter-clockwise from the $X$ axis | rad |
| $v_x, v_y$ | Longitudinal and lateral velocity of the CG, in the body frame | m/s |
| $r = \dot\psi$ | Yaw rate | rad/s |
| $\beta = \arctan(v_y / v_x)$ | Sideslip angle of the CG | rad |
| $v_f, v_r$ | Velocity of the front / rear wheel | m/s |
| $\alpha_f, \alpha_r$ | Slip angle of the front / rear tire | rad |
| $F_{yf}, F_{yr}$ | Lateral force of the front / rear axle | N |
| $\delta$ | Front steering angle (positive = left) | rad |
| $a_x$ | Longitudinal acceleration from the motor | m/s² |
| $l_f, l_r$ | Distance from the CG to the front / rear axle | m |
| $L = l_f + l_r$ | Wheelbase | m |
| $m, I_z$ | Mass, and yaw moment of inertia about the CG | kg, kg·m² |
| $C_{\alpha f}, C_{\alpha r}$ | Cornering stiffness of **one** front / rear tire | N/rad |

**Tire slip angles and lateral forces.** The slip angle of a tire is the angle between the direction the wheel points and the direction it moves (Figure 1.2). For the front and rear tires,

```math
\alpha_f = \delta - \arctan\left(\frac{v_y + l_f r}{v_x}\right), \qquad
\alpha_r = -\arctan\left(\frac{v_y - l_r r}{v_x}\right).
```

With linear tires, each axle (two tires) produces the lateral force

```math
F_{yf} = 2 C_{\alpha f} \alpha_f, \qquad F_{yr} = 2 C_{\alpha r} \alpha_r .
```

In the nonlinear model, each force can also be limited to the friction limit $\mu F_z$ of its axle, where $F_z$ is the static axle load.

**Equations of motion.** Newton's second law in the body frame and Euler's equation for the yaw motion give

```math
\begin{aligned}
m (\dot v_x - v_y r) &= m a_x - F_{yf} \sin\delta \\
m (\dot v_y + v_x r) &= F_{yf} \cos\delta + F_{yr} \\
I_z \dot r &= l_f F_{yf} \cos\delta - l_r F_{yr}
\end{aligned}
```

The terms $v_y r$ and $v_x r$ appear because the body frame rotates with the car. The position and heading in the global frame follow from

```math
\dot X = v_x \cos\psi - v_y \sin\psi, \qquad
\dot Y = v_x \sin\psi + v_y \cos\psi, \qquad
\dot\psi = r .
```

**State-space representation.** With state $\mathbf{x} = [X, Y, \psi, v_x, v_y, r]^\top$ and input $\mathbf{u} = [\delta, a_x]^\top$, the nonlinear model is

```math
\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u}) =
\begin{bmatrix}
v_x \cos\psi - v_y \sin\psi \\
v_x \sin\psi + v_y \cos\psi \\
r \\
a_x - \dfrac{F_{yf}\sin\delta}{m} + v_y r \\
\dfrac{F_{yf}\cos\delta + F_{yr}}{m} - v_x r \\
\dfrac{l_f F_{yf}\cos\delta - l_r F_{yr}}{I_z}
\end{bmatrix},
```

where $F_{yf}$ and $F_{yr}$ depend on the state and the steering angle through the slip angles above. The slip angles divide by $v_x$, so the model is not valid near standstill.

### 1.2.1 Linearization and Discretization

The LQR and LQG controllers need a **linear, discrete-time** model. It is obtained from the nonlinear model in two steps.

**Step 1: Linearization.** Two further assumptions are made [1, Sec. 2.3]:

- **Constant longitudinal speed** $v_x$. The speed becomes a parameter of the model, and the model is recomputed when the speed changes.
- **Small angles:** $\cos\delta \approx 1$, $\sin\delta \approx 0$ and $\arctan z \approx z$.

The tire forces then become linear in the states and the input,

```math
F_{yf} = 2C_{\alpha f}\left(\delta - \frac{v_y + l_f r}{v_x}\right), \qquad
F_{yr} = -2C_{\alpha r} \frac{v_y - l_r r}{v_x},
```

and the longitudinal equation decouples from the lateral and yaw equations. With the state $\mathbf{x} = [y, \dot y, \psi, \dot\psi]^\top$ and the input $u = \delta$, where $y$ is the lateral position and $\dot y = v_y$, $\dot\psi = r$, the lateral and yaw equations become the linear state-space model

```math
\dot{\mathbf{x}} = A \mathbf{x} + B \delta ,
```

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -\dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m v_x} & 0 & -v_x - \dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{m v_x} \\
0 & 0 & 0 & 1 \\
0 & -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z v_x} & 0 & -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z v_x}
\end{bmatrix},
\qquad
B =
\begin{bmatrix}
0 \\ \dfrac{2C_{\alpha f}}{m} \\ 0 \\ \dfrac{2C_{\alpha f} l_f}{I_z}
\end{bmatrix}.
```

These are the same matrices as a Jacobian linearization of $f(\mathbf{x}, \mathbf{u})$ about straight driving ($v_y = r = \delta = 0$) at constant $v_x$. For example, with the F1TENTH parameters ([Section 1.3](01_model_parameters.md)) at $v_x = 2$ m/s:

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -26.10 & 0 & -1.69 \\
0 & 0 & 0 & 1 \\
0 & 24.85 & 0 & -56.70
\end{bmatrix},
\qquad
B =
\begin{bmatrix}
0 \\ 25.21 \\ 0 \\ 317.62
\end{bmatrix}.
```

> **For path tracking**, the controllers use the same model written in terms of the lateral and heading errors to the reference path [1, Sec. 2.5]. That **error model** is derived in [Section 2](02_problem_formulation.md); it has the same structure and is discretized in the same way.

**Open-loop behaviour.** $A$ has two eigenvalues at zero (the integrators $y$ and $\psi$) and two stable eigenvalues of the lateral and yaw motion:

| $v_x$ [m/s] | 0.5 | 1.0 | 1.5 | 2.0 | 3.0 |
|---|---|---|---|---|---|
| Eigenvalues [1/s] | −104, −227 | −53, −113 | −36, −75 | −28, −55 | −20, −35 |

The lateral and yaw motion is fast (time constants of about 4–50 ms) and stable, but the integrators make the open-loop system only marginally stable: a lateral or heading offset is never corrected without feedback. The eigenvalues grow as $1/v_x$, so the model becomes very fast at low speed and is undefined at $v_x = 0$. For this reason the controllers compute their gains with a minimum speed (`min_speed`, 0.5 m/s).

**Step 2: Discretization.** The controllers run at a fixed sample time $T_s$ (0.02 s, i.e. 50 Hz) and hold the steering command constant between samples. Under this **zero-order hold**, the exact discrete-time model is

```math
\mathbf{x}_{k+1} = A_d \mathbf{x}_k + B_d \delta_k, \qquad
A_d = e^{A T_s}, \qquad
B_d = \int_0^{T_s} e^{A s} ds \, B .
```

Both matrices are computed with one matrix exponential:

```math
\exp\left(
\begin{bmatrix} A & B \\ 0 & 0 \end{bmatrix} T_s
\right) =
\begin{bmatrix} A_d & B_d \\ 0 & I \end{bmatrix}.
```

For $v_x = 2$ m/s and $T_s = 0.02$ s:

```math
A_d =
\begin{bmatrix}
1 & 0.0155 & 0 & -0.0002 \\
0 & 0.5892 & 0 & -0.0149 \\
0 & 0.0029 & 1 & 0.0119 \\
0 & 0.2199 & 0 & 0.3184
\end{bmatrix},
\qquad
B_d =
\begin{bmatrix}
0.0038 \\ 0.3286 \\ 0.0455 \\ 3.8644
\end{bmatrix}.
```

Use the exact discretization, not the forward-Euler approximation $A_d \approx I + A T_s$. Because the model is fast at low speed, forward Euler is inaccurate at $T_s = 0.02$ s and even becomes unstable below about 1.1 m/s (at 1 m/s, $I + A T_s$ has an eigenvalue of −1.26, outside the unit circle). Because the model depends on $v_x$, the controllers recompute $A_d$ and $B_d$ at the measured speed (gain scheduling).

**Accuracy of the linear model.** The script `experiments/compare_linear_nonlinear.py` applies the same steering steps to the linear and nonlinear models at a constant 3 m/s:

<p align="center">
  <img src="figures/linear_vs_nonlinear_step.png" alt="Linear vs nonlinear model comparison" width="900">
</p>
<p align="center"><em>Figure 1.3: Steering step responses (left, middle) and steady-state response vs steering angle (right) of the linear and nonlinear dynamic bicycle models at 3 m/s.</em></p>

| Steering angle $\delta$ | Steady yaw rate, linear | Steady yaw rate, nonlinear | Difference |
|---|---|---|---|
| 0.05 rad (3°) | 0.422 rad/s | 0.422 rad/s | 0.0 % |
| 0.20 rad (11°) | 1.689 rad/s | 1.675 rad/s | 0.8 % |
| 0.36 rad (21°) | 3.040 rad/s | 2.958 rad/s | 2.8 % |

The two models agree closely for small steering angles. At larger angles, the linear model slightly overestimates the yaw rate, but the error stays below 3 % up to the steering limit. The linear model cannot represent the **friction limit**: near $\delta \approx 0.37$ rad at 3 m/s, the front tire force of the nonlinear model saturates (the kink in the right-hand plots). Keep this in mind at higher speeds and on tighter paths. To reproduce the figure:

```bash
python3 experiments/compare_linear_nonlinear.py --speed 3.0 --steps 0.05 0.3 --out docs/figures/linear_vs_nonlinear_step.png
```

### 1.2.2 Implementation and Usage

Both forms of the model share the parameter class `DynamicBicycleParams`.

| Name | File | Description |
|---|---|---|
| `DynamicBicycleParams(m, iz, lf, lr, c_af, c_ar)` | `dynamic_bicycle.py` | Vehicle parameters $m$, $I_z$, $l_f$, $l_r$, $C_{\alpha f}$, $C_{\alpha r}$ (SI units, per-tire stiffness). `f1tenth_gym_defaults()` returns the values of [Section 1.3](01_model_parameters.md). |
| `NonlinearDynamicBicycle(params, mu=None, max_steer=None)` | `nonlinear_bicycle.py` | Nonlinear model. `mu` enables the friction limit of the tire forces; `max_steer` clips the steering input. |
| `.derivatives(state, delta, ax)` | `nonlinear_bicycle.py` | Returns $\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u})$ for the state $[X, Y, \psi, v_x, v_y, r]$. |
| `.step(state, delta, ax, dt)` | `nonlinear_bicycle.py` | Integrates one time step with 4th-order Runge–Kutta, inputs held constant. The simulations use `dt = 0.001` s. |
| `DynamicBicycleModel(params)` | `dynamic_bicycle.py` | Linear model. |
| `.vehicle_frame_matrices(vx)` | `dynamic_bicycle.py` | Returns $(A, B)$ of Step 1 for the state $[y, \dot y, \psi, \dot\psi]$. |
| `.error_matrices(vx)` | `dynamic_bicycle.py` | Returns $(A, B_1, B_2)$ of the path-tracking error model ([Section 2](02_problem_formulation.md)), used by the LQR and LQG. |
| `DynamicBicycleModel.discretize(A, B, dt)` | `dynamic_bicycle.py` | Zero-order-hold discretization of Step 2. Returns $(A_d, B_d)$. `B` may have several columns. |

**Example 1: simulate the car.** Drive at 2 m/s with a constant steering angle of 0.1 rad for 2 s:

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleParams
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle

params = DynamicBicycleParams.f1tenth_gym_defaults()
car = NonlinearDynamicBicycle(params, mu=1.0489, max_steer=0.4189)

x = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0])   # [X, Y, psi, vx, vy, r]
dt = 0.001
for _ in range(2000):                           # 2000 steps of 1 ms = 2 s
    x = car.step(x, delta=0.1, ax=0.0, dt=dt)
print("yaw rate:", x[5], "rad/s")
```

**Example 2: linear model for controller design.** Linearize at 2 m/s, check the eigenvalues and discretize at 50 Hz:

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams

model = DynamicBicycleModel(DynamicBicycleParams.f1tenth_gym_defaults())
A, B = model.vehicle_frame_matrices(vx=2.0)
print(np.linalg.eigvals(A))                     # 0, 0, -27.5, -55.3

Ad, Bd = model.discretize(A, B, dt=0.02)

# Path-tracking error model used by the LQR / LQG (Section 2)
A_e, B1, B2 = model.error_matrices(vx=2.0)
Ad_e, Bd_e = model.discretize(A_e, np.hstack([B1, B2]), dt=0.02)
```

**Using your own car.** Create the parameters directly, for example `DynamicBicycleParams(m=3.9, iz=0.05, lf=0.16, lr=0.17, c_af=45.0, c_ar=50.0)`. In the ROS 2 nodes, the same parameters are set in `ros2_ws/src/tracking_ros/config/car.yaml` (real car) and `sim.yaml` (simulation). [Section 1.3](01_model_parameters.md) explains how to measure them.

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Section 2.2 (kinematic model), Chapter 2 (lateral vehicle dynamics), Chapter 3 (steady-state cornering).
2. F1TENTH Gym simulator, https://github.com/f1tenth/f1tenth_gym
3. M. Althoff, M. Koschi, and S. Manzinger, "CommonRoad: Composable benchmarks for motion planning on roads," *IEEE Intelligent Vehicles Symposium*, 2017. Vehicle models documentation: https://gitlab.lrz.de/tum-cps/commonroad-vehicle-models
4. J. Kong, M. Pfeiffer, G. Schildbach, and F. Borrelli, "Kinematic and dynamic vehicle models for autonomous driving control design," *IEEE Intelligent Vehicles Symposium (IV)*, 2015, pp. 1094–1099.
5. P. Polack, F. Altché, B. d'Andréa-Novel, and A. de La Fortelle, "The kinematic bicycle model: A consistent model for planning feasible trajectories for autonomous vehicles?," *IEEE Intelligent Vehicles Symposium (IV)*, 2017, pp. 812–818.

---

**Next:** [1.3 F1TENTH Model Parameters](01_model_parameters.md)
