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
  - [1.2.1 Assumptions](#121-assumptions)
  - [1.2.2 Coordinate Frames, States and Inputs](#122-coordinate-frames-states-and-inputs)
  - [1.2.3 Tire Slip Angles and Lateral Tire Forces](#123-tire-slip-angles-and-lateral-tire-forces)
  - [1.2.4 Nonlinear Equations of Motion](#124-nonlinear-equations-of-motion)
  - [1.2.5 Linearization](#125-linearization)
  - [1.2.6 Discretization](#126-discretization)
  - [1.2.7 Model Properties](#127-model-properties)
  - [1.2.8 Validation: Linear vs Nonlinear Model](#128-validation-linear-vs-nonlinear-model)
- [1.3 F1TENTH Model Parameters](#13-f1tenth-model-parameters)
- [1.4 Implementation](#14-implementation)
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

The dynamic bicycle (single-track) model follows Rajamani [1, Ch. 2]. It captures the lateral and yaw dynamics of the car, including tire slip, which become important as speed and lateral acceleration increase.

### 1.2.1 Assumptions

1. **Planar motion:** the car moves on a flat surface; roll, pitch and vertical dynamics are neglected.
2. **Single-track (bicycle) representation:** the two front wheels are lumped into one front wheel at the front axle, and the two rear wheels into one rear wheel at the rear axle.
3. **Front-wheel steering** with steering angle $\delta$; the rear wheels are not steered.
4. **Linear tire model:** the lateral force of each tire is proportional to its slip angle (valid for small slip angles, well below the friction limit).
5. **Static axle loads:** no load transfer between the axles or between the left and right wheels.
6. **No aerodynamic drag or rolling resistance;** the drivetrain is represented by a longitudinal acceleration input $a_x$.

The **linear** model additionally assumes:

7. **Constant longitudinal velocity** $v_x$ (the model is linear for a fixed $v_x$ and is re-evaluated when $v_x$ changes).
8. **Small angles:** small steering angle $\delta$ and small slip angles, so that $\cos\delta \approx 1$, $\sin\delta \approx 0$ and $\arctan(z) \approx z$.

### 1.2.2 Coordinate Frames, States and Inputs

<p align="center">
  <img src="figures/dynamic_bicycle_model.svg" alt="Dynamic bicycle model" width="760">
</p>
<p align="center"><em>Figure 1.2: Dynamic bicycle model. CG: center of gravity. Angles are exaggerated for clarity.</em></p>

Two frames are used:

- **Global (inertial) frame** $(X, Y)$: fixed to the ground (`odom` or `map` in ROS).
- **Body frame** attached to the CG: $x$ points forward along the car's longitudinal axis, $y$ points to the left.

| Symbol | Description | Unit |
|---|---|---|
| $X, Y$ | Position of the CG in the global frame | m |
| $\psi$ | Heading (yaw) angle, measured counter-clockwise from the $X$ axis | rad |
| $v_x, v_y$ | Longitudinal and lateral velocity of the CG, in the body frame | m/s |
| $r = \dot\psi$ | Yaw rate | rad/s |
| $\beta = \arctan(v_y / v_x)$ | Vehicle side-slip angle at the CG | rad |
| $\delta$ | Front steering angle (positive = left) | rad |
| $a_x$ | Longitudinal acceleration from the drivetrain | m/s² |
| $l_f, l_r$ | Distance from the CG to the front / rear axle | m |
| $L = l_f + l_r$ | Wheelbase | m |
| $m, I_z$ | Mass and yaw moment of inertia about the CG | kg, kg·m² |
| $C_{\alpha f}, C_{\alpha r}$ | Cornering stiffness of **one** front / rear tire | N/rad |

**Sign conventions** (ROS REP 103): $x$ forward, $y$ left, $z$ up; angles and yaw rate are positive counter-clockwise; a positive steering angle turns the car to the left.

### 1.2.3 Tire Slip Angles and Lateral Tire Forces

The **slip angle** of a tire is the angle between the direction the wheel is pointing and the direction its contact point is moving. The velocity angles of the front and rear axles are

```math
\theta_{Vf} = \arctan\left(\frac{v_y + l_f\, r}{v_x}\right), \qquad
\theta_{Vr} = \arctan\left(\frac{v_y - l_r\, r}{v_x}\right),
```

and the slip angles are

```math
\alpha_f = \delta - \theta_{Vf}, \qquad \alpha_r = -\theta_{Vr}.
```

With the linear tire model, the lateral force on each axle (two tires) is

```math
F_{yf} = 2\, C_{\alpha f}\, \alpha_f, \qquad F_{yr} = 2\, C_{\alpha r}\, \alpha_r .
```

The factor 2 accounts for the two tires on each axle, following Rajamani's convention in which $C_{\alpha f}$ and $C_{\alpha r}$ are **per-tire** cornering stiffnesses.

**Friction limit (nonlinear model only).** The linear tire model is only valid well below the friction limit. In the nonlinear simulation model, each axle force can optionally be saturated at the maximum friction force for its static load:

```math
|F_{yf}| \le \mu\, m g\, \frac{l_r}{L}, \qquad |F_{yr}| \le \mu\, m g\, \frac{l_f}{L}.
```

### 1.2.4 Nonlinear Equations of Motion

Applying Newton's second law in the body frame (which rotates with yaw rate $r$) and Euler's equation for the yaw motion gives

```math
\begin{aligned}
m\,(\dot v_x - v_y\, r) &= m\, a_x - F_{yf} \sin\delta \\
m\,(\dot v_y + v_x\, r) &= F_{yf} \cos\delta + F_{yr} \\
I_z\, \dot r &= l_f\, F_{yf} \cos\delta - l_r\, F_{yr}
\end{aligned}
```

The terms $v_y r$ and $v_x r$ are the centripetal terms that appear because the body frame rotates. The global position and heading follow from the kinematics

```math
\begin{aligned}
\dot X &= v_x \cos\psi - v_y \sin\psi \\
\dot Y &= v_x \sin\psi + v_y \cos\psi \\
\dot\psi &= r
\end{aligned}
```

**State-space form.** With the state $\mathbf{x} = [X, Y, \psi, v_x, v_y, r]^\top$ and the input $\mathbf{u} = [\delta, a_x]^\top$, the nonlinear model is

```math
\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u}) =
\begin{bmatrix}
v_x \cos\psi - v_y \sin\psi \\
v_x \sin\psi + v_y \cos\psi \\
r \\
a_x - \dfrac{F_{yf}\sin\delta}{m} + v_y\, r \\
\dfrac{F_{yf}\cos\delta + F_{yr}}{m} - v_x\, r \\
\dfrac{l_f\, F_{yf}\cos\delta - l_r\, F_{yr}}{I_z}
\end{bmatrix},
```

with $F_{yf}$ and $F_{yr}$ from Section 1.2.3.

**How the nonlinear model is implemented** (`NonlinearDynamicBicycle`):

- `derivatives(state, delta, ax)` evaluates $f(\mathbf{x}, \mathbf{u})$ exactly as above.
- `step(state, delta, ax, dt)` integrates the model over one time step with the classical 4th-order Runge–Kutta method, holding the inputs constant during the step. The simulations use a step of 1 ms, while the controller runs at 50 Hz.
- The steering input can be limited to $\pm\delta_{\max}$, and the tire forces can be saturated with the friction coefficient $\mu$.
- In the slip-angle formulas, $v_x$ is bounded below by 0.1 m/s to avoid dividing by zero; the model is not meant for standstill.

### 1.2.5 Linearization

For controller design, the model is linearized following Rajamani [1, Sec. 2.3]. The longitudinal speed is treated as a constant parameter $v_x$, and the small-angle assumptions (8) are applied:

```math
\cos\delta \approx 1, \qquad \sin\delta \approx 0, \qquad
\theta_{Vf} \approx \frac{v_y + l_f\, r}{v_x}, \qquad
\theta_{Vr} \approx \frac{v_y - l_r\, r}{v_x}.
```

The tire forces then become linear in the states and the input:

```math
F_{yf} = 2C_{\alpha f}\left(\delta - \frac{v_y + l_f\, r}{v_x}\right), \qquad
F_{yr} = -2C_{\alpha r}\,\frac{v_y - l_r\, r}{v_x}.
```

Substituting these into the lateral and yaw equations of Section 1.2.4 gives

```math
\begin{aligned}
\dot v_y &= -\frac{2C_{\alpha f} + 2C_{\alpha r}}{m\, v_x}\, v_y
+ \left(-v_x - \frac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{m\, v_x}\right) r
+ \frac{2C_{\alpha f}}{m}\,\delta \\
\dot r &= -\frac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z\, v_x}\, v_y
- \frac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z\, v_x}\, r
+ \frac{2C_{\alpha f}\, l_f}{I_z}\,\delta
\end{aligned}
```

The longitudinal equation decouples: to first order, $F_{yf}\sin\delta$ and $v_y r$ are products of small quantities, so $v_x$ is unaffected by the lateral motion and can be treated as a constant parameter.

**Linear state-space model.** Following Rajamani, the state is $\mathbf{x} = [y, \dot y, \psi, \dot\psi]^\top$, where $\dot y = v_y$ is the lateral velocity and $\dot\psi = r$ the yaw rate. Here $y$ is the lateral position in a frame aligned with the car's initial heading, which is only meaningful while $\psi$ stays small. The input is the steering angle $u = \delta$:

```math
\dot{\mathbf{x}} = A\,\mathbf{x} + B\,\delta ,
```

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -\dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m\, v_x} & 0 & -v_x - \dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{m\, v_x} \\
0 & 0 & 0 & 1 \\
0 & -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z\, v_x} & 0 & -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z\, v_x}
\end{bmatrix}
```

```math
B =
\begin{bmatrix}
0 \\ \dfrac{2C_{\alpha f}}{m} \\ 0 \\ \dfrac{2C_{\alpha f}\, l_f}{I_z}
\end{bmatrix}.
```

**Relation to Jacobian linearization.** The same matrices are obtained by Jacobian linearization of the nonlinear model about the straight-driving equilibrium $v_y = r = \delta = 0$ at constant speed $v_x$:

```math
A_{\text{lat}} = \left.\frac{\partial f_{\text{lat}}}{\partial (v_y, r)}\right|_{\text{eq}}, \qquad
B_{\text{lat}} = \left.\frac{\partial f_{\text{lat}}}{\partial \delta}\right|_{\text{eq}},
```

where $f_{\text{lat}}$ are the $\dot v_y$ and $\dot r$ rows of $f$. The model is therefore exact to first order around straight driving, and its accuracy decreases with larger steering angles and lateral accelerations (Section 1.2.8).

**Example** (F1TENTH parameters, $v_x = 2$ m/s):

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -26.10 & 0 & -1.69 \\
0 & 0 & 0 & 1 \\
0 & 24.85 & 0 & -56.70
\end{bmatrix}
```

```math
B =
\begin{bmatrix}
0 \\ 25.21 \\ 0 \\ 317.62
\end{bmatrix}.
```

> **Path-tracking error model.** For path tracking, the same equations are rewritten in terms of the lateral and heading errors with respect to the reference path (Rajamani [1, Sec. 2.5]). That model, used by the controllers, is derived in [Section 2](02_problem_formulation.md).

### 1.2.6 Discretization

The controllers run in discrete time with sample time $T_s$ (default $T_s = 0.02$ s, i.e. 50 Hz). The continuous model is discretized **exactly** under a zero-order hold (the input is held constant between samples):

```math
\mathbf{x}_{k+1} = A_d\, \mathbf{x}_k + B_d\, \delta_k, \qquad
A_d = e^{A T_s}, \qquad
B_d = \int_0^{T_s} e^{A s}\, ds \; B .
```

Both matrices are computed with a single matrix exponential of an augmented matrix:

```math
\exp\!\left(
\begin{bmatrix} A & B \\ 0 & 0 \end{bmatrix} T_s
\right) =
\begin{bmatrix} A_d & B_d \\ 0 & I \end{bmatrix}.
```

This is implemented in `DynamicBicycleModel.discretize(A, B, dt)` and gives the same result as SciPy's `cont2discrete(..., method="zoh")`. Because the model depends on $v_x$, the discrete matrices are recomputed at the current speed at every controller step (gain scheduling).

**Example** ($v_x = 2$ m/s, $T_s = 0.02$ s):

```math
A_d =
\begin{bmatrix}
1 & 0.0155 & 0 & -0.0002 \\
0 & 0.5892 & 0 & -0.0149 \\
0 & 0.0029 & 1 & 0.0119 \\
0 & 0.2199 & 0 & 0.3184
\end{bmatrix}
```

```math
B_d =
\begin{bmatrix}
0.0038 \\ 0.3286 \\ 0.0455 \\ 3.8644
\end{bmatrix}.
```

Exact discretization matters here: the fastest lateral mode has a time constant of a few milliseconds at low speed (Section 1.2.7), so a simple forward-Euler approximation $A_d \approx I + A T_s$ would be inaccurate, and even unstable, at $T_s = 0.02$ s.

### 1.2.7 Model Properties

**Open-loop eigenvalues.** The matrix $A$ has two eigenvalues at zero (the integrators $y$ and $\psi$) and two eigenvalues of the lateral/yaw subsystem $(v_y, r)$:

| $v_x$ [m/s] | Lateral/yaw eigenvalues [1/s] | Character |
|---|---|---|
| 0.5 | −103.8, −227.4 | Real, very fast |
| 1.0 | −52.5, −113.1 | Real |
| 2.0 | −27.5, −55.3 | Real |
| 3.0 | −20.0, −35.2 | Real |
| 5.0 | −16.6 ± 3.3j | Complex, well damped |
| 7.0 | −11.8 ± 5.5j | Complex, less damped |

Observations:

- The lateral/yaw dynamics are **stable** at all speeds, but the open-loop system is only **marginally stable** because of the two integrators: without feedback, a lateral or heading offset is never corrected.
- The eigenvalues scale roughly with $1/v_x$. At low speed the model becomes very fast (stiff), and as $v_x \to 0$ the model is undefined. The controller therefore uses a minimum speed (`min_speed`, default 0.5 m/s) when computing its gain.
- Above about 4 m/s the lateral/yaw mode becomes oscillatory, and its damping decreases as the speed increases.

**Steady-state cornering and understeer.** For steady cornering on a circle of radius $R$ with lateral acceleration $a_y = v_x^2/R$, the model gives the required steering angle [1, Ch. 3]

```math
\delta_{ss} = \frac{L}{R} + K_v\, a_y, \qquad
K_v = \frac{m\, l_r}{2C_{\alpha f}\, L} - \frac{m\, l_f}{2C_{\alpha r}\, L}.
```

With the F1TENTH parameters, $K_v = 0.0028$ rad/(m/s²) > 0, so the car is slightly **understeering**: it needs a little more steering than the purely geometric (kinematic) value $L/R$ as the lateral acceleration grows. The characteristic speed, at which the required steering is twice the geometric value, is $v_{ch} = \sqrt{L/K_v} \approx 10.9$ m/s. That is far above the test speeds, so at 1–3 m/s the car behaves almost kinematically. For example, on a 1.5 m circle at 1 m/s, $\delta_{ss} = 0.220 + 0.002 = 0.222$ rad.

**Minimum turning radius.** The steering limit $\delta_{\max}$ limits the tightest circle the car can follow. At low speed, the radius of the circle traced by the CG is approximately

```math
R_{\min} \approx \sqrt{\left(\frac{L}{\tan\delta_{\max}}\right)^2 + l_r^2},
```

which gives 0.89 m for $\delta_{\max} = 0.36$ rad (car configuration) and 0.76 m for $\delta_{\max} = 0.4189$ rad (simulator limit).

**Range of validity.** The linear model is accurate for small steering angles and lateral accelerations well below the friction limit $\mu g \approx 10.3$ m/s², and for speeds above about 0.5 m/s.

### 1.2.8 Validation: Linear vs Nonlinear Model

To check the linearization, the same steering step is applied to the linear model and to the nonlinear model at a constant $v_x = 3$ m/s. In the nonlinear model, $v_x$ is held constant by cancelling its longitudinal dynamics. The script is `experiments/compare_linear_nonlinear.py`.

<p align="center">
  <img src="figures/linear_vs_nonlinear_step.png" alt="Linear vs nonlinear model comparison" width="900">
</p>
<p align="center"><em>Figure 1.3: Steering step responses (left, middle) and steady-state response vs steering angle (right) of the linear and nonlinear dynamic bicycle models at 3 m/s.</em></p>

| Steering angle $\delta$ | Steady yaw rate, linear | Steady yaw rate, nonlinear | Difference | Lateral acceleration |
|---|---|---|---|---|
| 0.05 rad (3°) | 0.422 rad/s | 0.422 rad/s | 0.0 % | 1.3 m/s² |
| 0.10 rad (6°) | 0.844 rad/s | 0.843 rad/s | 0.2 % | 2.5 m/s² |
| 0.20 rad (11°) | 1.689 rad/s | 1.675 rad/s | 0.8 % | 5.0 m/s² |
| 0.30 rad (17°) | 2.533 rad/s | 2.487 rad/s | 1.9 % | 7.5 m/s² |
| 0.36 rad (21°) | 3.040 rad/s | 2.958 rad/s | 2.8 % | 8.9 m/s² |

- For small steering angles, the two models are practically identical, both in the transient and in steady state.
- For larger steering angles, the linear model slightly overestimates the yaw rate and lateral velocity, because the small-angle approximations ($\cos\delta \approx 1$, $\arctan z \approx z$) overestimate the effective front tire force. Even at the car's steering limit (0.36 rad), the yaw-rate error is below 3 %.
- Near $\delta \approx 0.37$ rad, the front tire force of the nonlinear model reaches its friction limit $\mu F_{zf}$ (kink in the right-hand plots). The linear model cannot capture this saturation; it is the main effect to keep in mind at higher speeds and tighter paths.

To reproduce the figure:

```bash
python3 experiments/compare_linear_nonlinear.py --speed 3.0 --steps 0.05 0.3 --out docs/figures/linear_vs_nonlinear_step.png
```

---

## 1.3 F1TENTH Model Parameters

The parameters are those of the vehicle model in the `f1tenth_gym` simulator [2], which describes a 1/10-scale F1TENTH car. The same values are used for the real car until they are identified on the hardware.

**Parameters used** (`DynamicBicycleParams.f1tenth_gym_defaults()`; also in `config/sim.yaml` and `config/car.yaml`):

| Parameter | Symbol | Value | Unit | Source |
|---|---|---|---|---|
| Mass | $m$ | 3.74 | kg | f1tenth_gym |
| Yaw moment of inertia | $I_z$ | 0.04712 | kg·m² | f1tenth_gym |
| CG to front axle | $l_f$ | 0.15875 | m | f1tenth_gym |
| CG to rear axle | $l_r$ | 0.17145 | m | f1tenth_gym |
| Wheelbase | $L$ | 0.3302 | m | $l_f + l_r$ |
| Friction coefficient | $\mu$ | 1.0489 | – | f1tenth_gym |
| Normalized front cornering stiffness | $C_{Sf}$ | 4.718 | 1/rad | f1tenth_gym |
| Normalized rear cornering stiffness | $C_{Sr}$ | 5.4562 | 1/rad | f1tenth_gym |
| Front cornering stiffness (per tire) | $C_{\alpha f}$ | 47.14 | N/rad | derived (below) |
| Rear cornering stiffness (per tire) | $C_{\alpha r}$ | 50.47 | N/rad | derived (below) |
| Steering limit | $\delta_{\max}$ | 0.4189 (sim), 0.36 (car) | rad | f1tenth_gym / car config |
| Gravity | $g$ | 9.81 | m/s² | – |

**Derived quantities:**

| Quantity | Expression | Value |
|---|---|---|
| Static front axle load | $F_{zf} = m g l_r / L$ | 19.05 N |
| Static rear axle load | $F_{zr} = m g l_f / L$ | 17.64 N |
| Front axle cornering stiffness | $2C_{\alpha f}$ | 94.27 N/rad |
| Rear axle cornering stiffness | $2C_{\alpha r}$ | 100.95 N/rad |
| Max. front / rear lateral force | $\mu F_{zf}$, $\mu F_{zr}$ | 19.98 N, 18.50 N |
| Understeer gradient | $K_v$ | 0.0028 rad/(m/s²) |
| Characteristic speed | $\sqrt{L/K_v}$ | 10.9 m/s |
| Max. lateral acceleration | $\mu g$ | 10.3 m/s² |

**Conversion of the cornering stiffness.** `f1tenth_gym` uses the single-track model of the CommonRoad vehicle models [3], in which the cornering stiffness is normalized by the axle load: the lateral force of the front axle is $F_{yf} = \mu C_{Sf} F_{zf} \alpha_f$. Matching this to Rajamani's $F_{yf} = 2C_{\alpha f} \alpha_f$ gives the per-tire stiffnesses

```math
C_{\alpha f} = \frac{\mu\, C_{Sf}\, m g\, l_r}{2L}, \qquad
C_{\alpha r} = \frac{\mu\, C_{Sr}\, m g\, l_f}{2L}.
```

**Parameters for the real car.** The values above describe the simulated car. For the real car they should be identified and updated in `config/car.yaml` (used by all controllers):

| Parameter | Suggested method |
|---|---|
| $m$ | Weigh the car with the battery installed. |
| $l_f, l_r$ | Weigh each axle (two scales): $l_r = L F_{zf} / (m g)$, $l_f = L - l_r$. |
| $L$ | Measure between the axle centres. |
| $\delta_{\max}$ | Drive a slow full-lock circle and measure its diameter $D$: $\delta_{\max} = \arctan\big(L / (D/2)\big)$. |
| $I_z$ | Bifilar (two-wire) pendulum test, or estimate from the mass distribution. |
| $C_{\alpha f}, C_{\alpha r}$ | Steady-state cornering tests (measured yaw rate vs steering at several speeds), or system identification from logged data. |

---

## 1.4 Implementation

| Item | File | Class / function |
|---|---|---|
| Kinematic model | `tracking_core/models/kinematic_bicycle.py` | `KinematicBicycleModel`, `steering_from_curvature()` |
| Parameters | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleParams`, `f1tenth_gym_defaults()` |
| Linear model (vehicle frame) | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleModel.vehicle_frame_matrices(vx)` |
| Linear path-error model ([Section 2](02_problem_formulation.md)) | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleModel.error_matrices(vx)` |
| Zero-order-hold discretization | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleModel.discretize(A, B, dt)` |
| Nonlinear model | `tracking_core/models/nonlinear_bicycle.py` | `NonlinearDynamicBicycle.derivatives()`, `.step()` (RK4) |
| Linear vs nonlinear comparison | `experiments/compare_linear_nonlinear.py` | – |

Example usage:

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle

params = DynamicBicycleParams.f1tenth_gym_defaults()

# Linear model at 2 m/s, discretized at 50 Hz
model = DynamicBicycleModel(params)
A, B = model.vehicle_frame_matrices(vx=2.0)
Ad, Bd = model.discretize(A, B, dt=0.02)

# Nonlinear model: one 1 ms step with 0.1 rad steering and no acceleration
plant = NonlinearDynamicBicycle(params, mu=1.0489, max_steer=0.4189)
x = np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0])   # [X, Y, psi, vx, vy, r]
x = plant.step(x, delta=0.1, ax=0.0, dt=0.001)
```

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Section 2.2 (kinematic model), Chapter 2 (lateral vehicle dynamics), Chapter 3 (steady-state cornering).
2. F1TENTH Gym simulator, https://github.com/f1tenth/f1tenth_gym
3. M. Althoff, M. Koschi, and S. Manzinger, "CommonRoad: Composable benchmarks for motion planning on roads," *IEEE Intelligent Vehicles Symposium*, 2017. Vehicle models documentation: https://gitlab.lrz.de/tum-cps/commonroad-vehicle-models
4. J. Kong, M. Pfeiffer, G. Schildbach, and F. Borrelli, "Kinematic and dynamic vehicle models for autonomous driving control design," *IEEE Intelligent Vehicles Symposium (IV)*, 2015, pp. 1094–1099.
5. P. Polack, F. Altché, B. d'Andréa-Novel, and A. de La Fortelle, "The kinematic bicycle model: A consistent model for planning feasible trajectories for autonomous vehicles?," *IEEE Intelligent Vehicles Symposium (IV)*, 2017, pp. 812–818.

---

**Next:** [2. Path Tracking Problem Formulation](02_problem_formulation.md)
