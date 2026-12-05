# 2. Path Tracking Problem Formulation

This section defines the path-tracking problem, the reference path, the tracking errors, and the linear **error dynamics** on which the controllers of [Section 3](03_control_approaches.md) are designed. It builds on the dynamic bicycle model of [Section 1](01_vehicle_modelling.md).

**Contents**

- [2.1 Problem Statement and Objectives](#21-problem-statement-and-objectives)
- [2.2 Reference Path](#22-reference-path)
- [2.3 Tracking Errors](#23-tracking-errors)
- [2.4 Error Dynamics](#24-error-dynamics)
- [2.5 Properties of the Error Model](#25-properties-of-the-error-model)
- [2.6 Performance Metrics](#26-performance-metrics)
- [2.7 Implementation](#27-implementation)

---

## 2.1 Problem Statement and Objectives

**Problem.** Given a reference path in the plane and a desired forward speed $v_x$, compute the front steering angle $\delta$ at every control step so that the car's center of gravity (CG) follows the path.

Speed and steering are handled separately: the speed is commanded as a constant `target_speed` and regulated by the motor controller (VESC), while the path-tracking controller computes **only the steering angle**. The lateral dynamics depend on $v_x$, so the controller uses the measured speed at each step.

**Objectives.**

1. **Small lateral error:** the CG stays on the path ($e_1 \to 0$, Section 2.3), including on curves.
2. **Correct heading:** the heading error $e_2$ stays small and bounded. On curves, a small steady heading error remains because of the car's sideslip (Section 2.5); it cannot be removed by steering.
3. **Stable, well-damped convergence** from initial offsets, without oscillation.
4. **Feasible, smooth steering:** commands stay within the steering limit $|\delta| \le \delta_{\max}$ and do not chatter.
5. **Real-time operation** at 50 Hz on the car's onboard computer.
6. **Robustness** to speed changes, model-parameter errors and sensor noise.

---

## 2.2 Reference Path

The reference path is given as a list of waypoints $(x_i, y_i)$, either from a CSV file or generated (straight line, circle, figure eight). It is preprocessed once:

1. **Resampling** to uniform arc-length spacing $\Delta s = 0.05$ m.
2. **Heading** $\psi_{\text{des}}(s)$ from the tangent direction (central differences).
3. **Curvature** $\kappa(s) = d\psi_{\text{des}}/ds$ (positive for left turns), smoothed with a moving average to reduce waypoint noise. The radius of curvature is $R = 1/\kappa$.
4. **Open or closed:** a path whose last point returns to its first is treated as a loop.

At each control step, the point on the path **closest** to the CG is found by projecting the CG onto the path segments. The search is restricted to a window around the previous closest point, so the projection does not jump between branches where the path crosses itself (e.g. a figure eight). This gives the arc length $s$, the path heading $\psi_{\text{des}}$ and the curvature $\kappa$ at the car's position.

The **desired yaw rate** of a car moving along the path at speed $v_x$ is

```math
\dot\psi_{\text{des}} = \kappa\, v_x = \frac{v_x}{R}.
```

---

## 2.3 Tracking Errors

<p align="center">
  <img src="figures/tracking_errors.svg" alt="Path tracking errors" width="560">
</p>
<p align="center"><em>Figure 2.1: Lateral error e<sub>1</sub> and heading error e<sub>2</sub> with respect to the closest point on the reference path.</em></p>

Following Rajamani [1, Sec. 2.5], two errors are defined at the closest point on the path:

| Error | Definition | Sign |
|---|---|---|
| Lateral error $e_1$ | Signed distance from the path to the CG | $e_1 > 0$ when the car is **left** of the path |
| Heading error $e_2$ | $e_2 = \psi - \psi_{\text{des}}$, wrapped to $[-\pi, \pi)$ | $e_2 > 0$ when the car points **left** of the path direction |

Their rates follow from the car's velocities:

```math
\dot e_1 = v_y \cos e_2 + v_x \sin e_2 \;\approx\; v_y + v_x\, e_2,
\qquad
\dot e_2 = r - \dot\psi_{\text{des}} = r - \kappa\, v_x .
```

The controllers use the **error state**

```math
\mathbf{x} = \begin{bmatrix} e_1 & \dot e_1 & e_2 & \dot e_2 \end{bmatrix}^\top .
```

**From sensor data to errors.** The pose from odometry refers to the `base_link` frame, which on the car is at the rear axle. It is shifted to the CG, where the model is defined, using the distance `cg_offset` ($= l_r$ on the car, 0 in the simulator):

```math
x_{cg} = x + l_{\text{off}} \cos\psi, \qquad
y_{cg} = y + l_{\text{off}} \sin\psi, \qquad
v_{y,cg} = v_y + l_{\text{off}}\, r .
```

On the real car, the wheel odometry measures $v_x$ and a yaw rate $r$ derived from the steering angle, but **not** $v_y$, which is set to 0. The error rates are therefore approximate on hardware, which motivates the state estimation of the LQG controller ([Section 3.4](03_control_approaches.md#34-lqg-controller)).

---

## 2.4 Error Dynamics

Substituting the error definitions into the linear dynamic bicycle model ([Section 1.2.1](01_vehicle_modelling.md#121-linearization-and-discretization)), with constant $v_x$ and small $e_2$, gives the linear error dynamics [1, Sec. 2.5]:

```math
\dot{\mathbf{x}} = A\,\mathbf{x} + B_1\,\delta + B_2\,\dot\psi_{\text{des}}
```

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -\dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m v_x} & \dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m} & \dfrac{-2C_{\alpha f} l_f + 2C_{\alpha r} l_r}{m v_x} \\
0 & 0 & 0 & 1 \\
0 & -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z v_x} & \dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z} & -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z v_x}
\end{bmatrix}
```

```math
B_1 =
\begin{bmatrix}
0 \\ \dfrac{2C_{\alpha f}}{m} \\ 0 \\ \dfrac{2C_{\alpha f}\, l_f}{I_z}
\end{bmatrix},
\qquad
B_2 =
\begin{bmatrix}
0 \\ -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{m v_x} - v_x \\ 0 \\ -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z v_x}
\end{bmatrix}
```

- $\delta$ is the **control input**.
- $\dot\psi_{\text{des}} = \kappa v_x$ is a **known disturbance** set by the path curvature. It is zero on straight segments.

**Example** (F1TENTH parameters, [Section 1.3](01_model_parameters.md); $v_x = 2$ m/s):

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -26.10 & 52.20 & 0.31 \\
0 & 0 & 0 & 1 \\
0 & 24.85 & -49.70 & -56.70
\end{bmatrix},
\quad
B_1 =
\begin{bmatrix}
0 \\ 25.21 \\ 0 \\ 317.62
\end{bmatrix},
\quad
B_2 =
\begin{bmatrix}
0 \\ -1.69 \\ 0 \\ -56.70
\end{bmatrix}
```

**Discrete time.** With the zero-order-hold discretization of [Section 1.2.1](01_vehicle_modelling.md#121-linearization-and-discretization) at $T_s = 0.02$ s:

```math
\mathbf{x}_{k+1} = A_d\,\mathbf{x}_k + B_{1d}\,\delta_k + B_{2d}\,\dot\psi_{\text{des},k}.
```

Because $A$, $B_1$ and $B_2$ depend on $v_x$, they are recomputed at the measured speed at every step.

---

## 2.5 Properties of the Error Model

**Open-loop stability.** $A$ has two eigenvalues at zero, and two stable eigenvalues equal to those of the lateral/yaw dynamics ([Section 1.2.1](01_vehicle_modelling.md#121-linearization-and-discretization)). Without feedback, lateral and heading errors are never corrected, so feedback control is required.

**Controllability.** The pair $(A_d, B_{1d})$ is controllable (rank 4) at all tested speeds (0.5–5 m/s), so steering alone can place all four error states.

**Curvature acts as a disturbance.** On a curve, $B_2 \dot\psi_{\text{des}} \neq 0$. With state feedback alone, the errors settle at a nonzero equilibrium, i.e. the car tracks the curve with a steady **lateral offset**. A **feedforward** steering term based on $\kappa$ removes this offset ([Section 3.3.3](03_control_approaches.md#333-curvature-feedforward)).

**Steady-state heading error.** Even with $e_1 = 0$ on a curve of constant curvature, the heading error settles at

```math
e_{2,ss} = -\frac{l_r}{R} + \frac{l_f\, m\, v_x^2}{2C_{\alpha r}\, L\, R} = -\beta_{ss},
```

which is the negative of the steady-state **sideslip angle** $\beta_{ss}$ of the car at its CG. When cornering, a car's heading generally differs from its direction of motion. This error is a property of the vehicle, not of the controller, and **cannot be removed by steering**. Example: on a 1.5 m circle at 1 m/s, $e_{2,ss} = -0.10$ rad (−5.9°).

---

## 2.6 Performance Metrics

All controllers are compared with the same metrics, computed from the logged data of each run (`summary.md` in every results folder):

| Metric | Definition |
|---|---|
| RMS lateral error | $\sqrt{\frac{1}{N}\sum_k e_{1,k}^2}$ |
| Max. lateral error | $\max_k \lvert e_{1,k}\rvert$ |
| RMS / max. heading error | Same for $e_2$ (includes the unavoidable $e_{2,ss}$ on curves) |
| Steering saturation | Fraction of time with $\lvert\delta\rvert = \delta_{\max}$ |
| Speed tracking | Mean measured speed vs `target_speed` |

---

## 2.7 Implementation

| Item | File | Class / function |
|---|---|---|
| Reference path, projection, curvature | `tracking_core/planning/reference_path.py` | `ReferencePath`, `.project()` |
| Tracking errors | `tracking_core/planning/reference_path.py` | `ReferencePath.tracking_error()` → `TrackingError` |
| Error dynamics $A, B_1, B_2$ | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleModel.error_matrices(vx)` |
| Discretization | `tracking_core/models/dynamic_bicycle.py` | `DynamicBicycleModel.discretize(A, B, dt)` |
| Test paths | `tracking_core/planning/path_generators.py`, `paths/` | `straight()`, `circle()`, `figure_eight()` |

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Section 2.5 (dynamic model in terms of errors with respect to the road), Chapter 3 (lateral control).

---

**Previous:** [1. F1TENTH Vehicle Modelling](01_vehicle_modelling.md) · **Next:** [3. Path Tracking Control Approaches](03_control_approaches.md)
