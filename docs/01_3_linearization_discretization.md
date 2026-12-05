# 1.3 Linearization and Discretization

The LQR and LQG controllers need a **linear, discrete-time** model. This page derives it from the nonlinear dynamic bicycle model of [Section 1.2](01_2_dynamic_bicycle_model.md) in two steps: linearization, then discretization.

**Step 1: Linearization.** In addition to the assumptions of [Section 1.2](01_2_dynamic_bicycle_model.md), two further assumptions are made [1, Sec. 2.3]:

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

These are the same matrices as a Jacobian linearization of $f(\mathbf{x}, \mathbf{u})$ about straight driving ($v_y = r = \delta = 0$) at constant $v_x$. For example, with the F1TENTH parameters ([Section 1.4](01_4_model_parameters.md)) at $v_x = 2$ m/s:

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

**Implementation and usage.** The linear model is in `tracking_core/models/dynamic_bicycle.py`, and uses the same `DynamicBicycleParams` as the nonlinear model ([Section 1.2](01_2_dynamic_bicycle_model.md)).

| Name | Description |
|---|---|
| `DynamicBicycleModel(params)` | The linear model. |
| `.vehicle_frame_matrices(vx)` | Returns $(A, B)$ of Step 1 for the state $[y, \dot y, \psi, \dot\psi]$. Raises an error if `vx <= 0`. |
| `.error_matrices(vx)` | Returns $(A, B_1, B_2)$ of the path-tracking error model ([Section 2](02_problem_formulation.md)), used by the LQR and LQG. |
| `DynamicBicycleModel.discretize(A, B, dt)` | Zero-order-hold discretization of Step 2. Returns $(A_d, B_d)$. `B` may have several columns. |

Example: linearize at 2 m/s, check the eigenvalues and discretize at 50 Hz.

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

The LQR controller (`tracking_core/controllers/lqr.py`) repeats these steps at every control step, at the measured speed.

## References

Numbering as in the [Section 1 reference list](01_vehicle_modelling.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [1.2 Dynamic Bicycle Model](01_2_dynamic_bicycle_model.md) · **Next:** [1.4 Implemented Model Parameters](01_4_model_parameters.md)
