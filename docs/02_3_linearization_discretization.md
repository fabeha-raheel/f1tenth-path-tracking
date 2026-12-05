# 2.3 Linearization and Discretization

The error model of [Section 2.2](02_2_error_dynamics.md) is nonlinear. The LQR and LQG controllers need a **linear, discrete-time** model. This page linearizes the error model, discretizes it, and lists the properties that matter for controller design. The steps are the same as for the vehicle model in [Section 1.3](01_3_linearization_discretization.md).

**Step 1: Small-error assumptions.** Near the path, the errors, the steering angle and the slip angles are small [1, Sec. 2.5]:

- $\cos e_2 \approx 1$, $\sin e_2 \approx e_2$, and the product $v_y \dot e_2 \sin e_2$ is neglected (it is of second order);
- $\cos\delta \approx 1$ and $\arctan z \approx z$ in the slip angles;
- constant curvature and speed, so $\ddot\psi_{\text{des}} = 0$ and $\dot\psi_{\text{des}} = \kappa v_x$.

The relations of Step 3 in Section 2.2 then become

```math
v_y = \dot e_1 - v_x e_2, \qquad r = \dot e_2 + \dot\psi_{\text{des}} .
```

**Step 2: Linear tire forces.** Substituting these into the linearized slip angles gives tire forces that are linear in the error state, $\delta$ and $\dot\psi_{\text{des}}$:

```math
\begin{aligned}
F_{yf} &= 2C_{\alpha f}\left(\delta - \frac{v_y + l_f r}{v_x}\right)
= 2C_{\alpha f}\left(\delta - \frac{\dot e_1}{v_x} + e_2 - \frac{l_f \dot e_2}{v_x} - \frac{l_f \dot\psi_{\text{des}}}{v_x}\right) \\
F_{yr} &= -2C_{\alpha r}\,\frac{v_y - l_r r}{v_x}
= 2C_{\alpha r}\left(-\frac{\dot e_1}{v_x} + e_2 + \frac{l_r \dot e_2}{v_x} + \frac{l_r \dot\psi_{\text{des}}}{v_x}\right)
\end{aligned}
```

**Step 3: Substitute into the error equations.** With the assumptions of Step 1, the error model of Section 2.2 reduces to

```math
m \ddot e_1 = F_{yf} + F_{yr} - m v_x \dot\psi_{\text{des}}, \qquad
I_z \ddot e_2 = l_f F_{yf} - l_r F_{yr} .
```

Inserting the forces of Step 2 and collecting the terms in $\dot e_1$, $e_2$, $\dot e_2$, $\delta$ and $\dot\psi_{\text{des}}$:

```math
\begin{aligned}
m \ddot e_1 &= -\frac{2C_{\alpha f} + 2C_{\alpha r}}{v_x}\dot e_1
+ (2C_{\alpha f} + 2C_{\alpha r}) e_2
+ \frac{-2C_{\alpha f} l_f + 2C_{\alpha r} l_r}{v_x}\dot e_2
+ 2C_{\alpha f}\delta
+ \left(\frac{-2C_{\alpha f} l_f + 2C_{\alpha r} l_r}{v_x} - m v_x\right)\dot\psi_{\text{des}} \\
I_z \ddot e_2 &= -\frac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{v_x}\dot e_1
+ (2C_{\alpha f} l_f - 2C_{\alpha r} l_r) e_2
- \frac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{v_x}\dot e_2
+ 2C_{\alpha f} l_f \delta
- \frac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{v_x}\dot\psi_{\text{des}}
\end{aligned}
```

**Step 4: Linear state-space model.** Dividing by $m$ and $I_z$ and adding $\frac{d}{dt}e_1 = \dot e_1$ and $\frac{d}{dt}e_2 = \dot e_2$ gives

```math
\dot{\mathbf{x}} = A \mathbf{x} + B_1 \delta + B_2 \dot\psi_{\text{des}},
```

```math
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -\dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m v_x} & \dfrac{2C_{\alpha f} + 2C_{\alpha r}}{m} & \dfrac{-2C_{\alpha f} l_f + 2C_{\alpha r} l_r}{m v_x} \\
0 & 0 & 0 & 1 \\
0 & -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z v_x} & \dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{I_z} & -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z v_x}
\end{bmatrix},
```

```math
B_1 =
\begin{bmatrix}
0 \\ \dfrac{2C_{\alpha f}}{m} \\ 0 \\ \dfrac{2C_{\alpha f} l_f}{I_z}
\end{bmatrix},
\qquad
B_2 =
\begin{bmatrix}
0 \\ -\dfrac{2C_{\alpha f} l_f - 2C_{\alpha r} l_r}{m v_x} - v_x \\ 0 \\ -\dfrac{2C_{\alpha f} l_f^2 + 2C_{\alpha r} l_r^2}{I_z v_x}
\end{bmatrix}.
```

$\delta$ is the control input; $\dot\psi_{\text{des}} = \kappa v_x$ is a known disturbance, zero on straight segments. With the F1TENTH parameters ([Section 1.4](01_4_model_parameters.md)) at $v_x = 2$ m/s:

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
\end{bmatrix}.
```

**Step 5: Discretization.** The controllers run at $T_s = 0.02$ s and hold $\delta$ constant between samples. The zero-order-hold discretization of [Section 1.3](01_3_linearization_discretization.md) is applied to both inputs together, $[B_1 \; B_2]$:

```math
\mathbf{x}_{k+1} = A_d \mathbf{x}_k + B_{1d} \delta_k + B_{2d} \dot\psi_{\text{des},k}, \qquad
A_d = e^{A T_s}, \qquad
\begin{bmatrix} B_{1d} & B_{2d} \end{bmatrix} = \int_0^{T_s} e^{A s} ds \begin{bmatrix} B_1 & B_2 \end{bmatrix}.
```

At $v_x = 2$ m/s:

```math
A_d =
\begin{bmatrix}
1 & 0.0156 & 0.0088 & 0.0001 \\
0 & 0.5951 & 0.8098 & 0.0089 \\
0 & 0.0029 & 0.9941 & 0.0119 \\
0 & 0.2199 & -0.4399 & 0.3184
\end{bmatrix},
\quad
B_{1d} =
\begin{bmatrix}
0.0044 \\ 0.4197 \\ 0.0455 \\ 3.8644
\end{bmatrix},
\quad
B_{2d} =
\begin{bmatrix}
-0.0003 \\ -0.0311 \\ -0.0081 \\ -0.6816
\end{bmatrix}.
```

The matrices depend on $v_x$, so the controllers recompute them at the measured speed at every step (with a minimum of `min_speed` = 0.5 m/s).

**Properties of the linear error model.**

- **Open-loop behaviour.** $A$ has two eigenvalues at zero and the two stable eigenvalues of the lateral and yaw motion ([Section 1.3](01_3_linearization_discretization.md)). Without feedback the errors are never corrected.
- **Controllability.** $(A_d, B_{1d})$ has full rank 4 at all speeds from 0.5 to 5 m/s: the steering angle alone can drive all four error states.
- **Curvature is a disturbance.** On a curve, $B_2 \dot\psi_{\text{des}} \neq 0$. With state feedback alone, the car settles with a constant lateral offset. A curvature **feedforward** term removes it ([Section 3.3.3](03_control_approaches.md#333-curvature-feedforward)).
- **Steady-state heading error.** On a curve of radius $R$, even with $e_1 = 0$, the heading error settles at

    ```math
    e_{2,ss} = -\frac{l_r}{R} + \frac{l_f m v_x^2}{2C_{\alpha r} L R} = -\beta_{ss},
    ```

    the negative of the car's steady sideslip angle at the CG. While cornering, the car points slightly inwards of its direction of motion. This is a property of the vehicle and cannot be removed by steering. Example: on a 1 m circle at 1 m/s, $e_{2,ss} = -0.15$ rad (−8.8°).

**Implementation and usage.** The linear error model is implemented in `tracking_core/models/dynamic_bicycle.py`:

| Name | Description |
|---|---|
| `DynamicBicycleModel(params).error_matrices(vx)` | Returns $(A, B_1, B_2)$ of Step 4 at speed `vx`. |
| `DynamicBicycleModel.discretize(A, B, dt)` | Zero-order-hold discretization of Step 5. Pass `np.hstack([B1, B2])` to discretize both inputs at once. |

The LQR (`tracking_core/controllers/lqr.py`) calls both at every control step, at the measured speed, and computes its gain from $(A_d, B_{1d})$. The LQG uses the same model in its Kalman filter.

Example: build the discrete error model at 2 m/s and check its controllability.

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams

model = DynamicBicycleModel(DynamicBicycleParams.f1tenth_gym_defaults())
A, B1, B2 = model.error_matrices(vx=2.0)
Ad, Bd = model.discretize(A, np.hstack([B1, B2]), dt=0.02)
B1d, B2d = Bd[:, :1], Bd[:, 1:]

ctrb = np.hstack([np.linalg.matrix_power(Ad, i) @ B1d for i in range(4)])
print(np.linalg.matrix_rank(ctrb))       # 4: controllable

# One prediction step: error state, steering and desired yaw rate (1 m circle at 2 m/s)
x = np.array([0.1, 0.0, 0.0, 0.0])       # [e1, e1_dot, e2, e2_dot]
x_next = Ad @ x + B1d[:, 0] * 0.2 + B2d[:, 0] * (1.0 * 2.0)
```

## References

Numbering as in the [Section 2 reference list](02_problem_formulation.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [2.2 Error Dynamics](02_2_error_dynamics.md) · **Next:** [3. Path Tracking Control Approaches](03_control_approaches.md)
