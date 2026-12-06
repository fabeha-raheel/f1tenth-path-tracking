# 2.4 Properties of the Error Model

This page summarizes the properties of the linear error model of [Section 2.3](02_3_linearization_discretization.md),

```math
\dot{\mathbf{x}} = A \mathbf{x} + B_1 \delta + B_2 \dot\psi_{\text{des}}, \qquad
\mathbf{x} = \begin{bmatrix} e_1 & \dot e_1 & e_2 & \dot e_2 \end{bmatrix}^\top ,
```

that matter when designing a controller for it.

**1. No restoring force on the lateral error.** The first column of $A$ is zero: $e_1$ does not appear in any equation. A car with a lateral offset is in equilibrium as long as it drives parallel to the path, so it has no natural tendency to return to the path. The lateral error can only be removed by feedback.

**2. Open-loop eigenvalues.** $A$ has two eigenvalues at zero (from $e_1$ and $e_2$) and the two stable eigenvalues of the car's lateral and yaw motion, the same as in [Section 1.3](01_3_linearization_discretization.md):

| $v_x$ [m/s] | 0.5 | 1.0 | 1.5 | 2.0 | 3.0 |
|---|---|---|---|---|---|
| Eigenvalues [1/s] | 0, 0, −104, −227 | 0, 0, −53, −113 | 0, 0, −36, −75 | 0, 0, −28, −55 | 0, 0, −20, −35 |

The open-loop system is therefore only marginally stable, and the stable eigenvalues become faster as the speed decreases.

**3. Controllability.** The controllability matrix of $(A_d, B_{1d})$,

```math
\mathcal{C} = \begin{bmatrix} B_{1d} & A_d B_{1d} & A_d^2 B_{1d} & A_d^3 B_{1d} \end{bmatrix},
```

has full rank 4 at all speeds from 0.5 to 5 m/s. The steering angle alone can therefore drive all four error states, and a stabilizing state-feedback gain (such as the LQR gain) exists.

**4. Curvature acts as a disturbance.** On a curve, the term $B_2 \dot\psi_{\text{des}} = B_2 \kappa v_x$ is nonzero. It pushes the car off the path, and pure state feedback $\delta = -K\mathbf{x}$ settles with a constant lateral error. The controllers add a **feedforward** steering term computed from the curvature to remove it ([Section 3.2](03_2_lqr.md)).

**5. Steady-state cornering.** On a curve of constant radius $R$ at constant speed, the errors settle ($\dot e_1 = \dot e_2 = 0$, so $\ddot e_1 = \ddot e_2 = 0$). Rows 2 and 4 of the model then give two equations in two unknowns, $e_2$ and $\delta$ ($e_1$ does not appear, property 1):

```math
0 = a_{23} e_2 + b_{1,2} \delta + b_{2,2} \dot\psi_{\text{des}}, \qquad
0 = a_{43} e_2 + b_{1,4} \delta + b_{2,4} \dot\psi_{\text{des}} .
```

Solving them gives the steady-state steering angle and heading error, which do not depend on the controller:

```math
\delta_{ss} = \frac{L}{R} + K_v a_y, \qquad
e_{2,ss} = -\frac{l_r}{R} + \frac{l_f m v_x^2}{2C_{\alpha r} L R} = -\beta_{ss},
```

with the lateral acceleration $a_y = v_x^2/R$ and the understeer gradient $K_v$ of [Section 1.4](01_4_model_parameters.md#steady-state-cornering-and-understeer).

- $\delta_{ss}$ is the kinematic steering angle $L/R$ plus a small correction for tire slip.
- $e_{2,ss}$ is the negative of the car's sideslip angle $\beta_{ss}$: while cornering, the car points slightly inwards of its direction of motion. This heading error is a property of the vehicle and **cannot be removed by steering**. It appears in the measured RMS heading error on every curved path.

For the 1 m test circle:

| $v_x$ | $\delta_{ss}$ | $e_{2,ss}$ |
|---|---|---|
| 1.0 m/s | 0.333 rad | −0.154 rad (−8.8°) |
| 1.5 m/s | 0.336 rad | −0.131 rad (−7.5°) |
| 2.0 m/s | 0.341 rad | −0.100 rad (−5.7°) |

The required steering is close to the car's 0.36 rad limit ([Section 1.4](01_4_model_parameters.md#minimum-turning-radius)). On the car, the measured steady steering matched $\delta_{ss}$ to within 0.01 rad. The measured heading error, however, stayed near the kinematic value $-l_r/R$ = −0.171 rad at all speeds ([Section 5.3](05_3_experiments_results.md#e-steady-state-cornering-model-vs-measurement)).

**6. Speed dependence.** $A$, $B_1$ and $B_2$ depend on $v_x$, and several entries scale with $1/v_x$. The controllers recompute the model and gain at the measured speed at every step (gain scheduling), with a minimum speed `min_speed` = 0.5 m/s. The model is not valid at standstill.

**7. Validity.** The model is linear only for small errors, small steering angles and small slip angles (Section 2.3, Step 1). Start the car close to the path and aligned with it. Large initial errors, or paths that need steering near the friction limit, are outside its range ([Section 1.3](01_3_linearization_discretization.md)).

**Implementation and usage.** These properties can be checked with `DynamicBicycleModel` ([Section 2.3](02_3_linearization_discretization.md)). `LQRController.design(vx)` in `tracking_core/controllers/lqr.py` also returns all design matrices at a speed, together with the closed-loop eigenvalues.

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams

model = DynamicBicycleModel(DynamicBicycleParams.f1tenth_gym_defaults())
vx, R = 1.0, 1.0
A, B1, B2 = model.error_matrices(vx)

# 2. Open-loop eigenvalues
print(np.linalg.eigvals(A))                      # 0, 0, -52.5, -113.1

# 3. Controllability of the discrete model
Ad, B1d = model.discretize(A, B1, dt=0.02)
ctrb = np.hstack([np.linalg.matrix_power(Ad, i) @ B1d for i in range(4)])
print(np.linalg.matrix_rank(ctrb))               # 4

# 5. Steady-state steering and heading error on a circle of radius R
M = np.array([[A[1, 2], B1[1, 0]], [A[3, 2], B1[3, 0]]])
e2_ss, delta_ss = np.linalg.solve(M, -np.array([B2[1, 0], B2[3, 0]]) * vx / R)
print(delta_ss, e2_ss)                           # 0.333 rad, -0.154 rad
```

## References

Numbering as in the [Section 2 reference list](02_problem_formulation.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [2.3 Linearization and Discretization](02_3_linearization_discretization.md) · **Next:** [2.5 Performance Metrics](02_5_performance_metrics.md)
