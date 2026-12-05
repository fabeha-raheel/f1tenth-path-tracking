# 2.2 Error Dynamics

The controllers need a model that predicts how the tracking errors $e_1$ and $e_2$ ([Section 2.1](02_1_path_tracking_problem.md)) respond to the steering angle. This page derives that **error model** from the nonlinear dynamic bicycle model of [Section 1.2](01_2_dynamic_bicycle_model.md), following Rajamani [1, Sec. 2.5]. The result is still nonlinear; it is linearized in [Section 2.3](02_3_linearization_discretization.md).

**Assumption.** The longitudinal speed $v_x$ is constant ($\dot v_x = 0$). The speed is held by the motor controller, and the path-tracking controller only steers.

**Step 1: Start from the vehicle model.** From [Section 1.2](01_2_dynamic_bicycle_model.md), the lateral and yaw motion of the car is

```math
\dot v_y = \frac{F_{yf}\cos\delta + F_{yr}}{m} - v_x r, \qquad
\dot r = \frac{l_f F_{yf}\cos\delta - l_r F_{yr}}{I_z},
```

with the tire forces $F_{yf} = 2C_{\alpha f}\alpha_f$, $F_{yr} = 2C_{\alpha r}\alpha_r$ and the slip angles

```math
\alpha_f = \delta - \arctan\left(\frac{v_y + l_f r}{v_x}\right), \qquad
\alpha_r = -\arctan\left(\frac{v_y - l_r r}{v_x}\right).
```

**Step 2: Rates of the errors.** Split the velocity of the CG into the components along and across the path at the closest point. The car's heading differs from the path direction by $e_2$, so the velocity across the path, which is the rate of the lateral error, is

```math
\dot e_1 = v_x \sin e_2 + v_y \cos e_2 .
```

The heading error $e_2 = \psi - \psi_{\text{des}}$ changes at

```math
\dot e_2 = r - \dot\psi_{\text{des}}, \qquad \dot\psi_{\text{des}} = \kappa \dot s,
```

where $\dot s$ is the speed at which the closest point moves along the path. For small errors, $\dot s \approx v_x$, so $\dot\psi_{\text{des}} \approx \kappa v_x$. The desired yaw rate $\dot\psi_{\text{des}}$ is set by the path: it is an input to the error model that the controller cannot change.

**Step 3: Choose the error state.** Following Rajamani, the state is the two errors and their rates:

```math
\mathbf{x} = \begin{bmatrix} e_1 & \dot e_1 & e_2 & \dot e_2 \end{bmatrix}^\top .
```

The vehicle velocities $v_y$ and $r$ can be written in terms of this state by solving Step 2 for them:

```math
r = \dot e_2 + \dot\psi_{\text{des}}, \qquad
v_y = \frac{\dot e_1 - v_x \sin e_2}{\cos e_2}.
```

**Step 4: Lateral acceleration $\ddot e_1$.** Differentiate $\dot e_1$ with constant $v_x$:

```math
\ddot e_1 = \dot v_y \cos e_2 - v_y \dot e_2 \sin e_2 + v_x \dot e_2 \cos e_2
= (\dot v_y + v_x \dot e_2)\cos e_2 - v_y \dot e_2 \sin e_2 .
```

Substitute $\dot v_y$ from Step 1 and $r = \dot e_2 + \dot\psi_{\text{des}}$. The terms $-v_x r + v_x \dot e_2$ combine to $-v_x \dot\psi_{\text{des}}$:

```math
\ddot e_1 = \left(\frac{F_{yf}\cos\delta + F_{yr}}{m} - v_x \dot\psi_{\text{des}}\right)\cos e_2 - v_y \dot e_2 \sin e_2 .
```

**Step 5: Heading acceleration $\ddot e_2$.** Differentiate $\dot e_2 = r - \dot\psi_{\text{des}}$ and substitute $\dot r$ from Step 1:

```math
\ddot e_2 = \frac{l_f F_{yf}\cos\delta - l_r F_{yr}}{I_z} - \ddot\psi_{\text{des}} .
```

**Step 6: Tire forces in error coordinates.** Substituting $v_y$ and $r$ from Step 3 into the slip angles expresses the tire forces in terms of the error state, $\delta$ and $\dot\psi_{\text{des}}$:

```math
\alpha_f = \delta - \arctan\left(\frac{v_y + l_f (\dot e_2 + \dot\psi_{\text{des}})}{v_x}\right), \qquad
\alpha_r = -\arctan\left(\frac{v_y - l_r (\dot e_2 + \dot\psi_{\text{des}})}{v_x}\right),
```

with $v_y = (\dot e_1 - v_x \sin e_2)/\cos e_2$.

**Result: the nonlinear error model.** Steps 2–6 give the complete error dynamics

```math
\frac{d}{dt}
\begin{bmatrix} e_1 \\ \dot e_1 \\ e_2 \\ \dot e_2 \end{bmatrix}
=
\begin{bmatrix}
\dot e_1 \\
\left(\dfrac{F_{yf}\cos\delta + F_{yr}}{m} - v_x \dot\psi_{\text{des}}\right)\cos e_2 - v_y \dot e_2 \sin e_2 \\
\dot e_2 \\
\dfrac{l_f F_{yf}\cos\delta - l_r F_{yr}}{I_z} - \ddot\psi_{\text{des}}
\end{bmatrix},
```

with $F_{yf}$ and $F_{yr}$ from Step 6. It has

- one **control input**: the steering angle $\delta$;
- one **known disturbance**: the desired yaw rate $\dot\psi_{\text{des}} = \kappa v_x$ (and its derivative $\ddot\psi_{\text{des}}$, which is zero on paths of constant curvature).

On a straight path with zero errors, all terms are zero: the car stays on the path with $\delta = 0$. On a curve, a nonzero steering angle is needed to balance $\dot\psi_{\text{des}}$ ([Section 2.4](02_4_error_model_properties.md)).

**Implementation and usage.** The code does not integrate this error model directly. In simulation, the nonlinear **vehicle** model is integrated ([Section 1.2](01_2_dynamic_bicycle_model.md)) and the errors are computed from the car's state at every step with `ReferencePath.tracking_error()`. This is equivalent, and it also includes the effects this derivation neglects (for example a varying speed). `tracking_error()` computes

| Quantity | Computed as |
|---|---|
| $e_1$ | Signed distance from the closest point to the CG |
| $\dot e_1$ | $v_x \sin e_2 + v_y \cos e_2$ (Step 2) |
| $e_2$ | $\psi - \psi_{\text{des}}$, wrapped to $[-\pi, \pi)$ |
| $\dot e_2$ | $r - \kappa v_x$ (Step 2, with $\dot s \approx v_x$) |

Example: simulate the car for 3 s on a 1 m circle with a constant steering angle, and log the errors.

```python
import numpy as np
from tracking_core.models.dynamic_bicycle import DynamicBicycleParams
from tracking_core.models.nonlinear_bicycle import NonlinearDynamicBicycle
from tracking_core.planning.path_generators import circle
from tracking_core.planning.reference_path import ReferencePath

car = NonlinearDynamicBicycle(DynamicBicycleParams.f1tenth_gym_defaults(), mu=1.0489)
path = ReferencePath(*circle(radius=1.0)[:2], closed=True)

state = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0])     # [X, Y, psi, vx, vy, r]
for k in range(3000):                                # 1 ms steps
    state = car.step(state, delta=0.30, ax=0.0, dt=0.001)
    X, Y, psi, vx, vy, r = state
    err = path.tracking_error(X, Y, psi, vx, vy, r)
print(err.as_array())                                # [e1, e1_dot, e2, e2_dot] after 3 s
```

With a fixed steering angle the car drifts off the path; the controllers of [Section 3](03_control_approaches.md) close the loop by computing $\delta$ from these errors. The full closed-loop simulation is `experiments/sim_path_tracking.py` ([Section 4.1](04_1_standalone_simulation.md)).

## References

Numbering as in the [Section 2 reference list](02_problem_formulation.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [2.1 The Path Tracking Problem](02_1_path_tracking_problem.md) · **Next:** [2.3 Linearization and Discretization](02_3_linearization_discretization.md)
