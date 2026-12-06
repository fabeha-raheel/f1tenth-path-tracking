# 1.1 Kinematic Bicycle Model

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

## References

Numbering as in the [Section 1 reference list](01_vehicle_modelling.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [1. F1TENTH Vehicle Modelling](01_vehicle_modelling.md) · **Next:** [1.2 Dynamic Bicycle Model](01_2_dynamic_bicycle_model.md)
