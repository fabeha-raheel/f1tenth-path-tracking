# 1.2 Dynamic Bicycle Model

The dynamic bicycle model adds forces to the kinematic model. It describes the lateral and yaw motion of the car, including **tire slip**, which becomes important as the speed and lateral acceleration increase. It follows Rajamani [1, Ch. 2]. This repository uses the model in two forms:

- the **nonlinear model** (`nonlinear_bicycle.py`), with **6 states and 2 inputs**, which simulates the car (this page), and
- the **linear model** (`dynamic_bicycle.py`), with **4 states and 1 input** (the steering angle), which is used to design the LQR and LQG controllers ([Section 1.3](01_3_linearization_discretization.md)).

The controllers never use the 6-state model directly. It is the simulated car on which they are tested.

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

**From 6 states to the 4 states of the controllers.** This full model is used only as the simulated car. The LQR and LQG are designed on a reduced, linear model with 4 states and 1 input, derived in [Section 1.3](01_3_linearization_discretization.md) and [Section 2](02_problem_formulation.md):

| | Nonlinear model (this page) | Linear model (controller design) |
|---|---|---|
| States | $[X, Y, \psi, v_x, v_y, r]$ (6) | $[e_1, \dot e_1, e_2, \dot e_2]$ (4); in the vehicle frame $[y, \dot y, \psi, \dot\psi]$ |
| Inputs | $\delta$, $a_x$ (2) | $\delta$ (1); the path curvature enters as a known disturbance |
| Code | `nonlinear_bicycle.py` | `dynamic_bicycle.py` |
| Used for | Simulating the car | LQR and LQG design, Kalman filter |

The reduction follows from the assumptions of [Section 1.3](01_3_linearization_discretization.md):

- **$v_x$ and $a_x$:** the speed is assumed constant, so it becomes a parameter of the model (the model is recomputed at the measured speed), and the acceleration input $a_x$ drops out. The speed is held by a separate speed controller (the motor controller on the car).
- **$X$, $Y$, $\psi$:** for path tracking only the position and heading relative to the path matter, so they are replaced by the lateral and heading errors $e_1$ and $e_2$.
- **$v_y$ and $r$:** these lateral and yaw velocities appear in the error rates $\dot e_1$ and $\dot e_2$.

**Implementation and usage.** The nonlinear model is in `tracking_core/models/nonlinear_bicycle.py`. Its parameters are defined in `dynamic_bicycle.py`, and are shared with the linear model of [Section 1.3](01_3_linearization_discretization.md).

| Name | Description |
|---|---|
| `DynamicBicycleParams(m, iz, lf, lr, c_af, c_ar)` | Vehicle parameters $m$, $I_z$, $l_f$, $l_r$, $C_{\alpha f}$, $C_{\alpha r}$ (SI units, per-tire stiffness). `f1tenth_gym_defaults()` returns the values of [Section 1.4](01_4_model_parameters.md). |
| `NonlinearDynamicBicycle(params, mu=None, max_steer=None)` | The model. `mu` enables the friction limit of the tire forces; `max_steer` clips the steering input. |
| `.derivatives(state, delta, ax)` | Returns $\dot{\mathbf{x}} = f(\mathbf{x}, \mathbf{u})$ for the state $[X, Y, \psi, v_x, v_y, r]$. |
| `.step(state, delta, ax, dt)` | Integrates one time step with 4th-order Runge–Kutta, inputs held constant. The simulations use `dt = 0.001` s. |

Example: drive at 2 m/s with a constant steering angle of 0.1 rad for 2 s.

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

The standalone simulations of [Section 4.1](04_1_standalone_simulation.md) and [Section 4.3](04_3_matlab_simulation.md) use this model as the car.

**Using your own car.** Create the parameters directly, for example `DynamicBicycleParams(m=3.9, iz=0.05, lf=0.16, lr=0.17, c_af=45.0, c_ar=50.0)`. In the ROS 2 nodes, the same parameters are set in `ros2_ws/src/tracking_ros/config/car.yaml` (real car) and `sim.yaml` (simulation). [Section 1.4](01_4_model_parameters.md) explains how to measure them.

## References

Numbering as in the [Section 1 reference list](01_vehicle_modelling.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.
3. M. Althoff, M. Koschi, and S. Manzinger, "CommonRoad: Composable benchmarks for motion planning on roads," *IEEE Intelligent Vehicles Symposium*, 2017. Vehicle models documentation: https://gitlab.lrz.de/tum-cps/commonroad-vehicle-models

---

**Previous:** [1.1 Kinematic Bicycle Model](01_1_kinematic_bicycle_model.md) · **Next:** [1.3 Linearization and Discretization](01_3_linearization_discretization.md)
