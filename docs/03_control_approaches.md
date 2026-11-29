# 3. Path Tracking Control Approaches

This section presents the path-tracking controllers. All of them solve the problem of [Section 2](02_problem_formulation.md): compute the steering angle $\delta$ from the tracking errors so that the car follows the reference path.

**Contents**

- [3.0 Common Structure](#30-common-structure)
- [3.1 LQR Controller](#31-lqr-controller)
  - [3.1.1 Control Law](#311-control-law)
  - [3.1.2 Optimal Feedback Gain](#312-optimal-feedback-gain)
  - [3.1.3 Curvature Feedforward](#313-curvature-feedforward)
  - [3.1.4 Gain Scheduling and Steering Limits](#314-gain-scheduling-and-steering-limits)
  - [3.1.5 Tuning and Closed-Loop Properties](#315-tuning-and-closed-loop-properties)
  - [3.1.6 Algorithm and Implementation](#316-algorithm-and-implementation)
  - [3.1.7 Limitations](#317-limitations)
- [3.2 LQG Controller](#32-lqg-controller)
- [3.3 MPC Controller](#33-mpc-controller)
- [3.4 MPPI Controller](#34-mppi-controller)

---

## 3.0 Common Structure

| Controller | Idea | Model | Status |
|---|---|---|---|
| **LQR** | Optimal linear state feedback + curvature feedforward | Linear error model | ✅ Implemented |
| **LQG** | LQR + Kalman filter to estimate the error state from noisy, partial measurements | Linear error model | ⏳ Planned |
| **MPC** | Optimizes the steering over a prediction horizon, with steering constraints | Linear error model | ⏳ Planned |
| **MPPI** | Sampling-based optimization over many simulated trajectories | Nonlinear model | ⏳ Planned |

All controllers share the same structure:

- **Inputs** at each step: the error state $\mathbf{x} = [e_1,\ \dot e_1,\ e_2,\ \dot e_2]^\top$, the path curvature $\kappa$ and the measured speed $v_x$ ([Section 2.3](02_problem_formulation.md#23-tracking-errors)).
- **Output:** the steering angle $\delta$, limited to $\pm\delta_{\max}$.
- **Speed:** a constant `target_speed`, regulated by the motor controller (VESC).
- **Rate:** 50 Hz ($T_s = 0.02$ s).

The core algorithms are in `tracking_core/controllers/` (ROS-independent) and are run on the car and in the simulator by ROS 2 nodes in `ros2_ws/src/tracking_ros/`.

---

## 3.1 LQR Controller

The Linear Quadratic Regulator (LQR) computes the state-feedback gain that minimizes a quadratic cost on the tracking errors and the steering effort. It is combined with a curvature **feedforward** term following Rajamani [1, Ch. 3].

### 3.1.1 Control Law

```math
\delta_k = \operatorname{sat}\Big( -K(v_x)\,\mathbf{x}_k + \delta_{ff}(v_x, \kappa_k) \Big),
\qquad
\operatorname{sat}(\delta) = \min\!\big(\max(\delta, -\delta_{\max}),\ \delta_{\max}\big)
```

- $-K\mathbf{x}$: **feedback**, which drives the errors to zero (Section 3.1.2).
- $\delta_{ff}$: **feedforward**, which supplies the steering needed for the curvature of the path (Section 3.1.3).
- $\operatorname{sat}$: limits the command to the steering range (Section 3.1.4).

### 3.1.2 Optimal Feedback Gain

The gain $K = [k_1,\ k_2,\ k_3,\ k_4]$ minimizes the infinite-horizon discrete-time cost

```math
J = \sum_{k=0}^{\infty} \left( \mathbf{x}_k^\top Q\, \mathbf{x}_k + R\, \delta_k^2 \right)
```

subject to the discretized error dynamics $\mathbf{x}_{k+1} = A_d \mathbf{x}_k + B_{1d}\,\delta_k$ ([Section 2.4](02_problem_formulation.md#24-error-dynamics)). The curvature term $B_{2d}\dot\psi_{\text{des}}$ is handled by the feedforward and is not part of this design.

- $Q = \operatorname{diag}(q_1, q_2, q_3, q_4) \succeq 0$ weights the four error states.
- $R > 0$ weights the steering effort.

The optimal gain is

```math
K = \left(R + B_{1d}^\top P\, B_{1d}\right)^{-1} B_{1d}^\top P\, A_d ,
```

where $P = P^\top \succ 0$ is the solution of the **discrete algebraic Riccati equation** (DARE):

```math
P = A_d^\top P A_d - A_d^\top P B_{1d} \left(R + B_{1d}^\top P B_{1d}\right)^{-1} B_{1d}^\top P A_d + Q .
```

A unique stabilizing solution exists because $(A_d, B_{1d})$ is controllable ([Section 2.5](02_problem_formulation.md#25-properties-of-the-error-model)) and $(A_d, Q^{1/2})$ is observable for the chosen $Q$: $e_1$ and $e_2$ are weighted, and their rates are observable through the dynamics. The closed loop $A_d - B_{1d}K$ is then asymptotically stable. The DARE is solved with `scipy.linalg.solve_discrete_are`.

### 3.1.3 Curvature Feedforward

On a curve, the disturbance $B_2\dot\psi_{\text{des}}$ makes state feedback alone settle with a nonzero lateral error. To remove it, a feedforward term is added. In steady state on a path of constant curvature $\kappa = 1/R$, set $\dot{\mathbf{x}} = 0$ in the closed-loop error dynamics with $\delta = -K\mathbf{x} + \delta_{ff}$, and choose $\delta_{ff}$ so that $e_{1,ss} = 0$. This gives Rajamani's feedforward [1, Ch. 3], written here with $\kappa$ so that straight paths ($\kappa = 0$) need no special case:

```math
\delta_{ff} = \frac{m\, v_x^2\, \kappa}{L}\left( \frac{l_r}{2C_{\alpha f}} - \frac{l_f}{2C_{\alpha r}} + \frac{l_f}{2C_{\alpha r}}\, k_3 \right) + L\kappa - l_r \kappa\, k_3 .
```

With this term:

- the steady-state **lateral error is zero**;
- the steady-state **heading error** is $e_{2,ss} = -\beta_{ss}$ ([Section 2.5](02_problem_formulation.md#25-properties-of-the-error-model)), independent of $K$;
- the **total** steady steering, $\delta_{ss} = \delta_{ff} - k_3 e_{2,ss} = L\kappa + K_v a_y$, equals the steering needed for steady cornering ([Section 1.2.7](01_vehicle_modelling.md#127-model-properties)). Part of it comes from the feedback through $k_3 e_{2,ss}$.

Example ($R = 1.5$ m, $v_x = 1$ m/s, default weights): $\delta_{ff} = 0.092$ rad, $-k_3 e_{2,ss} = 0.130$ rad, total $\delta_{ss} = 0.222$ rad.

The zero-order-hold discretization preserves the equilibria of the continuous model, so the same feedforward is exact for the discrete controller.

**Effect** (simulation, nonlinear model, figure eight with $R = 1.5$ m at 2 m/s): RMS lateral error **1.0 mm with feedforward**, **45 mm without**.

### 3.1.4 Gain Scheduling and Steering Limits

- **Gain scheduling.** $A_d$ and $B_{1d}$ depend on $v_x$, so $K$ is recomputed from the DARE at the measured speed at every step. A full controller step (discretization, DARE and feedforward) takes about 0.6 ms on a desktop CPU, so even if it runs several times slower on the car's onboard computer it fits easily in the 20 ms control period.
- **Low speed.** The model is singular as $v_x \to 0$. Below `min_speed` (default 0.5 m/s), the gain and feedforward are computed at `min_speed`. This also covers starting from standstill.
- **Steering limit.** The command is clipped to $\pm\delta_{\max}$ (0.4189 rad in the simulator, 0.36 rad on the car). The LQR does not account for the limit; on paths that need more steering than available, the car cannot follow the path (see the minimum turning radius in [Section 1.2.7](01_vehicle_modelling.md#127-model-properties)). The controller has no integrator, so clipping causes no wind-up.

### 3.1.5 Tuning and Closed-Loop Properties

**Default weights:**

```math
Q = \operatorname{diag}(10,\ 0,\ 1,\ 0), \qquad R = 1 .
```

| Weight | Penalizes | Effect of increasing it |
|---|---|---|
| $q_1$ | Lateral error $e_1$ | Faster return to the path; more aggressive steering |
| $q_2$ | Lateral error rate $\dot e_1$ | More damping of the lateral motion |
| $q_3$ | Heading error $e_2$ | Keeps the heading aligned with the path; smoother approach |
| $q_4$ | Heading error rate $\dot e_2$ | More damping of the yaw motion |
| $R$ | Steering effort | Smaller, smoother steering; slower convergence |

Only the ratios between $Q$ and $R$ matter. A practical procedure:

1. Start with $q_1$ and $q_3$ only, and tune $q_1/R$ until the car converges to the path without overshoot.
2. Increase $q_3$ if the car approaches the path at too steep an angle.
3. Add $q_2$ or $q_4$ if the response oscillates.
4. Increase $R$ if the steering chatters or saturates often.

**Gains and closed-loop poles** (default weights, $T_s = 0.02$ s). The poles are given as the equivalent continuous-time values $s = \ln(z)/T_s$:

| $v_x$ [m/s] | $K = [k_1,\ k_2,\ k_3,\ k_4]$ | Dominant closed-loop poles [1/s] | Max. $\lvert z \rvert$ |
|---|---|---|---|
| 0.5 | [3.08, 0.035, 1.28, 0.006] | −1.4 ± 0.7j | 0.973 |
| 1.0 | [3.00, 0.067, 1.27, 0.011] | −2.8 ± 1.4j | 0.946 |
| 2.0 | [2.86, 0.120, 1.27, 0.021] | −5.3 ± 3.0j | 0.899 |
| 3.0 | [2.74, 0.160, 1.28, 0.029] | −7.2 ± 5.1j | 0.865 |
| 5.0 | [2.59, 0.211, 1.33, 0.040] | −8.0 ± 8.4j | 0.852 |

- The closed loop is stable at all speeds (all $\lvert z \rvert < 1$). The other two poles are the fast lateral/yaw modes of the car.
- The dominant poles are well damped and scale roughly with $v_x$. In terms of **distance travelled**, the convergence is therefore similar at all speeds: one time constant corresponds to about 0.35–0.4 m of travel up to 3 m/s (0.6 m at 5 m/s).
- The gain changes only moderately with speed, mostly in $k_2$ and $k_4$.

### 3.1.6 Algorithm and Implementation

At each control step (50 Hz):

1. Read the pose and velocities from odometry, and shift them to the CG.
2. Find the closest point on the path; compute $\mathbf{x} = [e_1, \dot e_1, e_2, \dot e_2]$ and $\kappa$.
3. Compute $A_d, B_{1d}$ at $\max(v_x, v_{\min})$ and solve the DARE for $K$.
4. Compute $\delta = \operatorname{sat}(-K\mathbf{x} + \delta_{ff})$.
5. Publish $\delta$ and `target_speed` (`ackermann_msgs/AckermannDriveStamped` on `/drive`).

| Item | File | Class / function |
|---|---|---|
| LQR controller | `tracking_core/controllers/lqr.py` | `LQRController.compute_gain()`, `.feedforward()`, `.compute_steering()` |
| ROS 2 node | `ros2_ws/src/tracking_ros/tracking_ros/lqr_node.py` | `LQRNode` |
| Parameters | `ros2_ws/src/tracking_ros/config/lqr_sim.yaml`, `lqr_car.yaml` | see below |
| Standalone simulation | `experiments/sim_lqr_nonlinear.py` | – |

| Parameter (config) | Meaning | Default |
|---|---|---|
| `q_diag` | Diagonal of $Q$ | `[10.0, 0.0, 1.0, 0.0]` |
| `r` | $R$ | `1.0` |
| `control_rate` | $1/T_s$ [Hz] | `50.0` |
| `min_speed` | Minimum speed for the gain computation [m/s] | `0.5` |
| `max_steer` | $\delta_{\max}$ [rad] | `0.4189` (sim), `0.36` (car) |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | Model parameters ([Section 1.3](01_vehicle_modelling.md#13-f1tenth-model-parameters)) | f1tenth_gym values |

### 3.1.7 Limitations

- **Full-state feedback:** the LQR needs all four error states. On the car, $v_y$ is not measured, so $\dot e_1$ is approximate, and the odometry is noisy. → addressed by **LQG** (Kalman filter).
- **Model-based:** the gain and the feedforward depend on $m$, $I_z$, $l_f$, $l_r$, $C_{\alpha f}$ and $C_{\alpha r}$. Parameter errors leave a residual lateral error on curves.
- **Linear model:** the design is valid near straight driving with small slip angles ([Section 1.2.8](01_vehicle_modelling.md#128-validation-linear-vs-nonlinear-model)); accuracy decreases at large steering angles and near the friction limit.
- **No constraint handling:** the steering limit is enforced only by clipping, and the controller does not plan ahead for upcoming curvature. → addressed by **MPC**.
- **Nonlinear effects** such as tire saturation are not modelled in the design. → addressed by **MPPI**.

---

## 3.2 LQG Controller

> ⏳ **Planned.** LQR combined with a Kalman filter that estimates the error state from the available (noisy, partial) measurements.

## 3.3 MPC Controller

> ⏳ **Planned.** Model predictive control on the linear error model, with explicit steering constraints and curvature preview over the prediction horizon.

## 3.4 MPPI Controller

> ⏳ **Planned.** Model Predictive Path Integral control: sampling-based optimization using the nonlinear vehicle model.

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Chapter 3 (lateral control: state feedback, steady-state error, feedforward).
2. B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*. Englewood Cliffs, NJ: Prentice Hall, 1990.

---

**Previous:** [2. Path Tracking Problem Formulation](02_problem_formulation.md)
