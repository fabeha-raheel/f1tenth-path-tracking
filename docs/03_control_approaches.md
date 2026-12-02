# 3. Path Tracking Control Approaches

This section presents the path-tracking controllers. All of them solve the problem of [Section 2](02_problem_formulation.md): compute the steering angle $\delta$ so that the car follows the reference path. The **geometric** controllers (pure pursuit, Stanley) are derived from the kinematic model ([Section 1.1](01_vehicle_modelling.md#11-kinematic-bicycle-model)); the **model-based** controllers (LQR, LQG) from the dynamic model ([Section 1.2](01_vehicle_modelling.md#12-dynamic-bicycle-model)).

**Contents**

- [3.0 Common Structure](#30-common-structure)
- [3.1 Pure Pursuit Controller](#31-pure-pursuit-controller)
- [3.2 Stanley Controller](#32-stanley-controller)
- [3.3 LQR Controller](#33-lqr-controller)
  - [3.3.1 Control Law](#331-control-law)
  - [3.3.2 Optimal Feedback Gain](#332-optimal-feedback-gain)
  - [3.3.3 Curvature Feedforward](#333-curvature-feedforward)
  - [3.3.4 Gain Scheduling and Steering Limits](#334-gain-scheduling-and-steering-limits)
  - [3.3.5 Tuning and Closed-Loop Properties](#335-tuning-and-closed-loop-properties)
  - [3.3.6 Algorithm and Implementation](#336-algorithm-and-implementation)
  - [3.3.7 Limitations](#337-limitations)
- [3.4 LQG Controller](#34-lqg-controller)
  - [3.4.1 Measurements on the Car](#341-measurements-on-the-car)
  - [3.4.2 Stochastic Model and Kalman Filter](#342-stochastic-model-and-kalman-filter)
  - [3.4.3 Control Law and Separation Principle](#343-control-law-and-separation-principle)
  - [3.4.4 IMU Yaw Rate](#344-imu-yaw-rate)
  - [3.4.5 Tuning and Properties](#345-tuning-and-properties)
  - [3.4.6 Implementation](#346-implementation)
- [3.5 Future Work: Pole Placement](#35-future-work-pole-placement)
- [3.6 Comparison](#36-comparison)

---

## 3.0 Common Structure

| Controller | Idea | Model | Reference point | Status |
|---|---|---|---|---|
| **Pure pursuit** | Steer along the arc to a lookahead point on the path | Kinematic | Rear axle | ✅ Implemented |
| **Stanley** | Align the wheels with the path and correct the front-axle offset | Kinematic | Front axle | ✅ Implemented |
| **LQR** | Optimal linear state feedback + curvature feedforward | Linear dynamic error model | CG | ✅ Implemented |
| **LQG** | Kalman filter estimates the error state from odometry + IMU; LQR on the estimate | Linear dynamic error model | CG | ✅ Implemented |
| Pole placement | State feedback with chosen closed-loop poles | Linear dynamic error model | CG | Optional future work |

All controllers share the same structure:

- **Inputs** at each step: the vehicle pose and speed, the reference path, and (for the model-based controllers) the error state $\mathbf{x} = [e_1,\ \dot e_1,\ e_2,\ \dot e_2]^\top$ and the path curvature $\kappa$ ([Section 2.3](02_problem_formulation.md#23-tracking-errors)).
- **Output:** the steering angle $\delta$, limited to $\pm\delta_{\max}$.
- **Speed:** a constant `target_speed`, regulated by the motor controller (VESC).
- **Rate:** 50 Hz ($T_s = 0.02$ s).

The core algorithms are in `tracking_core/controllers/` (ROS-independent). In ROS 2, each controller is a small node (`lqr_node`, `pure_pursuit_node`, `stanley_node`) built on a common base node (`path_tracking_node.py`). The base node handles the path, odometry, logging and results, so all controllers are run and evaluated identically. Whatever point a controller regulates, the reported tracking errors are always those of the **CG**, which makes the controllers comparable.

---

## 3.1 Pure Pursuit Controller

Pure pursuit [2] is the path-tracking method of the F1TENTH course (Lab 5 [3]). It "pursues" a goal point on the path a fixed distance ahead of the car.

<p align="center">
  <img src="figures/pure_pursuit.svg" alt="Pure pursuit geometry" width="560">
</p>
<p align="center"><em>Figure 3.1: Pure pursuit geometry. The car follows the circular arc through the rear axle and the goal point at distance L<sub>d</sub>.</em></p>

**Control law.** At each step:

1. Find the closest point on the path to the **rear axle** (arc length $s_0$).
2. Walk forward along the path from $s_0$ to the **goal point** $G$ at straight-line distance $L_d$ (the lookahead distance) from the rear axle, interpolating between waypoints.
3. Express $G$ in the car frame (x forward, y left). Its lateral offset is

    ```math
    y_G = -\sin\psi\,(X_G - X) + \cos\psi\,(Y_G - Y).
    ```

4. The circular arc through the rear axle (tangent to the car's heading) and $G$ has curvature

    ```math
    \kappa = \frac{2\, y_G}{L_d^2}
    ```

    This is the formula $\gamma = 2\lvert y\rvert / L^2$ of the F1TENTH lab, with the sign kept so the car steers left for $y_G > 0$. It follows from the circle of radius $R$ centred at $(0, R)$ in the car frame: $x_G^2 + (y_G - R)^2 = R^2$ with $x_G^2 + y_G^2 = L_d^2$ gives $R = L_d^2 / (2 y_G)$.

5. Convert the curvature to a steering angle with the kinematic model ([Section 1.1.3](01_vehicle_modelling.md#113-steering-and-curvature)):

    ```math
    \delta = \operatorname{sat}\big(\arctan(L\,\kappa)\big).
    ```

**Lookahead distance.** $L_d$ is the only tuning parameter. Optionally it grows with speed: $L_d = \operatorname{clip}(L_{d,0} + k_v v,\ L_{d,\min},\ L_{d,\max})$.

- A **short** lookahead tracks tightly but reacts strongly to small errors. With noise and delays it oscillates, and it saturates the steering more often.
- A **long** lookahead gives smooth steering but turns early where the curvature changes, cutting the corner.

Simulation on the nonlinear model (figure eight, $R = 1.5$ m, 0.3 m initial offset, metrics after 2 s):

| $L_d$ | RMS $e_1$ at 1 m/s | Max. $\lvert e_1\rvert$ at 1 m/s | RMS $e_1$ at 2 m/s | Steering saturated (2 m/s) |
|---|---|---|---|---|
| 0.4 m | 1.3 cm | 2.0 cm | 2.2 cm | 9.0 % |
| 0.6 m | 1.8 cm | 4.5 cm | 3.4 cm | 0.4 % |
| **0.8 m (default)** | 2.8 cm | 8.3 cm | 4.8 cm | 0 % |
| 1.2 m | 6.4 cm | 19.8 cm | 9.0 cm | 0 % |

The simulation has no sensor noise or delay, so it favours short lookaheads. On the real car, start with the default 0.8 m and reduce it gradually.

**Steady state on a circle.** On a circle of radius $R$, with the kinematic model, pure pursuit converges with its **rear axle exactly on the path**, for any lookahead. The CG then lies $\sqrt{R^2 + l_r^2} - R$ **outside** the path (+1.0 cm for $R = 1.5$ m, +1.5 cm for $R = 1$ m). At higher speed, understeer adds a further outward offset, because $\delta = \arctan(L\kappa)$ ignores tire slip.

**Special cases.**

- At the end of an open path, the path is extended straight along its final heading, so the lookahead and steering stay smooth up to the stop.
- If the car is farther than $L_d$ from the path, the closest path point is used as the goal.

| Item | File | Class / function |
|---|---|---|
| Controller | `tracking_core/controllers/pure_pursuit.py` | `PurePursuitController.compute()` → goal point, curvature, steering |
| ROS 2 node | `ros2_ws/src/tracking_ros/tracking_ros/pure_pursuit_node.py` | `PurePursuitNode`; publishes the goal point on `/pure_pursuit/goal` (RViz marker) |
| Parameters | `ros2_ws/src/tracking_ros/config/pure_pursuit.yaml` | `lookahead` (0.8 m), `lookahead_gain` (0 s), `lookahead_min` (0.3 m), `lookahead_max` (3.0 m) |

---

## 3.2 Stanley Controller

The Stanley controller [4, 5] was developed for the Stanford vehicle that won the 2005 DARPA Grand Challenge. It steers the front wheels to cancel the heading error and adds a correction for the lateral error of the **front axle**.

**Control law.** With the front-axle center $(X + L\cos\psi,\ Y + L\sin\psi)$ projected onto the path:

```math
\delta = \operatorname{sat}\left( -e_\psi - \arctan\frac{k\, e_{fa}}{k_s + v} \right)
```

- $e_{fa}$: signed lateral error of the front axle (positive when left of the path).
- $e_\psi = \psi - \psi_{\text{des}}$: heading error at the front axle's closest point.
- $k$ [1/s]: cross-track gain.
- $k_s$ [m/s]: softening speed, which keeps the correction bounded at low speed.

The signs follow this project's conventions ([Section 2.3](02_problem_formulation.md#23-tracking-errors)).

**How it works.** The first term turns the wheels parallel to the path. The second steers the wheels toward the path, with an angle that shrinks as the speed grows. With the kinematic model and small errors, $\dot e_{fa} \approx -k\, e_{fa}$ for $v \gg k_s$ [5], so the front-axle error decays exponentially with time constant $1/k$, **independent of speed**. The $\arctan$ limits the correction to ±90°, so even very large offsets give bounded commands.

**Steady state on a circle.** With the kinematic model, Stanley converges with its **front axle exactly on the path**. The required steering $\arcsin(L/R)$ comes entirely from the heading term, so no feedforward is needed. The CG then lies $R - \sqrt{R^2 - L^2 + l_r^2}$ **inside** the path (−2.7 cm for $R = 1.5$ m, −4.1 cm for $R = 1$ m). As with pure pursuit, understeer adds an outward error at higher speed.

**Tuning.** A larger $k$ corrects lateral errors faster but steers more aggressively. Simulation on the nonlinear model (figure eight, $R = 1.5$ m, metrics after 2 s):

| $k$ [1/s] | RMS $e_1$ at 1 m/s | RMS $e_1$ at 2 m/s | Max. $\lvert e_1\rvert$ at 2 m/s | Steering saturated (2 m/s) |
|---|---|---|---|---|
| 1 | 3.0 cm | 8.8 cm | 12.2 cm | 0 % |
| **2 (default)** | 1.6 cm | 5.0 cm | 6.3 cm | 0 % |
| 4 | 1.8 cm | 1.9 cm | 2.7 cm | 0 % |
| 8 | 2.1 cm | 0.2 cm | 0.9 cm | 0.6 % |

As for pure pursuit, sensor noise and delay on the car limit how high $k$ can go. Increase it gradually from the default.

| Item | File | Class / function |
|---|---|---|
| Controller | `tracking_core/controllers/stanley.py` | `StanleyController.compute()` → heading and cross-track terms |
| ROS 2 node | `ros2_ws/src/tracking_ros/tracking_ros/stanley_node.py` | `StanleyNode` |
| Parameters | `ros2_ws/src/tracking_ros/config/stanley.yaml` | `k` (2.0 1/s), `k_soft` (1.0 m/s) |

---

## 3.3 LQR Controller

The Linear Quadratic Regulator (LQR) computes the state-feedback gain that minimizes a quadratic cost on the tracking errors and the steering effort. It is combined with a curvature **feedforward** term following Rajamani [1, Ch. 3].

### 3.3.1 Control Law

```math
\delta_k = \operatorname{sat}\Big( -K(v_x)\,\mathbf{x}_k + \delta_{ff}(v_x, \kappa_k) \Big),
\qquad
\operatorname{sat}(\delta) = \min\!\big(\max(\delta, -\delta_{\max}),\ \delta_{\max}\big)
```

- $-K\mathbf{x}$: **feedback**, which drives the errors to zero (Section 3.3.2).
- $\delta_{ff}$: **feedforward**, which supplies the steering needed for the curvature of the path (Section 3.3.3).
- $\operatorname{sat}$: limits the command to the steering range (Section 3.3.4).

### 3.3.2 Optimal Feedback Gain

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

### 3.3.3 Curvature Feedforward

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

### 3.3.4 Gain Scheduling and Steering Limits

- **Gain scheduling.** $A_d$ and $B_{1d}$ depend on $v_x$, so $K$ is recomputed from the DARE at the measured speed at every step. A full controller step (discretization, DARE and feedforward) takes about 0.6 ms on a desktop CPU, so even if it runs several times slower on the car's onboard computer it fits easily in the 20 ms control period.
- **Low speed.** The model is singular as $v_x \to 0$. Below `min_speed` (default 0.5 m/s), the gain and feedforward are computed at `min_speed`. This also covers starting from standstill.
- **Steering limit.** The command is clipped to $\pm\delta_{\max}$ (0.4189 rad in the simulator, 0.36 rad on the car). The LQR does not account for the limit; on paths that need more steering than available, the car cannot follow the path (see the minimum turning radius in [Section 1.2.7](01_vehicle_modelling.md#127-model-properties)). The controller has no integrator, so clipping causes no wind-up.

### 3.3.5 Tuning and Closed-Loop Properties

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

### 3.3.6 Algorithm and Implementation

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
| Parameters | `ros2_ws/src/tracking_ros/config/lqr.yaml` (gains), `sim.yaml` / `car.yaml` (platform) | see below |
| Standalone simulation | `experiments/sim_path_tracking.py`, `experiments/sim_lqr_nonlinear.py` | – |

| Parameter (config) | Meaning | Default |
|---|---|---|
| `q_diag` | Diagonal of $Q$ | `[10.0, 0.0, 1.0, 0.0]` |
| `r` | $R$ | `1.0` |
| `control_rate` | $1/T_s$ [Hz] | `50.0` |
| `min_speed` | Minimum speed for the gain computation [m/s] | `0.5` |
| `max_steer` | $\delta_{\max}$ [rad] | `0.4189` (sim), `0.36` (car) |
| `m`, `iz`, `lf`, `lr`, `c_af`, `c_ar` | Model parameters ([Section 1.3](01_vehicle_modelling.md#13-f1tenth-model-parameters)) | f1tenth_gym values |

### 3.3.7 Limitations

- **Full-state feedback:** the LQR needs all four error states. On the car, $v_y$ is not measured, so $\dot e_1$ is approximate, and the odometry yaw rate is computed from the steering command rather than measured. → addressed by the **LQG** (Section 3.4).
- **Model-based:** the gain and the feedforward depend on $m$, $I_z$, $l_f$, $l_r$, $C_{\alpha f}$ and $C_{\alpha r}$. Parameter errors leave a residual lateral error on curves.
- **Linear model:** the design is valid near straight driving with small slip angles ([Section 1.2.8](01_vehicle_modelling.md#128-validation-linear-vs-nonlinear-model)); accuracy decreases at large steering angles and near the friction limit.
- **No constraint handling:** the steering limit is enforced only by clipping, and the controller does not plan ahead for upcoming curvature changes.
- **Nonlinear effects** such as tire saturation are not modelled in the design; this limits the usable speed on tight paths ([Section 5.6](05_hardware.md#56-test-procedure)).

---

## 3.4 LQG Controller

The Linear Quadratic Gaussian (LQG) controller combines a **Kalman filter**, which estimates the error state from the measurements available on the car, with the LQR of Section 3.3, which acts on the estimate [6]. It addresses the LQR's main practical weakness: on the car, the full error state is not measured.

### 3.4.1 Measurements on the Car

| Quantity | Available on the car | Used by |
|---|---|---|
| $e_1$, $e_2$ | Yes: odometry pose projected onto the reference path | LQR, LQG |
| $v_x$ | Yes: wheel speed (VESC) | LQR, LQG |
| Yaw rate $r$ | Odometry: **computed** from $v_x$ and the commanded steering ($r = v_x\tan\delta/L$, not a measurement). IMU gyro: **measured** | LQR: odometry; LQG: IMU |
| $v_y$ | **No** | – |

The LQR builds $\dot e_1 = v_y\cos e_2 + v_x\sin e_2$ with $v_y = 0$, and $\dot e_2 = r - \kappa v_x$ from the kinematic yaw rate. Both are biased whenever the car slips or understeers. The LQG instead **estimates** $\dot e_1$ and $\dot e_2$ from the measured $e_1$, $e_2$ and the gyro yaw rate.

### 3.4.2 Stochastic Model and Kalman Filter

The discrete error model of [Section 2.4](02_problem_formulation.md#24-error-dynamics) is extended with process noise $w_k$ (unmodelled dynamics, parameter errors) and measurement noise $v_k$:

```math
\mathbf{x}_{k+1} = A_d\,\mathbf{x}_k + B_{1d}\,\delta_k + B_{2d}\,\dot\psi_{\text{des},k} + w_k, \qquad w_k \sim \mathcal{N}(0, W)
```

```math
\mathbf{y}_k = C\,\mathbf{x}_k + v_k, \qquad v_k \sim \mathcal{N}(0, V), \qquad
C =
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
```

The measurements are $\mathbf{y} = [e_1,\ e_2,\ \dot e_2]^\top$, with $\dot e_2 = r_{\text{IMU}} - \kappa v_x$. Without an IMU, the last row is dropped. $(A_d, C)$ is **observable** (rank 4) with or without the gyro row, at all tested speeds: $\dot e_1$ is recovered from how $e_1$ evolves.

Because $A_d$, $B_{1d}$ and $B_{2d}$ change with $v_x$, a **time-varying** Kalman filter is run at every step $k$:

**Predict:**

```math
\hat{\mathbf{x}}_k^- = A_d\,\hat{\mathbf{x}}_{k-1} + B_{1d}\,\delta_{k-1} + B_{2d}\,\dot\psi_{\text{des},k-1},
\qquad
P_k^- = A_d P_{k-1} A_d^\top + W
```

**Update:**

```math
L_k = P_k^- C^\top \left(C P_k^- C^\top + V\right)^{-1},
\qquad
\hat{\mathbf{x}}_k = \hat{\mathbf{x}}_k^- + L_k\left(\mathbf{y}_k - C\hat{\mathbf{x}}_k^-\right)
```

```math
P_k = (I - L_k C)\, P_k^-\, (I - L_k C)^\top + L_k V L_k^\top
```

- The covariance update uses the Joseph form, which keeps $P$ symmetric and positive definite.
- The heading innovation is wrapped to $[-\pi, \pi)$.
- The filter is initialized from the first measurement, with $\dot e_1 = 0$.
- The prediction uses the steering actually applied in the previous step (after saturation), so the estimate stays consistent when the steering saturates.

### 3.4.3 Control Law and Separation Principle

```math
\delta_k = \operatorname{sat}\Big( -K(v_x)\,\hat{\mathbf{x}}_k + \delta_{ff}(v_x, \kappa_k) \Big)
```

$K$ and $\delta_{ff}$ are exactly those of the LQR (Section 3.3). By the **separation principle**, for the linear model the controller and the estimator can be designed independently. The closed-loop eigenvalues are those of $A_d - B_{1d}K$ (controller) together with those of $(I - LC)A_d$ (estimator).

### 3.4.4 IMU Yaw Rate

The gyro yaw rate $\omega_z$ is read from the VESC IMU, either `/sensors/imu` (`vesc_msgs/VescImuStamped`, field `imu.angular_velocity.z`, the default on the car) or a `sensor_msgs/Imu` topic (`angular_velocity.z`), and corrected before use:

```math
r_{\text{IMU}} = s \cdot c \cdot \omega_z - b
```

- $s = \pm 1$ (`imu_yaw_rate_sign`) depends on how the IMU is mounted. A left turn must give a positive rate.
- $c$ (`imu_yaw_rate_scale`) converts to rad/s. The VESC driver publishes the gyro in **deg/s** on both topics, so the car uses $c = \pi/180$ (1 for a driver that publishes rad/s).
- $b$ is the **gyro bias**, estimated as the mean rate while the car stands still during a settling phase before each run (`settle_time`, default 1 s).

The IMU is handled by the common base node (`path_tracking_node.py`), which on the car also uses the gyro for the heading of all controllers (`heading_source: imu`, [Section 5.3](05_hardware.md#53-odometry)). If no IMU message arrives during the settling phase, the run is aborted before the car moves. Two plausibility checks protect against a wrong scale $c$: a bias above 0.2 rad/s aborts the run before the car moves, and readings above `imu_max_yaw_rate` (5 rad/s; the car reaches about 2.5 rad/s) are not used by the filter and stop the car if they last 0.2 s. A missing or rejected gyro sample is handled by updating with $e_1$ and $e_2$ only (the first two rows of $C$ and $V$).

> **Hardware lesson.** In the first LQG runs on the car, the deg/s values were used as rad/s. The gyro then reported yaw rates 57 times too large, the filter followed them, and the steering switched between its limits until the car left the path. With the correct scale, the gyro and the odometry agree (apart from a delay of about 0.15–0.2 s, mainly the steering servo; the VESC odometry computes the yaw rate from the *commanded* steering angle).

### 3.4.5 Tuning and Properties

**Noise covariances** (`config/lqg.yaml`):

| Matrix | Default (diagonal) | Meaning |
|---|---|---|
| $W$ | $[10^{-6},\ 10^{-3},\ 10^{-6},\ 10^{-2}]$ for $[e_1, \dot e_1, e_2, \dot e_2]$, per step | Model uncertainty, mainly in the accelerations $\ddot e_1$, $\ddot e_2$ |
| $V$ | $[10^{-4},\ 10^{-4},\ 2.5\cdot10^{-3}]$ for $[e_1, e_2, \dot e_2]$ | Measurement noise: standard deviations of 1 cm, 0.01 rad, 0.05 rad/s. The gyro itself is much less noisy (0.003 rad/s measured at standstill); the larger value covers vibration while driving and the servo delay, which the model does not include |

- **Larger $W$** (or smaller $V$): the filter trusts the measurements more. It reacts faster but filters less.
- **Smaller $W$**: the filter trusts the model more. It is smoother but lags where the model is wrong, e.g. at the figure-8's curvature switch.

The default was chosen in simulation, comparing three settings on 1 m paths at 1.5–2 m/s; the smallest $W$ roughly tripled the lateral error on the figure-8.

**Steady-state filter** at 1 m/s, with the IMU:

```math
L =
\begin{bmatrix}
0.110 & 0.012 & 0.000 \\
0.076 & 0.106 & 0.007 \\
0.012 & 0.101 & 0.000 \\
0.007 & 0.005 & 0.801
\end{bmatrix}
```

The large last entry means the gyro dominates the $\dot e_2$ estimate. The slowest estimator poles are at about −5.6 ± 0.4j 1/s, comparable to the dominant LQR poles (−2.8 ± 1.4j 1/s). The estimator is therefore not much faster than the controller. This is acceptable because the estimate is mostly smoothed by the model rather than limited by it.

**Simulation** (nonlinear model, 1 m paths, 2 laps, metrics on lap 2). Measurement errors as on the car: pose noise of 5 mm and 0.005 rad. The LQR uses the odometry-style rates ($v_y = 0$, kinematic yaw rate). The LQG uses a gyro with 0.03 rad/s noise.

| Path | Speed | LQR (odometry rates), RMS $e_1$ | LQG, RMS $e_1$ | LQG estimate error, $\dot e_1$ (RMS) |
|---|---|---|---|---|
| Circle | 0.5 m/s | 0.33 cm | 0.34 cm | 0.3 cm/s |
| Circle | 1.0 m/s | 0.53 cm | 0.29 cm | 0.3 cm/s |
| Circle | 1.5 m/s | 0.64 cm | 0.22 cm | 0.3 cm/s |
| Circle | 2.0 m/s | 0.62 cm | 0.09 cm | 0.5 cm/s |
| Figure-8 | 0.5 m/s | 0.51 cm | 0.45 cm | 0.4 cm/s |
| Figure-8 | 1.0 m/s | 0.49 cm | 0.39 cm | 0.9 cm/s |
| Figure-8 | 1.5 m/s | 0.68 cm | 0.29 cm | 1.5 cm/s |
| Figure-8 | 2.0 m/s | 0.62 cm | 0.41 cm | 2.3 cm/s |

The benefit grows with speed, where the odometry's $v_y = 0$ assumption is most wrong. The LQG's main cost is a slightly larger peak error at the figure-8's curvature switch.

**On the car there is no ground truth:** the estimate can only be compared with the measurements (the estimation plot of each run). A consistent filter has small, zero-mean innovations.

### 3.4.6 Implementation

| Item | File | Class / function |
|---|---|---|
| Controller | `tracking_core/controllers/lqg.py` | `LQGController.compute()` (Kalman filter + LQR), `.design()` (steady-state $L$, estimator poles) |
| ROS 2 node | `ros2_ws/src/tracking_ros/tracking_ros/lqg_node.py` | `LQGNode`: IMU subscription, gyro bias calibration, estimation plot |
| Parameters | `ros2_ws/src/tracking_ros/config/lqg.yaml` | `q_diag`, `r`, `min_speed`, `w_diag`, `v_diag`, `imu_calibrate_bias`, `settle_time`; IMU settings in `config/car.yaml` (`use_imu`, `imu_topic`, `imu_msg_type`, `imu_yaw_rate_sign`, `imu_yaw_rate_scale`, `imu_max_yaw_rate`) |

For every run, the LQG node logs the measurements, estimates, innovations, covariance diagonal and gains in the data file. It also saves an `_estimation.png` plot of measured vs estimated states, and stores $C$, $W$, $V$, the steady-state $L$ and the estimator eigenvalues in the `_model.json` file.

---

## 3.5 Future Work: Pole Placement

Optional, if time allows: state feedback $\delta = -K_{pp}\mathbf{x} + \delta_{ff}$, with $K_{pp}$ chosen to place the closed-loop poles of $A_d - B_{1d}K_{pp}$ at specified locations (e.g. with `scipy.signal.place_poles`). This would allow a direct comparison of hand-placed poles with the LQR's optimal ones (Section 3.3.5).

---

## 3.6 Comparison

All three implemented controllers on the nonlinear model (figure eight, $R = 1.5$ m, 1 m/s, 0.3 m initial offset, default settings; `experiments/sim_path_tracking.py`):

<p align="center">
  <img src="figures/controller_comparison_figure8.png" alt="Controller comparison on a figure eight" width="900">
</p>
<p align="center"><em>Figure 3.2: Pure pursuit, Stanley and LQR on a figure eight at 1 m/s (simulation, nonlinear model).</em></p>

| | Pure pursuit | Stanley | LQR |
|---|---|---|---|
| RMS $e_1$ (after 2 s) | 2.8 cm | 1.6 cm | 0.15 cm |
| Max. $\lvert e_1\rvert$ (after 2 s) | 8.3 cm | 5.9 cm | 0.7 cm |
| Model needed | Wheelbase | Wheelbase | Full dynamic model ($m$, $I_z$, $l_f$, $l_r$, $C_{\alpha f}$, $C_{\alpha r}$) |
| Inputs needed | Pose | Pose | Pose, velocities ($v_y$, $r$) |
| Tuning parameters | 1 ($L_d$) | 2 ($k$, $k_s$) | $Q$ (4), $R$ |
| Handles curvature | Implicitly (lookahead) | Heading term | Feedforward |
| Main weakness | Corner cutting on curvature changes | Sensitive to noise in heading | Model and velocity-measurement errors |

- The **geometric controllers** need almost no model and only the pose, which makes them robust and easy to tune. They are limited by the kinematic assumption: at higher speeds the unmodelled tire slip causes offsets on curves.
- The **LQR** uses the dynamic model and feedforward, and is an order of magnitude more accurate in simulation. On the car its performance depends on the accuracy of the vehicle parameters and of the velocity estimates (no $v_y$ measurement), which motivates the LQG.

The LQR / LQG comparison on the real car is generated with the experiment campaign ([Section 5.6](05_hardware.md#56-test-procedure)) and discussed in Section 6.

---

## References

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012. Chapter 3 (lateral control: state feedback, steady-state error, feedforward).
2. R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Robotics Institute, Tech. Rep. CMU-RI-TR-92-01, 1992.
3. F1TENTH / RoboRacer, "Lab 5: SLAM and Pure Pursuit," https://github.com/f1tenth/f1tenth_lab5_template
4. S. Thrun et al., "Stanley: The robot that won the DARPA Grand Challenge," *Journal of Field Robotics*, vol. 23, no. 9, pp. 661–692, 2006.
5. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, and S. Thrun, "Autonomous automobile trajectory tracking for off-road driving: Controller design, experimental validation and racing," *American Control Conference*, 2007.
6. B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*. Englewood Cliffs, NJ: Prentice Hall, 1990.

---

**Previous:** [2. Path Tracking Problem Formulation](02_problem_formulation.md) · **Next:** [4. Simulation Setup and Testing](04_simulation.md)
