# 2.1 The Path Tracking Problem

<p align="center">
  <img src="figures/path_tracking_problem.svg" alt="F1TENTH path tracking problem" width="760">
</p>
<p align="center"><em>Figure 2.1: The path-tracking problem. The car must follow the reference path at speed v<sub>x</sub>. The controller measures the lateral error e<sub>1</sub> and heading error e<sub>2</sub> at the closest point of the path, and computes the steering angle δ.</em></p>

**Problem.** Given a reference path and a forward speed $v_x$, compute the steering angle $\delta$ at every control step (50 Hz) so that the car's center of gravity (CG) follows the path.

The speed is commanded as a constant `target_speed` and held by the motor controller (VESC). The path-tracking controller computes **only the steering angle**, using the measured speed.

**Objectives.**

1. Keep the lateral error $e_1$ small, on straights and on curves.
2. Keep the heading error $e_2$ small.
3. Converge from an initial offset without oscillation.
4. Stay within the steering limit $|\delta| \le \delta_{\max}$, with smooth commands.

**Reference path.** The path is a list of waypoints $(x_i, y_i)$, loaded from a CSV file or generated (straight line, circle, figure eight). When it is loaded, it is resampled at a uniform spacing of 0.05 m, and the **path heading** $\psi_{\text{des}}$ and **curvature** $\kappa$ are computed at every point. The curvature is positive for left turns, and $R = 1/\kappa$ is the radius of the curve.

At every control step, the CG is projected onto the path to find the **closest point**. There, the path gives its heading $\psi_{\text{des}}$ and curvature $\kappa$. A car that follows the path at speed $v_x$ turns at the **desired yaw rate**

```math
\dot\psi_{\text{des}} = \kappa v_x .
```

**Tracking errors.** Following Rajamani [1, Sec. 2.5], two errors are measured at the closest point (Figure 2.1):

| Error | Definition | Sign |
|---|---|---|
| Lateral error $e_1$ | Distance from the closest point to the CG | $e_1 > 0$ when the car is **left** of the path |
| Heading error $e_2$ | $e_2 = \psi - \psi_{\text{des}}$, wrapped to $[-\pi, \pi)$ | $e_2 > 0$ when the car points **left** of the path direction |

Together with their rates, they form the **error state** used by the controllers:

```math
\mathbf{x} = \begin{bmatrix} e_1 & \dot e_1 & e_2 & \dot e_2 \end{bmatrix}^\top .
```

How the rates are computed, and how the errors evolve, is derived in [Section 2.2](02_2_error_dynamics.md).

**Performance metrics.** Each run is evaluated with the same metrics (written to `summary.md` in every results folder):

| Metric | Definition |
|---|---|
| RMS / max. lateral error | $\sqrt{\frac{1}{N}\sum_k e_{1,k}^2}$, $\max_k \lvert e_{1,k}\rvert$ |
| RMS / max. heading error | Same for $e_2$ |
| Steering saturation | Fraction of time at the steering limit |
| Speed tracking | Mean measured speed vs `target_speed` |

**Implementation and usage.** The reference path is implemented in `tracking_core/planning/reference_path.py`:

| Name | Description |
|---|---|
| `ReferencePath(x, y, closed=False, ds=0.05)` | Builds the path from waypoints: resampling, heading `.yaw` and curvature `.kappa`. `closed=True` for a loop. |
| `ReferencePath.from_csv(filename)` | Loads a path from a CSV file (`x,y` per line). A path that ends at its first point is treated as a loop. |
| `.project(x, y)` | Closest point on the path. Returns a `PathPoint` with `s`, `x`, `y`, `yaw`, `kappa` and `lateral_error`. |
| `.tracking_error(x, y, yaw, vx, vy, yaw_rate)` | Error state at the CG. Returns a `TrackingError`; `.as_array()` gives $[e_1, \dot e_1, e_2, \dot e_2]$. |
| `.reset_search(index)` | Restarts the closest-point search at a given point (used at the start of a figure eight, where the path crosses itself). |
| `path_generators.straight()`, `circle()`, `figure_eight()` | Test paths in `tracking_core/planning/path_generators.py`. |

The closest-point search only looks within 2 m of the previous closest point, so that the projection does not jump between the two branches where a figure eight crosses itself.

Example: the errors of a car about 0.1 m to the left of a 1 m circle, pointing about 0.05 rad to the left of the path direction.

```python
from tracking_core.planning.path_generators import circle
from tracking_core.planning.reference_path import ReferencePath

x, y, closed = circle(radius=1.0)            # starts at (0, 0) heading along +x, turns left
path = ReferencePath(x, y, closed=closed)

err = path.tracking_error(x=0.0, y=0.1, yaw=0.05, vx=1.0, vy=0.0, yaw_rate=1.0)
print(err.as_array())                        # [e1, e1_dot, e2, e2_dot]
print(err.kappa)                             # curvature at the closest point, about 1.0 1/m
```

**Test paths.** The standard test paths are CSV files in `paths/`. Generate new ones with

```bash
python3 paths/generate_path.py circle --radius 1.5
```

```bash
python3 paths/generate_path.py figure8 --radius 1.0
```

The paths start at $(0, 0)$ heading along $+x$, in the car's start frame. With `path_relative:=true`, the ROS 2 node places the path at the car's pose when it starts.

**In the ROS 2 node.** The odometry pose refers to `base_link`, which on the car is at the rear axle. The node moves it to the CG with the parameter `cg_offset` ($l_r$ on the car, 0 in the simulator) before computing the errors:

```math
x_{cg} = x + l_{\text{off}} \cos\psi, \qquad
y_{cg} = y + l_{\text{off}} \sin\psi, \qquad
v_{y,cg} = v_y + l_{\text{off}} r .
```

## References

Numbering as in the [Section 2 reference list](02_problem_formulation.md#references).

1. R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York: Springer, 2012.

---

**Previous:** [2. Path Tracking Problem Formulation](02_problem_formulation.md) · **Next:** [2.2 Error Dynamics](02_2_error_dynamics.md)
