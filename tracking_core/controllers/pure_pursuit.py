"""Pure pursuit path-tracking controller.

References:
    R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking
    Algorithm," Carnegie Mellon University, Tech. Rep. CMU-RI-TR-92-01, 1992.
    F1TENTH Lab 5 "SLAM and Pure Pursuit":
    https://github.com/f1tenth/f1tenth_lab5_template

Idea: pick a goal point on the path at the lookahead distance L_d ahead of
the car, and steer along the circular arc that joins the rear axle to that
point (kinematic bicycle model, rear-axle reference).

Algorithm (each control step):

1. Find the closest point on the path to the rear axle (arc length s0).
2. Walk forward along the path from s0 to the first point whose straight-line
   distance from the rear axle equals L_d (the goal point).
3. Express the goal point in the car frame (x forward, y left):

       y_g = -sin(psi) (X_g - X) + cos(psi) (Y_g - Y)

4. Curvature of the arc through the rear axle and the goal point
   (F1TENTH Lab 5: gamma = 2|y| / L^2, here with the sign of y):

       kappa = 2 y_g / L_d^2

5. Steering angle from the kinematic bicycle model:

       delta = atan(L kappa)        (L = wheelbase)

The lookahead distance can grow with speed:
``L_d = clip(lookahead + lookahead_gain * v, lookahead_min, lookahead_max)``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from tracking_core.models.kinematic_bicycle import steering_from_curvature
from tracking_core.planning.reference_path import ReferencePath


@dataclass(frozen=True)
class PurePursuitResult:
    """Steering command and diagnostics of one pure pursuit step."""

    delta: float          # steering command (saturated) [rad]
    kappa: float          # curvature of the pursuit arc [1/m]
    lookahead: float      # lookahead distance used [m]
    goal_x: float         # goal point in the world frame [m]
    goal_y: float
    goal_y_local: float   # lateral offset of the goal point in the car frame [m]
    s: float              # arc length of the closest point to the rear axle [m]


class PurePursuitController:
    """Pure pursuit steering controller (rear-axle reference)."""

    def __init__(
        self,
        wheelbase: float,
        lookahead: float = 0.8,
        lookahead_gain: float = 0.0,
        lookahead_min: float = 0.3,
        lookahead_max: float = 3.0,
        max_steer: float | None = 0.4189,
    ) -> None:
        """
        Args:
            wheelbase:      Distance between the axles L [m].
            lookahead:      Base lookahead distance [m].
            lookahead_gain: Extra lookahead per unit speed [s] (0: constant lookahead).
            lookahead_min:  Lower bound of the lookahead distance [m].
            lookahead_max:  Upper bound of the lookahead distance [m].
            max_steer:      Steering limit [rad], or None for no limit.
        """
        if wheelbase <= 0 or lookahead <= 0:
            raise ValueError("wheelbase and lookahead must be positive")
        self.wheelbase = wheelbase
        self.lookahead = lookahead
        self.lookahead_gain = lookahead_gain
        self.lookahead_min = lookahead_min
        self.lookahead_max = lookahead_max
        self.max_steer = max_steer

    def lookahead_distance(self, v: float) -> float:
        """Lookahead distance [m] for speed ``v`` [m/s]."""
        ld = self.lookahead + self.lookahead_gain * max(v, 0.0)
        return min(max(ld, self.lookahead_min), self.lookahead_max)

    def find_goal(self, path: ReferencePath, x: float, y: float, s0: float, ld: float):
        """Goal point at straight-line distance ``ld`` from (x, y), searching forward from ``s0``.

        Returns ``(goal_x, goal_y, distance)``. On an open path, if the end is
        closer than ``ld``, the path is extended straight beyond its end along
        the final heading, so the lookahead distance (and the steering
        behaviour) stays the same up to the end.
        """
        step = 0.5 * (path.length / max(path.n - 1, 1))  # half the point spacing
        s_max = s0 + (path.length if path.closed else path.length - s0)
        prev = None
        s = s0
        while s <= s_max:
            gx, gy, _, _ = path.point_at(s)
            d = math.hypot(gx - x, gy - y)
            if d >= ld:
                if prev is None:
                    return gx, gy, d
                # Linear interpolation between the last point inside and the first point outside
                ps, pd = prev
                t = (ld - pd) / (d - pd) if d > pd else 1.0
                gx, gy, _, _ = path.point_at(ps + t * (s - ps))
                return gx, gy, math.hypot(gx - x, gy - y)
            prev = (s, d)
            s += step
        # Open path whose end is within the lookahead: extend it along the final
        # heading and solve |E + t u - p| = ld for t >= 0.
        ex, ey, eyaw, _ = path.point_at(s_max)
        ux, uy = math.cos(eyaw), math.sin(eyaw)
        wx, wy = ex - x, ey - y
        b = wx * ux + wy * uy
        c = wx * wx + wy * wy - ld * ld
        t = -b + math.sqrt(max(b * b - c, 0.0))
        gx, gy = ex + max(t, 0.0) * ux, ey + max(t, 0.0) * uy
        return gx, gy, math.hypot(gx - x, gy - y)

    def compute(self, path: ReferencePath, x: float, y: float, yaw: float, v: float) -> PurePursuitResult:
        """One pure pursuit step.

        Args:
            path:   Reference path.
            x, y:   Position of the REAR AXLE (base_link on the F1TENTH car) [m].
            yaw:    Heading [rad].
            v:      Speed [m/s] (used for the speed-dependent lookahead).
        """
        ld = self.lookahead_distance(v)
        s0 = path.project(x, y).s
        gx, gy, d = self.find_goal(path, x, y, s0, ld)

        # Goal point in the car frame (x forward, y left)
        dx, dy = gx - x, gy - y
        y_local = -math.sin(yaw) * dx + math.cos(yaw) * dy
        d = max(d, 1e-6)
        kappa = 2.0 * y_local / d**2

        delta = steering_from_curvature(kappa, self.wheelbase)
        if self.max_steer is not None:
            delta = min(max(delta, -self.max_steer), self.max_steer)
        return PurePursuitResult(delta, kappa, d, gx, gy, y_local, s0)

    def compute_steering(self, path: ReferencePath, x: float, y: float, yaw: float, v: float) -> float:
        """Steering command [rad] (see ``compute``)."""
        return self.compute(path, x, y, yaw, v).delta
