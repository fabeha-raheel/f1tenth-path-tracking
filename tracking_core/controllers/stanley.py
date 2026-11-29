"""Stanley path-tracking controller.

References:
    S. Thrun et al., "Stanley: The robot that won the DARPA Grand Challenge,"
    Journal of Field Robotics, vol. 23, no. 9, pp. 661-692, 2006.
    G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, and S. Thrun, "Autonomous
    Automobile Trajectory Tracking for Off-Road Driving: Controller Design,
    Experimental Validation and Racing," American Control Conference, 2007.

Idea: steer to (1) align the front wheels with the path and (2) correct the
lateral error of the FRONT AXLE, with a correction that becomes gentler as the
speed increases (kinematic bicycle model, front-axle reference).

Control law, with this project's sign conventions (errors positive when the
car is left of / pointing left of the path, positive steering = left)::

    delta = -e_psi - atan( k e_fa / (k_soft + v) )

    e_fa   signed lateral error of the front-axle center [m]
    e_psi  heading error psi - psi_path at the closest point to the front axle [rad]
    k      cross-track gain [1/s]
    k_soft softening speed [m/s]: keeps the gain bounded at low speed

For small errors the lateral error decays exponentially, e_fa(t) ~ exp(-k t)
(kinematic model, Hoffmann et al. 2007), independently of the speed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from tracking_core.planning.reference_path import ReferencePath, wrap_angle


@dataclass(frozen=True)
class StanleyResult:
    """Steering command and diagnostics of one Stanley step."""

    delta: float          # steering command (saturated) [rad]
    e_fa: float           # lateral error of the front axle [m]
    e_psi: float          # heading error [rad]
    heading_term: float   # -e_psi [rad]
    crosstrack_term: float  # -atan(k e_fa / (k_soft + v)) [rad]
    s: float              # arc length of the closest point to the front axle [m]


class StanleyController:
    """Stanley steering controller (front-axle reference)."""

    def __init__(
        self,
        wheelbase: float,
        k: float = 2.0,
        k_soft: float = 1.0,
        max_steer: float | None = 0.4189,
    ) -> None:
        """
        Args:
            wheelbase: Distance between the axles L [m]; used to locate the
                       front axle from the rear-axle pose.
            k:         Cross-track gain [1/s].
            k_soft:    Softening speed [m/s] (avoids a very large gain near standstill).
            max_steer: Steering limit [rad], or None for no limit.
        """
        if wheelbase <= 0 or k <= 0 or k_soft < 0:
            raise ValueError("wheelbase and k must be positive, k_soft non-negative")
        self.wheelbase = wheelbase
        self.k = k
        self.k_soft = k_soft
        self.max_steer = max_steer

    def compute(self, path: ReferencePath, x: float, y: float, yaw: float, v: float) -> StanleyResult:
        """One Stanley step.

        Args:
            path:   Reference path.
            x, y:   Position of the REAR AXLE (base_link on the F1TENTH car) [m].
            yaw:    Heading [rad].
            v:      Speed [m/s].
        """
        # Front-axle center
        fx = x + self.wheelbase * math.cos(yaw)
        fy = y + self.wheelbase * math.sin(yaw)
        p = path.project(fx, fy)

        e_fa = p.lateral_error
        e_psi = float(wrap_angle(yaw - p.yaw))
        heading_term = -e_psi
        crosstrack_term = -math.atan2(self.k * e_fa, self.k_soft + max(v, 0.0))

        delta = heading_term + crosstrack_term
        if self.max_steer is not None:
            delta = min(max(delta, -self.max_steer), self.max_steer)
        return StanleyResult(delta, e_fa, e_psi, heading_term, crosstrack_term, p.s)

    def compute_steering(self, path: ReferencePath, x: float, y: float, yaw: float, v: float) -> float:
        """Steering command [rad] (see ``compute``)."""
        return self.compute(path, x, y, yaw, v).delta
