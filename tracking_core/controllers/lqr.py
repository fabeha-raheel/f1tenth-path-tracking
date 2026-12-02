"""Discrete-time LQR lateral (steering) controller with curvature feedforward.

Reference:
    R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012,
    Chapter 3 (state feedback and feedforward for lateral control).

Control law::

    delta = -K x + delta_ff

where ``x = [e1, e1_dot, e2, e2_dot]`` is the error state of the dynamic
bicycle model (see ``tracking_core.models.dynamic_bicycle``):

    e1     lateral (cross-track) error of the CG [m]
    e1_dot rate of lateral error [m/s]
    e2     heading error [rad]
    e2_dot rate of heading error [rad/s]

Feedback:
    ``K`` is the infinite-horizon discrete LQR gain for the ZOH-discretized
    error model, minimizing ``sum(x' Q x + u' R u)``. Because the model depends
    on ``vx``, the gain is recomputed for the current speed (gain scheduling).

Feedforward:
    On a curved path, state feedback alone leaves a steady-state lateral error.
    Rajamani's feedforward term removes it (the steady-state heading error that
    remains is a property of the vehicle and cannot be removed by steering)::

        delta_ff = m vx^2 / (R L) * (lr / (2 C_af) - lf / (2 C_ar) + lf / (2 C_ar) k3)
                   + L / R - lr / R * k3

    with ``L = lf + lr`` and ``k3`` the third element of ``K``. Here it is
    written with the path curvature ``kappa = 1 / R`` so straight paths
    (``kappa = 0``) are handled without dividing by zero.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_discrete_are

from tracking_core.models.dynamic_bicycle import DynamicBicycleModel


@dataclass(frozen=True)
class LQRResult:
    """Steering command and diagnostics of one LQR step."""

    delta: float      # steering command (saturated) [rad]
    delta_fb: float   # feedback part -K x [rad]
    delta_ff: float   # feedforward part [rad]
    K: np.ndarray     # gain used, shape (4,)
    vx_gain: float    # speed used for the gain (>= min_speed) [m/s]


class LQRController:
    """Gain-scheduled discrete LQR steering controller."""

    def __init__(
        self,
        model: DynamicBicycleModel,
        Q: np.ndarray,
        R: float | np.ndarray,
        dt: float,
        min_speed: float = 0.5,
        max_steer: float | None = 0.4189,
    ) -> None:
        """
        Args:
            model:     Dynamic bicycle model providing the error dynamics.
            Q:         State weight (4x4, symmetric positive semi-definite).
            R:         Steering weight (scalar or 1x1, positive).
            dt:        Controller sample time [s].
            min_speed: Speed [m/s] used for the gain when the car is slower
                       than this, since the model is invalid near standstill.
            max_steer: Steering limit [rad] (default: f1tenth_gym limit).
                       Use None to disable saturation.
        """
        self.model = model
        self.Q = np.asarray(Q, dtype=float)
        self.R = np.atleast_2d(np.asarray(R, dtype=float))
        self.dt = dt
        self.min_speed = min_speed
        self.max_steer = max_steer

        if self.Q.shape != (4, 4):
            raise ValueError(f"Q must be 4x4, got shape {self.Q.shape}")
        if self.R.shape != (1, 1) or self.R[0, 0] <= 0:
            raise ValueError("R must be a positive scalar")

    def compute_gain(self, vx: float) -> np.ndarray:
        """Discrete LQR gain ``K`` (1x4) for longitudinal speed ``vx`` [m/s]."""
        vx = max(vx, self.min_speed)
        A, B1, _ = self.model.error_matrices(vx)
        Ad, Bd = self.model.discretize(A, B1, self.dt)
        P = solve_discrete_are(Ad, Bd, self.Q, self.R)
        return np.linalg.solve(self.R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)

    def feedforward(self, K: np.ndarray, vx: float, kappa: float) -> float:
        """Rajamani's feedforward steering [rad] for path curvature ``kappa`` [1/m]."""
        p = self.model.p
        L = p.lf + p.lr
        k3 = K[0, 2]
        return (
            p.m * vx**2 * kappa / L
            * (p.lr / (2 * p.c_af) - p.lf / (2 * p.c_ar) + p.lf / (2 * p.c_ar) * k3)
            + L * kappa
            - p.lr * kappa * k3
        )

    def compute(self, x: np.ndarray, vx: float, kappa: float) -> LQRResult:
        """One LQR step with diagnostics (feedback / feedforward parts, gain used).

        Args:
            x:     Error state ``[e1, e1_dot, e2, e2_dot]``.
            vx:    Current longitudinal speed [m/s].
            kappa: Curvature of the reference path at the closest point [1/m]
                   (positive for a left turn).
        """
        vx = max(vx, self.min_speed)
        K = self.compute_gain(vx)
        x = np.asarray(x, dtype=float).reshape(4, 1)
        delta_fb = float(-(K @ x)[0, 0])
        delta_ff = self.feedforward(K, vx, kappa)
        delta = delta_fb + delta_ff
        if self.max_steer is not None:
            delta = float(np.clip(delta, -self.max_steer, self.max_steer))
        return LQRResult(delta=delta, delta_fb=delta_fb, delta_ff=delta_ff, K=K.ravel().copy(), vx_gain=vx)

    def compute_steering(self, x: np.ndarray, vx: float, kappa: float) -> float:
        """Steering command [rad], saturated to ``max_steer`` if set (see ``compute``)."""
        return self.compute(x, vx, kappa).delta

    def design(self, vx: float) -> dict:
        """Model and design matrices at speed ``vx`` (for documentation / logging).

        Returns a dict of numpy arrays: continuous ``A, B1, B2``, discrete
        ``Ad, B1d, B2d``, ``Q, R``, Riccati solution ``P``, gain ``K`` and the
        closed-loop eigenvalues of ``Ad - B1d K``.
        """
        vx = max(vx, self.min_speed)
        A, B1, B2 = self.model.error_matrices(vx)
        Ad, Bd = self.model.discretize(A, np.hstack([B1, B2]), self.dt)
        B1d, B2d = Bd[:, :1], Bd[:, 1:]
        P = solve_discrete_are(Ad, B1d, self.Q, self.R)
        K = np.linalg.solve(self.R + B1d.T @ P @ B1d, B1d.T @ P @ Ad)
        return {
            "vx": vx, "dt": self.dt, "A": A, "B1": B1, "B2": B2, "Ad": Ad, "B1d": B1d, "B2d": B2d,
            "Q": self.Q, "R": self.R, "P": P, "K": K,
            "closed_loop_eigenvalues": np.linalg.eigvals(Ad - B1d @ K),
        }
