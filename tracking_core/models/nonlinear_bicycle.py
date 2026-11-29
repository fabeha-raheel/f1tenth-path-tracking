"""Nonlinear dynamic bicycle model for simulation.

This is the nonlinear model that Rajamani's linear model (``dynamic_bicycle.py``)
is derived from. It is used to test controllers designed on the linear model.
Unlike the linear model it keeps:

    * the global pose (X, Y, psi) and the full trigonometry,
    * nonlinear slip angles (arctan instead of small-angle approximations),
    * a varying longitudinal speed vx,
    * optional friction saturation of the lateral tire forces.

State  ``[X, Y, psi, vx, vy, r]``:
    X, Y   position of the CG in the world frame [m]
    psi    heading [rad]
    vx, vy longitudinal / lateral velocity in the body frame [m/s]
    r      yaw rate [rad/s]

Inputs:
    delta  front steering angle [rad]
    ax     longitudinal acceleration from the drivetrain [m/s^2]

Equations::

    alpha_f = delta - atan((vy + lf r) / vx)
    alpha_r = -atan((vy - lr r) / vx)
    Fyf = 2 C_af alpha_f,  Fyr = 2 C_ar alpha_r   (optionally saturated at mu * Fz)

    X_dot   = vx cos(psi) - vy sin(psi)
    Y_dot   = vx sin(psi) + vy cos(psi)
    psi_dot = r
    vx_dot  = ax - Fyf sin(delta) / m + vy r
    vy_dot  = (Fyf cos(delta) + Fyr) / m - vx r
    r_dot   = (lf Fyf cos(delta) - lr Fyr) / Iz

The model is not valid near standstill (slip angles divide by vx).
"""

from __future__ import annotations

import numpy as np

from tracking_core.models.dynamic_bicycle import DynamicBicycleParams

GRAVITY = 9.81


class NonlinearDynamicBicycle:
    """Nonlinear single-track model with linear (optionally saturated) tires."""

    def __init__(
        self,
        params: DynamicBicycleParams,
        mu: float | None = None,
        max_steer: float | None = None,
    ) -> None:
        """
        Args:
            params:    Vehicle parameters (same as the linear model).
            mu:        Tire-road friction coefficient. If given, each axle's
                       lateral force is limited to ``mu * Fz`` (static axle load).
                       If None, tire forces are unlimited (purely linear tires).
            max_steer: Steering limit [rad] applied to the input, or None.
        """
        self.p = params
        self.max_steer = max_steer
        L = params.lf + params.lr
        if mu is None:
            self._fyf_max = self._fyr_max = np.inf
        else:
            self._fyf_max = mu * params.m * GRAVITY * params.lr / L
            self._fyr_max = mu * params.m * GRAVITY * params.lf / L

    def derivatives(self, state: np.ndarray, delta: float, ax: float) -> np.ndarray:
        """Continuous-time state derivative."""
        p = self.p
        _, _, psi, vx, vy, r = state
        if self.max_steer is not None:
            delta = np.clip(delta, -self.max_steer, self.max_steer)

        vx_safe = max(vx, 0.1)  # avoid division by zero near standstill
        alpha_f = delta - np.arctan((vy + p.lf * r) / vx_safe)
        alpha_r = -np.arctan((vy - p.lr * r) / vx_safe)
        fyf = np.clip(2 * p.c_af * alpha_f, -self._fyf_max, self._fyf_max)
        fyr = np.clip(2 * p.c_ar * alpha_r, -self._fyr_max, self._fyr_max)

        return np.array(
            [
                vx * np.cos(psi) - vy * np.sin(psi),
                vx * np.sin(psi) + vy * np.cos(psi),
                r,
                ax - fyf * np.sin(delta) / p.m + vy * r,
                (fyf * np.cos(delta) + fyr) / p.m - vx * r,
                (p.lf * fyf * np.cos(delta) - p.lr * fyr) / p.iz,
            ]
        )

    def step(self, state: np.ndarray, delta: float, ax: float, dt: float) -> np.ndarray:
        """Integrate one step with 4th-order Runge-Kutta (inputs held constant)."""
        f = self.derivatives
        k1 = f(state, delta, ax)
        k2 = f(state + 0.5 * dt * k1, delta, ax)
        k3 = f(state + 0.5 * dt * k2, delta, ax)
        k4 = f(state + dt * k3, delta, ax)
        return state + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
