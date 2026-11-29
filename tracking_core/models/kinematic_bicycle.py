"""Kinematic bicycle (Ackermann steering) model.

Reference:
    R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012,
    Section 2.2 (kinematic model of lateral vehicle motion).

The kinematic model assumes that the wheels roll without slipping (no tire
slip angles): each wheel moves in the direction it points. This holds at low
speed and low lateral acceleration, which is where geometric controllers such
as pure pursuit and Stanley are typically used.

State ``[X, Y, psi, v]``:
    X, Y  position of the reference point in the world frame [m]
    psi   heading [rad]
    v     speed of the reference point [m/s]

Inputs:
    delta  front steering angle [rad]
    a      longitudinal acceleration [m/s^2]

Two reference points are supported:

* ``"rear"`` (rear-axle center, the ``base_link`` of the F1TENTH car;
  used by pure pursuit)::

      X_dot   = v cos(psi)
      Y_dot   = v sin(psi)
      psi_dot = v tan(delta) / L
      v_dot   = a

* ``"cg"`` (center of gravity, with the sideslip angle beta)::

      beta    = atan(lr tan(delta) / L)
      X_dot   = v cos(psi + beta)
      Y_dot   = v sin(psi + beta)
      psi_dot = v cos(beta) tan(delta) / L
      v_dot   = a

The path curvature followed by the rear axle is ``kappa = tan(delta) / L``,
so ``delta = atan(L kappa)`` (see ``steering_from_curvature``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class KinematicBicycleParams:
    """Geometric parameters of the vehicle.

    Attributes:
        wheelbase: Distance between the front and rear axles L [m].
        lr:        Distance from the CG to the rear axle [m] (only used with
                   the "cg" reference point).
        max_steer: Steering limit [rad], or None for no limit.
    """

    wheelbase: float
    lr: float
    max_steer: float | None = None

    @classmethod
    def f1tenth_gym_defaults(cls) -> KinematicBicycleParams:
        """Geometry of the default f1tenth_gym car (lf = 0.15875, lr = 0.17145)."""
        return cls(wheelbase=0.15875 + 0.17145, lr=0.17145, max_steer=0.4189)


def steering_from_curvature(kappa: float, wheelbase: float) -> float:
    """Steering angle [rad] for the rear axle to follow a path of curvature ``kappa`` [1/m]."""
    return math.atan(wheelbase * kappa)


def curvature_from_steering(delta: float, wheelbase: float) -> float:
    """Path curvature [1/m] of the rear axle for steering angle ``delta`` [rad]."""
    return math.tan(delta) / wheelbase


class KinematicBicycleModel:
    """Kinematic bicycle model with a rear-axle or CG reference point."""

    def __init__(self, params: KinematicBicycleParams, reference: str = "rear") -> None:
        if reference not in ("rear", "cg"):
            raise ValueError(f"reference must be 'rear' or 'cg', got '{reference}'")
        self.p = params
        self.reference = reference

    def derivatives(self, state: np.ndarray, delta: float, a: float = 0.0) -> np.ndarray:
        """Continuous-time state derivative for state ``[X, Y, psi, v]``."""
        _, _, psi, v = state
        if self.p.max_steer is not None:
            delta = float(np.clip(delta, -self.p.max_steer, self.p.max_steer))
        L = self.p.wheelbase
        if self.reference == "rear":
            return np.array([v * math.cos(psi), v * math.sin(psi), v * math.tan(delta) / L, a])
        beta = math.atan(self.p.lr * math.tan(delta) / L)
        return np.array(
            [
                v * math.cos(psi + beta),
                v * math.sin(psi + beta),
                v * math.cos(beta) * math.tan(delta) / L,
                a,
            ]
        )

    def step(self, state: np.ndarray, delta: float, a: float, dt: float) -> np.ndarray:
        """Integrate one step with 4th-order Runge-Kutta (inputs held constant)."""
        f = self.derivatives
        k1 = f(state, delta, a)
        k2 = f(state + 0.5 * dt * k1, delta, a)
        k3 = f(state + 0.5 * dt * k2, delta, a)
        k4 = f(state + dt * k3, delta, a)
        return state + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)

    def linearize(self, v: float, delta0: float = 0.0, psi0: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        """Jacobian linearization ``(A, B)`` about heading ``psi0``, steering ``delta0``, speed ``v``.

        State ``[X, Y, psi, v]``, input ``[delta, a]``. Rear-axle reference only.
        """
        if self.reference != "rear":
            raise NotImplementedError("linearize() is implemented for the rear-axle reference")
        L = self.p.wheelbase
        c, s = math.cos(psi0), math.sin(psi0)
        A = np.array(
            [
                [0.0, 0.0, -v * s, c],
                [0.0, 0.0, v * c, s],
                [0.0, 0.0, 0.0, math.tan(delta0) / L],
                [0.0, 0.0, 0.0, 0.0],
            ]
        )
        B = np.array(
            [
                [0.0, 0.0],
                [0.0, 0.0],
                [v / (L * math.cos(delta0) ** 2), 0.0],
                [0.0, 1.0],
            ]
        )
        return A, B
