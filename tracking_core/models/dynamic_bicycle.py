"""Linear dynamic bicycle model (lateral dynamics), after Rajamani.

Reference:
    R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012,
    Chapter 2: Section 2.3 (bicycle model of lateral vehicle dynamics) and
    Section 2.5 (dynamic model in terms of errors with respect to the road).

Assumptions (as in Rajamani):
    * Constant longitudinal velocity ``vx`` (the model is linear for fixed vx).
    * Small slip angles, so the lateral tire forces are linear in slip angle.
    * Small steering angle.
    * ``c_af`` and ``c_ar`` are the cornering stiffness of ONE tire [N/rad].
      The factor 2 in the equations accounts for the two tires on each axle.

Two state-space forms are provided:

1. Vehicle-frame model, state ``x = [y, y_dot, psi, psi_dot]``::

       x_dot = A x + B delta

2. Path-tracking error model, state ``x = [e1, e1_dot, e2, e2_dot]``::

       x_dot = A x + B1 delta + B2 psi_dot_des

   where ``e1`` is the lateral (cross-track) error of the center of gravity,
   ``e2`` is the heading error, and ``psi_dot_des = vx / R`` is the yaw rate of
   the reference path (``R`` = path radius of curvature).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm


@dataclass(frozen=True)
class DynamicBicycleParams:
    """Physical parameters of the vehicle.

    Attributes:
        m:    Vehicle mass [kg].
        iz:   Yaw moment of inertia about the CG [kg m^2].
        lf:   Distance from the CG to the front axle [m].
        lr:   Distance from the CG to the rear axle [m].
        c_af: Cornering stiffness of one front tire [N/rad].
        c_ar: Cornering stiffness of one rear tire [N/rad].
    """

    m: float
    iz: float
    lf: float
    lr: float
    c_af: float
    c_ar: float

    @classmethod
    def f1tenth_gym_defaults(cls) -> DynamicBicycleParams:
        """Approximate parameters matching the default ``f1tenth_gym`` car.

        ``f1tenth_gym`` uses normalized cornering stiffnesses ``C_Sf`` and
        ``C_Sr`` [1/rad]. They are converted to Rajamani's per-tire cornering
        stiffness using the static axle loads:

            C_alpha_f = mu * C_Sf * m * g * lr / (lf + lr) / 2
            C_alpha_r = mu * C_Sr * m * g * lf / (lf + lr) / 2

        These values are only a starting point. For the real car, identify the
        parameters from measured data.
        """
        m, iz, lf, lr = 3.74, 0.04712, 0.15875, 0.17145
        mu, c_sf, c_sr, g = 1.0489, 4.718, 5.4562, 9.81
        wheelbase = lf + lr
        c_af = mu * c_sf * m * g * lr / wheelbase / 2.0
        c_ar = mu * c_sr * m * g * lf / wheelbase / 2.0
        return cls(m=m, iz=iz, lf=lf, lr=lr, c_af=c_af, c_ar=c_ar)


class DynamicBicycleModel:
    """Rajamani's linear dynamic bicycle model."""

    def __init__(self, params: DynamicBicycleParams) -> None:
        self.p = params

    # ------------------------------------------------------------------
    # Continuous-time models
    # ------------------------------------------------------------------
    def vehicle_frame_matrices(self, vx: float) -> tuple[np.ndarray, np.ndarray]:
        """Continuous-time ``(A, B)`` for state ``[y, y_dot, psi, psi_dot]``.

        Args:
            vx: Longitudinal velocity [m/s], must be > 0.

        Returns:
            A (4x4) and B (4x1), with the steering angle ``delta`` [rad] as input.
        """
        self._check_speed(vx)
        m, iz, lf, lr, caf, car = self._unpack()

        a22 = -(2 * caf + 2 * car) / (m * vx)
        a24 = -vx - (2 * caf * lf - 2 * car * lr) / (m * vx)
        a42 = -(2 * lf * caf - 2 * lr * car) / (iz * vx)
        a44 = -(2 * lf**2 * caf + 2 * lr**2 * car) / (iz * vx)

        A = np.array(
            [
                [0.0, 1.0, 0.0, 0.0],
                [0.0, a22, 0.0, a24],
                [0.0, 0.0, 0.0, 1.0],
                [0.0, a42, 0.0, a44],
            ]
        )
        B = np.array([[0.0], [2 * caf / m], [0.0], [2 * lf * caf / iz]])
        return A, B

    def error_matrices(self, vx: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Continuous-time ``(A, B1, B2)`` for state ``[e1, e1_dot, e2, e2_dot]``.

        Args:
            vx: Longitudinal velocity [m/s], must be > 0.

        Returns:
            A (4x4), B1 (4x1) for the steering angle ``delta`` [rad], and
            B2 (4x1) for the reference yaw rate ``psi_dot_des`` [rad/s], which
            acts as a known disturbance.
        """
        self._check_speed(vx)
        m, iz, lf, lr, caf, car = self._unpack()

        a22 = -(2 * caf + 2 * car) / (m * vx)
        a23 = (2 * caf + 2 * car) / m
        a24 = (-2 * caf * lf + 2 * car * lr) / (m * vx)
        a42 = -(2 * caf * lf - 2 * car * lr) / (iz * vx)
        a43 = (2 * caf * lf - 2 * car * lr) / iz
        a44 = -(2 * caf * lf**2 + 2 * car * lr**2) / (iz * vx)

        A = np.array(
            [
                [0.0, 1.0, 0.0, 0.0],
                [0.0, a22, a23, a24],
                [0.0, 0.0, 0.0, 1.0],
                [0.0, a42, a43, a44],
            ]
        )
        B1 = np.array([[0.0], [2 * caf / m], [0.0], [2 * caf * lf / iz]])
        B2 = np.array(
            [
                [0.0],
                [-(2 * caf * lf - 2 * car * lr) / (m * vx) - vx],
                [0.0],
                [-(2 * caf * lf**2 + 2 * car * lr**2) / (iz * vx)],
            ]
        )
        return A, B1, B2

    # ------------------------------------------------------------------
    # Discretization
    # ------------------------------------------------------------------
    @staticmethod
    def discretize(A: np.ndarray, B: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """Exact zero-order-hold discretization.

        Computes ``Ad = exp(A dt)`` and ``Bd = integral_0^dt exp(A s) ds B``
        using the matrix exponential of the augmented matrix ``[[A, B], [0, 0]]``.
        ``B`` may have several columns (e.g. ``np.hstack([B1, B2])``).

        Args:
            A:  Continuous-time state matrix (n x n).
            B:  Continuous-time input matrix (n x m).
            dt: Sample time [s], must be > 0.

        Returns:
            Ad (n x n) and Bd (n x m).
        """
        if dt <= 0:
            raise ValueError(f"dt must be positive, got {dt}")
        n, m = B.shape
        M = np.zeros((n + m, n + m))
        M[:n, :n] = A
        M[:n, n:] = B
        Md = expm(M * dt)
        return Md[:n, :n], Md[:n, n:]

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _unpack(self) -> tuple[float, float, float, float, float, float]:
        p = self.p
        return p.m, p.iz, p.lf, p.lr, p.c_af, p.c_ar

    @staticmethod
    def _check_speed(vx: float) -> None:
        # The model divides by vx and is not valid at (or near) standstill.
        if vx <= 0:
            raise ValueError(f"vx must be positive, got {vx}")
