"""LQG path-tracking controller: Kalman filter + LQR (with curvature feedforward).

The LQR of ``lqr.py`` needs the full error state ``x = [e1, e1_dot, e2, e2_dot]``.
On the car, only some of it is measured:

* ``e1`` and ``e2`` from the odometry pose and the reference path,
* the yaw rate ``r`` from the IMU gyro, which gives ``e2_dot = r - kappa vx``.

The lateral velocity ``vy`` (needed for ``e1_dot``) is NOT measured. The LQG
estimates the full state with a discrete Kalman filter on the same linear error
model that the LQR is designed on (separation principle) [Anderson & Moore]:

    model        x[k+1] = Ad x[k] + B1d delta[k] + B2d psi_dot_des[k] + w[k],   w ~ N(0, W)
    measurement  y[k]   = C x[k] + v[k],                                         v ~ N(0, V)

    C = [[1, 0, 0, 0],          e1
         [0, 0, 1, 0],          e2
         [0, 0, 0, 1]]          e2_dot (only if a yaw-rate measurement is used)

Each step (time-varying Kalman filter, because Ad, B1d, B2d depend on vx):

    predict   x_ = Ad x + B1d delta_prev + B2d psi_dot_des_prev,   P_ = Ad P Ad' + W
    update    L  = P_ C' (C P_ C' + V)^-1
              x  = x_ + L (y - C x_),   P = (I - L C) P_ (I - L C)' + L V L'
    control   delta = sat(-K x + delta_ff)          (same K and delta_ff as the LQR)
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_discrete_are

from tracking_core.controllers.lqr import LQRController
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel
from tracking_core.planning.reference_path import wrap_angle


@dataclass(frozen=True)
class LQGResult:
    """Steering command and diagnostics of one LQG step."""

    delta: float             # steering command (saturated) [rad]
    delta_fb: float          # feedback part -K x_hat [rad]
    delta_ff: float          # feedforward part [rad]
    x_hat: np.ndarray        # estimated error state [e1, e1_dot, e2, e2_dot], shape (4,)
    innovation: np.ndarray   # y - C x_pred, shape (n_meas,)
    K: np.ndarray            # LQR gain used, shape (4,)
    L: np.ndarray            # Kalman gain used, shape (4, n_meas)
    P_diag: np.ndarray       # diagonal of the estimate covariance, shape (4,)


class LQGController:
    """Kalman filter + LQR steering controller on the dynamic bicycle error model."""

    def __init__(
        self,
        model: DynamicBicycleModel,
        Q: np.ndarray,
        R: float | np.ndarray,
        dt: float,
        W: np.ndarray,
        V: np.ndarray,
        use_yaw_rate: bool = True,
        min_speed: float = 0.5,
        max_steer: float | None = 0.4189,
        P0: np.ndarray | None = None,
    ) -> None:
        """
        Args:
            model:        Dynamic bicycle model (error dynamics).
            Q, R:         LQR weights (see ``LQRController``).
            dt:           Sample time [s].
            W:            Process noise covariance (4x4, per step).
            V:            Measurement noise covariance: 2x2 for [e1, e2], or 3x3 for
                          [e1, e2, e2_dot] when ``use_yaw_rate`` is True.
            use_yaw_rate: Use the measured e2_dot (from a yaw-rate sensor) in the update.
            min_speed:    Minimum speed for the model / gain [m/s].
            max_steer:    Steering limit [rad], or None.
            P0:           Initial estimate covariance (default: diag of V-sized values).
        """
        self.lqr = LQRController(model, Q, R, dt, min_speed=min_speed, max_steer=max_steer)
        self.model = model
        self.dt = dt
        self.min_speed = min_speed
        self.max_steer = max_steer
        self.use_yaw_rate = use_yaw_rate
        self.C = np.array([[1.0, 0, 0, 0], [0, 0, 1.0, 0]] + ([[0, 0, 0, 1.0]] if use_yaw_rate else []))
        self.W = np.asarray(W, dtype=float)
        self.V = np.atleast_2d(np.asarray(V, dtype=float))
        m = self.C.shape[0]
        if self.W.shape != (4, 4):
            raise ValueError(f"W must be 4x4, got {self.W.shape}")
        if self.V.shape != (m, m):
            raise ValueError(f"V must be {m}x{m} for use_yaw_rate={use_yaw_rate}, got {self.V.shape}")
        self.P0 = np.diag([0.05**2, 0.2**2, 0.05**2, 0.2**2]) if P0 is None else np.asarray(P0, dtype=float)
        self.reset()

    def reset(self) -> None:
        """Forget the estimate (the next step initializes it from the measurement)."""
        self.x_hat: np.ndarray | None = None
        self.P = self.P0.copy()
        self._delta_prev = 0.0
        self._psi_dot_des_prev = 0.0

    def _discrete_model(self, vx: float):
        A, B1, B2 = self.model.error_matrices(vx)
        Ad, Bd = self.model.discretize(A, np.hstack([B1, B2]), self.dt)
        return Ad, Bd[:, :1], Bd[:, 1:]

    def _measurement(self, e1: float, e2: float, e2_dot: float | None):
        """Measurement vector with the matching C and V (the e2_dot row is dropped if it is missing)."""
        if self.use_yaw_rate and e2_dot is not None and np.isfinite(e2_dot):
            return np.array([e1, e2, e2_dot]), self.C, self.V
        return np.array([e1, e2]), self.C[:2], self.V[:2, :2]

    def compute(self, e1: float, e2: float, e2_dot: float | None, vx: float, kappa: float) -> LQGResult:
        """One LQG step.

        Args:
            e1:     Measured lateral error [m].
            e2:     Measured heading error [rad].
            e2_dot: Measured heading-error rate r_meas - kappa vx [rad/s]. None (or NaN) if not
                    used or not available in this step: the update then uses e1 and e2 only.
            vx:     Measured longitudinal speed [m/s].
            kappa:  Path curvature at the closest point [1/m].
        """
        v = max(vx, self.min_speed)
        y, C, V = self._measurement(e1, e2, e2_dot)
        Ad, B1d, B2d = self._discrete_model(v)

        if self.x_hat is None:  # initialize from the first measurement
            self.x_hat = np.array([e1, 0.0, e2, y[2] if len(y) == 3 else 0.0])
            x_pred, P_pred = self.x_hat.copy(), self.P.copy()
        else:  # predict with the input applied during the last step
            x_pred = Ad @ self.x_hat + B1d[:, 0] * self._delta_prev + B2d[:, 0] * self._psi_dot_des_prev
            P_pred = Ad @ self.P @ Ad.T + self.W

        innov = y - C @ x_pred
        innov[1] = float(wrap_angle(innov[1]))  # heading error difference
        S = C @ P_pred @ C.T + V
        L = P_pred @ C.T @ np.linalg.inv(S)
        self.x_hat = x_pred + L @ innov
        IKC = np.eye(4) - L @ C
        self.P = IKC @ P_pred @ IKC.T + L @ V @ L.T  # Joseph form (numerically robust)

        r = self.lqr.compute(self.x_hat, vx, kappa)
        self._delta_prev = r.delta
        self._psi_dot_des_prev = kappa * v
        return LQGResult(
            delta=r.delta, delta_fb=r.delta_fb, delta_ff=r.delta_ff, x_hat=self.x_hat.copy(),
            innovation=innov, K=r.K, L=L, P_diag=np.diag(self.P).copy(),
        )

    def set_applied_steering(self, delta: float) -> None:
        """Steering actually applied in the last step, if it was limited further after ``compute``
        (e.g. to the servo range); the next prediction uses it."""
        self._delta_prev = float(delta)

    def design(self, vx: float) -> dict:
        """LQR design plus the steady-state Kalman filter at speed ``vx`` (for logging).

        Adds to ``LQRController.design``: ``C, W, V``, the steady-state predicted
        covariance ``P_kf``, the steady-state Kalman gain ``L`` and the estimator
        eigenvalues of ``(I - L C) Ad``.
        """
        d = self.lqr.design(vx)
        Ad = d["Ad"]
        P_kf = solve_discrete_are(Ad.T, self.C.T, self.W, self.V)
        L = P_kf @ self.C.T @ np.linalg.inv(self.C @ P_kf @ self.C.T + self.V)
        d.update({
            "C": self.C, "W": self.W, "V": self.V, "P_kf": P_kf, "L": L,
            "estimator_eigenvalues": np.linalg.eigvals((np.eye(4) - L @ self.C) @ Ad),
        })
        return d
