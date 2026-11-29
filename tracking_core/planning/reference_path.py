"""Reference path representation and path-tracking error computation.

The path is stored as uniformly resampled points with heading and curvature.
Given the vehicle pose and velocities, ``ReferencePath.tracking_error`` returns
the error state used by the Rajamani error model and the LQR controller:

    e1      lateral error of the CG, positive when the car is LEFT of the path [m]
    e1_dot  rate of lateral error: vy cos(e2) + vx sin(e2)                    [m/s]
    e2      heading error: psi - psi_path, wrapped to [-pi, pi)              [rad]
    e2_dot  rate of heading error: r - kappa vx  (r = yaw rate)              [rad/s]

Curvature ``kappa`` is positive for left turns (counter-clockwise).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def wrap_angle(angle):
    """Wrap an angle (scalar or array) to [-pi, pi)."""
    return (np.asarray(angle) + np.pi) % (2.0 * np.pi) - np.pi


def load_waypoints(
    filename: str,
    columns: tuple[int, int] = (0, 1),
    delimiter: str = ",",
    skiprows: int = 0,
) -> tuple[np.ndarray, np.ndarray]:
    """Read x, y waypoints from a CSV file (lines starting with ``#`` are ignored).

    The defaults read the first two columns as x and y, which matches the files
    in ``paths/`` and the centerline files of the F1TENTH racetracks repository
    (``x_m, y_m, w_tr_right_m, w_tr_left_m``). For raceline files
    (``s_m; x_m; y_m; ...``) use ``columns=(1, 2)`` and ``delimiter=";"``.
    """
    data = np.loadtxt(
        filename, delimiter=delimiter, comments="#", usecols=columns, skiprows=skiprows, ndmin=2
    )
    return data[:, 0], data[:, 1]


def looks_closed(x, y) -> bool:
    """Guess whether waypoints describe a closed loop.

    True if the last point is back at the first one (within two typical point
    spacings), e.g. a circle, a figure eight or a race track centerline.
    """
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    spacing = np.hypot(np.diff(x), np.diff(y))
    spacing = spacing[spacing > 1e-9]
    if spacing.size == 0:
        return False
    return bool(np.hypot(x[-1] - x[0], y[-1] - y[0]) <= 2.0 * np.median(spacing))


@dataclass(frozen=True)
class PathPoint:
    """Closest point on the path to a query position."""

    index: int            # index of the path segment start point
    s: float              # arc length along the path [m]
    x: float              # position of the closest point [m]
    y: float
    yaw: float            # path heading [rad]
    kappa: float          # path curvature [1/m]
    lateral_error: float  # signed distance to the path, positive to the left [m]


@dataclass(frozen=True)
class TrackingError:
    """Error state with respect to the reference path."""

    e1: float
    e1_dot: float
    e2: float
    e2_dot: float
    kappa: float  # path curvature at the closest point [1/m]
    s: float      # arc length at the closest point [m]

    def as_array(self) -> np.ndarray:
        """Return ``[e1, e1_dot, e2, e2_dot]``."""
        return np.array([self.e1, self.e1_dot, self.e2, self.e2_dot])


class ReferencePath:
    """A 2-D reference path with heading and curvature."""

    def __init__(
        self,
        x,
        y,
        closed: bool = False,
        ds: float = 0.05,
        smoothing_window: int = 9,
        search_window: float = 2.0,
    ) -> None:
        """
        Args:
            x, y:             Waypoint coordinates [m] (at least 3 points).
            closed:           True for a loop (e.g. a race track).
            ds:               Resampling spacing [m].
            smoothing_window: Moving-average window (number of points) applied to
                              the curvature, to reduce noise from raw waypoints.
                              Use 1 to disable smoothing.
            search_window:    Distance [m] around the previous closest point that
                              is searched first. This avoids jumping between
                              branches where the path crosses itself (e.g. a
                              figure eight).
        """
        x = np.asarray(x, dtype=float).ravel()
        y = np.asarray(y, dtype=float).ravel()
        if x.size != y.size or x.size < 3:
            raise ValueError("x and y must have the same length (at least 3 points)")
        if closed and np.hypot(x[-1] - x[0], y[-1] - y[0]) < 1e-9:
            x, y = x[:-1], y[:-1]  # drop a duplicated closing point

        self.closed = closed
        self.x, self.y = self._resample(x, y, ds, closed)
        self.n = self.x.size

        # Segment i goes from point i to point i+1 (wrapping around if closed).
        if closed:
            x_next, y_next = np.roll(self.x, -1), np.roll(self.y, -1)
            self._seg_dx = x_next - self.x
            self._seg_dy = y_next - self.y
        else:
            self._seg_dx = np.diff(self.x)
            self._seg_dy = np.diff(self.y)
        self._seg_len = np.hypot(self._seg_dx, self._seg_dy)

        self.s = np.concatenate(([0.0], np.cumsum(self._seg_len)))[: self.n]
        self.length = float(np.sum(self._seg_len))
        self.yaw, self.kappa = self._heading_and_curvature(smoothing_window)

        self._search_window = float(search_window)
        self._window_pts = max(int(np.ceil(search_window / ds)), 1)
        self._last_index: int | None = None

    # ------------------------------------------------------------------
    # Construction helpers
    # ------------------------------------------------------------------
    @classmethod
    def from_csv(
        cls,
        filename: str,
        closed: bool | None = None,
        columns: tuple[int, int] = (0, 1),
        delimiter: str = ",",
        skiprows: int = 0,
        **kwargs,
    ) -> ReferencePath:
        """Load a path from a CSV file (see ``load_waypoints`` for the format).

        Args:
            closed: True / False, or None to detect it with ``looks_closed``.
        """
        x, y = load_waypoints(filename, columns, delimiter, skiprows)
        if closed is None:
            closed = looks_closed(x, y)
        return cls(x, y, closed=closed, **kwargs)

    @staticmethod
    def _resample(x, y, ds, closed):
        """Resample a polyline to (approximately) uniform spacing ``ds``."""
        if closed:
            x, y = np.append(x, x[0]), np.append(y, y[0])
        d = np.hypot(np.diff(x), np.diff(y))
        keep = np.concatenate(([True], d > 1e-9))  # remove repeated points
        x, y = x[keep], y[keep]
        s_raw = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))))
        total = s_raw[-1]
        n = max(int(round(total / ds)), 3)
        s_new = np.linspace(0.0, total, n, endpoint=not closed)
        return np.interp(s_new, s_raw, x), np.interp(s_new, s_raw, y)

    def _heading_and_curvature(self, window):
        if self.closed:
            dx = np.roll(self.x, -1) - np.roll(self.x, 1)
            dy = np.roll(self.y, -1) - np.roll(self.y, 1)
            yaw = np.arctan2(dy, dx)
            h = self.length / self.n
            kappa = wrap_angle(np.roll(yaw, -1) - np.roll(yaw, 1)) / (2.0 * h)
        else:
            yaw = np.arctan2(np.gradient(self.y), np.gradient(self.x))
            kappa = np.gradient(np.unwrap(yaw), self.s)

        window = int(window)
        if window > 1:
            if window % 2 == 0:
                window += 1
            pad = window // 2
            mode = "wrap" if self.closed else "edge"
            kappa = np.convolve(np.pad(kappa, pad, mode=mode), np.ones(window) / window, "valid")
        return yaw, kappa

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------
    def reset_search(self, index: int | None = None) -> None:
        """Reset the closest-point search.

        Args:
            index: Segment index to search around on the next query (e.g. 0 to
                   start at the beginning of the path; useful when the start
                   point lies on a crossing, as in a figure eight). If None,
                   the next query searches the whole path.
        """
        self._last_index = index

    def project(self, px: float, py: float) -> PathPoint:
        """Find the closest point on the path to ``(px, py)``."""
        n_seg = self._seg_dx.size
        point = None
        if self._last_index is not None:
            offsets = np.arange(-self._window_pts, self._window_pts + 1)
            idx = self._last_index + offsets
            idx = idx % n_seg if self.closed else np.unique(np.clip(idx, 0, n_seg - 1))
            point = self._closest_on_segments(px, py, idx)
            if abs(point.lateral_error) > self._search_window:
                point = None  # lost track (e.g. pose jump): fall back to a global search
        if point is None:
            point = self._closest_on_segments(px, py, np.arange(n_seg))
        self._last_index = point.index
        return point

    def point_at(self, s: float) -> tuple[float, float, float, float]:
        """Interpolated ``(x, y, yaw, kappa)`` at arc length ``s`` [m].

        ``s`` wraps around for a closed path and is clamped to ``[0, length]``
        for an open path.
        """
        if self.closed:
            s = s % self.length
        else:
            s = min(max(s, 0.0), self.length)
        i = int(np.searchsorted(self.s, s, side="right") - 1)
        i = min(max(i, 0), self._seg_len.size - 1)
        t = min(max((s - self.s[i]) / self._seg_len[i], 0.0), 1.0)
        j = (i + 1) % self.n
        return (
            float(self.x[i] + t * self._seg_dx[i]),
            float(self.y[i] + t * self._seg_dy[i]),
            float(wrap_angle(self.yaw[i] + t * wrap_angle(self.yaw[j] - self.yaw[i]))),
            float(self.kappa[i] + t * (self.kappa[j] - self.kappa[i])),
        )

    def _closest_on_segments(self, px, py, idx) -> PathPoint:
        x0, y0 = self.x[idx], self.y[idx]
        dx, dy = self._seg_dx[idx], self._seg_dy[idx]
        t = np.clip(((px - x0) * dx + (py - y0) * dy) / (dx**2 + dy**2), 0.0, 1.0)
        cx, cy = x0 + t * dx, y0 + t * dy
        k = int(np.argmin((px - cx) ** 2 + (py - cy) ** 2))

        i, tk = int(idx[k]), float(t[k])
        j = (i + 1) % self.n
        seg_len = self._seg_len[i]
        tx, ty = dx[k] / seg_len, dy[k] / seg_len
        return PathPoint(
            index=i,
            s=float(self.s[i] + tk * seg_len),
            x=float(cx[k]),
            y=float(cy[k]),
            yaw=float(wrap_angle(self.yaw[i] + tk * wrap_angle(self.yaw[j] - self.yaw[i]))),
            kappa=float(self.kappa[i] + tk * (self.kappa[j] - self.kappa[i])),
            lateral_error=float(tx * (py - cy[k]) - ty * (px - cx[k])),
        )

    def tracking_error(
        self,
        x: float,
        y: float,
        yaw: float,
        vx: float,
        vy: float,
        yaw_rate: float,
    ) -> TrackingError:
        """Error state of the vehicle with respect to the path.

        Args:
            x, y:     Position of the vehicle CG in the path frame [m].
            yaw:      Vehicle heading [rad].
            vx, vy:   Longitudinal / lateral velocity in the body frame at the CG [m/s].
            yaw_rate: Yaw rate [rad/s].
        """
        p = self.project(x, y)
        e2 = float(wrap_angle(yaw - p.yaw))
        return TrackingError(
            e1=p.lateral_error,
            e1_dot=vy * np.cos(e2) + vx * np.sin(e2),
            e2=e2,
            e2_dot=yaw_rate - p.kappa * vx,
            kappa=p.kappa,
            s=p.s,
        )
