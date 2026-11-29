"""Simple synthetic reference paths for testing.

All paths start at the origin heading along +x. Use ``transform_to_pose`` to
place a path at the vehicle's starting pose. Each generator returns
``(x, y, closed)`` which can be passed to ``ReferencePath(x, y, closed=closed)``.
"""

from __future__ import annotations

import numpy as np


def straight(length: float = 10.0, ds: float = 0.05):
    """Straight line of the given length [m]."""
    x = np.arange(0.0, length + ds, ds)
    return x, np.zeros_like(x), False


def circle(radius: float = 1.5, ds: float = 0.05, clockwise: bool = False):
    """Circle of the given radius [m].

    Counter-clockwise (turning left) by default; ``clockwise=True`` turns right.
    """
    n = max(int(np.ceil(2 * np.pi * radius / ds)), 8)
    th = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    side = -1.0 if clockwise else 1.0
    return radius * np.sin(th), side * radius * (1.0 - np.cos(th)), True


def figure_eight(radius: float = 1.5, ds: float = 0.05):
    """Figure eight made of a left circle followed by a right circle.

    The two circles touch at the origin, so the curvature switches sign there
    (a good test of the feedforward term and of tracking through a crossing).
    """
    n = max(int(np.ceil(2 * np.pi * radius / ds)), 8)
    th = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    x_left, y_left = radius * np.sin(th), radius * (1.0 - np.cos(th))
    x_right, y_right = radius * np.sin(th), -radius * (1.0 - np.cos(th))
    return np.concatenate((x_left, x_right)), np.concatenate((y_left, y_right)), True


def transform_to_pose(x, y, x0: float, y0: float, yaw0: float):
    """Rotate by ``yaw0`` and translate to ``(x0, y0)``."""
    c, s = np.cos(yaw0), np.sin(yaw0)
    x, y = np.asarray(x), np.asarray(y)
    return x0 + c * x - s * y, y0 + s * x + c * y
