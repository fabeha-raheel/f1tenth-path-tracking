"""ROS 2 node: LQR path-tracking controller on the dynamic bicycle model (docs Section 3.2).

Parameters (config/lqr.yaml), in addition to the common ones of
``path_tracking_node.PathTrackingNode`` (config/sim.yaml, config/car.yaml):

    q_diag     diagonal of Q for [e1, e1_dot, e2, e2_dot]
    r          steering weight R
    min_speed  minimum speed used for the gain computation [m/s]

Extra logged columns: K1..K4 (gain used), delta_fb, delta_ff.
Model file: A, B1, B2, Ad, B1d, B2d, Q, R, P, K, closed-loop eigenvalues at the target speed.
"""

from __future__ import annotations

import numpy as np

from tracking_core.controllers.lqr import LQRController
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel
from tracking_ros.path_tracking_node import PathTrackingNode, VehicleState, run


class LQRNode(PathTrackingNode):
    CONTROLLER_NAME = "LQR"
    PREFIX = "lqr"

    def __init__(self) -> None:
        super().__init__("lqr_node")

    def setup_controller(self) -> None:
        self.declare_parameter("q_diag", [10.0, 0.0, 1.0, 0.0])
        self.declare_parameter("r", 1.0)
        self.declare_parameter("min_speed", 0.5)
        self.controller = LQRController(
            DynamicBicycleModel(self.vehicle),
            Q=np.diag(self.gp("q_diag")),
            R=self.gp("r"),
            dt=self.dt,
            min_speed=self.gp("min_speed"),
            max_steer=self.max_steer,
        )
        self._last = None

    def compute_steering(self, state: VehicleState) -> float:
        err = state.error
        self._last = self.controller.compute(err.as_array(), state.vx, err.kappa)
        return self._last.delta

    def extra_log(self) -> dict:
        if self._last is None:
            return {}
        K = self._last.K
        return {"K1": K[0], "K2": K[1], "K3": K[2], "K4": K[3],
                "delta_fb": self._last.delta_fb, "delta_ff": self._last.delta_ff}

    def controller_model(self) -> dict:
        d = self.controller.design(self.target_speed)
        return {
            "controller": "LQR",
            "model": "dynamic bicycle model, path-tracking error dynamics (Rajamani)",
            "state": ["e1", "e1_dot", "e2", "e2_dot"],
            "input": "delta",
            "disturbance": "psi_dot_des = kappa * vx",
            "note": "Matrices at the target speed; the gain is recomputed at the measured speed "
                    "every step (gain scheduling) - see columns K1..K4 in the data file.",
            "min_speed": self.gp("min_speed"),
            **d,
        }

    def controller_info(self) -> dict:
        K = self.controller.design(self.target_speed)["K"].ravel()
        return {
            "Q (diag)": str(list(self.gp("q_diag"))),
            "R": str(self.gp("r")),
            "Min speed (gain scheduling)": f"{self.gp('min_speed')} m/s",
            "LQR gain K at target speed": "[" + ", ".join(f"{k:.4f}" for k in K) + "]",
        }


def main(args=None) -> None:
    run(LQRNode, args)


if __name__ == "__main__":
    main()
