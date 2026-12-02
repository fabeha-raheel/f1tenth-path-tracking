"""ROS 2 node: LQR path-tracking controller (see docs Section 3.3).

Parameters (config/lqr.yaml), in addition to the common ones of
``path_tracking_node.PathTrackingNode`` (config/sim.yaml, config/car.yaml):

    q_diag     diagonal of Q for [e1, e1_dot, e2, e2_dot]
    r          steering weight R
    min_speed  minimum speed used for the gain computation [m/s]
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

    def compute_steering(self, state: VehicleState) -> float:
        err = state.error
        return self.controller.compute_steering(err.as_array(), state.vx, err.kappa)

    def controller_info(self) -> dict:
        return {
            "Q (diag)": str(list(self.gp("q_diag"))),
            "R": str(self.gp("r")),
            "Min speed (gain scheduling)": f"{self.gp('min_speed')} m/s",
        }


def main(args=None) -> None:
    run(LQRNode, args)


if __name__ == "__main__":
    main()
