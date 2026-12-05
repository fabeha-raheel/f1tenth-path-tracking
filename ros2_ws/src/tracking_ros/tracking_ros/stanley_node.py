"""ROS 2 node: Stanley path-tracking controller (optional; not covered in the docs).

Parameters (config/stanley.yaml), in addition to the common ones of
``path_tracking_node.PathTrackingNode`` (config/sim.yaml, config/car.yaml):

    k       cross-track gain [1/s]
    k_soft  softening speed [m/s]
"""

from __future__ import annotations

from tracking_core.controllers.stanley import StanleyController
from tracking_ros.path_tracking_node import PathTrackingNode, VehicleState, run


class StanleyNode(PathTrackingNode):
    CONTROLLER_NAME = "Stanley"
    PREFIX = "stanley"

    def __init__(self) -> None:
        super().__init__("stanley_node")

    def setup_controller(self) -> None:
        self.declare_parameter("k", 2.0)
        self.declare_parameter("k_soft", 1.0)
        self.controller = StanleyController(
            wheelbase=self.wheelbase,
            k=self.gp("k"),
            k_soft=self.gp("k_soft"),
            max_steer=self.max_steer,
        )

    def compute_steering(self, state: VehicleState) -> float:
        self._last = self.controller.compute(self.ctrl_path, state.x_rear, state.y_rear, state.yaw, state.vx)
        return self._last.delta

    def extra_log(self) -> dict:
        r = getattr(self, "_last", None)
        if r is None:
            return {}
        return {"e_fa": r.e_fa, "e_psi": r.e_psi, "heading_term": r.heading_term,
                "crosstrack_term": r.crosstrack_term}

    def controller_model(self) -> dict:
        return {"controller": "Stanley", "model": "kinematic bicycle model (front axle)",
                "wheelbase": self.wheelbase, "k": self.gp("k"), "k_soft": self.gp("k_soft"),
                "law": "delta = -e_psi - atan(k e_fa / (k_soft + v))"}

    def controller_info(self) -> dict:
        return {"Cross-track gain k": f"{self.gp('k')} 1/s", "Softening speed k_soft": f"{self.gp('k_soft')} m/s"}


def main(args=None) -> None:
    run(StanleyNode, args)


if __name__ == "__main__":
    main()
