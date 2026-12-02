"""ROS 2 node: pure pursuit path-tracking controller (see docs Section 3.1).

Parameters (config/pure_pursuit.yaml), in addition to the common ones of
``path_tracking_node.PathTrackingNode`` (config/sim.yaml, config/car.yaml):

    lookahead       base lookahead distance [m]
    lookahead_gain  extra lookahead per unit speed [s]
    lookahead_min   lower bound of the lookahead distance [m]
    lookahead_max   upper bound of the lookahead distance [m]

Also publishes the goal (lookahead) point for RViz:
    /pure_pursuit/goal   visualization_msgs/Marker
"""

from __future__ import annotations

from visualization_msgs.msg import Marker

from tracking_core.controllers.pure_pursuit import PurePursuitController
from tracking_ros.path_tracking_node import PathTrackingNode, VehicleState, run


class PurePursuitNode(PathTrackingNode):
    CONTROLLER_NAME = "Pure Pursuit"
    PREFIX = "pure_pursuit"

    def __init__(self) -> None:
        super().__init__("pure_pursuit_node")

    def setup_controller(self) -> None:
        self.declare_parameter("lookahead", 0.8)
        self.declare_parameter("lookahead_gain", 0.0)
        self.declare_parameter("lookahead_min", 0.3)
        self.declare_parameter("lookahead_max", 3.0)
        self.controller = PurePursuitController(
            wheelbase=self.wheelbase,
            lookahead=self.gp("lookahead"),
            lookahead_gain=self.gp("lookahead_gain"),
            lookahead_min=self.gp("lookahead_min"),
            lookahead_max=self.gp("lookahead_max"),
            max_steer=self.max_steer,
        )
        self.goal_pub = self.create_publisher(Marker, f"/{self.PREFIX}/goal", 10)

    def compute_steering(self, state: VehicleState) -> float:
        res = self.controller.compute(self.ctrl_path, state.x_rear, state.y_rear, state.yaw, state.vx)
        self._publish_goal(res.goal_x, res.goal_y)
        self._last = res
        return res.delta

    def extra_log(self) -> dict:
        r = getattr(self, "_last", None)
        if r is None:
            return {}
        return {"lookahead": r.lookahead, "goal_x": r.goal_x, "goal_y": r.goal_y,
                "goal_y_local": r.goal_y_local, "kappa_pursuit": r.kappa}

    def controller_model(self) -> dict:
        return {"controller": "Pure pursuit", "model": "kinematic bicycle model (rear axle)",
                "wheelbase": self.wheelbase, "lookahead": self.gp("lookahead"),
                "lookahead_gain": self.gp("lookahead_gain"), "lookahead_min": self.gp("lookahead_min"),
                "lookahead_max": self.gp("lookahead_max"),
                "law": "kappa = 2 y_G / L_d^2, delta = atan(L kappa)"}

    def _publish_goal(self, x: float, y: float) -> None:
        m = Marker()
        m.header.frame_id = self.path_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = "goal", 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.15
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.2, 1.0
        self.goal_pub.publish(m)

    def controller_info(self) -> dict:
        return {
            "Lookahead": f"{self.gp('lookahead')} m",
            "Lookahead gain": f"{self.gp('lookahead_gain')} s",
            "Lookahead limits": f"[{self.gp('lookahead_min')}, {self.gp('lookahead_max')}] m",
        }


def main(args=None) -> None:
    run(PurePursuitNode, args)


if __name__ == "__main__":
    main()
