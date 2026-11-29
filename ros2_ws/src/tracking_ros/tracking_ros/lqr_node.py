"""ROS 2 node running the LQR path-tracking controller.

The same node is used in simulation (f1tenth_gym_ros) and on the car; only the
parameter file changes (see ``config/lqr_sim.yaml`` and ``config/lqr_car.yaml``).

Reference path (one of):
    * ``path_file`` set, ``path_relative: false``: CSV in the map frame (e.g. a
      track centerline), used as is.
    * ``path_file`` set, ``path_relative: true``: CSV in the car's start frame
      (e.g. the test paths in ``paths/``), placed at the car's pose when the
      node receives its first pose.
    * ``path_file`` empty: synthetic ``path_type`` path, placed at the car's pose.

Subscribes:
    <pose_topic>      nav_msgs/Odometry  vehicle pose in the path frame
    <velocity_topic>  nav_msgs/Odometry  body-frame velocities (twist)
                      (may be the same topic as pose_topic)
Publishes:
    <drive_topic>     ackermann_msgs/AckermannDriveStamped  steering + speed
    /lqr/path         nav_msgs/Path                         reference path (RViz)
    /lqr/errors       std_msgs/Float64MultiArray
                      [e1, e1_dot, e2, e2_dot, kappa, delta, vx] for logging
"""

from __future__ import annotations

import math
import os

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray

from tracking_core.controllers.lqr import LQRController
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams
from tracking_core.planning import path_generators
from tracking_core.planning.reference_path import ReferencePath, load_waypoints, looks_closed


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def parse_closed(value) -> bool | None:
    """'auto' -> None (detect from the waypoints), 'true'/True -> True, 'false'/False -> False."""
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text == "auto":
        return None
    if text in ("true", "1", "yes"):
        return True
    if text in ("false", "0", "no"):
        return False
    raise ValueError(f"path_closed must be auto, true or false, got '{value}'")


class LQRNode(Node):
    def __init__(self) -> None:
        super().__init__("lqr_node")
        defaults = DynamicBicycleParams.f1tenth_gym_defaults()

        # ---- Parameters ----
        self.declare_parameter("pose_topic", "/ego_racecar/odom")
        self.declare_parameter("velocity_topic", "/ego_racecar/odom")
        self.declare_parameter("drive_topic", "/drive")
        self.declare_parameter("path_frame", "map")
        # Reference path (see module docstring)
        self.declare_parameter("path_file", "")
        self.declare_parameter("path_relative", False)
        self.declare_parameter(
            "path_closed", "auto", ParameterDescriptor(dynamic_typing=True)
        )  # auto | true | false
        self.declare_parameter("path_type", "circle")  # circle | figure8 | straight
        self.declare_parameter("path_radius", 1.5)
        self.declare_parameter("path_length", 5.0)
        # Control
        self.declare_parameter("target_speed", 1.0)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("q_diag", [10.0, 0.0, 1.0, 0.0])
        self.declare_parameter("r", 1.0)
        self.declare_parameter("min_speed", 0.5)
        self.declare_parameter("max_steer", 0.4189)
        # Distance from the pose frame origin forward to the CG [m]
        # (e.g. lr if the pose is at the rear axle, 0 if it is already the CG).
        self.declare_parameter("cg_offset", 0.0)
        # Vehicle parameters (defaults: f1tenth_gym car)
        self.declare_parameter("m", defaults.m)
        self.declare_parameter("iz", defaults.iz)
        self.declare_parameter("lf", defaults.lf)
        self.declare_parameter("lr", defaults.lr)
        self.declare_parameter("c_af", defaults.c_af)
        self.declare_parameter("c_ar", defaults.c_ar)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        params = DynamicBicycleParams(
            m=gp("m"), iz=gp("iz"), lf=gp("lf"), lr=gp("lr"), c_af=gp("c_af"), c_ar=gp("c_ar")
        )
        self.dt = 1.0 / gp("control_rate")
        self.target_speed = gp("target_speed")
        self.cg_offset = gp("cg_offset")
        self.path_frame = gp("path_frame")
        self.controller = LQRController(
            DynamicBicycleModel(params),
            Q=np.diag(gp("q_diag")),
            R=gp("r"),
            dt=self.dt,
            min_speed=gp("min_speed"),
            max_steer=gp("max_steer"),
        )

        # ---- Reference path ----
        self.path: ReferencePath | None = None
        self.path_file = os.path.expanduser(gp("path_file"))
        self.path_relative = gp("path_relative")
        self.path_closed = parse_closed(gp("path_closed"))
        self.waypoints = None  # raw (x, y) from path_file
        if self.path_file:
            self.waypoints = load_waypoints(self.path_file)
            if not self.path_relative:  # already in the map frame: use as is
                self._set_path(*self.waypoints, closed=self.path_closed, source=self.path_file)

        # ---- State ----
        self.pose_msg: Odometry | None = None
        self.vel_msg: Odometry | None = None
        self.finished = False

        # ---- ROS interfaces ----
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, gp("drive_topic"), 10)
        self.path_pub = self.create_publisher(Path, "/lqr/path", latched)
        self.err_pub = self.create_publisher(Float64MultiArray, "/lqr/errors", 10)

        pose_topic, vel_topic = gp("pose_topic"), gp("velocity_topic")
        self.create_subscription(Odometry, pose_topic, self._pose_cb, 10)
        if vel_topic != pose_topic:
            self.create_subscription(Odometry, vel_topic, self._vel_cb, 10)
        self._same_topic = vel_topic == pose_topic

        self.create_timer(self.dt, self._control_step)
        if self.path is not None:
            self._publish_path()
        self.get_logger().info(
            f"LQR node started: pose={pose_topic}, velocity={vel_topic}, "
            f"drive={gp('drive_topic')}, speed={self.target_speed} m/s"
        )

    # ------------------------------------------------------------------
    def _pose_cb(self, msg: Odometry) -> None:
        self.pose_msg = msg
        if self._same_topic:
            self.vel_msg = msg

    def _vel_cb(self, msg: Odometry) -> None:
        self.vel_msg = msg

    def _set_path(self, x, y, closed: bool | None, source: str) -> None:
        if closed is None:
            closed = looks_closed(x, y)
        self.path = ReferencePath(x, y, closed=closed)
        self.path.reset_search(0)  # start tracking from the beginning of the path
        kind = "closed loop" if closed else "open path"
        self.get_logger().info(f"Path: {source} ({kind}, {self.path.length:.2f} m)")

    def _make_path_at_pose(self, x0: float, y0: float, yaw0: float) -> None:
        """Place a start-frame path (relative CSV or synthetic) at the given pose."""
        if self.waypoints is not None:
            x, y = self.waypoints
            closed, source = self.path_closed, f"{self.path_file} (relative to start pose)"
        else:
            gp = lambda name: self.get_parameter(name).value  # noqa: E731
            kind = gp("path_type")
            if kind == "circle":
                x, y, closed = path_generators.circle(gp("path_radius"))
            elif kind == "figure8":
                x, y, closed = path_generators.figure_eight(gp("path_radius"))
            elif kind == "straight":
                x, y, closed = path_generators.straight(gp("path_length"))
            else:
                raise ValueError(f"Unknown path_type '{kind}'")
            source = f"synthetic {kind} at start pose"
        x, y = path_generators.transform_to_pose(x, y, x0, y0, yaw0)
        self._set_path(x, y, closed=closed, source=source)
        self._publish_path()

    def _publish_path(self) -> None:
        msg = Path()
        msg.header.frame_id = self.path_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in zip(self.path.x, self.path.y, self.path.yaw):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def _publish_drive(self, steering: float, speed: float) -> None:
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    def _control_step(self) -> None:
        if self.pose_msg is None or self.vel_msg is None:
            return  # waiting for data

        pose = self.pose_msg.pose.pose
        twist = self.vel_msg.twist.twist
        yaw = yaw_from_quaternion(pose.orientation)
        vx, vy, r = twist.linear.x, twist.linear.y, twist.angular.z

        # Shift from the pose frame origin to the CG
        x = pose.position.x + self.cg_offset * math.cos(yaw)
        y = pose.position.y + self.cg_offset * math.sin(yaw)
        vy = vy + self.cg_offset * r

        if self.path is None:
            self._make_path_at_pose(x, y, yaw)

        err = self.path.tracking_error(x, y, yaw, vx, vy, r)
        if not self.path.closed and err.s >= self.path.length - 0.2:
            if not self.finished:
                self.get_logger().info("Reached the end of the path, stopping.")
                self.finished = True
            self._publish_drive(0.0, 0.0)
            return

        delta = self.controller.compute_steering(err.as_array(), vx, err.kappa)
        self._publish_drive(delta, self.target_speed)

        self.err_pub.publish(
            Float64MultiArray(data=[err.e1, err.e1_dot, err.e2, err.e2_dot, err.kappa, delta, vx])
        )

    def stop(self) -> None:
        """Send a zero-speed command (called on shutdown)."""
        self._publish_drive(0.0, 0.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LQRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
