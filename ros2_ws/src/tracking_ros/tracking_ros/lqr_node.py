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

A run happens ONCE: it ends at the end of an open path, or after ``laps`` laps
of a closed path. The node then commands zero speed for ``stop_duration``
seconds, saves the results (see ``run_logger.py``) and exits.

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

import datetime
import math
import os
from pathlib import Path as FsPath

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray

import tracking_core
from tracking_core.controllers.lqr import LQRController
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel, DynamicBicycleParams
from tracking_core.planning import path_generators
from tracking_core.planning.reference_path import ReferencePath, load_waypoints, looks_closed
from tracking_ros.run_logger import RunLogger

# Repository root (tracking_core is imported from the repository via PYTHONPATH)
REPO_ROOT = FsPath(list(tracking_core.__path__)[0]).resolve().parent

END_TOLERANCE = 0.2   # open path: run ends this far before the end [m]
LAP_TOLERANCE = 0.05  # closed path: run ends this far before completing the laps [m]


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
        self.declare_parameter("platform", "")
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
        # Run
        self.declare_parameter("laps", 1)              # laps of a closed path per run
        self.declare_parameter("stop_duration", 1.0)   # zero-speed commands after the run [s]
        self.declare_parameter("save_results", True)
        self.declare_parameter("results_dir", "")      # empty: <repository>/results
        self.declare_parameter("description", "")      # short note saved with the results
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
        self.gp = gp
        params = DynamicBicycleParams(
            m=gp("m"), iz=gp("iz"), lf=gp("lf"), lr=gp("lr"), c_af=gp("c_af"), c_ar=gp("c_ar")
        )
        self.dt = 1.0 / gp("control_rate")
        self.target_speed = gp("target_speed")
        self.cg_offset = gp("cg_offset")
        self.path_frame = gp("path_frame")
        self.laps = max(int(gp("laps")), 1)
        self.stop_duration = gp("stop_duration")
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
        self.path_source = ""
        self.path_file = os.path.expanduser(gp("path_file"))
        self.path_relative = gp("path_relative")
        self.path_closed = parse_closed(gp("path_closed"))
        self.waypoints = None  # raw (x, y) from path_file
        if self.path_file:
            self.waypoints = load_waypoints(self.path_file)
            if not self.path_relative:  # already in the map frame: use as is
                self._set_path(*self.waypoints, closed=self.path_closed, source=self.path_file)

        # ---- Run state ----
        # waiting -> running -> stopping -> done
        self.state = "waiting"
        self.end_reason = ""
        self.t0: float | None = None
        self.stop_time: float | None = None
        self.s_prev: float | None = None
        self.progress = 0.0  # distance travelled along the path [m]
        self.run_log = RunLogger()
        self.pose_msg: Odometry | None = None
        self.vel_msg: Odometry | None = None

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
    # Callbacks and helpers
    # ------------------------------------------------------------------
    def _pose_cb(self, msg: Odometry) -> None:
        self.pose_msg = msg
        if self._same_topic:
            self.vel_msg = msg

    def _vel_cb(self, msg: Odometry) -> None:
        self.vel_msg = msg

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_path(self, x, y, closed: bool | None, source: str) -> None:
        if closed is None:
            closed = looks_closed(x, y)
        self.path = ReferencePath(x, y, closed=closed)
        self.path.reset_search(0)  # start tracking from the beginning of the path
        self.path_source = source
        kind = f"closed loop, {self.laps} lap(s) per run" if closed else "open path"
        self.get_logger().info(f"Path: {source} ({kind}, {self.path.length:.2f} m)")

    def _make_path_at_pose(self, x0: float, y0: float, yaw0: float) -> None:
        """Place a start-frame path (relative CSV or synthetic) at the given pose."""
        gp = self.gp
        if self.waypoints is not None:
            x, y = self.waypoints
            closed, source = self.path_closed, f"{self.path_file} (relative to start pose)"
        else:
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

    def _update_progress(self, s: float) -> None:
        """Accumulate the distance travelled along the path (handles the lap wrap-around)."""
        if self.s_prev is None:
            self.s_prev = s
            return
        ds = s - self.s_prev
        if self.path.closed:
            half = 0.5 * self.path.length
            if ds < -half:
                ds += self.path.length
            elif ds > half:
                ds -= self.path.length
        self.progress += ds
        self.s_prev = s

    def _run_complete(self, s: float) -> bool:
        if self.path.closed:
            return self.progress >= self.laps * self.path.length - LAP_TOLERANCE
        return s >= self.path.length - END_TOLERANCE

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------
    def _control_step(self) -> None:
        if self.state == "done" or self.pose_msg is None or self.vel_msg is None:
            return

        pose = self.pose_msg.pose.pose
        twist = self.vel_msg.twist.twist
        yaw = yaw_from_quaternion(pose.orientation)
        vx, vy_raw, r = twist.linear.x, twist.linear.y, twist.angular.z

        # Shift from the pose frame origin to the CG
        x_cg = pose.position.x + self.cg_offset * math.cos(yaw)
        y_cg = pose.position.y + self.cg_offset * math.sin(yaw)
        vy_cg = vy_raw + self.cg_offset * r

        now = self._now()
        if self.state == "waiting":
            if self.path is None:
                self._make_path_at_pose(x_cg, y_cg, yaw)
            self.state = "running"
            self.t0 = now

        err = self.path.tracking_error(x_cg, y_cg, yaw, vx, vy_cg, r)
        self._update_progress(err.s)

        if self.state == "running" and self._run_complete(err.s):
            laps_note = f"{self.laps} lap(s), " if self.path.closed else ""
            self.end_reason = "completed"
            self.get_logger().info(
                f"Run complete ({laps_note}{self.progress:.2f} m along the path). Stopping."
            )
            self.state = "stopping"
            self.stop_time = now

        if self.state == "stopping":
            delta, speed = 0.0, 0.0
            if now - self.stop_time >= self.stop_duration:
                self.state = "done"  # main() saves the results and exits
        else:
            delta = self.controller.compute_steering(err.as_array(), vx, err.kappa)
            speed = self.target_speed

        self._publish_drive(delta, speed)
        self.err_pub.publish(
            Float64MultiArray(data=[err.e1, err.e1_dot, err.e2, err.e2_dot, err.kappa, delta, vx])
        )
        self.run_log.log(
            t=now - self.t0, x=pose.position.x, y=pose.position.y, yaw=yaw,
            vx=vx, vy=vy_raw, yaw_rate=r, x_cg=x_cg, y_cg=y_cg,
            s=err.s, progress=self.progress,
            e1=err.e1, e1_dot=err.e1_dot, e2=err.e2, e2_dot=err.e2_dot, kappa=err.kappa,
            delta=delta, speed_cmd=speed,
        )

    # ------------------------------------------------------------------
    # End of run
    # ------------------------------------------------------------------
    def stop(self) -> None:
        """Send a zero-speed command."""
        self._publish_drive(0.0, 0.0)

    def save_results(self) -> None:
        gp = self.gp
        if not gp("save_results"):
            return
        if len(self.run_log) < 2 or self.path is None:
            self.get_logger().warning("No run data recorded, nothing to save.")
            return
        if not self.end_reason:
            self.end_reason = "interrupted before completion"

        if self.path_file:
            name = FsPath(self.path_file).stem
        else:
            name = gp("path_type")
        name = f"lqr_{name}"
        results_dir = gp("results_dir") or str(REPO_ROOT / "results")
        info = {
            "Run name": name,
            "Description": gp("description"),
            "Controller": "LQR",
            "Date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "Platform": gp("platform") or "(not set)",
            "Run ended": self.end_reason,
            "Path": self.path_source,
            "Path type": f"closed loop, {self.laps} lap(s)" if self.path.closed else "open path",
            "Path length": f"{self.path.length:.2f} m",
            "Pose topic / frame": f"{gp('pose_topic')} / {self.path_frame}",
            "Pose frame": self.path_frame,
            "Target speed": f"{self.target_speed} m/s",
            "Control rate": f"{gp('control_rate')} Hz",
            "Q (diag)": str(list(gp("q_diag"))),
            "R": str(gp("r")),
            "Max steer": f"{gp('max_steer')} rad",
            "CG offset": f"{self.cg_offset} m",
            "Vehicle (m, iz, lf, lr, c_af, c_ar)": ", ".join(
                f"{gp(k):g}" for k in ("m", "iz", "lf", "lr", "c_af", "c_ar")
            ),
            "max_steer": gp("max_steer"),
        }
        out = self.run_log.save(results_dir, name, self.path, info)
        self.get_logger().info(f"Results saved to {out}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LQRNode()
    try:
        while rclpy.ok() and node.state != "done":
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node.stop()
        except Exception:
            pass
        try:
            node.save_results()
        except Exception as exc:  # never lose the shutdown because of a plotting error
            print(f"[lqr_node] Could not save results: {exc}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
