"""Common ROS 2 node for the path-tracking controllers.

``PathTrackingNode`` does everything that is the same for every controller:

* reads the parameters of the platform (``config/sim.yaml`` or ``config/car.yaml``),
* builds the reference path (CSV file, start-relative CSV file or synthetic path),
* subscribes to odometry, shifts the pose to the CG and computes the tracking
  errors (used for logging and the common performance metrics),
* optionally (``heading_source: imu``) replaces the odometry heading by the IMU
  gyro: the pose is dead-reckoned from the wheel speed and the gyro yaw rate.
  On the car, the VESC odometry computes the yaw rate from the *commanded*
  steering angle (v tan(delta) / wheelbase), which differs from the real yaw
  rate when the steering calibration or the wheelbase is not exact; the
  gyro measures it,
* limits the steering command to the servo range of the VESC
  (``steering_to_servo_gain/offset``, ``servo_min/max``), so the driver never
  has to clip it,
* runs the control loop, publishes the drive command and diagnostics,
* runs ONCE: the run ends at the end of an open path or after ``laps`` laps of
  a closed path; the car is then stopped, the results are saved (see
  ``run_logger.py``) and the node exits.

Run phases: waiting (no odometry yet) -> settling (optional, ``settle_time`` s of
zero-speed commands, used for the gyro bias calibration) -> running ->
stopping -> done (or aborted, if the controller reports it is not ready).

A controller node subclasses it and implements ``setup_controller()``,
``compute_steering()`` and ``controller_info()``, and optionally
``extra_log()``, ``controller_model()``, ``extra_plots()``, ``settle_sample()``
and ``ready()`` (see ``lqr_node.py``, ``lqg_node.py``, ``pure_pursuit_node.py``
and ``stanley_node.py``).

Reference path (one of):
    * ``path_file`` set, ``path_relative: false``: CSV in the pose frame (e.g. a
      track centerline), used as is.
    * ``path_file`` set, ``path_relative: true``: CSV in the car's start frame
      (e.g. the test paths in ``paths/``), placed at the car's pose when the
      node receives its first pose.
    * ``path_file`` empty: synthetic ``path_type`` path, placed at the car's pose.

Subscribes:
    <pose_topic>      nav_msgs/Odometry  vehicle pose in the path frame
    <velocity_topic>  nav_msgs/Odometry  body-frame velocities (twist)
    <imu_topic>       vesc_msgs/VescImuStamped or sensor_msgs/Imu (if the IMU is used)
Publishes:
    <drive_topic>         ackermann_msgs/AckermannDriveStamped  steering + speed
    /<prefix>/path        nav_msgs/Path               reference path (RViz)
    /<prefix>/errors      std_msgs/Float64MultiArray  [e1, e1_dot, e2, e2_dot, kappa, delta, vx]
"""

from __future__ import annotations

import datetime
import math
import os
from dataclasses import dataclass
from pathlib import Path as FsPath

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
from tracking_core.models.dynamic_bicycle import DynamicBicycleParams
from tracking_core.planning import path_generators
from tracking_core.planning.reference_path import (
    ReferencePath,
    TrackingError,
    load_waypoints,
    looks_closed,
)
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


@dataclass(frozen=True)
class VehicleState:
    """Vehicle state passed to the controllers at each step."""

    x_cg: float       # CG position [m]
    y_cg: float
    x_rear: float     # rear-axle position [m]
    y_rear: float
    yaw: float        # heading [rad]
    vx: float         # longitudinal speed [m/s]
    vy_cg: float      # lateral velocity at the CG [m/s] (0 on the car: not measured)
    yaw_rate: float   # [rad/s]
    error: TrackingError  # tracking errors of the CG (Section 2.3 of the docs)


class PathTrackingNode(Node):
    """Base class of the path-tracking controller nodes."""

    #: Display name of the controller (results summary, plot title)
    CONTROLLER_NAME = "controller"
    #: Prefix of the diagnostic topics and of the results folder names
    PREFIX = "controller"

    def __init__(self, node_name: str) -> None:
        super().__init__(node_name)
        defaults = DynamicBicycleParams.f1tenth_gym_defaults()

        # ---- Common parameters (config/sim.yaml, config/car.yaml) ----
        self.declare_parameter("platform", "")
        self.declare_parameter("pose_topic", "/ego_racecar/odom")
        self.declare_parameter("velocity_topic", "/ego_racecar/odom")
        self.declare_parameter("drive_topic", "/drive")
        self.declare_parameter("path_frame", "map")
        self.declare_parameter("path_file", "")
        self.declare_parameter("path_relative", False)
        self.declare_parameter("path_closed", "auto", ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("path_type", "circle")  # circle | figure8 | straight
        self.declare_parameter("path_radius", 1.5)
        self.declare_parameter("path_length", 5.0)
        self.declare_parameter("laps", 1)
        self.declare_parameter("stop_duration", 1.0)
        self.declare_parameter("save_results", True)
        self.declare_parameter("results_dir", "")
        self.declare_parameter("description", "")
        self.declare_parameter("run_name", "")         # names the run folder and prefixes its files
        self.declare_parameter("settle_time", 0.0)     # [s] zero-speed phase before the run
        self.declare_parameter("target_speed", 1.0)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("max_steer", 0.4189)
        self.declare_parameter("cg_offset", 0.0)
        # Heading source and IMU (gyro yaw rate)
        self.declare_parameter("heading_source", "odom")   # odom | imu
        self.declare_parameter("imu_topic", "/sensors/imu")
        self.declare_parameter("imu_msg_type", "vesc")     # vesc (VescImuStamped) | imu (sensor_msgs/Imu)
        self.declare_parameter("imu_yaw_rate_sign", 1.0)
        self.declare_parameter("imu_yaw_rate_scale", math.pi / 180.0)
        self.declare_parameter("imu_max_yaw_rate", 5.0)
        self.declare_parameter("imu_calibrate_bias", True)
        # VESC servo mapping (copy from f1tenth_stack/config/vesc.yaml); gain 0 = not used
        self.declare_parameter("steering_to_servo_gain", 0.0)
        self.declare_parameter("steering_to_servo_offset", 0.5)
        self.declare_parameter("servo_min", 0.0)
        self.declare_parameter("servo_max", 1.0)
        self.declare_parameter("m", defaults.m)
        self.declare_parameter("iz", defaults.iz)
        self.declare_parameter("lf", defaults.lf)
        self.declare_parameter("lr", defaults.lr)
        self.declare_parameter("c_af", defaults.c_af)
        self.declare_parameter("c_ar", defaults.c_ar)

        gp = self.gp
        self.vehicle = DynamicBicycleParams(
            m=gp("m"), iz=gp("iz"), lf=gp("lf"), lr=gp("lr"), c_af=gp("c_af"), c_ar=gp("c_ar")
        )
        self.wheelbase = self.vehicle.lf + self.vehicle.lr
        self.dt = 1.0 / gp("control_rate")
        self.target_speed = gp("target_speed")
        self.max_steer = gp("max_steer")
        self.steer_min, self.steer_max = self._steering_limits()
        self.cg_offset = gp("cg_offset")
        self.path_frame = gp("path_frame")
        self.laps = max(int(gp("laps")), 1)
        self.stop_duration = gp("stop_duration")
        self.settle_time = max(float(gp("settle_time")), 0.0)

        # ---- IMU ----
        self.heading_source = str(gp("heading_source")).lower()
        if self.heading_source not in ("odom", "imu"):
            raise ValueError(f"heading_source must be 'odom' or 'imu', got {self.heading_source!r}")
        self.needs_imu = False         # set by a controller that uses the gyro itself (LQG)
        self.imu_rate_raw: float | None = None   # latest gyro z [rad/s] (sign and scale applied)
        self.imu_count = 0
        self.gyro_bias = 0.0
        self.gyro_rejected = 0
        self._implausible = 0
        self._bias_samples: list[float] = []
        self.abort_reason: str | None = None   # set to stop the run safely
        self.fused: list[float] | None = None    # dead-reckoned pose [x, y, yaw] (heading_source imu)
        self._t_fused: float | None = None
        self.r_gyro: float | None = None         # gyro yaw rate of the current step (None: not available)

        # ---- Controller (subclass) ----
        self.setup_controller()
        self.use_imu_topic = self.heading_source == "imu" or self.needs_imu

        # ---- Reference path ----
        # self.path: CG tracking errors (logging, metrics); self.ctrl_path: an
        # identical copy for controllers that query the path themselves (pure
        # pursuit, Stanley), so their closest-point searches do not interfere.
        self.path: ReferencePath | None = None
        self.ctrl_path: ReferencePath | None = None
        self.path_source = ""
        self.path_file = os.path.expanduser(gp("path_file"))
        self.path_relative = gp("path_relative")
        self.path_closed = parse_closed(gp("path_closed"))
        self.waypoints = None
        if self.path_file:
            self.waypoints = load_waypoints(self.path_file)
            if not self.path_relative:
                self._set_path(*self.waypoints, closed=self.path_closed, source=self.path_file)

        # ---- Run state: waiting -> settling -> running -> stopping -> done ----
        self.state = "waiting"
        self.end_reason = ""
        self.t0: float | None = None
        self.settle_start: float | None = None
        self.stop_time: float | None = None
        self.s_prev: float | None = None
        self.progress = 0.0
        self.run_log = RunLogger()
        self.pose_msg: Odometry | None = None
        self.vel_msg: Odometry | None = None

        # ---- ROS interfaces ----
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, gp("drive_topic"), 10)
        self.path_pub = self.create_publisher(Path, f"/{self.PREFIX}/path", latched)
        self.err_pub = self.create_publisher(Float64MultiArray, f"/{self.PREFIX}/errors", 10)
        pose_topic, vel_topic = gp("pose_topic"), gp("velocity_topic")
        self.create_subscription(Odometry, pose_topic, self._pose_cb, 10)
        if vel_topic != pose_topic:
            self.create_subscription(Odometry, vel_topic, self._vel_cb, 10)
        self._same_topic = vel_topic == pose_topic
        if self.use_imu_topic:
            self._subscribe_imu()
        self.create_timer(self.dt, self._control_step)
        if self.path is not None:
            self._publish_path()
        self.get_logger().info(
            f"{self.CONTROLLER_NAME} node started: pose={pose_topic}, velocity={vel_topic}, "
            f"drive={gp('drive_topic')}, speed={self.target_speed} m/s, heading={self.heading_source}"
            + (f", IMU={gp('imu_topic')}" if self.use_imu_topic else "")
        )
        self.get_logger().info(f"Steering limits: [{self.steer_min:+.4f}, {self.steer_max:+.4f}] rad")
        if self.use_imu_topic and gp("imu_calibrate_bias") and self.settle_time <= 0:
            self.get_logger().warning("settle_time is 0: the gyro bias is not calibrated")

    # ------------------------------------------------------------------
    # To be implemented by the controller nodes
    # ------------------------------------------------------------------
    def setup_controller(self) -> None:
        """Declare the controller parameters and create the controller."""
        raise NotImplementedError

    def compute_steering(self, state: VehicleState) -> float:
        """Return the steering command [rad] for the current state."""
        raise NotImplementedError

    def controller_info(self) -> dict:
        """Controller settings shown in the results summary."""
        return {}

    def extra_log(self) -> dict:
        """Controller-specific values logged at the current step (extra CSV columns)."""
        return {}

    def controller_model(self) -> dict | None:
        """Model and controller design (matrices, gains) saved as <run>_model.json."""
        return None

    def extra_plots(self):
        """Optional callable f(col, out_dir, prefix, info) -> [(file, description)] for extra plots."""
        return None

    def settle_sample(self, state: VehicleState) -> None:
        """Called at every step of the settling phase (car stationary), e.g. to calibrate sensors."""

    def ready(self) -> tuple[bool, str]:
        """Called at the end of the settling phase; return (False, reason) to abort the run."""
        return True, ""

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def gp(self, name: str):
        return self.get_parameter(name).value

    def _pose_cb(self, msg: Odometry) -> None:
        self.pose_msg = msg
        if self._same_topic:
            self.vel_msg = msg

    def _vel_cb(self, msg: Odometry) -> None:
        self.vel_msg = msg

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _steering_limits(self) -> tuple[float, float]:
        """Steering range [rad]: +-max_steer, narrowed to the VESC servo range if configured.

        The VESC converts the steering angle to a servo position with
        servo = gain * delta + offset and clips it to [servo_min, servo_max]. With a
        negative gain (F1TENTH default), left steering (delta > 0) gives small servo values.
        """
        lo, hi = -float(self.max_steer), float(self.max_steer)
        g = float(self.gp("steering_to_servo_gain"))
        if g != 0.0:
            o = float(self.gp("steering_to_servo_offset"))
            a, b = (float(self.gp("servo_min")) - o) / g, (float(self.gp("servo_max")) - o) / g
            margin = 1e-3  # [rad] stay just inside, so rounding never triggers the driver's clipping
            lo, hi = max(lo, min(a, b) + margin), min(hi, max(a, b) - margin)
            if lo >= 0.0 or hi <= 0.0:
                raise ValueError(f"Servo limits leave no steering range ([{lo:.3f}, {hi:.3f}] rad): "
                                 "check steering_to_servo_gain/offset and servo_min/max")
        return lo, hi

    def _subscribe_imu(self) -> None:
        topic, msg_type = self.gp("imu_topic"), str(self.gp("imu_msg_type")).lower()
        self._imu_gain = float(self.gp("imu_yaw_rate_sign")) * float(self.gp("imu_yaw_rate_scale"))
        if msg_type == "vesc":
            try:
                from vesc_msgs.msg import VescImuStamped
            except ImportError as exc:
                raise RuntimeError(
                    "imu_msg_type is 'vesc' but vesc_msgs is not available: source the F1TENTH "
                    "driver workspace, or set imu_msg_type: imu (sensor_msgs/Imu)") from exc
            self.create_subscription(VescImuStamped, topic, lambda m: self._imu_cb(m.imu.angular_velocity.z), 50)
        elif msg_type == "imu":
            from sensor_msgs.msg import Imu
            self.create_subscription(Imu, topic, lambda m: self._imu_cb(m.angular_velocity.z), 50)
        else:
            raise ValueError(f"imu_msg_type must be 'vesc' or 'imu', got {msg_type!r}")

    def _imu_cb(self, gyro_z: float) -> None:
        self.imu_rate_raw = self._imu_gain * float(gyro_z)
        self.imu_count += 1

    def gyro_rate(self) -> float | None:
        """Bias-corrected gyro yaw rate [rad/s], or None if there is no plausible reading.
        Called once per control step; controllers read ``self.r_gyro``."""
        if self.imu_rate_raw is None:
            return None
        r = self.imu_rate_raw - self.gyro_bias
        limit = float(self.gp("imu_max_yaw_rate"))
        if abs(r) <= limit:
            self._implausible = 0
            return r
        self.gyro_rejected += 1
        self._implausible += 1
        if self._implausible >= 10 and self.state == "running":  # 0.2 s at 50 Hz
            self.abort_reason = (
                f"gyro yaw rate {r:+.1f} rad/s above imu_max_yaw_rate ({limit} rad/s) for 0.2 s: "
                "check imu_yaw_rate_scale (the VESC gyro is in deg/s: 0.0174533)")
        return None

    def _imu_ready(self) -> tuple[bool, str]:
        """IMU checks at the end of the settling phase (gyro bias calibration)."""
        if not self.use_imu_topic:
            return True, ""
        if self.imu_count == 0:
            return False, (f"no IMU messages on {self.gp('imu_topic')} (check imu_topic / imu_msg_type, "
                           "or set heading_source: odom and use_imu: false)")
        if self.gp("imu_calibrate_bias") and self._bias_samples:
            self.gyro_bias = float(sum(self._bias_samples) / len(self._bias_samples))
            self.get_logger().info(f"Gyro bias: {self.gyro_bias:+.4f} rad/s ({len(self._bias_samples)} samples)")
            if abs(self.gyro_bias) > 0.2:
                return False, (f"gyro bias {self.gyro_bias:+.3f} rad/s is implausibly large: the car moved "
                               "during settling, or imu_yaw_rate_scale is wrong (the VESC gyro is in deg/s: 0.0174533)")
        return True, ""

    def _update_fused_pose(self, x: float, y: float, yaw: float, vx: float, r_odom: float,
                           r_gyro: float | None, now: float) -> None:
        """Dead reckoning of the pose-frame origin with the wheel speed and the gyro yaw rate.

        Before the run (waiting, settling) the pose follows the odometry; from the start of
        the run, the heading is integrated from the gyro (the odometry yaw rate is used for
        a step without a plausible gyro reading).
        """
        if self.fused is None or self.state in ("waiting", "settling"):
            self.fused, self._t_fused = [x, y, yaw], now
            return
        dt = min(max(now - self._t_fused, 0.0), 0.2)
        self._t_fused = now
        r = r_gyro if r_gyro is not None else r_odom
        yaw_mid = self.fused[2] + 0.5 * r * dt
        self.fused[0] += vx * math.cos(yaw_mid) * dt
        self.fused[1] += vx * math.sin(yaw_mid) * dt
        self.fused[2] = math.atan2(math.sin(self.fused[2] + r * dt), math.cos(self.fused[2] + r * dt))

    def steering_applied(self, delta: float) -> None:
        """Called with the steering command actually sent (after all limits)."""

    def _set_path(self, x, y, closed: bool | None, source: str) -> None:
        if closed is None:
            closed = looks_closed(x, y)
        self.path = ReferencePath(x, y, closed=closed)
        self.ctrl_path = ReferencePath(x, y, closed=closed)
        self.path.reset_search(0)
        self.ctrl_path.reset_search(0)
        self.path_source = source
        kind = f"closed loop, {self.laps} lap(s) per run" if closed else "open path"
        self.get_logger().info(f"Path: {source} ({kind}, {self.path.length:.2f} m)")

    def _make_path_at_pose(self, x0: float, y0: float, yaw0: float) -> None:
        """Place a start-frame path (relative CSV or synthetic) at the CG pose."""
        if self.waypoints is not None:
            x, y = self.waypoints
            closed, source = self.path_closed, f"{self.path_file} (relative to start pose)"
        else:
            kind = self.gp("path_type")
            if kind == "circle":
                x, y, closed = path_generators.circle(self.gp("path_radius"))
            elif kind == "figure8":
                x, y, closed = path_generators.figure_eight(self.gp("path_radius"))
            elif kind == "straight":
                x, y, closed = path_generators.straight(self.gp("path_length"))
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
        yaw_odom = yaw_from_quaternion(pose.orientation)
        vx, vy_raw, r_odom = twist.linear.x, twist.linear.y, twist.angular.z
        now = self._now()

        # Yaw rate and pose: odometry, or dead reckoning with the gyro (heading_source: imu)
        r_gyro = self.gyro_rate() if self.use_imu_topic else None
        self.r_gyro = r_gyro   # for the controller (one plausibility check per step)
        if self.heading_source == "imu":
            self._update_fused_pose(pose.position.x, pose.position.y, yaw_odom, vx, r_odom, r_gyro, now)
            px, py, yaw = self.fused
            r = r_gyro if r_gyro is not None else r_odom
        else:
            px, py, yaw = pose.position.x, pose.position.y, yaw_odom
            r = r_odom
        c, s = math.cos(yaw), math.sin(yaw)

        # Pose frame origin -> CG -> rear axle
        x_cg = px + self.cg_offset * c
        y_cg = py + self.cg_offset * s
        vy_cg = vy_raw + self.cg_offset * r
        x_rear, y_rear = x_cg - self.vehicle.lr * c, y_cg - self.vehicle.lr * s

        if self.state == "waiting":
            if self.path is None:
                self._make_path_at_pose(x_cg, y_cg, yaw)
            self.settle_start = now
            self.state = "settling" if self.settle_time > 0 else "running"
            if self.state == "settling":
                self.get_logger().info(f"Settling for {self.settle_time:.1f} s (keep the car still)...")
            self.t0 = now

        err = self.path.tracking_error(x_cg, y_cg, yaw, vx, vy_cg, r)
        state = VehicleState(x_cg, y_cg, x_rear, y_rear, yaw, vx, vy_cg, r, err)

        if self.state == "settling":
            if self.use_imu_topic and self.imu_rate_raw is not None:
                self._bias_samples.append(self.imu_rate_raw)
            self.settle_sample(state)
            self._publish_drive(0.0, 0.0)
            if now - self.settle_start < self.settle_time:
                return
            ok, reason = self._imu_ready()
            if ok:
                ok, reason = self.ready()
            if not ok:
                self.get_logger().error(f"Run aborted: {reason}")
                self.end_reason = f"aborted: {reason}"
                self.state = "done"
                return
            self.state = "running"
            self.t0 = now
            if self.path.closed:
                self.path.reset_search(0)
            self.s_prev = None

        self._update_progress(err.s)

        if self.state == "running" and self.abort_reason:
            self.get_logger().error(f"Run aborted: {self.abort_reason}. Stopping.")
            self.end_reason = f"aborted: {self.abort_reason}"
            self.state = "stopping"
            self.stop_time = now
        elif self.state == "running" and self._run_complete(err.s):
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
                self.state = "done"  # run() saves the results and exits
        else:
            delta = float(self.compute_steering(state))
            delta = min(max(delta, self.steer_min), self.steer_max)
            self.steering_applied(delta)
            speed = self.target_speed

        self._publish_drive(delta, speed)
        self.err_pub.publish(
            Float64MultiArray(data=[err.e1, err.e1_dot, err.e2, err.e2_dot, err.kappa, delta, vx])
        )
        # controller-specific columns only while the controller runs (empty = NaN when stopping)
        extra = self.extra_log() if self.state == "running" else {}
        sensors = {}
        if self.use_imu_topic:
            sensors["r_imu"] = r_gyro if r_gyro is not None else math.nan
        if self.heading_source == "imu":
            sensors.update(x_odom=pose.position.x, y_odom=pose.position.y, yaw_odom=yaw_odom)
        self.run_log.log(
            t=now - self.t0, x=px, y=py, yaw=yaw,
            vx=vx, vy=vy_raw, yaw_rate=r_odom, x_cg=x_cg, y_cg=y_cg,
            s=err.s, progress=self.progress,
            e1=err.e1, e1_dot=err.e1_dot, e2=err.e2, e2_dot=err.e2_dot, kappa=err.kappa,
            delta=delta, speed_cmd=speed, **sensors, **extra,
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

        path_name = FsPath(self.path_file).stem if self.path_file else gp("path_type")
        run_name = gp("run_name").strip()
        name = run_name or f"{self.PREFIX}_{path_name}"
        results_dir = FsPath(gp("results_dir") or str(REPO_ROOT / "results")).expanduser()
        if run_name:
            out_dir, prefix = results_dir / run_name, f"{run_name}_"
        else:
            out_dir = results_dir / f"{datetime.datetime.now().strftime('%Y%m%d-%H%M%S')}_{name}"
            prefix = ""
        now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        info = {
            "Run name": name,
            "Description": gp("description"),
            "Controller": self.CONTROLLER_NAME,
            "Date": now_str,
            "Platform": gp("platform") or "(not set)",
            "Run ended": self.end_reason,
            "Path": self.path_source,
            "Path type": f"closed loop, {self.laps} lap(s)" if self.path.closed else "open path",
            "Path length": f"{self.path.length:.2f} m",
            "Pose topic / frame": f"{gp('pose_topic')} / {self.path_frame}",
            "Heading source": ("IMU gyro (pose dead-reckoned from wheel speed + gyro)"
                               if self.heading_source == "imu" else "odometry"),
            "IMU topic / gyro bias": (f"{gp('imu_topic')} ({gp('imu_msg_type')}, scale "
                                      f"{self._imu_gain:+.6g}) / {self.gyro_bias:+.4f} rad/s, "
                                      f"{self.gyro_rejected} implausible readings rejected"
                                      if self.use_imu_topic else "not used"),
            "Pose frame": self.path_frame,
            "Target speed": f"{self.target_speed} m/s",
            "Control rate": f"{gp('control_rate')} Hz",
            **self.controller_info(),
            "Max steer": f"{self.max_steer} rad",
            "Steering limits (incl. servo range)": f"[{self.steer_min:+.4f}, {self.steer_max:+.4f}] rad",
            "CG offset": f"{self.cg_offset} m",
            "Vehicle (m, iz, lf, lr, c_af, c_ar)": ", ".join(
                f"{gp(k):g}" for k in ("m", "iz", "lf", "lr", "c_af", "c_ar")
            ),
            "max_steer": [self.steer_min, self.steer_max],
        }
        metadata = {
            "run_name": name,
            "controller": self.PREFIX,
            "controller_name": self.CONTROLLER_NAME,
            "description": gp("description"),
            "date": now_str,
            "platform": gp("platform"),
            "run_ended": self.end_reason,
            "path_file": self.path_file,
            "path_name": path_name,
            "path_closed": bool(self.path.closed),
            "path_length_m": float(self.path.length),
            "laps": self.laps,
            "target_speed_mps": float(self.target_speed),
            "dt": float(self.dt),
            "max_steer_rad": self.max_steer,
            "steering_limits_rad": [self.steer_min, self.steer_max],
            "heading_source": self.heading_source,
            "imu": ({k: gp(k) for k in ("imu_topic", "imu_msg_type", "imu_yaw_rate_sign", "imu_yaw_rate_scale",
                                        "imu_max_yaw_rate")} | {"gyro_bias_rad_s": self.gyro_bias,
                                                                "gyro_samples_rejected": self.gyro_rejected}
                    if self.use_imu_topic else None),
            "servo": {k: gp(k) for k in ("steering_to_servo_gain", "steering_to_servo_offset", "servo_min", "servo_max")},
            "vehicle": {k: float(gp(k)) for k in ("m", "iz", "lf", "lr", "c_af", "c_ar")},
            "cg_offset_m": float(self.cg_offset),
        }
        model = self.controller_model()
        out = self.run_log.save(out_dir, prefix, self.path, info, metadata, model, self.extra_plots())
        self.get_logger().info(f"Results saved to {out}")


def run(node_class, args=None) -> None:
    """Create the node, run it until the run is done (or Ctrl+C), then save the results."""
    rclpy.init(args=args)
    node = node_class()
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
            print(f"[{node.get_name()}] Could not save results: {exc}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
