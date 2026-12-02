"""ROS 2 node: LQG path-tracking controller (Kalman filter + LQR) on the dynamic bicycle model
(docs Section 3.4).

Measurements used by the Kalman filter:
    e1, e2   from the odometry pose and the reference path
    e2_dot   from the IMU gyro: r_imu - kappa * vx   (if use_imu is true)

The gyro bias is estimated during the settling phase (``settle_time`` s, car
standing still) and subtracted afterwards.

Parameters (config/lqg.yaml), in addition to the common ones of
``path_tracking_node.PathTrackingNode`` (config/sim.yaml, config/car.yaml):

    q_diag, r, min_speed   LQR weights and minimum speed (as for the LQR node)
    w_diag                 process noise covariance diag(W) for [e1, e1_dot, e2, e2_dot] (per step)
    v_diag                 measurement noise covariance diag(V) for [e1, e2, e2_dot]
    use_imu                use the gyro yaw rate as a measurement
    imu_topic              IMU topic (car: /sensors/imu from the VESC driver)
    imu_msg_type           "vesc" (vesc_msgs/VescImuStamped) or "imu" (sensor_msgs/Imu)
    imu_yaw_rate_sign      +1 or -1 (depends on how the IMU is mounted)
    imu_yaw_rate_scale     scale to rad/s. The VESC driver publishes the gyro in deg/s on both
                           /sensors/imu and /sensors/imu/raw, so the car uses 0.0174533 (pi/180)
    imu_max_yaw_rate       [rad/s] plausibility limit: larger readings are not used, and if they
                           persist (wrong units/scale) the run is stopped
    imu_calibrate_bias     estimate the gyro bias during the settling phase

Extra logged columns: r_imu, e1_meas, e2_meas, e2_dot_meas, e1_hat, e1_dot_hat,
e2_hat, e2_dot_hat, innov_e1, innov_e2, innov_e2_dot, P11..P44 (diagonal),
K1..K4, delta_fb, delta_ff.
Extra plot: <run>_estimation.png (measured vs estimated states).
"""

from __future__ import annotations

import math

import numpy as np

from tracking_core.controllers.lqg import LQGController
from tracking_core.models.dynamic_bicycle import DynamicBicycleModel
from tracking_ros.path_tracking_node import PathTrackingNode, VehicleState, run


class LQGNode(PathTrackingNode):
    CONTROLLER_NAME = "LQG"
    PREFIX = "lqg"

    def __init__(self) -> None:
        super().__init__("lqg_node")

    # ------------------------------------------------------------------
    def setup_controller(self) -> None:
        self.declare_parameter("q_diag", [10.0, 0.0, 1.0, 0.0])
        self.declare_parameter("r", 1.0)
        self.declare_parameter("min_speed", 0.5)
        self.declare_parameter("w_diag", [1e-6, 1e-3, 1e-6, 1e-2])
        self.declare_parameter("v_diag", [1e-4, 1e-4, 2.5e-3])
        self.declare_parameter("use_imu", True)
        self.declare_parameter("imu_topic", "/sensors/imu")
        self.declare_parameter("imu_msg_type", "vesc")
        self.declare_parameter("imu_yaw_rate_sign", 1.0)
        self.declare_parameter("imu_yaw_rate_scale", math.pi / 180.0)
        self.declare_parameter("imu_max_yaw_rate", 5.0)
        self.declare_parameter("imu_calibrate_bias", True)

        self.use_imu = bool(self.gp("use_imu"))
        v_diag = list(self.gp("v_diag"))
        V = np.diag(v_diag[:3] if self.use_imu else v_diag[:2])
        self.controller = LQGController(
            DynamicBicycleModel(self.vehicle),
            Q=np.diag(self.gp("q_diag")),
            R=self.gp("r"),
            dt=self.dt,
            W=np.diag(self.gp("w_diag")),
            V=V,
            use_yaw_rate=self.use_imu,
            min_speed=self.gp("min_speed"),
            max_steer=self.max_steer,
        )
        self.imu_rate_raw: float | None = None   # latest gyro z [rad/s] (sign + scale applied)
        self.imu_count = 0
        self.gyro_bias = 0.0
        self._bias_samples: list[float] = []
        self.imu_max = float(self.gp("imu_max_yaw_rate"))
        self._implausible = 0          # consecutive implausible gyro readings
        self.gyro_rejected = 0         # total gyro readings not used (above imu_max_yaw_rate)
        self._last = None
        self._meas = (math.nan, math.nan, math.nan, math.nan)
        self._imu_gain = float(self.gp("imu_yaw_rate_sign")) * float(self.gp("imu_yaw_rate_scale"))
        if self.use_imu:
            msg_type = str(self.gp("imu_msg_type")).lower()
            if msg_type == "vesc":
                try:
                    from vesc_msgs.msg import VescImuStamped
                except ImportError as exc:
                    raise RuntimeError(
                        "imu_msg_type is 'vesc' but vesc_msgs is not available: source the F1TENTH "
                        "driver workspace, or set imu_msg_type: imu (sensor_msgs/Imu)") from exc
                self.create_subscription(VescImuStamped, self.gp("imu_topic"),
                                         lambda m: self._imu_cb(m.imu.angular_velocity.z), 50)
            elif msg_type == "imu":
                from sensor_msgs.msg import Imu
                self.create_subscription(Imu, self.gp("imu_topic"),
                                         lambda m: self._imu_cb(m.angular_velocity.z), 50)
            else:
                raise ValueError(f"imu_msg_type must be 'vesc' or 'imu', got {msg_type!r}")

    def _imu_cb(self, gyro_z: float) -> None:
        self.imu_rate_raw = self._imu_gain * float(gyro_z)
        self.imu_count += 1

    def settle_sample(self, state: VehicleState) -> None:
        if self.use_imu and self.imu_rate_raw is not None:
            self._bias_samples.append(self.imu_rate_raw)

    def ready(self) -> tuple[bool, str]:
        if not self.use_imu:
            return True, ""
        if self.imu_count == 0:
            return False, (f"no IMU messages on {self.gp('imu_topic')} "
                           "(check imu_topic, or set use_imu: false in config/lqg.yaml)")
        if self.gp("imu_calibrate_bias") and self._bias_samples:
            self.gyro_bias = float(np.mean(self._bias_samples))
            if abs(self.gyro_bias) > 0.2:
                return False, (f"gyro bias {self.gyro_bias:+.3f} rad/s is implausibly large: the car moved "
                               "during settling, or imu_yaw_rate_scale is wrong (the VESC gyro is in deg/s: 0.0174533)")
            self.get_logger().info(f"Gyro bias: {self.gyro_bias:+.4f} rad/s "
                                   f"({len(self._bias_samples)} samples)")
        self.controller.reset()
        return True, ""

    # ------------------------------------------------------------------
    def compute_steering(self, state: VehicleState) -> float:
        err = state.error
        r_imu = (self.imu_rate_raw - self.gyro_bias) if (self.use_imu and self.imu_rate_raw is not None) else math.nan
        e2_dot_meas = None
        if self.use_imu and math.isfinite(r_imu):
            if abs(r_imu) <= self.imu_max:
                e2_dot_meas = r_imu - err.kappa * state.vx
                self._implausible = 0
            else:  # not physically possible for this car: do not feed it to the filter
                self.gyro_rejected += 1
                self._implausible += 1
                if self._implausible >= 10:  # 0.2 s at 50 Hz
                    self.abort_reason = (
                        f"gyro yaw rate {r_imu:+.1f} rad/s above imu_max_yaw_rate ({self.imu_max} rad/s) "
                        "for 0.2 s: check imu_yaw_rate_scale (the VESC gyro is in deg/s: 0.0174533)")
        self._last = self.controller.compute(err.e1, err.e2, e2_dot_meas, state.vx, err.kappa)
        self._meas = (r_imu, err.e1, err.e2,
                      r_imu - err.kappa * state.vx if self.use_imu else math.nan)
        return self._last.delta

    def extra_log(self) -> dict:
        if self._last is None:
            return {}
        res = self._last
        innov = list(res.innovation) + [math.nan] * (3 - len(res.innovation))
        r_imu, e1m, e2m, e2dm = self._meas
        out = {
            "r_imu": r_imu, "e1_meas": e1m, "e2_meas": e2m, "e2_dot_meas": e2dm,
            "e1_hat": res.x_hat[0], "e1_dot_hat": res.x_hat[1], "e2_hat": res.x_hat[2], "e2_dot_hat": res.x_hat[3],
            "innov_e1": innov[0], "innov_e2": innov[1], "innov_e2_dot": innov[2],
            "P11": res.P_diag[0], "P22": res.P_diag[1], "P33": res.P_diag[2], "P44": res.P_diag[3],
            "K1": res.K[0], "K2": res.K[1], "K3": res.K[2], "K4": res.K[3],
            "delta_fb": res.delta_fb, "delta_ff": res.delta_ff,
        }
        return out

    def controller_model(self) -> dict:
        d = self.controller.design(self.target_speed)
        return {
            "controller": "LQG (steady-state Kalman filter + LQR)",
            "model": "dynamic bicycle model, path-tracking error dynamics (Rajamani)",
            "state": ["e1", "e1_dot", "e2", "e2_dot"],
            "measurements": ["e1", "e2"] + (["e2_dot (IMU gyro)"] if self.use_imu else []),
            "input": "delta",
            "disturbance": "psi_dot_des = kappa * vx",
            "note": "Matrices at the target speed. The controller runs a time-varying Kalman filter "
                    "and recomputes the LQR gain at the measured speed every step.",
            "min_speed": self.gp("min_speed"),
            "imu_topic": self.gp("imu_topic") if self.use_imu else None,
            "imu_msg_type": self.gp("imu_msg_type") if self.use_imu else None,
            "imu_yaw_rate_sign": self.gp("imu_yaw_rate_sign"),
            "imu_yaw_rate_scale": self.gp("imu_yaw_rate_scale"),
            "gyro_samples_rejected": self.gyro_rejected,
            "gyro_bias_rad_s": self.gyro_bias,
            **d,
        }

    def controller_info(self) -> dict:
        d = self.controller.design(self.target_speed)
        return {
            "Q (diag)": str(list(self.gp("q_diag"))),
            "R": str(self.gp("r")),
            "W (diag)": str(list(self.gp("w_diag"))),
            "V (diag)": str(list(np.diag(self.controller.V))),
            "Measurements": "e1, e2" + (", e2_dot (IMU)" if self.use_imu else ""),
            "IMU topic / gyro bias": (f"{self.gp('imu_topic')} ({self.gp('imu_msg_type')}, scale "
                                      f"{self._imu_gain:+.6g}) / {self.gyro_bias:+.4f} rad/s, "
                                      f"{self.gyro_rejected} implausible readings rejected"
                                      if self.use_imu else "not used"),
            "Min speed (gain scheduling)": f"{self.gp('min_speed')} m/s",
            "LQR gain K at target speed": "[" + ", ".join(f"{k:.4f}" for k in d["K"].ravel()) + "]",
        }

    def extra_plots(self):
        return plot_estimation


def plot_estimation(col, out_dir, prefix, info):
    """Measured vs estimated error states (and innovations) of the Kalman filter."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if "e1_hat" not in col:
        return []
    t = col["t"]
    fig, axs = plt.subplots(5, 1, figsize=(11, 13), sharex=True)
    rows = [
        ("e1 [m]", [("e1_meas", "measured (odometry)", "-", 1.0), ("e1_hat", "estimated", "-", 1.4)]),
        ("ė1 [m/s]", [("e1_dot", "odometry-derived (vy = 0)", "-", 1.0), ("e1_dot_hat", "estimated", "-", 1.4)]),
        ("e2 [rad]", [("e2_meas", "measured (odometry)", "-", 1.0), ("e2_hat", "estimated", "-", 1.4)]),
        ("ė2 [rad/s]", [("e2_dot_meas", "measured (IMU gyro)", "-", 0.8), ("e2_dot", "odometry (kinematic r)", ":", 1.0),
                        ("e2_dot_hat", "estimated", "-", 1.4)]),
    ]
    for ax, (label, series) in zip(axs, rows):
        for key, name, ls, lw in series:
            if key in col and not np.all(np.isnan(col[key])):
                ax.plot(t, col[key], ls, lw=lw, label=name)
        ax.set_ylabel(label)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    ax = axs[4]
    for key, name in (("innov_e1", "e1 [m]"), ("innov_e2", "e2 [rad]"), ("innov_e2_dot", "ė2 [rad/s]")):
        if key in col and not np.all(np.isnan(col[key])):
            ax.plot(t, col[key], lw=0.9, label=name)
    ax.set_ylabel("innovation")
    ax.set_xlabel("time [s]")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")
    fig.suptitle(f"LQG state estimation: {info.get('Run name', '')}\n"
                 "(on the car there is no ground truth: measured = odometry / IMU)")
    fig.tight_layout()
    name = f"{prefix}estimation.png"
    fig.savefig(out_dir / name, dpi=150)
    plt.close(fig)
    return [(name, "measured vs estimated error states and Kalman filter innovations")]


def main(args=None) -> None:
    run(LQGNode, args)


if __name__ == "__main__":
    main()
