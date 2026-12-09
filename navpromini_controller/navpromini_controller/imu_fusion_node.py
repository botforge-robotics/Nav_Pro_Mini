#!/usr/bin/env python3
"""Raspberry Pi 9-DOF IMU Fusion & Industrial Calibration Action Server.

Subscribes to raw BNO055 AMG streams from ESP32 micro-ROS:
  - /imu/raw          (sensor_msgs/Imu, raw accel + gyro)
  - /imu/mag          (sensor_msgs/MagneticField, raw magnetometer)

Runs on-Pi calibration & 9-DOF Madgwick AHRS sensor fusion, publishing:
  - /imu                (sensor_msgs/Imu, fused quaternion + calibrated accel/gyro)
  - /imu/heading        (std_msgs/Float64, calibrated ENU compass heading in rad)
  - /imu/mag_calibrated (sensor_msgs/MagneticField)

Exposes ROS 2 Action Server:
  - /imu/calibrate      (navpromini_imu_interfaces/action/CalibrateImu)
    Modes: "gyro", "accel_level", "accel_6pos", "mag", "full"
"""

from __future__ import annotations

import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from navpromini_imu_interfaces.action import CalibrateImu
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Float64

from .imu_math import (
    GRAVITY_MPS2,
    ImuCalibration,
    MadgwickAHRS,
    calibrate_accel_6pos,
    calibrate_accel_level,
    calibrate_gyro_stationary,
    calibrate_magnetometer_ellipsoid,
    normalize_angle,
    quaternion_to_yaw,
    tilt_compensated_heading,
)

SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)


class ImuFusionNode(Node):
    def __init__(self) -> None:
        super().__init__("navpromini_imu_fusion")

        self.declare_parameter("raw_imu_topic", "imu/raw")
        self.declare_parameter("raw_mag_topic", "imu/mag")
        self.declare_parameter("fused_imu_topic", "imu")
        self.declare_parameter("heading_topic", "imu/heading")
        self.declare_parameter("calibrated_mag_topic", "imu/mag_calibrated")
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("madgwick_beta", 0.04)
        self.declare_parameter("magnetic_declination_rad", 0.0)
        self.declare_parameter("compass_offset_rad", 0.0)
        self.declare_parameter("axis_map", [0, 1, 2])
        self.declare_parameter("axis_sign", [1.0, 1.0, 1.0])
        self.declare_parameter("calib_path", "")

        self._raw_imu_topic = str(self.get_parameter("raw_imu_topic").value)
        self._raw_mag_topic = str(self.get_parameter("raw_mag_topic").value)
        self._fused_imu_topic = str(self.get_parameter("fused_imu_topic").value)
        self._heading_topic = str(self.get_parameter("heading_topic").value)
        self._cal_mag_topic = str(self.get_parameter("calibrated_mag_topic").value)
        self._cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self._frame_id = str(self.get_parameter("imu_frame_id").value)
        beta = float(self.get_parameter("madgwick_beta").value)
        calib_path_str = str(self.get_parameter("calib_path").value).strip()
        self._calib_path = calib_path_str if calib_path_str else None

        self._calib = ImuCalibration.load(self._calib_path)
        # Apply YAML parameter overrides if no custom file override exists
        decl = float(self.get_parameter("magnetic_declination_rad").value)
        if decl != 0.0:
            self._calib.magnetic_declination_rad = decl
        comp_off = float(self.get_parameter("compass_offset_rad").value)
        if comp_off != 0.0:
            self._calib.compass_offset_rad = comp_off
        axis_map = list(self.get_parameter("axis_map").value)
        axis_sign = [float(x) for x in self.get_parameter("axis_sign").value]
        if len(axis_map) == 3:
            self._calib.axis_map = [int(x) for x in axis_map]
        if len(axis_sign) == 3:
            self._calib.axis_sign = axis_sign

        self._ahrs = MadgwickAHRS(beta=beta)
        self._ahrs_has_mag_init = False
        self._lock = threading.Lock()
        self._last_imu_time: Optional[float] = None
        self._latest_raw_mag: Optional[Tuple[float, float, float]] = None
        self._latest_cal_mag: Optional[Tuple[float, float, float]] = None

        # Calibration sample buffers (populated when calibration is active)
        self._capturing = False
        self._capture_gyro: List[Tuple[float, float, float]] = []
        self._capture_accel: List[Tuple[float, float, float]] = []
        self._capture_mag: List[Tuple[float, float, float]] = []

        self._cb_group = ReentrantCallbackGroup()

        self._imu_pub = self.create_publisher(Imu, self._fused_imu_topic, 20)
        self._heading_pub = self.create_publisher(Float64, self._heading_topic, 20)
        self._cal_mag_pub = self.create_publisher(MagneticField, self._cal_mag_topic, 20)
        self._cmd_vel_pub = self.create_publisher(Twist, self._cmd_vel_topic, 10)

        self.create_subscription(
            Imu,
            self._raw_imu_topic,
            self._on_raw_imu,
            SENSOR_QOS,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            MagneticField,
            self._raw_mag_topic,
            self._on_raw_mag,
            SENSOR_QOS,
            callback_group=self._cb_group,
        )

        self._action_server = ActionServer(
            self,
            CalibrateImu,
            "imu/calibrate",
            execute_callback=self._execute_calibration,
            goal_callback=self._on_calib_goal,
            cancel_callback=self._on_calib_cancel,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"Pi 9-DOF IMU Fusion active: {self._raw_imu_topic} + {self._raw_mag_topic} "
            f"-> {self._fused_imu_topic} & {self._heading_topic} (action: /imu/calibrate)"
        )

    def _on_raw_mag(self, msg: MagneticField) -> None:
        raw = (
            float(msg.magnetic_field.x),
            float(msg.magnetic_field.y),
            float(msg.magnetic_field.z),
        )
        with self._lock:
            self._latest_raw_mag = raw
            remapped = tuple(float(x) for x in self._calib.apply_remap(raw))
            cal = self._calib.calibrate_mag(raw)
            self._latest_cal_mag = (float(cal[0]), float(cal[1]), float(cal[2]))
            if self._capturing:
                self._capture_mag.append(remapped)

        out = MagneticField()
        out.header = msg.header
        out.header.frame_id = self._frame_id
        out.magnetic_field.x = float(cal[0])
        out.magnetic_field.y = float(cal[1])
        out.magnetic_field.z = float(cal[2])
        out.magnetic_field_covariance = [
            1.0e-9, 0.0, 0.0,
            0.0, 1.0e-9, 0.0,
            0.0, 0.0, 1.0e-9,
        ]
        self._cal_mag_pub.publish(out)

    def _on_raw_imu(self, msg: Imu) -> None:
        now = time.monotonic()
        raw_acc = (
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.linear_acceleration.z),
        )
        raw_gyr = (
            float(msg.angular_velocity.x),
            float(msg.angular_velocity.y),
            float(msg.angular_velocity.z),
        )

        with self._lock:
            dt = (now - self._last_imu_time) if self._last_imu_time is not None else 0.04
            self._last_imu_time = now

            if self._capturing:
                rem_acc = tuple(float(x) for x in self._calib.apply_remap(raw_acc))
                rem_gyr = tuple(float(x) for x in self._calib.apply_remap(raw_gyr))
                self._capture_accel.append(rem_acc)
                self._capture_gyro.append(rem_gyr)

            cal_acc = self._calib.calibrate_accel(raw_acc)
            cal_gyr = self._calib.calibrate_gyro(raw_gyr)
            mag = self._latest_cal_mag
            decl = self._calib.magnetic_declination_rad
            comp_off = self._calib.compass_offset_rad

            acc_t = (float(cal_acc[0]), float(cal_acc[1]), float(cal_acc[2]))
            gyr_t = (float(cal_gyr[0]), float(cal_gyr[1]), float(cal_gyr[2]))

            # Deadband tiny stationary gyro noise
            if abs(gyr_t[0]) < 0.003 and abs(gyr_t[1]) < 0.003 and abs(gyr_t[2]) < 0.003:
                gyr_t = (0.0, 0.0, 0.0)

            # Reject severe local magnetic disturbances once calibrated (Earth field ~25-65 uT)
            mag_for_ahrs = mag
            if mag is not None and any(abs(v) > 1e-9 for v in self._calib.mag_hard_iron):
                m_norm = math.sqrt(mag[0] * mag[0] + mag[1] * mag[1] + mag[2] * mag[2])
                if m_norm < 15.0e-6 or m_norm > 120.0e-6:
                    mag_for_ahrs = None

            # Snap AHRS yaw to magnetic heading on first valid mag sample (avoids 15s convergence ramp)
            if not self._ahrs_has_mag_init and mag_for_ahrs is not None:
                self._ahrs.reset_from_accel_mag(acc_t, mag_for_ahrs)
                self._ahrs_has_mag_init = True

            qw, qx, qy, qz = self._ahrs.update(gyr_t, acc_t, mag_for_ahrs, dt)

            # Real-time gyro-driven, mag-anchored yaw:
            # MadgwickAHRS is NWU (0=North, CCW+); convert to ROS ENU (0=East, +pi/2=North).
            nwu_yaw = quaternion_to_yaw((qw, qx, qy, qz))
            compass_yaw = normalize_angle(nwu_yaw + (math.pi * 0.5) + decl + comp_off)

            # Rotate /imu orientation quaternion by +pi/2 around Z to match ROS ENU frame
            c45 = 0.7071067811865476
            ew = c45 * qw - c45 * qz
            ex = c45 * qx - c45 * qy
            ey = c45 * qy + c45 * qx
            ez = c45 * qz + c45 * qw

        fused = Imu()
        fused.header.stamp = self.get_clock().now().to_msg()
        fused.header.frame_id = self._frame_id
        fused.orientation.w = ew
        fused.orientation.x = ex
        fused.orientation.y = ey
        fused.orientation.z = ez
        fused.orientation_covariance = [
            0.002, 0.0, 0.0,
            0.0, 0.002, 0.0,
            0.0, 0.0, 0.005,
        ]
        fused.angular_velocity.x = gyr_t[0]
        fused.angular_velocity.y = gyr_t[1]
        fused.angular_velocity.z = gyr_t[2]
        fused.angular_velocity_covariance = [
            0.001, 0.0, 0.0,
            0.0, 0.001, 0.0,
            0.0, 0.0, 0.0005,
        ]
        fused.linear_acceleration.x = acc_t[0]
        fused.linear_acceleration.y = acc_t[1]
        fused.linear_acceleration.z = acc_t[2]
        fused.linear_acceleration_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01,
        ]
        self._imu_pub.publish(fused)

        h_msg = Float64()
        h_msg.data = float(compass_yaw)
        self._heading_pub.publish(h_msg)

    # ==================== Calibration Action Server ====================

    def _on_calib_goal(self, goal_request: CalibrateImu.Goal) -> GoalResponse:
        mode = (goal_request.mode or "full").strip().lower()
        if mode not in ("gyro", "accel_level", "accel_6pos", "mag", "full"):
            self.get_logger().warn(f"Rejected unknown calibration mode: {mode!r}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_calib_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _start_capture(self) -> None:
        with self._lock:
            self._capture_gyro.clear()
            self._capture_accel.clear()
            self._capture_mag.clear()
            self._capturing = True

    def _stop_capture(self) -> Tuple[List, List, List]:
        with self._lock:
            self._capturing = False
            return (
                list(self._capture_gyro),
                list(self._capture_accel),
                list(self._capture_mag),
            )

    def _publish_stop(self) -> None:
        self._cmd_vel_pub.publish(Twist())

    def _collect_window(
        self,
        goal_handle,
        stage: str,
        instruction: str,
        duration_sec: float,
        base_pct: float,
        span_pct: float,
        auto_rotate: bool = False,
    ) -> Optional[Tuple[List, List, List]]:
        self._start_capture()
        start = time.monotonic()
        fb = CalibrateImu.Feedback()
        fb.stage = stage
        fb.instruction = instruction

        try:
            while True:
                if goal_handle.is_cancel_requested:
                    self._stop_capture()
                    if auto_rotate:
                        self._publish_stop()
                    return None

                elapsed = time.monotonic() - start
                frac = min(1.0, elapsed / max(duration_sec, 0.5))
                if auto_rotate:
                    t = Twist()
                    t.angular.z = 0.40
                    self._cmd_vel_pub.publish(t)

                with self._lock:
                    count = (
                        len(self._capture_mag)
                        if "mag" in stage
                        else len(self._capture_accel)
                    )

                fb.progress_pct = float(base_pct + frac * span_pct)
                fb.samples_collected = int(count)
                fb.residual_error = 0.0
                goal_handle.publish_feedback(fb)

                if elapsed >= duration_sec:
                    break
                time.sleep(0.2)
        finally:
            if auto_rotate:
                self._publish_stop()

        return self._stop_capture()

    def _detect_dominant_face(self, accel_samples: List[Tuple[float, float, float]]) -> Optional[str]:
        if len(accel_samples) < 10:
            return None
        arr = np.asarray(accel_samples, dtype=np.float64)
        mean = np.mean(arr, axis=0)
        std = float(np.linalg.norm(np.std(arr, axis=0)))
        if std > 0.45:
            return None
        idx = int(np.argmax(np.abs(mean)))
        val = mean[idx]
        if abs(val) < 7.0:
            return None
        labels = [("X", "+X", "-X"), ("Y", "+Y", "-Y"), ("Z", "+Z", "-Z")]
        return labels[idx][1] if val > 0 else labels[idx][2]

    def _collect_stationary_until_confident(
        self,
        goal_handle,
        stage: str,
        label: str,
        base_pct: float,
        span_pct: float,
        min_quality: float,
        max_sem: float,
        min_sec: float = 2.0,
        max_sec: float = 15.0,
    ) -> Optional[Tuple[List, List, List]]:
        """Capture stationary samples until statistical confidence & accuracy converge."""
        self._start_capture()
        start = time.monotonic()
        fb = CalibrateImu.Feedback()
        fb.stage = stage
        is_gyro = stage == "gyro_bias"

        try:
            while True:
                if goal_handle.is_cancel_requested:
                    self._stop_capture()
                    return None

                elapsed = time.monotonic() - start
                with self._lock:
                    pts = list(self._capture_gyro if is_gyro else self._capture_accel)

                count = len(pts)
                quality = 0.0
                res = 0.0
                confident = False

                if count >= 40:
                    try:
                        if is_gyro:
                            _, res, quality = calibrate_gyro_stationary(pts)
                        else:
                            _, _, res, quality = calibrate_accel_level(pts)
                        sem = res / math.sqrt(count)
                        confident = (
                            elapsed >= min_sec
                            and quality >= min_quality
                            and sem <= max_sem
                        )
                    except ValueError:
                        # Motion detected — reset buffer and keep waiting
                        with self._lock:
                            self._capture_gyro.clear()
                            self._capture_accel.clear()
                        quality = 0.0
                        res = 9.9

                frac = min(1.0, max(elapsed / max_sec, quality if confident else 0.9 * (quality / max(min_quality, 1e-6)) * min(1.0, elapsed / min_sec)))
                fb.progress_pct = float(base_pct + min(1.0, frac) * span_pct)
                fb.samples_collected = int(count)
                fb.residual_error = float(res)
                fb.instruction = (
                    f"{label} (confidence {quality * 100.0:.0f}%, {count} samples)"
                )
                goal_handle.publish_feedback(fb)

                if confident or (elapsed >= max_sec and count >= 40):
                    break
                time.sleep(0.25)
        except Exception:
            self._stop_capture()
            raise

        return self._stop_capture()

    def _collect_mag_closed_loop(
        self,
        goal_handle,
        base_pct: float,
        span_pct: float,
        auto_rotate: bool,
        min_sec: float = 10.0,
        max_sec: float = 40.0,
        min_quality: float = 0.82,
        max_rel_err: float = 0.07,
    ) -> Optional[List[Tuple[float, float, float]]]:
        """Closed-loop magnetometer capture until >=360 deg spin AND fit confidence/accuracy converge."""
        self._start_capture()
        start = time.monotonic()
        fb = CalibrateImu.Feedback()
        fb.stage = "mag_ellipsoid"
        integrated_rad = 0.0
        last_t = start

        try:
            while True:
                if goal_handle.is_cancel_requested:
                    self._stop_capture()
                    if auto_rotate:
                        self._publish_stop()
                    return None

                now = time.monotonic()
                dt = now - last_t
                last_t = now
                elapsed = now - start

                if auto_rotate:
                    t = Twist()
                    t.angular.z = 0.40
                    self._cmd_vel_pub.publish(t)

                with self._lock:
                    mag_pts = list(self._capture_mag)
                    if self._capture_gyro:
                        gz = self._capture_gyro[-1][2] - self._calib.gyro_bias[2]
                        integrated_rad += abs(gz) * dt

                mag_count = len(mag_pts)
                deg_done = min(360.0, math.degrees(integrated_rad))
                fit_quality = 0.0
                rel_err = 0.0
                confident = False

                if elapsed >= min_sec and integrated_rad >= 2.0 * math.pi and mag_count >= 80:
                    try:
                        _, _, rel_err, fit_quality = calibrate_magnetometer_ellipsoid(mag_pts)
                        confident = fit_quality >= min_quality and rel_err <= max_rel_err
                    except ValueError:
                        fit_quality = 0.0

                rot_frac = min(1.0, deg_done / 360.0)
                qual_frac = min(1.0, fit_quality / max(min_quality, 1e-6)) if integrated_rad >= 2.0 * math.pi else 0.0
                frac = min(1.0, max(0.75 * rot_frac + 0.25 * qual_frac, elapsed / max_sec))
                fb.progress_pct = float(base_pct + frac * span_pct)
                fb.samples_collected = int(mag_count)
                fb.residual_error = float(rel_err)
                prefix = "Auto-rotating robot to calibrate compass" if auto_rotate else "Rotate robot 360° smoothly"
                if fit_quality > 0.0:
                    fb.instruction = (
                        f"Step 3/3: {prefix} ({deg_done:.0f}° | fit confidence {fit_quality * 100.0:.0f}%)"
                    )
                else:
                    fb.instruction = (
                        f"Step 3/3: {prefix} ({deg_done:.0f}° / 360°)"
                    )
                goal_handle.publish_feedback(fb)

                if confident or (elapsed >= max_sec and mag_count >= 40):
                    break
                time.sleep(0.25)
        finally:
            if auto_rotate:
                self._publish_stop()

        _, _, mag_samples = self._stop_capture()
        return mag_samples

    def _execute_calibration(self, goal_handle) -> CalibrateImu.Result:
        mode = (goal_handle.request.mode or "full").strip().lower()
        dur = float(goal_handle.request.duration_sec or 0.0)
        # Standardized closed-loop procedure auto-rotates by default unless explicitly disabled
        auto_rotate = bool(goal_handle.request.auto_rotate_robot) if mode != "" else True

        result = CalibrateImu.Result()
        quality_scores: List[float] = []

        try:
            # Step 1/3: Gyroscope zero-rate bias (confidence-driven stillness check)
            if mode in ("gyro", "full"):
                for attempt in range(5):
                    label = (
                        "Step 1/3: Hold robot still — calibrating Gyro bias"
                        if attempt == 0
                        else f"Step 1/3: Motion detected — hold still (retry {attempt}/4)"
                    )
                    captured = self._collect_stationary_until_confident(
                        goal_handle,
                        "gyro_bias",
                        label,
                        0.0,
                        25.0 if mode == "full" else 95.0,
                        min_quality=0.90,
                        max_sem=0.0015,
                    )
                    if captured is None:
                        goal_handle.canceled()
                        result.success = False
                        result.message = "Calibration canceled"
                        return result
                    try:
                        gyr_bias, g_res, g_q = calibrate_gyro_stationary(captured[0])
                        break
                    except ValueError as exc:
                        if attempt == 4:
                            raise
                        self.get_logger().warn(f"Gyro retry: {exc}")

                with self._lock:
                    self._calib.gyro_bias = gyr_bias
                quality_scores.append(g_q)
                self.get_logger().info(f"Gyro bias calibrated: {gyr_bias} (std={g_res:.5f})")

            # Step 2/3: Accelerometer level calibration (confidence-driven stillness check)
            if mode in ("accel_level", "full"):
                for attempt in range(5):
                    label = (
                        "Step 2/3: Keep robot level & still — calibrating Accelerometer"
                        if attempt == 0
                        else f"Step 2/3: Motion detected — keep level & still (retry {attempt}/4)"
                    )
                    captured = self._collect_stationary_until_confident(
                        goal_handle,
                        "accel_level",
                        label,
                        25.0 if mode == "full" else 0.0,
                        25.0 if mode == "full" else 95.0,
                        min_quality=0.88,
                        max_sem=0.015,
                    )
                    if captured is None:
                        goal_handle.canceled()
                        result.success = False
                        result.message = "Calibration canceled"
                        return result
                    try:
                        a_bias, a_scale, a_res, a_q = calibrate_accel_level(captured[1])
                        break
                    except ValueError as exc:
                        if attempt == 4:
                            raise
                        self.get_logger().warn(f"Accel retry: {exc}")

                with self._lock:
                    self._calib.accel_bias = a_bias
                    self._calib.accel_scale = a_scale
                quality_scores.append(a_q)
                self.get_logger().info(f"Accel level calibrated: bias={a_bias}, res={a_res:.4f}")

            # Optional 6-position tumble calibration
            if mode == "accel_6pos":
                faces_needed = ("+Z", "-Z", "+X", "-X", "+Y", "-Y")
                face_data: Dict[str, List[Tuple[float, float, float]]] = {}
                face_dur = dur if dur > 0.0 else 4.0

                for i, face in enumerate(faces_needed):
                    while face not in face_data:
                        if goal_handle.is_cancel_requested:
                            goal_handle.canceled()
                            result.success = False
                            result.message = "6-position calibration canceled"
                            return result

                        captured = self._collect_window(
                            goal_handle,
                            f"accel_6pos_{face}",
                            f"Orientation {i+1}/6: Place robot {face} UP and hold still...",
                            face_dur,
                            (i / 6.0) * 90.0,
                            90.0 / 6.0,
                        )
                        if captured is None:
                            goal_handle.canceled()
                            result.success = False
                            result.message = "Calibration canceled"
                            return result
                        detected = self._detect_dominant_face(captured[1])
                        if detected == face:
                            face_data[face] = captured[1]
                        else:
                            self.get_logger().warn(
                                f"Expected face {face}, detected {detected}; retrying..."
                            )

                a_bias, a_scale, a_res, a_q = calibrate_accel_6pos(face_data)
                with self._lock:
                    self._calib.accel_bias = a_bias
                    self._calib.accel_scale = a_scale
                quality_scores.append(a_q)
                self.get_logger().info(
                    f"Accel 6-pos calibrated: bias={a_bias}, scale={a_scale}, res={a_res:.4f}"
                )

            # Step 3/3: Closed-loop 360 deg magnetometer calibration
            if mode in ("mag", "full"):
                m_max = dur if dur > 0.0 else 35.0
                mag_samples = self._collect_mag_closed_loop(
                    goal_handle,
                    base_pct=50.0 if mode == "full" else 0.0,
                    span_pct=45.0 if mode == "full" else 95.0,
                    auto_rotate=auto_rotate,
                    min_sec=12.0,
                    max_sec=m_max,
                )
                if mag_samples is None:
                    goal_handle.canceled()
                    result.success = False
                    result.message = "Magnetometer calibration canceled"
                    return result

                hard, soft, m_res, m_q = calibrate_magnetometer_ellipsoid(mag_samples)
                with self._lock:
                    self._calib.mag_hard_iron = hard
                    self._calib.mag_soft_iron = soft
                quality_scores.append(m_q)
                self.get_logger().info(
                    f"Mag calibrated: hard={hard}, res={m_res:.4f}, quality={m_q:.2f}"
                )

            # Save calibration & reset AHRS orientation cleanly
            with self._lock:
                saved = self._calib.save(self._calib_path)
                self._ahrs.initialized = False
                self._ahrs_has_mag_init = False
                cal_snapshot = self._calib.to_dict()

            avg_q = float(sum(quality_scores) / max(len(quality_scores), 1))
            fb = CalibrateImu.Feedback()
            fb.stage = "complete"
            fb.instruction = f"Calibration saved to {saved}"
            fb.progress_pct = 100.0
            fb.samples_collected = 0
            fb.residual_error = 0.0
            goal_handle.publish_feedback(fb)

            goal_handle.succeed()
            result.success = True
            result.message = f"Calibration ({mode}) succeeded and saved to {saved}"
            result.gyro_bias = [float(x) for x in cal_snapshot["gyro_bias"]]
            result.accel_bias = [float(x) for x in cal_snapshot["accel_bias"]]
            result.accel_scale = [float(x) for x in cal_snapshot["accel_scale"]]
            result.mag_hard_iron = [float(x) for x in cal_snapshot["mag_hard_iron"]]
            result.mag_soft_iron = [
                float(x) for row in cal_snapshot["mag_soft_iron"] for x in row
            ]
            result.quality_score = avg_q
            result.saved_path = str(saved)
            return result

        except Exception as exc:
            self._stop_capture()
            self._publish_stop()
            self.get_logger().error(f"Calibration ({mode}) failed: {exc}")
            goal_handle.abort()
            result.success = False
            result.message = str(exc)
            return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuFusionNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
