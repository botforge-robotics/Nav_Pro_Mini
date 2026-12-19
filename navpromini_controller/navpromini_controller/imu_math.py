"""Pure-Python + NumPy 9-DOF IMU fusion & industrial-standard calibration math.

Includes:
- Calibration persistence (gyro bias, accel 6-position bias+scale, mag 3D ellipsoid / 2D ellipse fit)
- Configurable chip-to-REP-103 axis remapping
- 9-DOF Madgwick AHRS gradient-descent sensor fusion (with 6-DOF fallback)
- Tilt-compensated magnetic compass heading (ENU yaw)
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

GRAVITY_MPS2 = 9.80665
DEFAULT_CALIB_PATHS = (
    Path("/etc/navpro/imu_calibration.json"),
    Path(os.path.expanduser("~/.navpromini_imu_calib.json")),
)


def default_calib_path() -> Path:
    env_path = os.environ.get("NAVPRO_IMU_CALIB_PATH")
    if env_path:
        return Path(env_path)
    for p in DEFAULT_CALIB_PATHS:
        if p.is_file():
            return p
    # Prefer /etc/navpro if writable, else user home
    etc_dir = DEFAULT_CALIB_PATHS[0].parent
    if etc_dir.is_dir() and os.access(etc_dir, os.W_OK):
        return DEFAULT_CALIB_PATHS[0]
    return DEFAULT_CALIB_PATHS[1]


@dataclass
class ImuCalibration:
    gyro_bias: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    accel_bias: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    accel_scale: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0])
    mag_hard_iron: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mag_soft_iron: List[List[float]] = field(
        default_factory=lambda: [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    magnetic_declination_rad: float = 0.0
    compass_offset_rad: float = 0.0
    axis_map: List[int] = field(default_factory=lambda: [0, 1, 2])
    axis_sign: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0])

    def apply_remap(self, vec: Tuple[float, float, float]) -> np.ndarray:
        return np.array(
            [
                vec[self.axis_map[0]] * self.axis_sign[0],
                vec[self.axis_map[1]] * self.axis_sign[1],
                vec[self.axis_map[2]] * self.axis_sign[2],
            ],
            dtype=np.float64,
        )

    def calibrate_gyro(self, raw_gyro: Tuple[float, float, float]) -> np.ndarray:
        g = self.apply_remap(raw_gyro)
        return g - np.asarray(self.gyro_bias, dtype=np.float64)

    def calibrate_accel(self, raw_accel: Tuple[float, float, float]) -> np.ndarray:
        a = self.apply_remap(raw_accel)
        b = np.asarray(self.accel_bias, dtype=np.float64)
        s = np.asarray(self.accel_scale, dtype=np.float64)
        return s * (a - b)

    def calibrate_mag(self, raw_mag: Tuple[float, float, float]) -> np.ndarray:
        m = self.apply_remap(raw_mag)
        h = np.asarray(self.mag_hard_iron, dtype=np.float64)
        A = np.asarray(self.mag_soft_iron, dtype=np.float64)
        return A @ (m - h)

    def to_dict(self) -> Dict:
        return {
            "gyro_bias": [float(x) for x in self.gyro_bias],
            "accel_bias": [float(x) for x in self.accel_bias],
            "accel_scale": [float(x) for x in self.accel_scale],
            "mag_hard_iron": [float(x) for x in self.mag_hard_iron],
            "mag_soft_iron": [[float(x) for x in row] for row in self.mag_soft_iron],
            "magnetic_declination_rad": float(self.magnetic_declination_rad),
            "compass_offset_rad": float(self.compass_offset_rad),
            "axis_map": [int(x) for x in self.axis_map],
            "axis_sign": [float(x) for x in self.axis_sign],
        }

    @classmethod
    def from_dict(cls, data: Dict) -> "ImuCalibration":
        cal = cls()
        if "gyro_bias" in data and len(data["gyro_bias"]) == 3:
            cal.gyro_bias = [float(x) for x in data["gyro_bias"]]
        if "accel_bias" in data and len(data["accel_bias"]) == 3:
            cal.accel_bias = [float(x) for x in data["accel_bias"]]
        if "accel_scale" in data and len(data["accel_scale"]) == 3:
            cal.accel_scale = [float(x) for x in data["accel_scale"]]
        if "mag_hard_iron" in data and len(data["mag_hard_iron"]) == 3:
            cal.mag_hard_iron = [float(x) for x in data["mag_hard_iron"]]
        if "mag_soft_iron" in data and len(data["mag_soft_iron"]) == 3:
            mat = [[float(x) for x in row] for row in data["mag_soft_iron"]]
            arr = np.asarray(mat, dtype=np.float64)
            if np.all(np.isfinite(arr)) and np.max(np.abs(arr)) <= 4.0 and np.linalg.det(arr) > 0.05:
                cal.mag_soft_iron = mat
        if "magnetic_declination_rad" in data:
            cal.magnetic_declination_rad = float(data["magnetic_declination_rad"])
        if "compass_offset_rad" in data:
            cal.compass_offset_rad = float(data["compass_offset_rad"])
        if "axis_map" in data and len(data["axis_map"]) == 3:
            cal.axis_map = [int(x) for x in data["axis_map"]]
        if "axis_sign" in data and len(data["axis_sign"]) == 3:
            cal.axis_sign = [float(x) for x in data["axis_sign"]]
        return cal

    def save(self, path: Optional[Path] = None) -> Path:
        target = Path(path) if path else default_calib_path()
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            with open(target, "w", encoding="utf-8") as f:
                json.dump(self.to_dict(), f, indent=2)
            return target
        except PermissionError:
            fallback = DEFAULT_CALIB_PATHS[1]
            fallback.parent.mkdir(parents=True, exist_ok=True)
            with open(fallback, "w", encoding="utf-8") as f:
                json.dump(self.to_dict(), f, indent=2)
            return fallback

    @classmethod
    def load(cls, path: Optional[Path] = None) -> "ImuCalibration":
        candidates = [Path(path)] if path else list(DEFAULT_CALIB_PATHS)
        for p in candidates:
            if p.is_file():
                try:
                    with open(p, "r", encoding="utf-8") as f:
                        return cls.from_dict(json.load(f))
                except Exception:
                    pass
        return cls()


def calibrate_gyro_stationary(
    samples: Iterable[Tuple[float, float, float]],
    max_std_rads: float = 0.08,
) -> Tuple[List[float], float, float]:
    """Compute 3-axis gyroscope zero-rate bias from stationary samples.

    Returns: (bias[3], residual_std, quality_score)
    """
    arr = np.asarray(list(samples), dtype=np.float64)
    if len(arr) < 20:
        raise ValueError(f"Need at least 20 gyro samples, got {len(arr)}")

    std = np.linalg.norm(np.std(arr, axis=0))
    if std > max_std_rads:
        raise ValueError(
            f"Robot moved during gyro calibration (std={std:.4f} > {max_std_rads} rad/s)"
        )
    bias = np.mean(arr, axis=0)
    quality = float(max(0.0, min(1.0, 1.0 - (std / max_std_rads))))
    return bias.tolist(), float(std), quality


def calibrate_accel_level(
    samples: Iterable[Tuple[float, float, float]],
    gravity: float = GRAVITY_MPS2,
) -> Tuple[List[float], List[float], float, float]:
    """Single-pose flat-level accelerometer calibration (+Z = +g).

    Returns: (bias[3], scale[3], residual_mps2, quality_score)
    """
    arr = np.asarray(list(samples), dtype=np.float64)
    if len(arr) < 20:
        raise ValueError(f"Need at least 20 accel samples, got {len(arr)}")

    std = float(np.linalg.norm(np.std(arr, axis=0)))
    if std > 0.35:
        raise ValueError(f"Robot not stationary during accel level calib (std={std:.3f})")

    mean = np.mean(arr, axis=0)
    bias = np.array([mean[0], mean[1], mean[2] - gravity], dtype=np.float64)
    scale = [1.0, 1.0, 1.0]
    corrected = arr - bias
    norms = np.linalg.norm(corrected, axis=1)
    residual = float(np.sqrt(np.mean((norms - gravity) ** 2)))
    quality = float(max(0.0, min(1.0, 1.0 - residual / 1.0)))
    return bias.tolist(), scale, residual, quality


def calibrate_accel_6pos(
    face_samples: Dict[str, Iterable[Tuple[float, float, float]]],
    gravity: float = GRAVITY_MPS2,
) -> Tuple[List[float], List[float], float, float]:
    """Industrial 6-position tumble accelerometer calibration.

    face_samples keys: '+X', '-X', '+Y', '-Y', '+Z', '-Z'
    Solves: a_cal = scale * (a_raw - bias) so each axis reads +-g.
    Returns: (bias[3], scale[3], residual_mps2, quality_score)
    """
    required = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
    for k in required:
        if k not in face_samples:
            raise ValueError(f"Missing 6-position calibration face {k}")

    means = {}
    all_pts = []
    for k in required:
        arr = np.asarray(list(face_samples[k]), dtype=np.float64)
        if len(arr) < 15:
            raise ValueError(f"Insufficient samples for face {k}: {len(arr)}")
        means[k] = np.mean(arr, axis=0)
        all_pts.append(arr)

    bias = np.zeros(3, dtype=np.float64)
    scale = np.ones(3, dtype=np.float64)

    for idx, (pos_k, neg_k) in enumerate((("+X", "-X"), ("+Y", "-Y"), ("+Z", "-Z"))):
        v_pos = means[pos_k][idx]
        v_neg = means[neg_k][idx]
        span = v_pos - v_neg
        if abs(span) < gravity:
            raise ValueError(f"Invalid accel span on axis {idx}: {span:.3f} m/s^2")
        bias[idx] = 0.5 * (v_pos + v_neg)
        scale[idx] = (2.0 * gravity) / span

    stacked = np.vstack(all_pts)
    cal = scale * (stacked - bias)
    norms = np.linalg.norm(cal, axis=1)
    residual = float(np.sqrt(np.mean((norms - gravity) ** 2)))
    quality = float(max(0.0, min(1.0, 1.0 - residual / 0.5)))
    return bias.tolist(), scale.tolist(), residual, quality


def calibrate_magnetometer_ellipsoid(
    samples: Iterable[Tuple[float, float, float]],
) -> Tuple[List[float], List[List[float]], float, float]:
    """Industrial hard-iron & soft-iron magnetometer calibration.

    Automatically selects:
    - Full 3D Ellipsoid-to-Sphere fit if sufficient 3D Z-axis coverage exists
    - Planar 2D Ellipse-to-Circle fit if robot rotated flat on floor (low Z variance)

    Returns: (hard_iron[3], soft_iron[3x3], sphericity_residual, quality_score)
    """
    pts = np.asarray(list(samples), dtype=np.float64)
    if len(pts) < 40:
        raise ValueError(f"Need at least 40 magnetometer samples, got {len(pts)}")

    ptp = np.ptp(pts, axis=0)
    if max(ptp[0], ptp[1]) < 5e-6:
        raise ValueError("Insufficient magnetic field rotation (X/Y span too small)")

    # Detect planar rotation (robot spinning on floor) vs full 3D figure-8 tumble
    is_planar = ptp[2] < 0.25 * max(ptp[0], ptp[1])

    if is_planar:
        # 2D Ellipse fit in XY: A*x^2 + B*x*y + C*y^2 + D*x + E*y + F = 0
        x = pts[:, 0]
        y = pts[:, 1]
        D_mat = np.column_stack([x * x, x * y, y * y, x, y, np.ones_like(x)])
        _, _, vt = np.linalg.svd(D_mat, full_matrices=False)
        a, b, c, d, e, _ = vt[-1]

        # Ensure positive-definite quadratic form
        M = np.array([[a, 0.5 * b], [0.5 * b, c]], dtype=np.float64)
        if np.linalg.det(M) <= 0 or a < 0:
            M = -M
            d, e = -d, -e

        eigvals, eigvecs = np.linalg.eigh(M)
        if np.any(eigvals <= 1e-12):
            # Fallback to bounding-box hard-iron + scale
            cx = 0.5 * (np.max(x) + np.min(x))
            cy = 0.5 * (np.max(y) + np.min(y))
            rx = max(0.5 * ptp[0], 1e-6)
            ry = max(0.5 * ptp[1], 1e-6)
            r_avg = 0.5 * (rx + ry)
            hard = [float(cx), float(cy), 0.0]
            soft = [
                [float(r_avg / rx), 0.0, 0.0],
                [0.0, float(r_avg / ry), 0.0],
                [0.0, 0.0, 1.0],
            ]
        else:
            center_2d = -0.5 * np.linalg.solve(M, np.array([d, e]))
            # Transform to circle preserving average radius
            inv_sqrt = eigvecs @ np.diag(1.0 / np.sqrt(eigvals)) @ eigvecs.T
            sqrt_m = eigvecs @ np.diag(np.sqrt(eigvals)) @ eigvecs.T
            centered = pts[:, :2] - center_2d
            mapped = (sqrt_m @ centered.T).T
            r_target = float(np.median(np.linalg.norm(centered, axis=1)))
            r_mapped = float(np.median(np.linalg.norm(mapped, axis=1)))
            scale_2d = r_target / max(r_mapped, 1e-12)
            A_2d = scale_2d * sqrt_m
            if np.max(np.abs(A_2d)) > 4.0 or (np.max(eigvals) / max(np.min(eigvals), 1e-18)) > 16.0:
                cx = 0.5 * (np.max(x) + np.min(x))
                cy = 0.5 * (np.max(y) + np.min(y))
                rx = max(0.5 * ptp[0], 1e-6)
                ry = max(0.5 * ptp[1], 1e-6)
                r_avg = 0.5 * (rx + ry)
                hard = [float(cx), float(cy), 0.0]
                soft = [
                    [float(r_avg / rx), 0.0, 0.0],
                    [0.0, float(r_avg / ry), 0.0],
                    [0.0, 0.0, 1.0],
                ]
            else:
                hard = [float(center_2d[0]), float(center_2d[1]), 0.0]
                soft = [
                    [float(A_2d[0, 0]), float(A_2d[0, 1]), 0.0],
                    [float(A_2d[1, 0]), float(A_2d[1, 1]), 0.0],
                    [0.0, 0.0, 1.0],
                ]
            _ = inv_sqrt

        cal_pts = (np.asarray(soft) @ (pts - np.asarray(hard)).T).T
        radii = np.linalg.norm(cal_pts[:, :2], axis=1)
        med_r = max(float(np.median(radii)), 1e-9)
        rel_err = float(np.std(radii) / med_r)
        quality = float(max(0.0, min(1.0, 1.0 - rel_err * 2.5)))
        return hard, soft, rel_err, quality

    # Full 3D Ellipsoid algebraic fit:
    # a*x^2 + b*y^2 + c*z^2 + 2d*xy + 2e*xz + 2f*yz + 2g*x + 2h*y + 2i*z + j = 0
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    D_mat = np.column_stack(
        [
            x * x,
            y * y,
            z * z,
            2.0 * x * y,
            2.0 * x * z,
            2.0 * y * z,
            2.0 * x,
            2.0 * y,
            2.0 * z,
            np.ones_like(x),
        ]
    )
    _, _, vt = np.linalg.svd(D_mat, full_matrices=False)
    v = vt[-1]
    Q = np.array(
        [
            [v[0], v[3], v[4]],
            [v[3], v[1], v[5]],
            [v[4], v[5], v[2]],
        ],
        dtype=np.float64,
    )
    p = np.array([v[6], v[7], v[8]], dtype=np.float64)

    if np.trace(Q) < 0:
        Q = -Q
        p = -p

    eigvals, eigvecs = np.linalg.eigh(Q)
    if np.any(eigvals <= 1e-12):
        # Safe bounding-box fallback if degenerate
        center = 0.5 * (np.max(pts, axis=0) + np.min(pts, axis=0))
        half_spans = np.maximum(0.5 * ptp, 1e-6)
        r_avg = float(np.mean(half_spans))
        soft = np.diag(r_avg / half_spans)
        hard = center
    else:
        hard = -np.linalg.solve(Q, p)
        sqrt_Q = eigvecs @ np.diag(np.sqrt(eigvals)) @ eigvecs.T
        centered = pts - hard
        mapped = (sqrt_Q @ centered.T).T
        r_target = float(np.median(np.linalg.norm(centered, axis=1)))
        r_mapped = float(np.median(np.linalg.norm(mapped, axis=1)))
        soft = (r_target / max(r_mapped, 1e-12)) * sqrt_Q
        if np.max(np.abs(soft)) > 4.0:
            center = 0.5 * (np.max(pts, axis=0) + np.min(pts, axis=0))
            half_spans = np.maximum(0.5 * ptp, 1e-6)
            r_avg = float(np.mean(half_spans))
            soft = np.diag(r_avg / half_spans)
            hard = center

    cal_pts = (soft @ (pts - hard).T).T
    radii = np.linalg.norm(cal_pts, axis=1)
    med_r = max(float(np.median(radii)), 1e-9)
    rel_err = float(np.std(radii) / med_r)
    quality = float(max(0.0, min(1.0, 1.0 - rel_err * 2.5)))
    return hard.tolist(), soft.tolist(), rel_err, quality


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q: Tuple[float, float, float, float]) -> float:
    """Extract yaw (radians) from quaternion (w, x, y, z)."""
    w, x, y, z = q
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def tilt_compensated_heading(
    accel: Tuple[float, float, float],
    mag: Tuple[float, float, float],
    declination_rad: float = 0.0,
) -> float:
    """Compute tilt-compensated ENU compass heading (radians, 0=East, pi/2=North)."""
    ax, ay, az = accel
    mx, my, mz = mag
    a_norm = math.sqrt(ax * ax + ay * ay + az * az)
    m_norm = math.sqrt(mx * mx + my * my + mz * mz)
    if a_norm < 1e-6 or m_norm < 1e-12:
        return 0.0

    ax /= a_norm
    ay /= a_norm
    az /= a_norm
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))

    cos_r, sin_r = math.cos(roll), math.sin(roll)
    cos_p, sin_p = math.cos(pitch), math.sin(pitch)

    xh = mx * cos_p + my * sin_r * sin_p + mz * cos_r * sin_p
    yh = my * cos_r - mz * sin_r

    # Vector pointing to Magnetic North in robot frame (xh, yh).
    # Rotating CCW from North shifts North's vector CW in body frame,
    # so nwu_yaw = atan2(-yh, xh) is CCW-positive from North.
    # Convert NWU yaw (0=North, pi/2=West) -> ENU yaw (0=East, pi/2=North):
    nwu_yaw = math.atan2(-yh, xh)
    enu_yaw = nwu_yaw + (math.pi * 0.5) + declination_rad
    return normalize_angle(enu_yaw)


class MadgwickAHRS:
    """9-DOF Madgwick gradient-descent AHRS filter running on Raspberry Pi."""

    def __init__(self, beta: float = 0.04) -> None:
        self.beta = float(beta)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)  # (w, x, y, z)
        self.initialized = False

    def reset_from_accel_mag(
        self,
        accel: Tuple[float, float, float],
        mag: Optional[Tuple[float, float, float]] = None,
        declination_rad: float = 0.0,
    ) -> None:
        ax, ay, az = accel
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if a_norm < 1e-6:
            return
        ax /= a_norm
        ay /= a_norm
        az /= a_norm
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        if mag is not None:
            mx, my, mz = mag
            cos_r, sin_r = math.cos(roll), math.sin(roll)
            cos_p, sin_p = math.cos(pitch), math.sin(pitch)
            xh = mx * cos_p + my * sin_r * sin_p + mz * cos_r * sin_p
            yh = my * cos_r - mz * sin_r
            # NWU yaw (0 = Magnetic North along +X, CCW positive)
            yaw = math.atan2(-yh, xh)
        else:
            yaw = 0.0

        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)

        self.q = np.array(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ],
            dtype=np.float64,
        )
        self.q /= np.linalg.norm(self.q)
        self.initialized = True

    def update(
        self,
        gyro: Tuple[float, float, float],
        accel: Tuple[float, float, float],
        mag: Optional[Tuple[float, float, float]],
        dt: float,
    ) -> Tuple[float, float, float, float]:
        if dt <= 0.0 or dt > 0.5:
            dt = 0.04

        if not self.initialized:
            self.reset_from_accel_mag(accel, mag)

        gx, gy, gz = gyro
        ax, ay, az = accel
        q1, q2, q3, q4 = self.q

        # Rate of change of quaternion from gyroscope
        q_dot1 = 0.5 * (-q2 * gx - q3 * gy - q4 * gz)
        q_dot2 = 0.5 * (q1 * gx + q3 * gz - q4 * gy)
        q_dot3 = 0.5 * (q1 * gy - q2 * gz + q4 * gx)
        q_dot4 = 0.5 * (q1 * gz + q2 * gy - q3 * gx)

        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        if a_norm > 1e-6:
            ax /= a_norm
            ay /= a_norm
            az /= a_norm

            # Use 9-DOF update if magnetometer is valid and non-zero
            use_mag = False
            if mag is not None:
                mx, my, mz = mag
                m_norm = math.sqrt(mx * mx + my * my + mz * mz)
                if m_norm > 1e-9:
                    mx /= m_norm
                    my /= m_norm
                    mz /= m_norm
                    use_mag = True

            if use_mag:
                _2q1mx = 2.0 * q1 * mx
                _2q1my = 2.0 * q1 * my
                _2q1mz = 2.0 * q1 * mz
                _2q2mx = 2.0 * q2 * mx
                _2q1 = 2.0 * q1
                _2q2 = 2.0 * q2
                _2q3 = 2.0 * q3
                _2q4 = 2.0 * q4
                _2q1q3 = 2.0 * q1 * q3
                _2q3q4 = 2.0 * q3 * q4
                q1q1 = q1 * q1
                q1q2 = q1 * q2
                q1q3 = q1 * q3
                q1q4 = q1 * q4
                q2q2 = q2 * q2
                q2q3 = q2 * q3
                q2q4 = q2 * q4
                q3q3 = q3 * q3
                q3q4 = q3 * q4
                q4q4 = q4 * q4

                hx = (
                    mx * q1q1
                    - _2q1my * q4
                    + _2q1mz * q3
                    + mx * q2q2
                    + _2q2 * my * q3
                    + _2q2 * mz * q4
                    - mx * q3q3
                    - mx * q4q4
                )
                hy = (
                    _2q1mx * q4
                    + my * q1q1
                    - _2q1mz * q2
                    + _2q2mx * q3
                    - my * q2q2
                    + my * q3q3
                    + _2q3 * mz * q4
                    - my * q4q4
                )
                _2bx = math.sqrt(hx * hx + hy * hy)
                _2bz = (
                    -_2q1mx * q3
                    + _2q1my * q2
                    + mz * q1q1
                    + _2q2mx * q4
                    - mz * q2q2
                    + _2q3 * my * q4
                    - mz * q3q3
                    + mz * q4q4
                )
                _4bx = 2.0 * _2bx
                _4bz = 2.0 * _2bz

                s1 = (
                    -_2q3 * (2.0 * q2q4 - _2q1q3 - ax)
                    + _2q2 * (2.0 * q1q2 + _2q3q4 - ay)
                    - _2bz * q3 * (_2bx * (0.5 - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx)
                    + (-_2bx * q4 + _2bz * q2)
                    * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my)
                    + _2bx * q3 * (_2bx * (q1q3 + q2q4) + _2bz * (0.5 - q2q2 - q3q3) - mz)
                )
                s2 = (
                    _2q4 * (2.0 * q2q4 - _2q1q3 - ax)
                    + _2q1 * (2.0 * q1q2 + _2q3q4 - ay)
                    - 4.0 * q2 * (1.0 - 2.0 * q2q2 - 2.0 * q3q3 - az)
                    + _2bz * q4 * (_2bx * (0.5 - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx)
                    + (_2bx * q3 + _2bz * q1)
                    * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my)
                    + (_2bx * q4 - _4bz * q2)
                    * (_2bx * (q1q3 + q2q4) + _2bz * (0.5 - q2q2 - q3q3) - mz)
                )
                s3 = (
                    -_2q1 * (2.0 * q2q4 - _2q1q3 - ax)
                    + _2q4 * (2.0 * q1q2 + _2q3q4 - ay)
                    - 4.0 * q3 * (1.0 - 2.0 * q2q2 - 2.0 * q3q3 - az)
                    + (-_4bx * q3 - _2bz * q1)
                    * (_2bx * (0.5 - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx)
                    + (_2bx * q2 + _2bz * q4)
                    * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my)
                    + (_2bx * q1 - _4bz * q3)
                    * (_2bx * (q1q3 + q2q4) + _2bz * (0.5 - q2q2 - q3q3) - mz)
                )
                s4 = (
                    _2q2 * (2.0 * q2q4 - _2q1q3 - ax)
                    + _2q3 * (2.0 * q1q2 + _2q3q4 - ay)
                    + (-_4bx * q4 + _2bz * q2)
                    * (_2bx * (0.5 - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx)
                    + (-_2bx * q1 + _2bz * q3)
                    * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my)
                    + _2bx * q2 * (_2bx * (q1q3 + q2q4) + _2bz * (0.5 - q2q2 - q3q3) - mz)
                )
            else:
                _2q1 = 2.0 * q1
                _2q2 = 2.0 * q2
                _2q3 = 2.0 * q3
                _2q4 = 2.0 * q4
                _4q1 = 4.0 * q1
                _4q2 = 4.0 * q2
                _4q3 = 4.0 * q3
                _8q2 = 8.0 * q2
                _8q3 = 8.0 * q3
                q1q1 = q1 * q1
                q2q2 = q2 * q2
                q3q3 = q3 * q3
                q4q4 = q4 * q4

                s1 = _4q1 * q3q3 + _2q3 * ax + _4q1 * q2q2 - _2q2 * ay
                s2 = (
                    _4q2 * q4q4
                    - _2q4 * ax
                    + 4.0 * q1q1 * q2
                    - _2q1 * ay
                    - _4q2
                    + _8q2 * q2q2
                    + _8q2 * q3q3
                    + _4q2 * az
                )
                s3 = (
                    4.0 * q1q1 * q3
                    + _2q1 * ax
                    + _4q3 * q4q4
                    - _2q4 * ay
                    - _4q3
                    + _8q3 * q2q2
                    + _8q3 * q3q3
                    + _4q3 * az
                )
                s4 = 4.0 * q2q2 * q4 - _2q2 * ax + 4.0 * q3q3 * q4 - _2q3 * ay

            s_norm = math.sqrt(s1 * s1 + s2 * s2 + s3 * s3 + s4 * s4)
            if s_norm > 1e-12:
                inv_s = 1.0 / s_norm
                q_dot1 -= self.beta * s1 * inv_s
                q_dot2 -= self.beta * s2 * inv_s
                q_dot3 -= self.beta * s3 * inv_s
                q_dot4 -= self.beta * s4 * inv_s

        q1 += q_dot1 * dt
        q2 += q_dot2 * dt
        q3 += q_dot3 * dt
        q4 += q_dot4 * dt
        q_norm = math.sqrt(q1 * q1 + q2 * q2 + q3 * q3 + q4 * q4)
        self.q = np.array([q1, q2, q3, q4], dtype=np.float64) / max(q_norm, 1e-12)
        return float(self.q[0]), float(self.q[1]), float(self.q[2]), float(self.q[3])
