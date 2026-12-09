"""Unit tests for Pi 9-DOF IMU fusion & industrial calibration algorithms."""

import math
import tempfile
from pathlib import Path

import numpy as np
import pytest

from navpromini_controller.imu_math import (
    GRAVITY_MPS2,
    ImuCalibration,
    MadgwickAHRS,
    calibrate_accel_6pos,
    calibrate_accel_level,
    calibrate_gyro_stationary,
    calibrate_magnetometer_ellipsoid,
    quaternion_to_yaw,
    tilt_compensated_heading,
)


def test_gyro_stationary_calibration():
    rng = np.random.default_rng(42)
    true_bias = np.array([0.015, -0.022, 0.008])
    samples = true_bias + rng.normal(0.0, 0.002, size=(100, 3))
    bias, std, quality = calibrate_gyro_stationary(samples)
    assert np.allclose(bias, true_bias, atol=0.002)
    assert std < 0.01
    assert quality > 0.8


def test_accel_level_calibration():
    rng = np.random.default_rng(7)
    true_bias = np.array([0.12, -0.08, 0.25])
    samples = np.array([0.0, 0.0, GRAVITY_MPS2]) + true_bias + rng.normal(0.0, 0.01, size=(80, 3))
    bias, scale, residual, quality = calibrate_accel_level(samples)
    assert np.allclose(bias, true_bias, atol=0.02)
    assert scale == [1.0, 1.0, 1.0]
    assert residual < 0.05
    assert quality > 0.9


def test_accel_6pos_industrial_calibration():
    rng = np.random.default_rng(99)
    true_bias = np.array([0.18, -0.14, 0.30])
    true_scale = np.array([1.02, 0.98, 1.03])
    # raw = bias + expected / scale
    faces = {
        "+X": np.array([GRAVITY_MPS2, 0.0, 0.0]),
        "-X": np.array([-GRAVITY_MPS2, 0.0, 0.0]),
        "+Y": np.array([0.0, GRAVITY_MPS2, 0.0]),
        "-Y": np.array([0.0, -GRAVITY_MPS2, 0.0]),
        "+Z": np.array([0.0, 0.0, GRAVITY_MPS2]),
        "-Z": np.array([0.0, 0.0, -GRAVITY_MPS2]),
    }
    face_samples = {}
    for k, expected in faces.items():
        raw_mean = true_bias + expected / true_scale
        face_samples[k] = raw_mean + rng.normal(0.0, 0.01, size=(40, 3))

    bias, scale, residual, quality = calibrate_accel_6pos(face_samples)
    assert np.allclose(bias, true_bias, atol=0.02)
    assert np.allclose(scale, true_scale, atol=0.01)
    assert residual < 0.05
    assert quality > 0.9


def test_mag_3d_ellipsoid_calibration():
    rng = np.random.default_rng(123)
    # Generate unit sphere points, distort by soft-iron & shift by hard-iron
    n = 300
    phi = rng.uniform(0, 2 * math.pi, n)
    costheta = rng.uniform(-1, 1, n)
    sintheta = np.sqrt(1 - costheta**2)
    sphere = 50e-6 * np.column_stack([sintheta * np.cos(phi), sintheta * np.sin(phi), costheta])

    true_hard = np.array([25e-6, -18e-6, 12e-6])
    distort = np.array([[1.25, 0.05, 0.0], [0.05, 0.85, 0.02], [0.0, 0.02, 1.10]])
    raw_mag = (distort @ sphere.T).T + true_hard

    hard, soft, rel_err, quality = calibrate_magnetometer_ellipsoid(raw_mag)
    assert np.allclose(hard, true_hard, atol=2e-6)
    cal = (np.asarray(soft) @ (raw_mag - np.asarray(hard)).T).T
    radii = np.linalg.norm(cal, axis=1)
    assert np.std(radii) / np.median(radii) < 0.02
    assert rel_err < 0.02
    assert quality > 0.9


def test_mag_2d_planar_spin_calibration():
    theta = np.linspace(0, 2 * math.pi, 120, endpoint=False)
    circle = 45e-6 * np.column_stack([np.cos(theta), np.sin(theta), np.full_like(theta, 0.3)])
    true_hard = np.array([15e-6, -22e-6, 0.0])
    raw_mag = circle * np.array([1.2, 0.85, 1.0]) + true_hard

    hard, soft, rel_err, quality = calibrate_magnetometer_ellipsoid(raw_mag)
    assert abs(hard[0] - true_hard[0]) < 2e-6
    assert abs(hard[1] - true_hard[1]) < 2e-6
    assert rel_err < 0.02
    assert quality > 0.9


def test_madgwick_9dof_convergence_and_heading():
    ahrs = MadgwickAHRS(beta=0.1)
    accel = (0.0, 0.0, GRAVITY_MPS2)
    # Magnetic North along +X -> ENU yaw = +pi/2 (90 deg)
    mag_north_x = (45e-6, 0.0, -20e-6)
    heading = tilt_compensated_heading(accel, mag_north_x)
    assert abs(heading - math.pi * 0.5) < 1e-4

    # Robot facing East -> North is along +Y -> ENU yaw = 0.0
    mag_east = (0.0, 45e-6, -20e-6)
    assert abs(tilt_compensated_heading(accel, mag_east) - 0.0) < 1e-4

    # Robot facing West -> North is along -Y -> ENU yaw = pi (or -pi)
    mag_west = (0.0, -45e-6, -20e-6)
    assert abs(abs(tilt_compensated_heading(accel, mag_west)) - math.pi) < 1e-4

    # Robot facing South -> North is along -X -> ENU yaw = -pi/2
    mag_south = (-45e-6, 0.0, -20e-6)
    assert abs(tilt_compensated_heading(accel, mag_south) - (-math.pi * 0.5)) < 1e-4

    ahrs.reset_from_accel_mag(accel, mag_north_x)
    for _ in range(50):
        q = ahrs.update((0.0, 0.0, 0.0), accel, mag_north_x, 0.04)
    yaw = quaternion_to_yaw(q)
    assert abs(yaw) < 0.05


def test_calibration_save_load_roundtrip():
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "calib.json"
        cal = ImuCalibration(
            gyro_bias=[0.01, -0.02, 0.03],
            accel_bias=[0.1, 0.2, -0.3],
            accel_scale=[1.01, 0.99, 1.02],
            mag_hard_iron=[1e-5, -2e-5, 3e-5],
            axis_map=[1, 0, 2],
            axis_sign=[-1.0, 1.0, 1.0],
        )
        cal.save(p)
        loaded = ImuCalibration.load(p)
        assert loaded.gyro_bias == pytest.approx(cal.gyro_bias)
        assert loaded.accel_scale == pytest.approx(cal.accel_scale)
        assert loaded.mag_hard_iron == pytest.approx(cal.mag_hard_iron)
        assert loaded.axis_map == [1, 0, 2]
        assert loaded.axis_sign == [-1.0, 1.0, 1.0]
