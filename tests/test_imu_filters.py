"""Birim testleri: Adaptive 1D Kalman, Madgwick 6-DOF AHRS, EMA LPF ve ZUPT Yaw."""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))

from imu_filters import (
    GRAVITY_MS2,
    IMUSensorFusion,
    KalmanAngle1D,
    MadgwickAHRS,
    YawDriftGuard,
    wrap_180,
)


def test_kalman_suppresses_accel_noise_and_tracks_bias() -> None:
    rng = random.Random(42)
    kf = KalmanAngle1D(q_angle=0.001, q_bias=0.003, r_measure=0.035)
    dt = 0.05  # 20 Hz
    true_angle = 15.0
    gyro_bias = 1.5  # deg/s sabit kayma

    kf.set_angle(true_angle)
    raw_errs = []
    filt_errs = []
    for _ in range(300):
        noisy_acc_angle = true_angle + rng.gauss(0.0, 2.5)
        gyro_meas = 0.0 + gyro_bias + rng.gauss(0.0, 0.1)
        est = kf.update(noisy_acc_angle, gyro_meas, dt)
        raw_errs.append(abs(noisy_acc_angle - true_angle))
        filt_errs.append(abs(est - true_angle))

    # Filtrelenmiş hata ham gürültüden belirgin biçimde küçük olmalı
    assert sum(filt_errs[-100:]) / 100.0 < (sum(raw_errs[-100:]) / 100.0) * 0.4
    # Kalman jiroskop bias'ına yaklaşmış olmalı
    assert abs(kf.bias - gyro_bias) < 0.6


def test_kalman_adaptive_r_rejects_shock() -> None:
    kf = KalmanAngle1D()
    dt = 0.05
    for _ in range(20):
        kf.update(0.0, 0.0, dt, r_scale=1.0)

    # Ani 45° sahte ivme darbesi (yüksek r_scale ile)
    est = kf.update(45.0, 0.0, dt, r_scale=200.0)
    assert abs(est) < 1.0


def test_kalman_handles_180_wrap() -> None:
    kf = KalmanAngle1D()
    kf.set_angle(179.0)
    est = kf.update(-179.0, 40.0, 0.05)
    assert abs(wrap_180(est - (-179.0))) < 5.0


def test_madgwick_unit_quaternion_and_inverted_mount() -> None:
    # Sensör ters dururken (az = -9.81, tıpkı Cem'in mevcut masadaki ESP32'si gibi)
    fusion = IMUSensorFusion(
        ref_ax=0.08,
        ref_ay=0.09,
        ref_az=-9.92,
        bias_gx_rad=-0.015,
        bias_gy_rad=-0.019,
        bias_gz_rad=0.023,
    )
    dt = 0.05
    for _ in range(60):
        out = fusion.update(0.08, 0.09, -9.92, -0.015, -0.019, 0.023, dt)

    q_norm = math.sqrt(
        fusion.madgwick.q0 ** 2
        + fusion.madgwick.q1 ** 2
        + fusion.madgwick.q2 ** 2
        + fusion.madgwick.q3 ** 2
    )
    assert abs(q_norm - 1.0) < 1e-6
    assert abs(out.kalman_roll) < 0.5
    assert abs(out.kalman_pitch) < 0.5
    assert abs(out.madgwick_roll) < 0.5
    assert abs(out.madgwick_pitch) < 0.5
    assert out.stationary is True


def test_zupt_prevents_yaw_drift_when_stationary() -> None:
    guard = YawDriftGuard()
    dt = 0.05
    # Sabit dururken 0.3 °/s küçük kayma yaw'ı kaydırmamalı
    for _ in range(200):
        y = guard.update(0.1, -0.1, 0.3, accel_dev_g=0.01, dt=dt)
    assert abs(y) < 1e-6
    assert guard.is_stationary is True

    # Gerçek dönüş (30 °/s, 1 saniye -> ~30°)
    for _ in range(20):
        y = guard.update(0.0, 0.0, 30.0, accel_dev_g=0.02, dt=dt)
    assert y > 20.0
    assert guard.is_stationary is False


def test_fusion_shock_triggers_adaptive_r_scale() -> None:
    fusion = IMUSensorFusion(0.0, 0.0, GRAVITY_MS2, 0.0, 0.0, 0.0)
    out_calm = fusion.update(0.0, 0.0, GRAVITY_MS2, 0.0, 0.0, 0.0, 0.05)
    assert out_calm.r_scale == 1.0

    # 0.5g yanal darbe
    out_shock = fusion.update(5.0, 0.0, GRAVITY_MS2, 0.0, 0.0, 0.0, 0.05)
    assert out_shock.r_scale > 2.0
    assert abs(out_shock.kalman_pitch) < 5.0
