#!/usr/bin/env python3
"""Earendil Rover — 6-DOF IMU Sensör Füzyonu ve Filtreleme Modülü (Saf Python).

İçerdiği filtreler:
1. LowPassEMA3D   : İvmeölçer / jiroskop için üstel hareketli ortalama (EMA) alçak geçiren filtre.
2. KalmanAngle1D  : 2-durumlu [açı, gyro_bias] Kalman filtresi (Lauszus modeli) +
                    dinamik ivme reddi (Adaptive R) + 180° sarım koruması.
3. MadgwickAHRS   : 6-DOF kuaterniyon tabanlı gradient-descent AHRS filtresi (gimbal lock yok).
4. YawDriftGuard  : Durgunluk tespiti (ZUPT) + ölü bant + çevrimiçi Z-ekseni bias takibi.
5. IMUSensorFusion: Tüm filtreleri tek döngüde çalıştırıp karşılaştırmalı sonuç üreten üst sınıf.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

GRAVITY_MS2 = 9.80665


def wrap_180(deg: float) -> float:
    """Açıyı [-180, +180) aralığına sarar."""
    return (deg + 180.0) % 360.0 - 180.0


def accel_roll_pitch_deg(ax: float, ay: float, az: float) -> tuple[float, float]:
    """İvmeölçer vektöründen ham Roll ve Pitch açılarını (derece) hesaplar."""
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


class LowPassEMA3D:
    """3 eksenli adaptif-dt Üstel Hareketli Ortalama (EMA) alçak geçiren filtre."""

    def __init__(self, cutoff_hz: float = 6.0) -> None:
        self.cutoff_hz = max(0.1, float(cutoff_hz))
        self._init = False
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

    def reset(self, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None:
        self.x, self.y, self.z = x, y, z
        self._init = True

    def update(self, x: float, y: float, z: float, dt: float) -> tuple[float, float, float]:
        if not self._init:
            self.reset(x, y, z)
            return self.x, self.y, self.z
        rc = 1.0 / (2.0 * math.pi * self.cutoff_hz)
        alpha = dt / (rc + dt)
        alpha = min(1.0, max(0.0, alpha))
        self.x += alpha * (x - self.x)
        self.y += alpha * (y - self.y)
        self.z += alpha * (z - self.z)
        return self.x, self.y, self.z


class KalmanAngle1D:
    """2-durumlu [angle (deg), gyro_bias (deg/s)] 1D Kalman Filtresi.

    Kristian Lauszus (TKJElectronics) MPU-6050 Kalman modeli üzerine
    dinamik ivme anında ölçüm gürültüsünü (R_measure) büyüten adaptif
    ağırlıklandırma ve [-180, 180) sarım koruması eklenmiştir.
    """

    def __init__(
        self,
        q_angle: float = 0.001,
        q_bias: float = 0.003,
        r_measure: float = 0.03,
        initial_angle: float = 0.0,
    ) -> None:
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_measure = r_measure

        self.angle = initial_angle
        self.bias = 0.0
        self.rate = 0.0

        # Hata kovaryans matrisi P (2x2)
        self.p00 = 0.0
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 0.0

    def set_angle(self, angle: float) -> None:
        self.angle = wrap_180(angle)

    def update(
        self,
        meas_angle_deg: float,
        gyro_rate_dps: float,
        dt: float,
        r_scale: float = 1.0,
    ) -> float:
        """Bir adım Predict + Update çalıştırır ve filtrelenmiş açıyı döndürür."""
        dt = max(1e-4, min(0.5, float(dt)))
        r_eff = self.r_measure * max(1.0, float(r_scale))

        # 1. Predict (Jiroskop entegrasyonu)
        self.rate = gyro_rate_dps - self.bias
        self.angle = wrap_180(self.angle + dt * self.rate)

        self.p00 += dt * (dt * self.p11 - self.p01 - self.p10 + self.q_angle)
        self.p01 -= dt * self.p11
        self.p10 -= dt * self.p11
        self.p11 += self.q_bias * dt

        # 2. Update (İvmeölçer ölçümü ile düzeltme)
        s = self.p00 + r_eff
        k0 = self.p00 / s
        k1 = self.p10 / s

        y = wrap_180(meas_angle_deg - self.angle)
        self.angle = wrap_180(self.angle + k0 * y)
        self.bias += k1 * y

        p00_t = self.p00
        p01_t = self.p01
        self.p00 -= k0 * p00_t
        self.p01 -= k0 * p01_t
        self.p10 -= k1 * p00_t
        self.p11 -= k1 * p01_t

        return self.angle


class MadgwickAHRS:
    """6-DOF Kuaterniyon tabanlı Madgwick AHRS filtresi (saf Python).

    Gimbal lock üretmez; dinamik ivme (|a| != 1g) yüksekken ivme düzeltme
    kazancını (beta) otomatik yumuşatır.
    """

    def __init__(self, beta: float = 0.04) -> None:
        self.beta = float(beta)
        self.q0 = 1.0
        self.q1 = 0.0
        self.q2 = 0.0
        self.q3 = 0.0

    def reset_from_accel(self, ax: float, ay: float, az: float) -> None:
        """Başlangıç kuaterniyonunu yerçekimi vektörüne hizalar (yaw=0)."""
        roll_rad = math.atan2(ay, az)
        pitch_rad = math.atan2(-ax, math.hypot(ay, az))
        cr = math.cos(roll_rad * 0.5)
        sr = math.sin(roll_rad * 0.5)
        cp = math.cos(pitch_rad * 0.5)
        sp = math.sin(pitch_rad * 0.5)
        self.q0 = cr * cp
        self.q1 = sr * cp
        self.q2 = cr * sp
        self.q3 = -sr * sp
        self._normalize()

    def _normalize(self) -> None:
        norm = math.sqrt(
            self.q0 * self.q0
            + self.q1 * self.q1
            + self.q2 * self.q2
            + self.q3 * self.q3
        )
        if norm > 1e-12:
            inv = 1.0 / norm
            self.q0 *= inv
            self.q1 *= inv
            self.q2 *= inv
            self.q3 *= inv

    def update(
        self,
        gx_rad: float,
        gy_rad: float,
        gz_rad: float,
        ax: float,
        ay: float,
        az: float,
        dt: float,
        accel_trust: float = 1.0,
    ) -> tuple[float, float, float]:
        """Kuaterniyonu günceller ve (roll_deg, pitch_deg, yaw_deg) döndürür."""
        dt = max(1e-4, min(0.5, float(dt)))
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3

        # Kuaterniyon türevi (jiroskop)
        q_dot1 = 0.5 * (-q1 * gx_rad - q2 * gy_rad - q3 * gz_rad)
        q_dot2 = 0.5 * (q0 * gx_rad + q2 * gz_rad - q3 * gy_rad)
        q_dot3 = 0.5 * (q0 * gy_rad - q1 * gz_rad + q3 * gx_rad)
        q_dot4 = 0.5 * (q0 * gz_rad + q1 * gy_rad - q2 * gx_rad)

        # İvmeölçer gradient-descent düzeltmesi
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        eff_beta = self.beta * max(0.0, min(1.0, float(accel_trust)))
        if a_norm > 1e-6 and eff_beta > 0.0:
            ax_n = ax / a_norm
            ay_n = ay / a_norm
            az_n = az / a_norm

            _2q0 = 2.0 * q0
            _2q1 = 2.0 * q1
            _2q2 = 2.0 * q2
            _2q3 = 2.0 * q3
            _4q0 = 4.0 * q0
            _4q1 = 4.0 * q1
            _4q2 = 4.0 * q2
            _8q1 = 8.0 * q1
            _8q2 = 8.0 * q2
            q0q0 = q0 * q0
            q1q1 = q1 * q1
            q2q2 = q2 * q2
            q3q3 = q3 * q3

            s0 = _4q0 * q2q2 + _2q2 * ax_n + _4q0 * q1q1 - _2q1 * ay_n
            s1 = (
                _4q1 * q3q3
                - _2q3 * ax_n
                + 4.0 * q0q0 * q1
                - _2q0 * ay_n
                - _4q1
                + _8q1 * q1q1
                + _8q1 * q2q2
                + _4q1 * az_n
            )
            s2 = (
                4.0 * q0q0 * q2
                + _2q0 * ax_n
                + _4q2 * q3q3
                - _2q3 * ay_n
                - _4q2
                + _8q2 * q1q1
                + _8q2 * q2q2
                + _4q2 * az_n
            )
            s3 = 4.0 * q1q1 * q3 - _2q1 * ax_n + 4.0 * q2q2 * q3 - _2q2 * ay_n

            s_norm = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if s_norm > 1e-12:
                inv_s = 1.0 / s_norm
                q_dot1 -= eff_beta * s0 * inv_s
                q_dot2 -= eff_beta * s1 * inv_s
                q_dot3 -= eff_beta * s2 * inv_s
                q_dot4 -= eff_beta * s3 * inv_s

        self.q0 += q_dot1 * dt
        self.q1 += q_dot2 * dt
        self.q2 += q_dot3 * dt
        self.q3 += q_dot4 * dt
        self._normalize()

        return self.get_euler_deg()

    def get_euler_deg(self) -> tuple[float, float, float]:
        """Mevcut kuaterniyondan (roll, pitch, yaw) açılarını derece olarak döndürür."""
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3

        sinr_cosp = 2.0 * (q0 * q1 + q2 * q3)
        cosr_cosp = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        sinp = 2.0 * (q0 * q2 - q3 * q1)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.degrees(math.asin(sinp))

        siny_cosp = 2.0 * (q0 * q3 + q1 * q2)
        cosy_cosp = 1.0 - 2.0 * (q2 * q2 + q3 * q3)
        yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

        return wrap_180(roll), wrap_180(pitch), wrap_180(yaw)


class YawDriftGuard:
    """Manyetometre yokken ZUPT (durgunluk) + ölü bant ile Yaw kaymasını bastırır."""

    def __init__(
        self,
        gyro_deadband_dps: float = 0.45,
        stationary_gyro_dps: float = 1.2,
        stationary_accel_g: float = 0.06,
        bias_adapt_rate: float = 0.02,
    ) -> None:
        self.gyro_deadband_dps = gyro_deadband_dps
        self.stationary_gyro_dps = stationary_gyro_dps
        self.stationary_accel_g = stationary_accel_g
        self.bias_adapt_rate = bias_adapt_rate
        self.yaw = 0.0
        self.online_bias_gz_dps = 0.0
        self.is_stationary = True

    def update(
        self,
        gx_dps: float,
        gy_dps: float,
        gz_dps: float,
        accel_dev_g: float,
        dt: float,
    ) -> float:
        gyro_mag = math.sqrt(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps)
        self.is_stationary = (
            gyro_mag < self.stationary_gyro_dps
            and accel_dev_g < self.stationary_accel_g
        )

        if self.is_stationary:
            # Durgunlukta Z bias'ını yavaşça takip et ve yaw'ı dondur
            self.online_bias_gz_dps += self.bias_adapt_rate * (gz_dps - self.online_bias_gz_dps)
            return self.yaw

        gz_corr = gz_dps - self.online_bias_gz_dps
        if abs(gz_corr) < self.gyro_deadband_dps:
            return self.yaw

        self.yaw = wrap_180(self.yaw + gz_corr * dt)
        return self.yaw


@dataclass
class FusionOutput:
    """Tek bir IMU örneğinin tüm filtre çıktıları."""

    # Ana seçili filtre veya Kalman çıktısı (referansa göre sıfırlanmış)
    kalman_roll: float
    kalman_pitch: float
    kalman_yaw: float

    # Madgwick 6-DOF çıktısı (referansa göre sıfırlanmış)
    madgwick_roll: float
    madgwick_pitch: float
    madgwick_yaw: float

    # Klasik Complementary çıktısı (karşılaştırma için)
    comp_roll: float
    comp_pitch: float

    # Ham ivmeölçer açıları (referansa göre)
    raw_roll: float
    raw_pitch: float

    # Filtrelenmiş ivme ve jiroskop
    ax_f: float
    ay_f: float
    az_f: float
    gx_dps: float
    gy_dps: float
    gz_dps: float

    # Tanı metrikleri
    accel_dev_g: float
    r_scale: float
    stationary: bool
    kalman_bias_x_dps: float
    kalman_bias_y_dps: float


class IMUSensorFusion:
    """GY-521 / MPU-6050 için çoklu sensör füzyonu (Kalman + Madgwick + Complementary + ZUPT)."""

    def __init__(
        self,
        ref_ax: float,
        ref_ay: float,
        ref_az: float,
        bias_gx_rad: float,
        bias_gy_rad: float,
        bias_gz_rad: float,
    ) -> None:
        self.bias_gx = bias_gx_rad
        self.bias_gy = bias_gy_rad
        self.bias_gz = bias_gz_rad

        self.ref_roll, self.ref_pitch = accel_roll_pitch_deg(ref_ax, ref_ay, ref_az)
        self.ref_g = math.sqrt(ref_ax * ref_ax + ref_ay * ref_ay + ref_az * ref_az)
        if self.ref_g < 1.0:
            self.ref_g = GRAVITY_MS2

        # Alçak geçiren EMA filtreleri
        self.acc_lpf = LowPassEMA3D(cutoff_hz=5.0)
        self.acc_lpf.reset(ref_ax, ref_ay, ref_az)
        self.gyro_lpf = LowPassEMA3D(cutoff_hz=12.0)
        self.gyro_lpf.reset(0.0, 0.0, 0.0)

        # Adaptif 1D Kalman filtreleri (referans = 0° olacak şekilde çalışır)
        self.kalman_roll = KalmanAngle1D(q_angle=0.001, q_bias=0.003, r_measure=0.035)
        self.kalman_pitch = KalmanAngle1D(q_angle=0.001, q_bias=0.003, r_measure=0.035)

        # Madgwick 6-DOF AHRS
        self.madgwick = MadgwickAHRS(beta=0.045)
        self.madgwick.reset_from_accel(ref_ax, ref_ay, ref_az)
        self._madg_ref_r, self._madg_ref_p, self._madg_ref_y = self.madgwick.get_euler_deg()

        # Complementary (karşılaştırma amaçlı)
        self._comp_r = 0.0
        self._comp_p = 0.0

        # Yaw drift koruması (ZUPT)
        self.yaw_guard = YawDriftGuard()

    def update(
        self,
        ax: float,
        ay: float,
        az: float,
        gx_rad: float,
        gy_rad: float,
        gz_rad: float,
        dt: float,
    ) -> FusionOutput:
        dt = max(1e-4, min(0.25, float(dt)))

        # 1. Başlangıç bias'ını düş
        gx_c = gx_rad - self.bias_gx
        gy_c = gy_rad - self.bias_gy
        gz_c = gz_rad - self.bias_gz

        # 2. Alçak geçiren EMA ön filtreleme
        ax_f, ay_f, az_f = self.acc_lpf.update(ax, ay, az, dt)
        gx_f, gy_f, gz_f = self.gyro_lpf.update(gx_c, gy_c, gz_c, dt)

        gx_dps = math.degrees(gx_f)
        gy_dps = math.degrees(gy_f)
        gz_dps = math.degrees(gz_f)

        # 3. Dinamik ivme sapmasını ölç (|a| - 1g)
        acc_mag = math.sqrt(ax * ax + ay * ay + az * az)
        accel_dev_g = abs(acc_mag - self.ref_g) / GRAVITY_MS2

        # Adaptif R ölçeği: 0.05g üzeri sarsıntı/ivmelenmede ivmeölçer güvenini hızla düşür
        if accel_dev_g <= 0.05:
            r_scale = 1.0
            accel_trust = 1.0
        else:
            excess = accel_dev_g - 0.05
            r_scale = 1.0 + 400.0 * (excess * excess)
            accel_trust = 1.0 / (1.0 + 25.0 * excess)

        # 4. Ham ivmeölçer açıları (referansa göre)
        r_abs, p_abs = accel_roll_pitch_deg(ax_f, ay_f, az_f)
        raw_r = wrap_180(r_abs - self.ref_roll)
        raw_p = wrap_180(p_abs - self.ref_pitch)

        # 5. Adaptif Kalman (Roll & Pitch) + ZUPT Yaw
        k_roll = self.kalman_roll.update(raw_r, gx_dps, dt, r_scale=r_scale)
        k_pitch = self.kalman_pitch.update(raw_p, gy_dps, dt, r_scale=r_scale)
        k_yaw = self.yaw_guard.update(gx_dps, gy_dps, gz_dps, accel_dev_g, dt)

        # 6. Madgwick 6-DOF Kuaterniyon AHRS
        mr_abs, mp_abs, my_abs = self.madgwick.update(
            gx_f, gy_f, gz_f, ax_f, ay_f, az_f, dt, accel_trust=accel_trust
        )
        m_roll = wrap_180(mr_abs - self._madg_ref_r)
        m_pitch = wrap_180(mp_abs - self._madg_ref_p)
        m_yaw = wrap_180(my_abs - self._madg_ref_y)

        # 7. Klasik Complementary (karşılaştırma için)
        self._comp_r = wrap_180(0.96 * (self._comp_r + gx_dps * dt) + 0.04 * raw_r)
        self._comp_p = wrap_180(0.96 * (self._comp_p + gy_dps * dt) + 0.04 * raw_p)

        return FusionOutput(
            kalman_roll=k_roll,
            kalman_pitch=k_pitch,
            kalman_yaw=k_yaw,
            madgwick_roll=m_roll,
            madgwick_pitch=m_pitch,
            madgwick_yaw=m_yaw,
            comp_roll=self._comp_r,
            comp_pitch=self._comp_p,
            raw_roll=raw_r,
            raw_pitch=raw_p,
            ax_f=ax_f,
            ay_f=ay_f,
            az_f=az_f,
            gx_dps=gx_dps,
            gy_dps=gy_dps,
            gz_dps=gz_dps,
            accel_dev_g=accel_dev_g,
            r_scale=r_scale,
            stationary=self.yaw_guard.is_stationary,
            kalman_bias_x_dps=self.kalman_roll.bias,
            kalman_bias_y_dps=self.kalman_pitch.bias,
        )
