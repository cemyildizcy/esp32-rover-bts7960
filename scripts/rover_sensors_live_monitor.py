#!/usr/bin/env python3
"""Earendil Rover — Toplu Sensör Canlı Monitörü (GY-521 IMU + M8N GPS + M8N Pusula).

Motorlara kesinlikle hareket komutu göndermez (yalnızca MOTOR:STOP + CMD:SCAN).
İlk 5 saniye GY-521 için referans kalibrasyonu alır, ardından tüm sensörleri
(GY-521 Roll/Pitch/Yaw, M8N Pusula Heading/µT, M8N GPS Fix/Uydu/Lat/Lon) tek
terminalde canlı gösterir.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from imu_filters import IMUSensorFusion, accel_roll_pitch_deg, wrap_180

try:
    import serial
except ImportError:
    serial = None

BAUD = 115200
CALIB_SEC = 5.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Earendil Rover — Filtreli Toplu Sensör Canlı Monitörü"
    )
    parser.add_argument(
        "target",
        nargs="?",
        default="/dev/ttyUSB0",
        help="Seri port (/dev/ttyUSB0) veya Wi-Fi TCP (tcp://192.168.4.1:8888)",
    )
    parser.add_argument(
        "--filter",
        choices=["kalman", "madgwick", "comp"],
        default="kalman",
        help="Ana gösterge filtresi (varsayılan: kalman)",
    )
    return parser.parse_args()


class LineStream:
    """Unified line reader/writer for USB serial or Wi-Fi TCP (`tcp://host:port`)."""

    def __init__(self, target: str):
        self.target = target
        self._ser = None
        self._sock = None
        self._rx_buf = bytearray()

    def __enter__(self):
        if self.target.startswith("tcp://"):
            addr = self.target[len("tcp://"):]
            host, _, port_s = addr.partition(":")
            port = int(port_s or "8888")
            self._sock = socket.create_connection((host, port), timeout=5.0)
            self._sock.settimeout(0.5)
        else:
            if serial is None:
                raise RuntimeError("pyserial kurulu değil")
            self._ser = serial.Serial(self.target, BAUD, timeout=0.5)
            time.sleep(1.3)
            self._ser.reset_input_buffer()
        return self

    def __exit__(self, *_):
        if self._sock:
            try:
                self._sock.close()
            except Exception:
                pass
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass

    def send(self, data: bytes) -> None:
        if self._sock:
            self._sock.sendall(data)
        elif self._ser:
            self._ser.write(data)
            self._ser.flush()

    def readline(self) -> bytes:
        if self._sock:
            nl = self._rx_buf.find(b"\n")
            if nl != -1:
                line = bytes(self._rx_buf[: nl + 1])
                del self._rx_buf[: nl + 1]
                return line
            try:
                chunk = self._sock.recv(1024)
            except socket.timeout:
                return b""
            if not chunk:
                return b""
            self._rx_buf.extend(chunk)
            nl = self._rx_buf.find(b"\n")
            if nl != -1:
                line = bytes(self._rx_buf[: nl + 1])
                del self._rx_buf[: nl + 1]
                return line
            return b""
        if self._ser:
            return self._ser.readline()
        return b""


def compass_cardinal(deg: float) -> str:
    dirs = ["K (N)", "KD (NE)", "D (E)", "GD (SE)", "G (S)", "GB (SW)", "B (W)", "KB (NW)"]
    return dirs[int(((deg % 360.0) + 22.5) // 45.0) % 8]


def bar(val: float, limit: float, width: int = 22) -> str:
    half = width // 2
    clamped = max(-limit, min(limit, val))
    pos = int(round((clamped / limit) * half))
    chars = ["─"] * (2 * half + 1)
    chars[half] = "│"
    if pos > 0:
        for i in range(half + 1, half + pos + 1):
            chars[i] = "█"
    elif pos < 0:
        for i in range(half + pos, half):
            chars[i] = "█"
    return "[" + "".join(chars) + "]"


FILTER_LABELS = {
    "kalman": "Adaptif Kalman + ZUPT",
    "madgwick": "Madgwick 6-DOF AHRS",
    "comp": "Complementary (0.96)",
}


def main() -> None:
    args = parse_args()
    target = args.target
    filter_mode = args.filter
    filter_label = FILTER_LABELS[filter_mode]

    print("\033[2J\033[H\033[1;36m=== EARENDİL ROVER — FİLTRELİ SENSÖR CANLI MONİTÖRÜ ===\033[0m")
    print(f"Bağlantı: {target} | Filtre: \033[1;35m{filter_label}\033[0m | Motorlar: \033[1;32mSTOP (kilitli)\033[0m\n")

    try:
        stream = LineStream(target)
        stream.open() if hasattr(stream, "open") else None
    except Exception as exc:
        print(f"\033[1;31mHATA: {target} açılamadı: {exc}\033[0m")
        input("\nKapatmak için Enter'a basın...")
        return

    with stream:
        stream.send(b"MOTOR:STOP\nCMD:SCAN\n")

        i2c0_list: list[str] = []
        i2c1_list: list[str] = []
        d32_hi = None
        d33_hi = None

        # --- FAZ 1: İlk 5 saniye GY-521 referans kalibrasyonu + I2C tarama ---
        print(f"\033[1;33m[KALİBRASYON] Kartı {CALIB_SEC:.0f} sn SABİT TUTUN — GY-521 referans & gyro bias...\033[0m")
        imu_samples = []
        t_start = time.monotonic()
        while True:
            elapsed = time.monotonic() - t_start
            if elapsed >= CALIB_SEC:
                break
            raw = stream.readline()
            if not raw:
                continue
            try:
                d = json.loads(raw.decode("utf-8", errors="ignore").strip())
            except json.JSONDecodeError:
                continue
            if "i2c_scan" in d:
                i2c0_list = d.get("i2c_scan", [])
                i2c1_list = d.get("i2c1_imu_scan", [])
                if "d32_hi" in d:
                    d32_hi = d.get("d32_hi")
                    d33_hi = d.get("d33_hi")
                continue
            if d.get("imu") == 1:
                imu_samples.append(d)
            rem = max(0.0, CALIB_SEC - elapsed)
            sys.stdout.write(
                f"\r  Kalan: \033[1;33m{rem:4.1f} sn\033[0m | IMU örnek: {len(imu_samples):3d} | "
                f"I2C0(32/33): {i2c0_list} | I2C1(23/22): {i2c1_list}   "
            )
            sys.stdout.flush()

        has_ref = len(imu_samples) >= 3
        fusion: IMUSensorFusion | None = None
        if has_ref:
            n = len(imu_samples)
            ref_ax = sum(s["ax"] for s in imu_samples) / n
            ref_ay = sum(s["ay"] for s in imu_samples) / n
            ref_az = sum(s["az"] for s in imu_samples) / n
            bias_gx = sum(s["gx"] for s in imu_samples) / n
            bias_gy = sum(s["gy"] for s in imu_samples) / n
            bias_gz = sum(s["gz"] for s in imu_samples) / n
            fusion = IMUSensorFusion(ref_ax, ref_ay, ref_az, bias_gx, bias_gy, bias_gz)

        roll_est = pitch_est = yaw_est = 0.0
        k_r = k_p = k_y = 0.0
        m_r = m_p = m_y = 0.0
        raw_r = raw_p = 0.0
        ax_f = ay_f = az_f = 0.0
        gx_dps = gy_dps = gz_dps = 0.0
        accel_dev_g = 0.0
        r_scale = 1.0
        stationary = True
        k_bx = k_by = 0.0

        last_t = time.monotonic()
        last_scan_t = last_t
        i2c0_stuck: int | None = None
        pkt = 0

        try:
            while True:
                raw = stream.readline()
                if not raw:
                    continue
                try:
                    d = json.loads(raw.decode("utf-8", errors="ignore").strip())
                except json.JSONDecodeError:
                    continue
                if "i2c_scan" in d:
                    i2c0_list = d.get("i2c_scan", [])
                    i2c1_list = d.get("i2c1_imu_scan", [])
                    if "d32_hi" in d:
                        d32_hi = d.get("d32_hi")
                        d33_hi = d.get("d33_hi")
                    if "i2c0_stuck" in d:
                        i2c0_stuck = d.get("i2c0_stuck")
                    continue
                if "cmd" not in d:
                    continue

                now = time.monotonic()
                dt = min(0.2, max(0.001, now - last_t))
                last_t = now
                pkt += 1

                # --- GY-521 IMU + Sensör Füzyonu ---
                imu_ok = bool(d.get("imu"))
                ax = float(d.get("ax", 0.0))
                ay = float(d.get("ay", 0.0))
                az = float(d.get("az", 0.0))
                gx_raw = float(d.get("gx", 0.0))
                gy_raw = float(d.get("gy", 0.0))
                gz_raw = float(d.get("gz", 0.0))

                if imu_ok and fusion is not None:
                    f_out = fusion.update(ax, ay, az, gx_raw, gy_raw, gz_raw, dt)
                    k_r, k_p, k_y = f_out.kalman_roll, f_out.kalman_pitch, f_out.kalman_yaw
                    m_r, m_p, m_y = f_out.madgwick_roll, f_out.madgwick_pitch, f_out.madgwick_yaw
                    raw_r, raw_p = f_out.raw_roll, f_out.raw_pitch
                    ax_f, ay_f, az_f = f_out.ax_f, f_out.ay_f, f_out.az_f
                    gx_dps, gy_dps, gz_dps = f_out.gx_dps, f_out.gy_dps, f_out.gz_dps
                    accel_dev_g = f_out.accel_dev_g
                    r_scale = f_out.r_scale
                    stationary = f_out.stationary
                    k_bx, k_by = f_out.kalman_bias_x_dps, f_out.kalman_bias_y_dps

                    if filter_mode == "kalman":
                        roll_est, pitch_est, yaw_est = k_r, k_p, k_y
                    elif filter_mode == "madgwick":
                        roll_est, pitch_est, yaw_est = m_r, m_p, m_y
                    else:
                        roll_est, pitch_est, yaw_est = f_out.comp_roll, f_out.comp_pitch, k_y

                # --- M8N Pusula ---
                mag_chip = str(d.get("mag", "NONE"))
                mag_ok = bool(d.get("mag_ok"))
                mag_rec = int(d.get("mag_rec", 0))
                mx = float(d.get("mx", 0.0))
                my = float(d.get("my", 0.0))
                mz = float(d.get("mz", 0.0))
                field_ut = math.sqrt(mx * mx + my * my + mz * mz)
                heading = float(d.get("heading", 0.0))
                mag_seq = int(d.get("mag_seq", 0))

                # Pusula henüz algılanmadıysa kabloları denerken canlı D32/D33 ve I2C0 taraması yenile
                if not mag_ok and (now - last_scan_t >= 1.5):
                    last_scan_t = now
                    try:
                        stream.send(b"CMD:SCAN\n")
                    except Exception:
                        pass

                # --- M8N GPS ---
                gps_ok = bool(d.get("gps_ok"))
                gps_bytes = int(d.get("gps_bytes", 0))
                fix_q = int(d.get("fix_quality", 0))
                sats = int(d.get("sats", 0))
                lat = float(d.get("lat", 0.0))
                lon = float(d.get("lon", 0.0))
                alt = float(d.get("alt", 0.0))
                gps_seq = int(d.get("gps_seq", 0))

                imu_badge = "\033[1;32mOK\033[0m" if imu_ok else "\033[1;31mYOK\033[0m"
                mag_badge = f"\033[1;32mOK ({mag_chip})\033[0m" if mag_ok else f"\033[1;31mYOK ({mag_chip})\033[0m"
                if gps_ok:
                    gps_badge = f"\033[1;32mFIX OK (Q={fix_q}, {sats} uydu)\033[0m"
                elif gps_bytes > 0:
                    gps_badge = f"\033[1;33mVERİ AKIYOR ({gps_bytes} B) — UYDU ARIYOR\033[0m"
                else:
                    gps_badge = "\033[0;37mBAĞLI DEĞİL / 0 B (TX-RX boşta)\033[0m"

                state_badge = (
                    "\033[1;32mSABİT (ZUPT)\033[0m"
                    if stationary
                    else "\033[1;33mHAREKET\033[0m"
                )
                vib_badge = (
                    f"\033[1;31mR×{r_scale:5.1f} (SARSINTI RED)\033[0m"
                    if r_scale > 1.5
                    else f"\033[0;36mR×{r_scale:4.1f}\033[0m"
                )

                if d32_hi is None:
                    d32_badge = "\033[0;37m?\033[0m"
                    d33_badge = "\033[0;37m?\033[0m"
                    bus_badge = "\033[0;37mBEKLENİYOR\033[0m"
                else:
                    d32_badge = "\033[1;32m1 (HIGH)\033[0m" if d32_hi else "\033[1;31m0 (LOW)\033[0m"
                    d33_badge = "\033[1;32m1 (HIGH)\033[0m" if d33_hi else "\033[1;31m0 (LOW)\033[0m"
                    if i2c0_stuck == 1 or (not d32_hi) or (not d33_hi):
                        bus_badge = "\033[1;31mKİLİTLİ (STUCK LOW)\033[0m"
                    elif i2c0_list:
                        bus_badge = f"\033[1;32mCİHAZ BULUNDU: {i2c0_list}\033[0m"
                    else:
                        bus_badge = "\033[1;33mSERBEST — ADRES YOK\033[0m"

                out = (
                    "\033[2J\033[H"
                    f"\033[1;36m=== EARENDİL ROVER — FİLTRELİ SENSÖR MONİTÖRÜ ({filter_label}) ===\033[0m\n"
                    f"I2C0 (D32/D33): {i2c0_list} | I2C1 (D23/D22): {i2c1_list}\n"
                    "════════════════════════════════════════════════════════════════════════\n"
                    f" [1] GY-521 IMU (D23/D22) : {imu_badge}  (WHO_AM_I={d.get('imu_who', '0x00')}) | {state_badge}\n"
                    f"     ROLL  : {roll_est:+7.2f}°  {bar(roll_est, 90.0)}\n"
                    f"     PITCH : {pitch_est:+7.2f}°  {bar(pitch_est, 90.0)}\n"
                    f"     YAW   : {yaw_est:+7.2f}°  {bar(yaw_est, 180.0)}\n"
                    "  ┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄\n"
                    f"     Kalman   : R={k_r:+6.2f}°  P={k_p:+6.2f}°  Y={k_y:+6.2f}°  (bias: {k_bx:+.2f}, {k_by:+.2f} °/s)\n"
                    f"     Madgwick : R={m_r:+6.2f}°  P={m_p:+6.2f}°  Y={m_y:+6.2f}°  |  Ham(Acc): R={raw_r:+6.1f}° P={raw_p:+6.1f}°\n"
                    f"     Adaptif  : |a|-1g = {accel_dev_g:4.2f}g  {vib_badge}\n"
                    f"     İvme(LP) : ax={ax_f:+6.2f}  ay={ay_f:+6.2f}  az={az_f:+6.2f} m/s²\n"
                    f"     Gyro(LP) : gx={gx_dps:+6.1f}  gy={gy_dps:+6.1f}  gz={gz_dps:+6.1f} °/s\n"
                    "────────────────────────────────────────────────────────────────────────\n"
                    f" [2] M8N PUSULA (D32/D33) : {mag_badge}  (seq={mag_seq} | rec={mag_rec})\n"
                    f"     Pinler: D32(SDA)={d32_badge}  |  D33(SCL)={d33_badge}\n"
                    f"     Hat   : {bus_badge}\n"
                    f"     Yön   : \033[1;33m{heading:6.1f}°  {compass_cardinal(heading)}\033[0m   |  |B| = {field_ut:6.1f} µT\n"
                    f"     Eksen : mx={mx:+6.1f}  my={my:+6.1f}  mz={mz:+6.1f} µT\n"
                    "────────────────────────────────────────────────────────────────────────\n"
                    f" [3] M8N GPS (RX2/TX2)    : {gps_badge}  (seq={gps_seq})\n"
                    f"     Konum : lat={lat:.7f}  lon={lon:.7f}  alt={alt:.1f} m\n"
                    "════════════════════════════════════════════════════════════════════════\n"
                    f" Paket #{pkt} | dt={dt*1000:4.1f}ms | Motor: \033[1;32m{d.get('cmd', 'STOP')}\033[0m | Çıkış: Ctrl+C\n"
                )
                sys.stdout.write(out)
                sys.stdout.flush()
        except KeyboardInterrupt:
            print("\n\033[1;32mMonitör kapatıldı.\033[0m")


if __name__ == "__main__":
    main()
