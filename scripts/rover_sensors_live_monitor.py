#!/usr/bin/env python3
"""Earendil Rover — Toplu Sensör Canlı Monitörü (GY-521 IMU + M8N GPS + M8N Pusula).

Motorlara kesinlikle hareket komutu göndermez (yalnızca MOTOR:STOP + CMD:SCAN).
İlk 5 saniye GY-521 için referans kalibrasyonu alır, ardından tüm sensörleri
(GY-521 Roll/Pitch/Yaw, M8N Pusula Heading/µT, M8N GPS Fix/Uydu/Lat/Lon) tek
terminalde canlı gösterir.
"""

from __future__ import annotations

import json
import math
import socket
import sys
import time

try:
    import serial
except ImportError:
    serial = None

TARGET = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200
CALIB_SEC = 5.0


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


def accel_roll_pitch_deg(ax: float, ay: float, az: float) -> tuple[float, float]:
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


def wrap_180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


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


def main() -> None:
    print("\033[2J\033[H\033[1;36m=== EARENDİL ROVER — TOPLU SENSÖR CANLI MONİTÖRÜ ===\033[0m")
    print(f"Bağlantı: {TARGET} | Motorlar: \033[1;32mSTOP (kilitli)\033[0m\n")

    try:
        stream = LineStream(TARGET)
        stream.open() if hasattr(stream, "open") else None
    except Exception as exc:
        print(f"\033[1;31mHATA: {TARGET} açılamadı: {exc}\033[0m")
        input("\nKapatmak için Enter'a basın...")
        return

    with stream:
        stream.send(b"MOTOR:STOP\nCMD:SCAN\n")

        i2c0_list: list[str] = []
        i2c1_list: list[str] = []

        # --- FAZ 1: İlk 5 saniye GY-521 referans kalibrasyonu + I2C tarama ---
        print(f"\033[1;33m[KALİBRASYON] Kartı {CALIB_SEC:.0f} sn SABİT TUTUN — GY-521 referans & I2C tarama...\033[0m")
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
                continue
            if d.get("imu") == 1:
                imu_samples.append(d)
            rem = max(0.0, CALIB_SEC - elapsed)
            sys.stdout.write(
                f"\r  Kalan: \033[1;33m{rem:4.1f} sn\033[0m | IMU örnek: {len(imu_samples):3d} | "
                f"I2C0(21/19): {i2c0_list} | I2C1(23/22): {i2c1_list}   "
            )
            sys.stdout.flush()

        has_ref = len(imu_samples) >= 3
        if has_ref:
            n = len(imu_samples)
            ref_ax = sum(s["ax"] for s in imu_samples) / n
            ref_ay = sum(s["ay"] for s in imu_samples) / n
            ref_az = sum(s["az"] for s in imu_samples) / n
            bias_gx = sum(s["gx"] for s in imu_samples) / n
            bias_gy = sum(s["gy"] for s in imu_samples) / n
            bias_gz = sum(s["gz"] for s in imu_samples) / n
            ref_roll, ref_pitch = accel_roll_pitch_deg(ref_ax, ref_ay, ref_az)
        else:
            ref_ax = ref_ay = ref_az = 0.0
            bias_gx = bias_gy = bias_gz = 0.0
            ref_roll = ref_pitch = 0.0

        roll_est = pitch_est = yaw_est = 0.0
        last_t = time.monotonic()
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
                    continue
                if "cmd" not in d:
                    continue

                now = time.monotonic()
                dt = min(0.2, max(0.001, now - last_t))
                last_t = now
                pkt += 1

                # --- GY-521 IMU ---
                imu_ok = bool(d.get("imu"))
                ax = float(d.get("ax", 0.0))
                ay = float(d.get("ay", 0.0))
                az = float(d.get("az", 0.0))
                gx = float(d.get("gx", 0.0)) - bias_gx
                gy = float(d.get("gy", 0.0)) - bias_gy
                gz = float(d.get("gz", 0.0)) - bias_gz
                if imu_ok and has_ref:
                    r_raw, p_raw = accel_roll_pitch_deg(ax, ay, az)
                    roll_est = 0.92 * (roll_est + math.degrees(gx) * dt) + 0.08 * wrap_180(r_raw - ref_roll)
                    pitch_est = 0.92 * (pitch_est + math.degrees(gy) * dt) + 0.08 * wrap_180(p_raw - ref_pitch)
                    yaw_est = wrap_180(yaw_est + math.degrees(gz) * dt)

                # --- M8N Pusula ---
                mag_chip = str(d.get("mag", "NONE"))
                mag_ok = bool(d.get("mag_ok"))
                mx = float(d.get("mx", 0.0))
                my = float(d.get("my", 0.0))
                mz = float(d.get("mz", 0.0))
                field_ut = math.sqrt(mx * mx + my * my + mz * mz)
                heading = float(d.get("heading", 0.0))
                mag_seq = int(d.get("mag_seq", 0))

                # --- M8N GPS ---
                gps_ok = bool(d.get("gps_ok"))
                gps_bytes = int(d.get("gps_bytes", 0))
                fix_q = int(d.get("fix_quality", 0))
                sats = int(d.get("sats", 0))
                hdop = float(d.get("hdop", 0.0))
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
                    gps_badge = "\033[1;31mVERİ YOK (0 B — TX/RX veya güç kontrol)\033[0m"

                out = (
                    "\033[2J\033[H"
                    "\033[1;36m=== EARENDİL ROVER — TOPLU SENSÖR CANLI MONİTÖRÜ ===\033[0m\n"
                    f"I2C0 (D32/D33): {i2c0_list} | I2C1 (D23/D22): {i2c1_list} | "
                    f"Motor: \033[1;32m{d.get('cmd', 'STOP')}\033[0m\n"
                    "══════════════════════════════════════════════════════════════════\n"
                    f" [1] GY-521 IMU (D23/D22) : {imu_badge}  (WHO_AM_I={d.get('imu_who', '0x00')})\n"
                    f"     ROLL  : {roll_est:+7.1f}°  {bar(roll_est, 90.0)}\n"
                    f"     PITCH : {pitch_est:+7.1f}°  {bar(pitch_est, 90.0)}\n"
                    f"     YAW   : {yaw_est:+7.1f}°  {bar(yaw_est, 180.0)}\n"
                    f"     İvme  : ax={ax:+6.2f}  ay={ay:+6.2f}  az={az:+6.2f} m/s²\n"
                    f"     Gyro  : gx={math.degrees(gx):+6.1f}  gy={math.degrees(gy):+6.1f}  gz={math.degrees(gz):+6.1f} °/s\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f" [2] M8N PUSULA (D32/D33) : {mag_badge}  (seq={mag_seq})\n"
                    f"     Yön   : \033[1;33m{heading:6.1f}°  {compass_cardinal(heading)}\033[0m   |  |B| = {field_ut:6.1f} µT\n"
                    f"     Eksen : mx={mx:+6.1f}  my={my:+6.1f}  mz={mz:+6.1f} µT\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f" [3] M8N GPS (RX2/TX2)    : {gps_badge}  (seq={gps_seq})\n"
                    f"     Konum : lat={lat:.7f}  lon={lon:.7f}  alt={alt:.1f} m\n"
                    f"     Kalite: fix={fix_q}  uydu={sats}  HDOP={hdop:.2f}\n"
                    "══════════════════════════════════════════════════════════════════\n"
                    f" Paket #{pkt}  |  Çıkış: Ctrl+C\n"
                )
                sys.stdout.write(out)
                sys.stdout.flush()
        except KeyboardInterrupt:
            print("\n\033[1;32mMonitör kapatıldı.\033[0m")


if __name__ == "__main__":
    main()
