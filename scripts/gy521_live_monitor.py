#!/usr/bin/env python3
"""Canlı GY-521 (MPU6050) terminal monitörü — ilk 5 saniye referans kalibrasyonu.

Motorlara kesinlikle hareket komutu göndermez (yalnızca başlangıçta MOTOR:STOP).
İlk 5 saniyede kartın durağan referans konumunu (ivmeölçer başlangıç roll/pitch
ve jiroskop sıfır sapması) öğrenir; ardından tüm hareketleri bu referansa göre
(0.0° başlangıçlı) canlı gösterir.
"""

from __future__ import annotations

import json
import math
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200
CALIB_SEC = 5.0


def accel_roll_pitch_deg(ax: float, ay: float, az: float) -> tuple[float, float]:
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


def bar(val: float, limit: float, width: int = 24) -> str:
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


def wrap_180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def main() -> None:
    print(f"\033[2J\033[H\033[1;36m=== GY-521 (MPU6050) CANLI REFERANSLI MONİTÖR ===\033[0m")
    print(f"Port: {PORT} @ {BAUD} baud  |  Motorlar: STOP (güvenli)\n")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.5)
    except Exception as exc:
        print(f"\033[1;31mHATA: {PORT} açılamadı: {exc}\033[0m")
        input("\nKapatmak için Enter'a basın...")
        return

    with ser:
        time.sleep(1.2)
        ser.reset_input_buffer()
        ser.write(b"MOTOR:STOP\n")
        ser.flush()

        # --- FAZ 1: İlk 5 saniye referans kalibrasyonu ---
        print(f"\033[1;33m[KALİBRASYON] Kartı {CALIB_SEC:.0f} saniye SABİT TUTUN — referans alınıyor...\033[0m")
        samples = []
        t_start = time.monotonic()
        while True:
            elapsed = time.monotonic() - t_start
            if elapsed >= CALIB_SEC:
                break
            raw = ser.readline()
            if not raw:
                continue
            try:
                d = json.loads(raw.decode("utf-8", errors="ignore").strip())
            except json.JSONDecodeError:
                continue
            if d.get("imu") == 1:
                samples.append(d)
                rem = max(0.0, CALIB_SEC - elapsed)
                sys.stdout.write(
                    f"\r  Kalan: \033[1;33m{rem:4.1f} sn\033[0m | Örnek: {len(samples):3d} | "
                    f"ax={d['ax']:+6.2f} ay={d['ay']:+6.2f} az={d['az']:+6.2f}   "
                )
                sys.stdout.flush()

        if len(samples) < 5:
            print("\n\033[1;31mHATA: GY-521'den yeterli örnek alınamadı (imu=1 gelmedi)!\033[0m")
            input("\nKapatmak için Enter'a basın...")
            return

        n = len(samples)
        ref_ax = sum(s["ax"] for s in samples) / n
        ref_ay = sum(s["ay"] for s in samples) / n
        ref_az = sum(s["az"] for s in samples) / n
        bias_gx = sum(s["gx"] for s in samples) / n
        bias_gy = sum(s["gy"] for s in samples) / n
        bias_gz = sum(s["gz"] for s in samples) / n
        ref_roll, ref_pitch = accel_roll_pitch_deg(ref_ax, ref_ay, ref_az)

        # --- FAZ 2: Canlı referanslı izleme ---
        roll_est = 0.0
        pitch_est = 0.0
        yaw_est = 0.0
        last_t = time.monotonic()
        count = 0

        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                try:
                    d = json.loads(raw.decode("utf-8", errors="ignore").strip())
                except json.JSONDecodeError:
                    continue
                if d.get("imu") != 1:
                    continue

                now = time.monotonic()
                dt = min(0.2, max(0.001, now - last_t))
                last_t = now
                count += 1

                ax, ay, az = float(d["ax"]), float(d["ay"]), float(d["az"])
                gx = float(d["gx"]) - bias_gx
                gy = float(d["gy"]) - bias_gy
                gz = float(d["gz"]) - bias_gz

                raw_roll, raw_pitch = accel_roll_pitch_deg(ax, ay, az)
                rel_roll_acc = wrap_180(raw_roll - ref_roll)
                rel_pitch_acc = wrap_180(raw_pitch - ref_pitch)

                # Tamamlayıcı filtre (gyro + accel) + gyro Z entegrasyonu
                alpha = 0.92
                roll_est = alpha * (roll_est + math.degrees(gx) * dt) + (1.0 - alpha) * rel_roll_acc
                pitch_est = alpha * (pitch_est + math.degrees(gy) * dt) + (1.0 - alpha) * rel_pitch_acc
                yaw_est = wrap_180(yaw_est + math.degrees(gz) * dt)

                dax = ax - ref_ax
                day = ay - ref_ay
                daz = az - ref_az

                # Yön özeti
                hints = []
                if abs(pitch_est) > 8.0:
                    hints.append("ÖNE EĞİK" if pitch_est > 0 else "ARKAYA EĞİK")
                if abs(roll_est) > 8.0:
                    hints.append("SAĞA YATIK" if roll_est > 0 else "SOLA YATIK")
                if abs(yaw_est) > 10.0:
                    hints.append("SOLA DÖNDÜ" if yaw_est > 0 else "SAĞA DÖNDÜ")
                status_txt = " + ".join(hints) if hints else "REFERANS KONUMDA (SABİT)"

                out = (
                    "\033[2J\033[H"
                    "\033[1;36m=== GY-521 (MPU6050) CANLI VERİ — REFERANSA GÖRE ===\033[0m\n"
                    f"Referans: {n} örnek ({CALIB_SEC:.0f} sn) | "
                    f"Ref Acc=({ref_ax:+.2f}, {ref_ay:+.2f}, {ref_az:+.2f}) m/s² | "
                    f"Motor: \033[1;32m{d.get('cmd', 'STOP')}\033[0m\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f"  \033[1mROLL  (Sağ/Sol Yatış)\033[0m : {roll_est:+7.1f}°  {bar(roll_est, 90.0)}\n"
                    f"  \033[1mPITCH (Ön/Arka Eğim) \033[0m : {pitch_est:+7.1f}°  {bar(pitch_est, 90.0)}\n"
                    f"  \033[1mYAW   (Dönüş - GyroZ)\033[0m : {yaw_est:+7.1f}°  {bar(yaw_est, 180.0)}\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f"  \033[1;33mDurum:\033[0m {status_txt}\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f"  Δİvme (m/s²)  : Δax={dax:+6.2f}   Δay={day:+6.2f}   Δaz={daz:+6.2f}\n"
                    f"  Ham İvme      :  ax={ax:+6.2f}    ay={ay:+6.2f}    az={az:+6.2f}\n"
                    f"  Jiroskop (°/s):  gx={math.degrees(gx):+6.1f}    gy={math.degrees(gy):+6.1f}    gz={math.degrees(gz):+6.1f}\n"
                    "──────────────────────────────────────────────────────────────────\n"
                    f"  Paket #{count} | M8N GPS: {'OK' if d.get('gps_ok') else 'BAĞLI DEĞİL'} | "
                    f"Pusula: {d.get('mag', 'NONE')} | Çıkış: Ctrl+C\n"
                )
                sys.stdout.write(out)
                sys.stdout.flush()
        except KeyboardInterrupt:
            print("\n\033[1;32mMonitör kapatıldı.\033[0m")


if __name__ == "__main__":
    main()
