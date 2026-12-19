/*
 * Earendil Rover — Sıfır Harici Kütüphaneli ESP32 Otonomi Firmware'i (Arduino IDE Hazır)
 *
 * Pin Bağlantıları:
 *   BTS7960 Sol Motor  : RPWM = GPIO 25 (İleri), LPWM = GPIO 26 (Geri)
 *   BTS7960 Sağ Motor  : RPWM = GPIO 27 (İleri), LPWM = GPIO 14 (Geri)
 *   BTS7960 R_EN/L_EN  : 5V (veya 3.3V High)
 *   M8N GNSS module    : module TX -> ESP32 GPIO 16 (UART2 RX)
 *                        module RX <- ESP32 GPIO 17 (UART2 TX)
 *   M8N #1 compass     : QMC5883L or HMC5883L on I2C0 (Wire)  SDA=32, SCL=33 (100 kHz)
 *   M8N #2 + GY-521 IMU: QMC/HMC + MPU6050    on I2C1 (Wire1) SDA=21, SCL=19 (100 kHz)
 *
 * Protokol (115200 baud, esp_hardware_bridge.py ile %100 uyumlu):
 *   TX (20 Hz JSON): GNSS fix, dual-compass fused microtesla/heading, GY-521 IMU (ax/ay/az, gx/gy/gz).
 *   RX Komutlar    : MOTOR:FWD:<0-255> | MOTOR:BACK:<0-255> | MOTOR:LEFT:<0-255> |
 *                    MOTOR:RIGHT:<0-255> | MOTOR:DIFF:<L>:<R> | MOTOR:STOP | CMD:SCAN
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <math.h>
#include "nmea_gnss.h"
#include "compass_status.h"

#define WIFI_AP_SSID    "EarendilRover-ESP32"
#define WIFI_AP_PASS    "earendil27"
#define TCP_PORT        8888

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
String tcp_buf;

#define PIN_LEFT_RPWM   25
#define PIN_LEFT_LPWM   26
#define PIN_RIGHT_RPWM  27
#define PIN_RIGHT_LPWM  14

#define PIN_I2C_SDA     32
#define PIN_I2C_SCL     33
#define PIN_IMU_SDA     21
#define PIN_IMU_SCL     19
#define I2C_FREQ_HZ     100000
#define PIN_GNSS_RX     16
#define PIN_GNSS_TX     17
#define GNSS_BAUD       9600

#define QMC5883L_ADDR          0x0D
#define QMC5883P_ADDR          0x2C
#define HMC5883L_ADDR          0x1E
#define IST8310_ADDR           0x0E
#define MPU6050_ADDR_PRIMARY   0x68
#define MPU6050_ADDR_ALT       0x69

// Calibrate these for the installed compass before treating heading as navigation-grade.
// Default values are identity corrections; calibration status is intentionally false.
const bool COMPASS_CALIBRATED = false;
const float MAG_OFFSET_X_UT = 0.0f, MAG_OFFSET_Y_UT = 0.0f, MAG_OFFSET_Z_UT = 0.0f;
const float MAG_SCALE_X = 1.0f, MAG_SCALE_Y = 1.0f, MAG_SCALE_Z = 1.0f;
const float COMPASS_MOUNTING_OFFSET_DEG = 0.0f;
const float MAG1_MOUNT_OFFSET_DEG = 0.0f;
const float MAG2_MOUNT_OFFSET_DEG = 0.0f;
const float MAGNETIC_DECLINATION_DEG = 0.0f;
// Rover geometry: width=25.5 cm, M8N#1 & M8N#2 placed 5.5 cm from left/right edges (baseline=14.5 cm)
const float ROVER_WIDTH_CM = 25.5f;
const float M8N_EDGE_OFFSET_CM = 5.5f;
const float M8N_BASELINE_CM = 14.5f;
// Nominal local geomagnetic field magnitude (Eskisehir ~47 uT) for interference weighting
const float EARTH_FIELD_NOMINAL_UT = 47.0f;

// Rear of the chassis is used as the new FRONT:
// - Forward/backward direction is inverted
// - Physical left and right motor channels are swapped
const bool DRIVE_REVERSED_CHASSIS = true;

#define PWM_FREQ        20000
#define PWM_RES         10
#define PWM_MAX_DUTY    1023

#define CH_LEFT_RPWM    0
#define CH_LEFT_LPWM    1
#define CH_RIGHT_RPWM   2
#define CH_RIGHT_LPWM   3

const uint32_t WATCHDOG_TIMEOUT_MS = 500;
const uint32_t TELEMETRY_PERIOD_MS = 50;
const uint32_t GNSS_MAX_AGE_MS = 1500;
const uint32_t MAG_MAX_AGE_MS = 300;
const uint32_t IMU_MAX_AGE_MS = 300;
const uint32_t MAG_RECOVERY_PERIOD_MS = 3000;

uint32_t last_cmd_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t last_mag_recovery_ms = 0;
uint32_t mag_recovery_count = 0;
String last_cmd_label = "MOTOR:STOP";
String serial_buf;

enum MagType {
    MAG_NONE = 0,
    MAG_QMC5883L = 1,
    MAG_HMC5883L = 2,
    MAG_QMC5883P = 3,
    MAG_IST8310  = 4
};
MagType mag_type = MAG_NONE;
MagType mag2_type = MAG_NONE;
uint8_t imu_addr = 0;
uint8_t imu_who_am_i = 0;
NmeaGnss gnss;
uint32_t gps_raw_bytes = 0;
uint32_t mag_received_ms = 0, mag_sequence = 0;
bool mag_sample_seen = false;
uint32_t imu_received_ms = 0, imu_sequence = 0;
bool imu_sample_seen = false;

struct Telemetry {
    bool mag_ok = false;
    uint8_t mag_cnt = 0;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    float heading = 0.0f;
    float h1 = 0.0f, h2 = 0.0f, mag_diff = 0.0f;
    bool imu_ok = false;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
} telem;

void setupPwmPin(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcAttach(pin, PWM_FREQ, PWM_RES);
#else
    ledcSetup(ch, PWM_FREQ, PWM_RES);
    ledcAttachPin(pin, ch);
#endif
}

void writePwm(uint8_t pin, uint8_t ch, uint32_t duty) {
    if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(ch, duty);
#endif
}

void stopMotors() {
    writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
    writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
    writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    last_cmd_label = "MOTOR:STOP";
}

void setWheelPwm(int left_pwm, int right_pwm) {
    left_pwm  = constrain(left_pwm, -255, 255);
    right_pwm = constrain(right_pwm, -255, 255);

    // When rear is used as front, swap left/right channels and invert sign:
    // new FWD (+p,+p) -> (-p,-p); new LEFT (-p,+p) -> (-p,+p) CCW; new RIGHT (+p,-p) -> (+p,-p) CW
    const int phys_left  = DRIVE_REVERSED_CHASSIS ? -right_pwm : left_pwm;
    const int phys_right = DRIVE_REVERSED_CHASSIS ? -left_pwm  : right_pwm;

    if (phys_left > 0) {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, (uint32_t)((phys_left / 255.0f) * PWM_MAX_DUTY));
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    } else if (phys_left < 0) {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, (uint32_t)((-phys_left / 255.0f) * PWM_MAX_DUTY));
    } else {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    }

    if (phys_right > 0) {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, (uint32_t)((phys_right / 255.0f) * PWM_MAX_DUTY));
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    } else if (phys_right < 0) {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, (uint32_t)((-phys_right / 255.0f) * PWM_MAX_DUTY));
    } else {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    }
}

bool i2cPingBus(TwoWire &bus, uint8_t addr) {
    bus.beginTransmission(addr);
    return (bus.endTransmission() == 0);
}

bool i2cPing(uint8_t addr) {
    return i2cPingBus(Wire, addr);
}

bool i2cWriteRegBus(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t val) {
    bus.beginTransmission(addr);
    bus.write(reg);
    bus.write(val);
    return (bus.endTransmission() == 0);
}

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    return i2cWriteRegBus(Wire, addr, reg, val);
}

bool i2cReadRegBus(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t &out) {
    bus.beginTransmission(addr);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    if (bus.requestFrom((int)addr, 1) != 1) return false;
    out = (uint8_t)bus.read();
    return true;
}

bool i2cPinsIdle(int sdaPin, int sclPin) {
    return digitalRead(sdaPin) == HIGH && digitalRead(sclPin) == HIGH;
}

bool recoverI2cBus(TwoWire &bus, int sdaPin, int sclPin, uint32_t freqHz) {
    bus.end();
    // Open-drain safe recovery: never drive HIGH push-pull (avoids current dump into unpowered/shorted slaves)
    pinMode(sdaPin, INPUT_PULLUP);
    pinMode(sclPin, INPUT_PULLUP);
    delayMicroseconds(10);

    // 9 clock pulses to release any slave holding SDA low
    for (int i = 0; i < 9; i++) {
        pinMode(sclPin, OUTPUT);
        digitalWrite(sclPin, LOW);
        delayMicroseconds(10);
        pinMode(sclPin, INPUT_PULLUP);
        delayMicroseconds(10);
    }

    // Generate STOP condition (SDA low -> SCL high -> SDA high) using open-drain releases
    pinMode(sdaPin, OUTPUT);
    digitalWrite(sdaPin, LOW);
    delayMicroseconds(10);
    pinMode(sclPin, INPUT_PULLUP);
    delayMicroseconds(10);
    pinMode(sdaPin, INPUT_PULLUP);
    delayMicroseconds(10);

    bool idle = i2cPinsIdle(sdaPin, sclPin);

    bus.begin(sdaPin, sclPin);
    bus.setClock(freqHz);
    bus.setTimeOut(20);
    return idle;
}

MagType initMagnetometerOnBus(TwoWire &bus, int sdaPin, int sclPin) {
    if (!i2cPinsIdle(sdaPin, sclPin)) {
        return MAG_NONE;
    }
    if (i2cPingBus(bus, QMC5883L_ADDR)) {
        i2cWriteRegBus(bus, QMC5883L_ADDR, 0x0B, 0x01);
        i2cWriteRegBus(bus, QMC5883L_ADDR, 0x09, 0x1D);
        return MAG_QMC5883L;
    }
    if (i2cPingBus(bus, QMC5883P_ADDR)) {
        i2cWriteRegBus(bus, QMC5883P_ADDR, 0x0B, 0x08); // Set/Reset on, +/-8G
        i2cWriteRegBus(bus, QMC5883P_ADDR, 0x0A, 0xCF); // Continuous mode, 200Hz
        return MAG_QMC5883P;
    }
    if (i2cPingBus(bus, HMC5883L_ADDR)) {
        i2cWriteRegBus(bus, HMC5883L_ADDR, 0x00, 0x70);
        i2cWriteRegBus(bus, HMC5883L_ADDR, 0x01, 0x20);
        i2cWriteRegBus(bus, HMC5883L_ADDR, 0x02, 0x00);
        return MAG_HMC5883L;
    }
    if (i2cPingBus(bus, IST8310_ADDR)) {
        i2cWriteRegBus(bus, IST8310_ADDR, 0x0B, 0x08); // Reset
        delay(5);
        i2cWriteRegBus(bus, IST8310_ADDR, 0x41, 0x24); // Average 16x
        i2cWriteRegBus(bus, IST8310_ADDR, 0x42, 0xC0); // Pulse duration normal
        i2cWriteRegBus(bus, IST8310_ADDR, 0x0A, 0x01); // Trigger single measurement
        return MAG_IST8310;
    }
    return MAG_NONE;
}

void initMagnetometer() {
    mag_type = initMagnetometerOnBus(Wire, PIN_I2C_SDA, PIN_I2C_SCL);
    mag2_type = initMagnetometerOnBus(Wire1, PIN_IMU_SDA, PIN_IMU_SCL);
}

void initImu() {
    imu_addr = 0;
    imu_who_am_i = 0;
    if (!i2cPinsIdle(PIN_IMU_SDA, PIN_IMU_SCL)) {
        return;
    }
    uint8_t candidates[2] = { MPU6050_ADDR_PRIMARY, MPU6050_ADDR_ALT };
    for (int i = 0; i < 2; i++) {
        uint8_t a = candidates[i];
        if (i2cPingBus(Wire1, a)) {
            imu_addr = a;
            i2cWriteRegBus(Wire1, imu_addr, 0x6B, 0x00); // Wake MPU6050 (PWR_MGMT_1)
            delay(5);
            i2cWriteRegBus(Wire1, imu_addr, 0x1C, 0x00); // Accel +/-2g
            i2cWriteRegBus(Wire1, imu_addr, 0x1B, 0x00); // Gyro +/-250 deg/s
            uint8_t who = 0;
            if (i2cReadRegBus(Wire1, imu_addr, 0x75, who)) {
                imu_who_am_i = who;
            }
            break;
        }
    }
}

void initSensors() {
    initMagnetometer();
    initImu();
}

bool readImu() {
    if (imu_addr == 0) return false;
    Wire1.beginTransmission(imu_addr);
    Wire1.write(0x3B); // ACCEL_XOUT_H
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((int)imu_addr, 14) != 14) return false;

    int16_t raw_ax = (int16_t)((Wire1.read() << 8) | Wire1.read());
    int16_t raw_ay = (int16_t)((Wire1.read() << 8) | Wire1.read());
    int16_t raw_az = (int16_t)((Wire1.read() << 8) | Wire1.read());
    (void)Wire1.read(); (void)Wire1.read(); // temperature
    int16_t raw_gx = (int16_t)((Wire1.read() << 8) | Wire1.read());
    int16_t raw_gy = (int16_t)((Wire1.read() << 8) | Wire1.read());
    int16_t raw_gz = (int16_t)((Wire1.read() << 8) | Wire1.read());

    const float ACCEL_SCALE = 9.80665f / 16384.0f;
    const float GYRO_SCALE  = (PI / 180.0f) / 131.0f;
    telem.ax = raw_ax * ACCEL_SCALE;
    telem.ay = raw_ay * ACCEL_SCALE;
    telem.az = raw_az * ACCEL_SCALE;
    telem.gx = raw_gx * GYRO_SCALE;
    telem.gy = raw_gy * GYRO_SCALE;
    telem.gz = raw_gz * GYRO_SCALE;

    if (!isfinite(telem.ax) || !isfinite(telem.ay) || !isfinite(telem.az)) return false;
    imu_received_ms = millis();
    ++imu_sequence;
    imu_sample_seen = true;
    return true;
}

bool readMagnetometerOnBus(TwoWire &bus, MagType mtype, float &out_mx, float &out_my, float &out_mz) {
    uint8_t address, statusReg;
    if (mtype == MAG_QMC5883L) {
        address = QMC5883L_ADDR; statusReg = 0x06;
    } else if (mtype == MAG_QMC5883P) {
        address = QMC5883P_ADDR; statusReg = 0x09;
    } else if (mtype == MAG_HMC5883L) {
        address = HMC5883L_ADDR; statusReg = 0x09;
    } else if (mtype == MAG_IST8310) {
        address = IST8310_ADDR; statusReg = 0x02;
    } else return false;

    bus.beginTransmission(address); bus.write(statusReg);
    if (bus.endTransmission(false) != 0 || bus.requestFrom((int)address, 1) != 1) return false;
    uint8_t status = (uint8_t)bus.read();
    const bool locked = (mtype == MAG_HMC5883L) && (status & 0x02);
    if (mtype == MAG_QMC5883L && !qmcSampleUsable(status)) return false;
    if (mtype == MAG_QMC5883P && !(status & 0x01)) return false;
    if (mtype == MAG_HMC5883L && !(status & 0x01) && !locked) return false;
    if (mtype == MAG_IST8310 && !(status & 0x01)) {
        i2cWriteRegBus(bus, IST8310_ADDR, 0x0A, 0x01);
        return false;
    }
    bool hmcOverflow = false;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;

    if (mtype == MAG_QMC5883L) {
        bus.beginTransmission(QMC5883L_ADDR);
        bus.write(0x00);
        if (bus.endTransmission(false) != 0) return false;
        if (bus.requestFrom((int)QMC5883L_ADDR, 6) != 6) return false;
        uint8_t xlo = bus.read(); uint8_t xhi = bus.read();
        uint8_t ylo = bus.read(); uint8_t yhi = bus.read();
        uint8_t zlo = bus.read(); uint8_t zhi = bus.read();
        int16_t rx = (int16_t)((uint16_t)xlo | ((uint16_t)xhi << 8));
        int16_t ry = (int16_t)((uint16_t)ylo | ((uint16_t)yhi << 8));
        int16_t rz = (int16_t)((uint16_t)zlo | ((uint16_t)zhi << 8));
        mx = rx / 30.0f; my = ry / 30.0f; mz = rz / 30.0f;
    } else if (mtype == MAG_QMC5883P) {
        bus.beginTransmission(QMC5883P_ADDR);
        bus.write(0x01);
        if (bus.endTransmission(false) != 0) return false;
        if (bus.requestFrom((int)QMC5883P_ADDR, 6) != 6) return false;
        uint8_t xlo = bus.read(); uint8_t xhi = bus.read();
        uint8_t ylo = bus.read(); uint8_t yhi = bus.read();
        uint8_t zlo = bus.read(); uint8_t zhi = bus.read();
        int16_t rx = (int16_t)((uint16_t)xlo | ((uint16_t)xhi << 8));
        int16_t ry = (int16_t)((uint16_t)ylo | ((uint16_t)yhi << 8));
        int16_t rz = (int16_t)((uint16_t)zlo | ((uint16_t)zhi << 8));
        mx = rx / 30.0f; my = ry / 30.0f; mz = rz / 30.0f;
    } else if (mtype == MAG_HMC5883L) {
        bus.beginTransmission(HMC5883L_ADDR);
        bus.write(0x03);
        if (bus.endTransmission(false) != 0) return false;
        if (bus.requestFrom((int)HMC5883L_ADDR, 6) != 6) return false;
        uint8_t xhi = bus.read(); uint8_t xlo = bus.read();
        uint8_t zhi = bus.read(); uint8_t zlo = bus.read();
        uint8_t yhi = bus.read(); uint8_t ylo = bus.read();
        int16_t rx = (int16_t)(((uint16_t)xhi << 8) | xlo);
        int16_t rz = (int16_t)(((uint16_t)zhi << 8) | zlo);
        int16_t ry = (int16_t)(((uint16_t)yhi << 8) | ylo);
        hmcOverflow = (rx == -4096 || ry == -4096 || rz == -4096);
        mx = rx / 10.9f; my = ry / 10.9f; mz = rz / 10.9f;
    } else if (mtype == MAG_IST8310) {
        bus.beginTransmission(IST8310_ADDR);
        bus.write(0x03);
        if (bus.endTransmission(false) != 0) return false;
        if (bus.requestFrom((int)IST8310_ADDR, 6) != 6) return false;
        uint8_t xlo = bus.read(); uint8_t xhi = bus.read();
        uint8_t ylo = bus.read(); uint8_t yhi = bus.read();
        uint8_t zlo = bus.read(); uint8_t zhi = bus.read();
        int16_t rx = (int16_t)((uint16_t)xlo | ((uint16_t)xhi << 8));
        int16_t ry = (int16_t)((uint16_t)ylo | ((uint16_t)yhi << 8));
        int16_t rz = (int16_t)((uint16_t)zlo | ((uint16_t)zhi << 8));
        mx = rx * 0.3f; my = ry * 0.3f; mz = rz * 0.3f;
        i2cWriteRegBus(bus, IST8310_ADDR, 0x0A, 0x01);
    }

    if (locked || hmcOverflow) return false;
    mx = (mx - MAG_OFFSET_X_UT) * MAG_SCALE_X;
    my = (my - MAG_OFFSET_Y_UT) * MAG_SCALE_Y;
    mz = (mz - MAG_OFFSET_Z_UT) * MAG_SCALE_Z;
    if (!isfinite(mx) || !isfinite(my) || !isfinite(mz) || (mx == 0.0f && my == 0.0f)) return false;
    out_mx = mx; out_my = my; out_mz = mz;
    return true;
}

float normalizeDeg360(float deg) {
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

float shortestAngleDiffDeg(float a, float b) {
    float d = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
    return fabsf(d);
}

bool readMagnetometer() {
    float mx1 = 0.0f, my1 = 0.0f, mz1 = 0.0f;
    float mx2 = 0.0f, my2 = 0.0f, mz2 = 0.0f;
    bool ok1 = readMagnetometerOnBus(Wire, mag_type, mx1, my1, mz1);
    bool ok2 = readMagnetometerOnBus(Wire1, mag2_type, mx2, my2, mz2);
    if (!ok1 && !ok2) {
        telem.mag_cnt = 0;
        return false;
    }

    const float deg2rad = PI / 180.0f;
    if (ok1 && ok2) {
        // Symmetric dual-M8N synthesis (25.5cm chassis, 5.5cm from left/right edges, 14.5cm baseline):
        // Weight each sensor by how close its total magnetic field |B| is to Earth's nominal (~47 uT)
        // so localized motor/EMI disturbance on one side is automatically down-weighted.
        float h1 = normalizeDeg360(atan2f(my1, mx1) * (180.0f / PI) + MAG1_MOUNT_OFFSET_DEG + COMPASS_MOUNTING_OFFSET_DEG + MAGNETIC_DECLINATION_DEG);
        float h2 = normalizeDeg360(atan2f(my2, mx2) * (180.0f / PI) + MAG2_MOUNT_OFFSET_DEG + COMPASS_MOUNTING_OFFSET_DEG + MAGNETIC_DECLINATION_DEG);

        float b1 = sqrtf(mx1 * mx1 + my1 * my1 + mz1 * mz1);
        float b2 = sqrtf(mx2 * mx2 + my2 * my2 + mz2 * mz2);
        float e1 = fabsf(b1 - EARTH_FIELD_NOMINAL_UT) / EARTH_FIELD_NOMINAL_UT;
        float e2 = fabsf(b2 - EARTH_FIELD_NOMINAL_UT) / EARTH_FIELD_NOMINAL_UT;
        float w1 = 1.0f / (1.0f + 4.0f * e1 * e1);
        float w2 = 1.0f / (1.0f + 4.0f * e2 * e2);
        float wsum = w1 + w2;
        if (wsum < 1e-6f) { w1 = 0.5f; w2 = 0.5f; wsum = 1.0f; }
        w1 /= wsum;
        w2 /= wsum;

        float vx = w1 * cosf(h1 * deg2rad) + w2 * cosf(h2 * deg2rad);
        float vy = w1 * sinf(h1 * deg2rad) + w2 * sinf(h2 * deg2rad);

        telem.mag_cnt = 2;
        telem.h1 = h1;
        telem.h2 = h2;
        telem.mag_diff = shortestAngleDiffDeg(h1, h2);
        telem.mx = w1 * mx1 + w2 * mx2;
        telem.my = w1 * my1 + w2 * my2;
        telem.mz = w1 * mz1 + w2 * mz2;
        telem.heading = normalizeDeg360(atan2f(vy, vx) * (180.0f / PI));
    } else {
        telem.mag_cnt = 1;
        telem.mx = ok1 ? mx1 : mx2;
        telem.my = ok1 ? my1 : my2;
        telem.mz = ok1 ? mz1 : mz2;
        float offset_deg = ok1 ? MAG1_MOUNT_OFFSET_DEG : MAG2_MOUNT_OFFSET_DEG;
        float hdg = normalizeDeg360(atan2f(telem.my, telem.mx) * (180.0f / PI) + offset_deg + COMPASS_MOUNTING_OFFSET_DEG + MAGNETIC_DECLINATION_DEG);
        telem.heading = hdg;
        telem.h1 = ok1 ? hdg : 0.0f;
        telem.h2 = ok2 ? hdg : 0.0f;
        telem.mag_diff = 0.0f;
    }
    mag_received_ms = millis();
    ++mag_sequence;
    mag_sample_seen = true;
    return true;
}

void broadcastLine(const char* buf, size_t len) {
    Serial.write((const uint8_t*)buf, len);
    if (tcpClient && tcpClient.connected()) {
        tcpClient.write((const uint8_t*)buf, len);
    }
}

void printI2cScan() {
    static char scan_buf[360];
    int sda_hi = digitalRead(PIN_I2C_SDA);
    int scl_hi = digitalRead(PIN_I2C_SCL);
    bool i2c0_idle = (sda_hi == HIGH && scl_hi == HIGH);

    int pos = snprintf(scan_buf, sizeof(scan_buf), "{\"i2c_scan\":[");
    if (i2c0_idle) {
        bool first = true;
        for (uint8_t addr = 1; addr < 127 && pos < (int)sizeof(scan_buf) - 96; addr++) {
            if (i2cPingBus(Wire, addr)) {
                pos += snprintf(scan_buf + pos, sizeof(scan_buf) - pos, "%s\"0x%02X\"", first ? "" : ",", addr);
                first = false;
            }
        }
    }
    pos += snprintf(scan_buf + pos, sizeof(scan_buf) - pos, "],\"i2c1_imu_scan\":[");
    if (i2cPinsIdle(PIN_IMU_SDA, PIN_IMU_SCL)) {
        bool first1 = true;
        for (uint8_t addr = 1; addr < 127 && pos < (int)sizeof(scan_buf) - 80; addr++) {
            if (i2cPingBus(Wire1, addr)) {
                pos += snprintf(scan_buf + pos, sizeof(scan_buf) - pos, "%s\"0x%02X\"", first1 ? "" : ",", addr);
                first1 = false;
            }
        }
    }
    pos += snprintf(
        scan_buf + pos,
        sizeof(scan_buf) - pos,
        "],\"imu_addr\":\"0x%02X\",\"imu_who_am_i\":\"0x%02X\",\"d32_hi\":%d,\"d33_hi\":%d,\"i2c0_stuck\":%d,\"wifi_ip\":\"%s\"}\n",
        imu_addr,
        imu_who_am_i,
        sda_hi,
        scl_hi,
        i2c0_idle ? 0 : 1,
        WiFi.softAPIP().toString().c_str()
    );
    if (pos > 0) {
        broadcastLine(scan_buf, (size_t)min(pos, (int)sizeof(scan_buf) - 1));
    }
}

void dumpBusRegisters(const char* busName, TwoWire &bus, int sdaPin, int sclPin) {
    if (!i2cPinsIdle(sdaPin, sclPin)) return;
    static char reg_buf[440];
    for (uint8_t addr = 1; addr < 127; addr++) {
        if (!i2cPingBus(bus, addr)) continue;
        int pos = snprintf(reg_buf, sizeof(reg_buf), "{\"reg_dump\":{\"bus\":\"%s\",\"addr\":\"0x%02X\",\"r00_1f\":\"", busName, addr);
        for (uint8_t reg = 0; reg < 0x20 && pos < (int)sizeof(reg_buf) - 48; reg++) {
            uint8_t val = 0;
            if (i2cReadRegBus(bus, addr, reg, val)) {
                pos += snprintf(reg_buf + pos, sizeof(reg_buf) - pos, "%02X", val);
            } else {
                pos += snprintf(reg_buf + pos, sizeof(reg_buf) - pos, "--");
            }
            if (reg < 0x1F) pos += snprintf(reg_buf + pos, sizeof(reg_buf) - pos, " ");
        }
        uint8_t r75 = 0;
        bool ok75 = i2cReadRegBus(bus, addr, 0x75, r75);
        pos += snprintf(reg_buf + pos, sizeof(reg_buf) - pos, "\",\"r75\":\"%s\"}}\n",
                        ok75 ? String(r75, HEX).c_str() : "--");
        if (pos > 0) broadcastLine(reg_buf, (size_t)min(pos, (int)sizeof(reg_buf) - 1));
    }
}

void handleSerialCommand(String line) {
    line.trim();
    if (line.isEmpty()) return;
    line.toUpperCase();

    if (line == "MOTOR:STOP") {
        stopMotors();
        last_cmd_ms = millis();
        return;
    }
    if (line == "CMD:SCAN") {
        stopMotors();
        last_cmd_ms=millis();
        recoverI2cBus(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
        initSensors();
        printI2cScan();
        return;
    }
    if (line == "CMD:REGS") {
        stopMotors();
        last_cmd_ms=millis();
        recoverI2cBus(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
        initSensors();
        printI2cScan();
        dumpBusRegisters("i2c0_d32_d33", Wire, PIN_I2C_SDA, PIN_I2C_SCL);
        dumpBusRegisters("i2c1_d23_d22", Wire1, PIN_IMU_SDA, PIN_IMU_SCL);
        return;
    }
    if (line.startsWith("MOTOR:FWD:")) {
        int pwm = constrain(line.substring(10).toInt(), 0, 255);
        setWheelPwm(pwm, pwm);
        last_cmd_label = "MOTOR:FWD:" + String(pwm);
        last_cmd_ms = millis();
    } else if (line.startsWith("MOTOR:BACK:")) {
        int pwm = constrain(line.substring(11).toInt(), 0, 255);
        setWheelPwm(-pwm, -pwm);
        last_cmd_label = "MOTOR:BACK:" + String(pwm);
        last_cmd_ms = millis();
    } else if (line.startsWith("MOTOR:LEFT:")) {
        int pwm = constrain(line.substring(11).toInt(), 0, 255);
        setWheelPwm(-pwm, pwm);
        last_cmd_label = "MOTOR:LEFT:" + String(pwm);
        last_cmd_ms = millis();
    } else if (line.startsWith("MOTOR:RIGHT:")) {
        int pwm = constrain(line.substring(12).toInt(), 0, 255);
        setWheelPwm(pwm, -pwm);
        last_cmd_label = "MOTOR:RIGHT:" + String(pwm);
        last_cmd_ms = millis();
    } else if (line.startsWith("MOTOR:DIFF:")) {
        String rest = line.substring(11);
        int sep = rest.indexOf(':');
        if (sep > 0) {
            int l = constrain(rest.substring(0, sep).toInt(), -255, 255);
            int r = constrain(rest.substring(sep + 1).toInt(), -255, 255);
            setWheelPwm(l, r);
            last_cmd_label = "MOTOR:DIFF:" + String(l) + ":" + String(r);
            last_cmd_ms = millis();
        }
    }
}

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);
    delay(100);
    setupPwmPin(PIN_LEFT_RPWM, CH_LEFT_RPWM);
    setupPwmPin(PIN_LEFT_LPWM, CH_LEFT_LPWM);
    setupPwmPin(PIN_RIGHT_RPWM, CH_RIGHT_RPWM);
    setupPwmPin(PIN_RIGHT_LPWM, CH_RIGHT_LPWM);
    stopMotors();

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
    tcpServer.begin();
    tcpServer.setNoDelay(true);
    ArduinoOTA.setHostname("earendil-esp32");
    ArduinoOTA.begin();

    recoverI2cBus(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
    recoverI2cBus(Wire1, PIN_IMU_SDA, PIN_IMU_SCL, 100000);

    initSensors();
    Serial2.begin(GNSS_BAUD, SERIAL_8N1, PIN_GNSS_RX, PIN_GNSS_TX);
    printI2cScan();
}

void loop() {
    ArduinoOTA.handle();

    while (Serial2.available()>0) {
        ++gps_raw_bytes;
        gnss.feed((char)Serial2.read(),millis());
    }

    // Accept new Wi-Fi TCP client (replace stale client cleanly)
    if (tcpServer.hasClient()) {
        if (tcpClient) tcpClient.stop();
        tcpClient = tcpServer.available();
        tcpClient.setNoDelay(true);
        tcp_buf = "";
        printI2cScan();
    }

    // Read commands from Wi-Fi TCP
    while (tcpClient && tcpClient.connected() && tcpClient.available() > 0) {
        char c = (char)tcpClient.read();
        if (c == '\n' || c == '\r') {
            if (!tcp_buf.isEmpty()) {
                handleSerialCommand(tcp_buf);
                tcp_buf = "";
            }
        } else if (tcp_buf.length() < 96) {
            tcp_buf += c;
        }
    }

    // Read commands from USB Serial
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (!serial_buf.isEmpty()) {
                handleSerialCommand(serial_buf);
                serial_buf = "";
            }
        } else if (serial_buf.length() < 96) {
            serial_buf += c;
        }
    }

    uint32_t now = millis();
    if (last_cmd_label != "MOTOR:STOP" && (now - last_cmd_ms > WATCHDOG_TIMEOUT_MS)) {
        stopMotors();
    }

    // Periodic automatic magnetometer I2C bus recovery every 3 seconds when unhealthy/disconnected
    // Never runs full 126-addr scan here so IMU telemetry stays 20 Hz even if I2C0 is stuck low.
    if ((mag_type == MAG_NONE || !telem.mag_ok) && (now - last_mag_recovery_ms >= MAG_RECOVERY_PERIOD_MS)) {
        last_mag_recovery_ms = now;
        ++mag_recovery_count;
        if (recoverI2cBus(Wire, PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ)) {
            initMagnetometer();
        } else {
            mag_type = MAG_NONE;
        }
    }

    // Periodic automatic IMU recovery on Wire1 if GY-521 slept or dropped out
    static uint32_t last_imu_recovery_ms = 0;
    if ((imu_addr == 0 || !telem.imu_ok) && (now - last_imu_recovery_ms >= MAG_RECOVERY_PERIOD_MS)) {
        last_imu_recovery_ms = now;
        if (recoverI2cBus(Wire1, PIN_IMU_SDA, PIN_IMU_SCL, 100000)) {
            initImu();
        }
    }

    if (now - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        telem.mag_ok = readMagnetometer();
        telem.imu_ok = readImu();
        const uint32_t now_ms=millis();
        if (!mag_sample_seen || (uint32_t)(now_ms-mag_received_ms)>MAG_MAX_AGE_MS) telem.mag_ok=false;
        if (!imu_sample_seen || (uint32_t)(now_ms-imu_received_ms)>IMU_MAX_AGE_MS) telem.imu_ok=false;
        const GnssFix &fix=gnss.fix();
        bool gps_ok=gnss.fresh(now_ms,GNSS_MAX_AGE_MS);
        uint32_t gps_age=fix.sequence ? (uint32_t)(now_ms-fix.received_ms) : UINT32_MAX;
        uint32_t mag_age=mag_sample_seen ? (uint32_t)(now_ms-mag_received_ms) : UINT32_MAX;
        MagType active_mag = (mag_type != MAG_NONE) ? mag_type : mag2_type;
        const char* mag_name = (active_mag == MAG_QMC5883L) ? "QMC5883L"
                             : (active_mag == MAG_QMC5883P) ? "QMC5883P"
                             : (active_mag == MAG_HMC5883L) ? "HMC5883L"
                             : (active_mag == MAG_IST8310)  ? "IST8310" : "NONE";
        static char json_buf[576];
        int n = snprintf(
            json_buf, sizeof(json_buf),
            "{\"imu\":%d,\"imu_who\":\"0x%02X\",\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
            "\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,"
            "\"gps_ok\":%d,\"gps_bytes\":%lu,\"fix_quality\":%u,\"sats\":%u,\"hdop\":%.2f,"
            "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,\"gps_age_ms\":%lu,\"gps_seq\":%lu,"
            "\"mag\":\"%s\",\"mag_ok\":%d,\"mag_cnt\":%u,\"mag_rec\":%lu,\"mag_age_ms\":%lu,\"mag_seq\":%lu,"
            "\"mx\":%.2f,\"my\":%.2f,\"mz\":%.2f,\"mag_unit\":\"uT\",\"heading\":%.1f,"
            "\"h1\":%.1f,\"h2\":%.1f,\"mag_diff\":%.1f,"
            "\"compass_calibrated\":%d,\"cmd\":\"%s\"}\n",
            telem.imu_ok?1:0, imu_who_am_i,
            telem.imu_ok?telem.ax:0.0f, telem.imu_ok?telem.ay:0.0f, telem.imu_ok?telem.az:0.0f,
            telem.imu_ok?telem.gx:0.0f, telem.imu_ok?telem.gy:0.0f, telem.imu_ok?telem.gz:0.0f,
            gps_ok?1:0, (unsigned long)gps_raw_bytes, gps_ok?fix.quality:0, gps_ok?fix.satellites:0, gps_ok?fix.hdop:0.0f,
            gps_ok?fix.latitude:0.0, gps_ok?fix.longitude:0.0, gps_ok?fix.altitude_m:0.0f,
            (unsigned long)gps_age,(unsigned long)fix.sequence, mag_name, telem.mag_ok?1:0,
            (unsigned)telem.mag_cnt,
            (unsigned long)mag_recovery_count, (unsigned long)mag_age,(unsigned long)mag_sequence,
            telem.mag_ok?telem.mx:0.0f, telem.mag_ok?telem.my:0.0f, telem.mag_ok?telem.mz:0.0f,
            telem.mag_ok?telem.heading:0.0f,
            telem.mag_ok?telem.h1:0.0f, telem.mag_ok?telem.h2:0.0f, telem.mag_ok?telem.mag_diff:0.0f,
            COMPASS_CALIBRATED?1:0,
            last_cmd_label.c_str()
        );
        if (n > 0) {
            broadcastLine(json_buf, (size_t)min(n, (int)sizeof(json_buf) - 1));
        }
    }
}
