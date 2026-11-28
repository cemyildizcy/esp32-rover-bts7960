/*
 * Earendil Rover — Sıfır Harici Kütüphaneli ESP32 Otonomi Firmware'i (Arduino IDE Hazır)
 *
 * Pin Bağlantıları:
 *   BTS7960 Sol Motor  : RPWM = GPIO 25 (İleri), LPWM = GPIO 26 (Geri)
 *   BTS7960 Sağ Motor  : RPWM = GPIO 27 (İleri), LPWM = GPIO 14 (Geri)
 *   BTS7960 R_EN/L_EN  : 5V (veya 3.3V High)
 *   GY-521 (MPU6050)   : VCC = 3.3V, GND = GND, SDA = GPIO 21, SCL = GPIO 22
 *   GY-271 (QMC/HMC)   : VCC = 3.3V, GND = GND, SDA = GPIO 21, SCL = GPIO 22
 *
 * Protokol (115200 baud, esp_hardware_bridge.py ile %100 uyumlu):
 *   TX (20 Hz JSON): {"ax":..,"ay":..,"az":..,"gx":..,"gy":..,"gz":..,"mx":..,"my":..,"mz":..,"heading":..}
 *   RX Komutlar    : MOTOR:FWD:<0-255> | MOTOR:BACK:<0-255> | MOTOR:LEFT:<0-255> |
 *                    MOTOR:RIGHT:<0-255> | MOTOR:DIFF:<L>:<R> | MOTOR:STOP | CMD:SCAN
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#define PIN_LEFT_RPWM   25
#define PIN_LEFT_LPWM   26
#define PIN_RIGHT_RPWM  27
#define PIN_RIGHT_LPWM  14

#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define I2C_FREQ_HZ     400000

#define MPU6050_ADDR_PRIMARY   0x68
#define MPU6050_ADDR_ALT       0x69
#define QMC5883L_ADDR          0x0D
#define HMC5883L_ADDR          0x1E

#define PWM_FREQ        20000
#define PWM_RES         10
#define PWM_MAX_DUTY    1023

#define CH_LEFT_RPWM    0
#define CH_LEFT_LPWM    1
#define CH_RIGHT_RPWM   2
#define CH_RIGHT_LPWM   3

const uint32_t WATCHDOG_TIMEOUT_MS = 500;
const uint32_t TELEMETRY_PERIOD_MS = 50;

uint32_t last_cmd_ms = 0;
uint32_t last_telemetry_ms = 0;
String last_cmd_label = "MOTOR:STOP";
String serial_buf;

uint8_t mpu_addr = 0;
enum MagType { MAG_NONE = 0, MAG_QMC5883L = 1, MAG_HMC5883L = 2 };
MagType mag_type = MAG_NONE;

struct Telemetry {
    bool imu_ok = false;
    bool mag_ok = false;
    float ax = 0.0f, ay = 0.0f, az = 9.81f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    float heading = 0.0f;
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

    if (left_pwm > 0) {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, (uint32_t)((left_pwm / 255.0f) * PWM_MAX_DUTY));
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    } else if (left_pwm < 0) {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, (uint32_t)((-left_pwm / 255.0f) * PWM_MAX_DUTY));
    } else {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    }

    if (right_pwm > 0) {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, (uint32_t)((right_pwm / 255.0f) * PWM_MAX_DUTY));
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    } else if (right_pwm < 0) {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, (uint32_t)((-right_pwm / 255.0f) * PWM_MAX_DUTY));
    } else {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    }
}

bool i2cPing(uint8_t addr) {
    Wire.beginTransmission(addr);
    return (Wire.endTransmission() == 0);
}

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0);
}

void initSensors() {
    mpu_addr = i2cPing(MPU6050_ADDR_PRIMARY) ? MPU6050_ADDR_PRIMARY
             : (i2cPing(MPU6050_ADDR_ALT) ? MPU6050_ADDR_ALT : 0);
    if (mpu_addr != 0) {
        i2cWriteReg(mpu_addr, 0x6B, 0x00);
        i2cWriteReg(mpu_addr, 0x1A, 0x03);
        i2cWriteReg(mpu_addr, 0x1B, 0x00);
        i2cWriteReg(mpu_addr, 0x1C, 0x00);
    }

    mag_type = MAG_NONE;
    if (i2cPing(QMC5883L_ADDR)) {
        mag_type = MAG_QMC5883L;
        i2cWriteReg(QMC5883L_ADDR, 0x0B, 0x01);
        i2cWriteReg(QMC5883L_ADDR, 0x09, 0x1D);
    } else if (i2cPing(HMC5883L_ADDR)) {
        mag_type = MAG_HMC5883L;
        i2cWriteReg(HMC5883L_ADDR, 0x00, 0x70);
        i2cWriteReg(HMC5883L_ADDR, 0x01, 0x20);
        i2cWriteReg(HMC5883L_ADDR, 0x02, 0x00);
    }
}

bool readMpu6050() {
    if (mpu_addr == 0) return false;
    Wire.beginTransmission(mpu_addr);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)mpu_addr, 14) != 14) return false;

    int16_t raw_ax = (Wire.read() << 8) | Wire.read();
    int16_t raw_ay = (Wire.read() << 8) | Wire.read();
    int16_t raw_az = (Wire.read() << 8) | Wire.read();
    (void)((Wire.read() << 8) | Wire.read());
    int16_t raw_gx = (Wire.read() << 8) | Wire.read();
    int16_t raw_gy = (Wire.read() << 8) | Wire.read();
    int16_t raw_gz = (Wire.read() << 8) | Wire.read();

    const float ACC_SCALE  = 9.80665f / 16384.0f;
    const float GYRO_SCALE = (PI / 180.0f) / 131.0f;
    telem.ax = raw_ax * ACC_SCALE;
    telem.ay = raw_ay * ACC_SCALE;
    telem.az = raw_az * ACC_SCALE;
    telem.gx = raw_gx * GYRO_SCALE;
    telem.gy = raw_gy * GYRO_SCALE;
    telem.gz = raw_gz * GYRO_SCALE;
    return true;
}

bool readMagnetometer() {
    if (mag_type == MAG_QMC5883L) {
        Wire.beginTransmission(QMC5883L_ADDR);
        Wire.write(0x00);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom((int)QMC5883L_ADDR, 6) != 6) return false;
        int16_t rx = (int16_t)(Wire.read() | (Wire.read() << 8));
        int16_t ry = (int16_t)(Wire.read() | (Wire.read() << 8));
        int16_t rz = (int16_t)(Wire.read() | (Wire.read() << 8));
        telem.mx = rx / 30.0f;
        telem.my = ry / 30.0f;
        telem.mz = rz / 30.0f;
    } else if (mag_type == MAG_HMC5883L) {
        Wire.beginTransmission(HMC5883L_ADDR);
        Wire.write(0x03);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom((int)HMC5883L_ADDR, 6) != 6) return false;
        int16_t rx = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t rz = (int16_t)((Wire.read() << 8) | Wire.read());
        int16_t ry = (int16_t)((Wire.read() << 8) | Wire.read());
        telem.mx = rx / 10.9f;
        telem.my = ry / 10.9f;
        telem.mz = rz / 10.9f;
    } else {
        return false;
    }

    float hdg = atan2f(telem.my, telem.mx) * (180.0f / PI);
    if (hdg < 0.0f) hdg += 360.0f;
    telem.heading = hdg;
    return true;
}

void printI2cScan() {
    Serial.print("{\"i2c_scan\":[");
    bool first = true;
    for (uint8_t addr = 1; addr < 127; addr++) {
        if (i2cPing(addr)) {
            if (!first) Serial.print(",");
            Serial.printf("\"0x%02X\"", addr);
            first = false;
        }
    }
    Serial.println("]}");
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
        initSensors();
        printI2cScan();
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
    Serial.begin(115200);
    delay(100);
    setupPwmPin(PIN_LEFT_RPWM, CH_LEFT_RPWM);
    setupPwmPin(PIN_LEFT_LPWM, CH_LEFT_LPWM);
    setupPwmPin(PIN_RIGHT_RPWM, CH_RIGHT_RPWM);
    setupPwmPin(PIN_RIGHT_LPWM, CH_RIGHT_LPWM);
    stopMotors();

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQ_HZ);
    initSensors();
    printI2cScan();
}

void loop() {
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

    if (now - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        telem.imu_ok = readMpu6050();
        telem.mag_ok = readMagnetometer();
        const char* mag_name = (mag_type == MAG_QMC5883L) ? "QMC5883L"
                             : (mag_type == MAG_HMC5883L) ? "HMC5883L" : "NONE";
        Serial.printf(
            "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.4f,\"gy\":%.4f,\"gz\":%.4f,"
            "\"mx\":%.2f,\"my\":%.2f,\"mz\":%.2f,\"heading\":%.1f,"
            "\"imu\":%d,\"mag\":\"%s\",\"mag_ok\":%d,\"cmd\":\"%s\"}\n",
            telem.ax, telem.ay, telem.az,
            telem.gx, telem.gy, telem.gz,
            telem.mx, telem.my, telem.mz, telem.heading,
            telem.imu_ok ? 1 : 0, mag_name, telem.mag_ok ? 1 : 0,
            last_cmd_label.c_str()
        );
    }
}
