#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <math.h>
#include "index_html.h"

// ==========================================
// Wi-Fi SoftAP Yapılandırması (Acil Manuel Web UI)
// ==========================================
const char* AP_SSID = "ESP32-Rover";
const char* AP_PASS = "RoverMark1-27";

// ==========================================
// BTS7960 Motor Sürücü Pin Tanımları
// ==========================================
#define PIN_LEFT_RPWM   25  // Sol İleri PWM
#define PIN_LEFT_LPWM   26  // Sol Geri PWM
#define PIN_RIGHT_RPWM  27  // Sağ İleri PWM
#define PIN_RIGHT_LPWM  14  // Sağ Geri PWM

// ==========================================
// I2C Sensör Pinleri (GY-521 MPU6050 + GY-271 QMC5883L/HMC5883L)
// ==========================================
#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define I2C_FREQ_HZ     400000

#define MPU6050_ADDR_PRIMARY   0x68
#define MPU6050_ADDR_ALT       0x69
#define QMC5883L_ADDR          0x0D
#define HMC5883L_ADDR          0x1E

// ==========================================
// PWM / LEDC Parametreleri (20 kHz, 10-bit)
// ==========================================
#define PWM_FREQ        20000
#define PWM_RES         10
#define PWM_MAX_DUTY    1023

#define CH_LEFT_RPWM    0
#define CH_LEFT_LPWM    1
#define CH_RIGHT_RPWM   2
#define CH_RIGHT_LPWM   3

// ==========================================
// Zamanlama ve Güvenlik (Watchdog)
// ==========================================
const uint32_t WATCHDOG_TIMEOUT_MS   = 500;  // 500 ms komut gelmezse STOP
const uint32_t TELEMETRY_PERIOD_MS   = 50;   // 20 Hz ROS 2 telemetri akışı

AsyncWebServer server(80);
AsyncWebSocket ws("/drive");

uint32_t last_cmd_ms = 0;
uint32_t last_telemetry_ms = 0;
bool ws_client_connected = false;
uint32_t active_client_id = 0;
String last_cmd_label = "MOTOR:STOP";

// ==========================================
// Sensör Durumu
// ==========================================
uint8_t mpu_addr = 0;
enum MagType { MAG_NONE = 0, MAG_QMC5883L = 1, MAG_HMC5883L = 2 };
MagType mag_type = MAG_NONE;

struct Telemetry {
    bool imu_ok = false;
    bool mag_ok = false;
    float ax = 0.0f, ay = 0.0f, az = 9.81f;   // m/s^2
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;    // rad/s
    float mx = 0.0f, my = 0.0f, mz = 0.0f;    // uT
    float heading = 0.0f;                     // deg (0..360)
} telem;

// ==========================================
// LEDC Core v2 / v3 Uyumlu Motor Yardımcıları
// ==========================================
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

// -255 .. +255 arası bağımsız sol/sağ motor sürüşü
void setWheelPwm(int left_pwm, int right_pwm) {
    left_pwm  = constrain(left_pwm, -255, 255);
    right_pwm = constrain(right_pwm, -255, 255);

    if (left_pwm > 0) {
        uint32_t duty = (uint32_t)((left_pwm / 255.0f) * PWM_MAX_DUTY);
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, duty);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    } else if (left_pwm < 0) {
        uint32_t duty = (uint32_t)((-left_pwm / 255.0f) * PWM_MAX_DUTY);
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, duty);
    } else {
        writePwm(PIN_LEFT_RPWM, CH_LEFT_RPWM, 0);
        writePwm(PIN_LEFT_LPWM, CH_LEFT_LPWM, 0);
    }

    if (right_pwm > 0) {
        uint32_t duty = (uint32_t)((right_pwm / 255.0f) * PWM_MAX_DUTY);
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, duty);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    } else if (right_pwm < 0) {
        uint32_t duty = (uint32_t)((-right_pwm / 255.0f) * PWM_MAX_DUTY);
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, duty);
    } else {
        writePwm(PIN_RIGHT_RPWM, CH_RIGHT_RPWM, 0);
        writePwm(PIN_RIGHT_LPWM, CH_RIGHT_LPWM, 0);
    }
}

void applyDrive(int throttle, int steering, int fwd_limit, int rev_limit, int turn_limit) {
    float base_speed = 0.0f;
    if (throttle > 0) {
        base_speed = (float)throttle * (fwd_limit / 100.0f);
    } else if (throttle < 0) {
        base_speed = (float)throttle * (rev_limit / 100.0f);
    }
    float turn_speed = (float)steering * (turn_limit / 100.0f);
    int left_pwm  = (int)constrain((base_speed + turn_speed) * 2.55f, -255.0f, 255.0f);
    int right_pwm = (int)constrain((base_speed - turn_speed) * 2.55f, -255.0f, 255.0f);
    setWheelPwm(left_pwm, right_pwm);
}

// ==========================================
// I2C Yardımcıları — GY-521 (MPU6050) & GY-271 (QMC5883L / HMC5883L)
// ==========================================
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
    mpu_addr = 0;
    if (i2cPing(MPU6050_ADDR_PRIMARY)) {
        mpu_addr = MPU6050_ADDR_PRIMARY;
    } else if (i2cPing(MPU6050_ADDR_ALT)) {
        mpu_addr = MPU6050_ADDR_ALT;
    }
    if (mpu_addr != 0) {
        i2cWriteReg(mpu_addr, 0x6B, 0x00);  // PWR_MGMT_1: uykudan çıkar
        i2cWriteReg(mpu_addr, 0x1A, 0x03);  // DLPF ~44 Hz
        i2cWriteReg(mpu_addr, 0x1B, 0x00);  // Gyro +-250 deg/s
        i2cWriteReg(mpu_addr, 0x1C, 0x00);  // Accel +-2g
    }

    mag_type = MAG_NONE;
    if (i2cPing(QMC5883L_ADDR)) {
        mag_type = MAG_QMC5883L;
        i2cWriteReg(QMC5883L_ADDR, 0x0B, 0x01);  // SET/RESET period
        i2cWriteReg(QMC5883L_ADDR, 0x09, 0x1D);  // OSR=512, RNG=8G, ODR=200Hz, Continuous
    } else if (i2cPing(HMC5883L_ADDR)) {
        mag_type = MAG_HMC5883L;
        i2cWriteReg(HMC5883L_ADDR, 0x00, 0x70);  // 8-average, 15 Hz
        i2cWriteReg(HMC5883L_ADDR, 0x01, 0x20);  // Gain = 1.3 Ga
        i2cWriteReg(HMC5883L_ADDR, 0x02, 0x00);  // Continuous mode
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
    (void)((Wire.read() << 8) | Wire.read());  // temp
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

        // 8G aralığı: ~3000 LSB/Gauss = 30 LSB/uT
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

        // 1.3 Ga: 1090 LSB/Gauss = 10.9 LSB/uT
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

// ==========================================
// Seri Port Komut Ayrıştırıcı (esp_hardware_bridge.py uyumlu)
// ==========================================
String serial_buf;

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

void pollSerial() {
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
}

// ==========================================
// WebSocket Olayları (Mevcut Web Arayüzü Korundu)
// ==========================================
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        if (!ws_client_connected) {
            ws_client_connected = true;
            active_client_id = client->id();
            client->text("ok");
        } else {
            client->text("busy");
            client->close();
        }
    } else if (type == WS_EVT_DISCONNECT) {
        if (client->id() == active_client_id) {
            ws_client_connected = false;
            stopMotors();
        }
    } else if (type == WS_EVT_DATA) {
        if (client->id() != active_client_id) return;
        AwsFrameInfo *info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == 5 && info->opcode == WS_BINARY) {
            last_cmd_ms = millis();
            int throttle   = (int)data[0] - 100;
            int steering   = (int)data[1] - 100;
            int fwd_limit  = data[2];
            int rev_limit  = data[3];
            int turn_limit = data[4];
            applyDrive(throttle, steering, fwd_limit, rev_limit, turn_limit);
            last_cmd_label = "WS:DRIVE";
            client->text("ok");
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(100);

    // Motor PWM kurulumu
    setupPwmPin(PIN_LEFT_RPWM, CH_LEFT_RPWM);
    setupPwmPin(PIN_LEFT_LPWM, CH_LEFT_LPWM);
    setupPwmPin(PIN_RIGHT_RPWM, CH_RIGHT_RPWM);
    setupPwmPin(PIN_RIGHT_LPWM, CH_RIGHT_LPWM);
    stopMotors();

    // I2C (GY-521 + GY-271)
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQ_HZ);
    initSensors();

    // SoftAP & WebSocket
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html; charset=utf-8", INDEX_HTML);
        response->addHeader("Cache-Control", "no-store");
        response->addHeader("X-Frame-Options", "DENY");
        request->send(response);
    });
    server.begin();

    printI2cScan();
}

void loop() {
    ws.cleanupClients();
    pollSerial();

    uint32_t now = millis();

    // Güvenlik Watchdog: 500 ms komut gelmezse motorları durdur
    if (last_cmd_label != "MOTOR:STOP" && (now - last_cmd_ms > WATCHDOG_TIMEOUT_MS)) {
        stopMotors();
    }

    // 20 Hz Sensör Okuma & JSON Telemetri Yayını (esp_hardware_bridge.py uyumlu)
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
