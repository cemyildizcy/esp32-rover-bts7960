#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "index_html.h"

// ==========================================
// Wi-Fi SoftAP Yapılandırması
// ==========================================
const char* AP_SSID = "ESP32-Rover";
const char* AP_PASS = "RoverMark1-27";

// ==========================================
// BTS7960 Motor Sürücü Pin Tanımları
// ==========================================
// Sol Motor Grubu (BTS7960 - 1)
#define PIN_LEFT_RPWM   25  // Sol İleri PWM
#define PIN_LEFT_LPWM   26  // Sol Geri PWM

// Sağ Motor Grubu (BTS7960 - 2)
#define PIN_RIGHT_RPWM  27  // Sağ İleri PWM
#define PIN_RIGHT_LPWM  14  // Sağ Geri PWM

// ==========================================
// PWM / LEDC Parametreleri
// ==========================================
#define PWM_FREQ        20000 // 20 kHz (Sessiz ultrasonik anahtarlama)
#define PWM_RES         10    // 10-bit çözünürlük (0 - 1023)
#define PWM_MAX_DUTY    1023

#define CH_LEFT_RPWM    0
#define CH_LEFT_LPWM    1
#define CH_RIGHT_RPWM   2
#define CH_RIGHT_LPWM   3

// ==========================================
// Sunucu ve Güvenlik Değişkenleri
// ==========================================
AsyncWebServer server(80);
AsyncWebSocket ws("/drive");

uint32_t last_packet_time = 0;
const uint32_t WATCHDOG_TIMEOUT_MS = 350; // 350 ms komut gelmezse durdur
bool client_connected = false;
uint32_t active_client_id = 0;

void setMotorDuty(uint8_t channel, uint32_t duty) {
    ledcWrite(channel, duty);
}

void stopMotors() {
    setMotorDuty(CH_LEFT_RPWM, 0);
    setMotorDuty(CH_LEFT_LPWM, 0);
    setMotorDuty(CH_RIGHT_RPWM, 0);
    setMotorDuty(CH_RIGHT_LPWM, 0);
}

// Diferansiyel (Skid-Steer) Sürüş Algoritması
void applyDrive(int throttle, int steering, int fwd_limit, int rev_limit, int turn_limit) {
    // throttle: -100 .. +100
    // steering: -100 .. +100
    float base_speed = 0.0f;
    if (throttle > 0) {
        base_speed = (float)throttle * (fwd_limit / 100.0f);
    } else if (throttle < 0) {
        base_speed = (float)throttle * (rev_limit / 100.0f);
    }

    float turn_speed = (float)steering * (turn_limit / 100.0f);

    float left_speed  = base_speed + turn_speed;
    float right_speed = base_speed - turn_speed;

    // Sınırlandırma (-100 .. 100)
    left_speed  = constrain(left_speed, -100.0f, 100.0f);
    right_speed = constrain(right_speed, -100.0f, 100.0f);

    // Sol motor çıkışı
    if (left_speed > 0) {
        uint32_t duty = (uint32_t)((left_speed / 100.0f) * PWM_MAX_DUTY);
        setMotorDuty(CH_LEFT_RPWM, duty);
        setMotorDuty(CH_LEFT_LPWM, 0);
    } else if (left_speed < 0) {
        uint32_t duty = (uint32_t)((-left_speed / 100.0f) * PWM_MAX_DUTY);
        setMotorDuty(CH_LEFT_RPWM, 0);
        setMotorDuty(CH_LEFT_LPWM, duty);
    } else {
        setMotorDuty(CH_LEFT_RPWM, 0);
        setMotorDuty(CH_LEFT_LPWM, 0);
    }

    // Sağ motor çıkışı
    if (right_speed > 0) {
        uint32_t duty = (uint32_t)((right_speed / 100.0f) * PWM_MAX_DUTY);
        setMotorDuty(CH_RIGHT_RPWM, duty);
        setMotorDuty(CH_RIGHT_LPWM, 0);
    } else if (right_speed < 0) {
        uint32_t duty = (uint32_t)((-right_speed / 100.0f) * PWM_MAX_DUTY);
        setMotorDuty(CH_RIGHT_RPWM, 0);
        setMotorDuty(CH_RIGHT_LPWM, duty);
    } else {
        setMotorDuty(CH_RIGHT_RPWM, 0);
        setMotorDuty(CH_RIGHT_LPWM, 0);
    }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        if (!client_connected) {
            client_connected = true;
            active_client_id = client->id();
            client->text("ok");
        } else {
            client->text("busy");
            client->close();
        }
    } else if (type == WS_EVT_DISCONNECT) {
        if (client->id() == active_client_id) {
            client_connected = false;
            stopMotors();
        }
    } else if (type == WS_EVT_DATA) {
        if (client->id() != active_client_id) return;
        
        AwsFrameInfo *info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == 5 && info->opcode == WS_BINARY) {
            last_packet_time = millis();

            int throttle = (int)data[0] - 100;
            int steering = (int)data[1] - 100;
            int fwd_limit  = data[2];
            int rev_limit  = data[3];
            int turn_limit = data[4];

            applyDrive(throttle, steering, fwd_limit, rev_limit, turn_limit);
            client->text("ok");
        }
    }
}

void setup() {
    Serial.begin(115200);

    // PWM Kanalları Kurulumu
    ledcSetup(CH_LEFT_RPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_LEFT_LPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_RIGHT_RPWM, PWM_FREQ, PWM_RES);
    ledcSetup(CH_RIGHT_LPWM, PWM_FREQ, PWM_RES);

    ledcAttachPin(PIN_LEFT_RPWM, CH_LEFT_RPWM);
    ledcAttachPin(PIN_LEFT_LPWM, CH_LEFT_LPWM);
    ledcAttachPin(PIN_RIGHT_RPWM, CH_RIGHT_RPWM);
    ledcAttachPin(PIN_RIGHT_LPWM, CH_RIGHT_LPWM);

    stopMotors();

    // SoftAP Başlatma
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);

    // HTTP & WebSocket Başlatma
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html; charset=utf-8", INDEX_HTML);
        response->addHeader("Cache-Control", "no-store");
        response->addHeader("X-Frame-Options", "DENY");
        request->send(response);
    });

    server.begin();
    Serial.printf("Wi-Fi: %s | Kontrol paneli: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
    ws.cleanupClients();

    // Watchdog: 350 ms komut gelmezse durdur
    if (client_connected && (millis() - last_packet_time > WATCHDOG_TIMEOUT_MS)) {
        stopMotors();
    }
}
