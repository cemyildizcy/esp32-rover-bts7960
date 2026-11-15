# ESP32 Rover BTS7960 Controller (Mark 1 Rover)

ESP32 tabanlı, çift BTS7960 (IBT-2) motor sürücüsü ile 18V DC motorları diferansiyel (skid-steer) sürüş mantığıyla kontrol eden otonom/manuel rover bellenimi ve web kontrol arayüzü.

Bu repo, ESP32 flash belleğinden tersine mühendislikle elde edilmiş orijinal firmware, gömülü web arayüzü ve flash yedeğini içerir.

---

## 🛠 Donanım Mimarisi

* **Mikrodenetleyici:** ESP32-D0WD-V3 (Dual Core 240 MHz, 4MB Flash)
* **Motor Sürücüler:** 2x BTS7960 (IBT-2) 43A Yüksek Güçlü H-Köprüsü
* **Motorlar:** 18V DC Redüktörlü Motorlar
* **Güç Girişi:** 12V Ana Besleme (Akü / LiPo) $\rightarrow$ Voltaj regülatörleri ile lojik seviyelere (5V / 3.3V) dağıtılır.
* *Not:* 18V motorların 12V ile beslenmesi termal açıdan son derece güvenlidir. Nominal tork ve devir yaklaşık %66 seviyesindedir.

---

## 📌 Pin Bağlantı Şeması

| Sürücü / Fonksiyon | ESP32 GPIO | LEDC Kanal | BTS7960 Pini | Sinyal Tipi |
| :--- | :---: | :---: | :--- | :--- |
| **Sol Motor İleri** | **GPIO 25** | Kanal 0 | Sol BTS7960 `RPWM` | 20 kHz PWM (0–100%) |
| **Sol Motor Geri** | **GPIO 26** | Kanal 1 | Sol BTS7960 `LPWM` | 20 kHz PWM (0–100%) |
| **Sağ Motor İleri** | **GPIO 27** | Kanal 2 | Sağ BTS7960 `RPWM` | 20 kHz PWM (0–100%) |
| **Sağ Motor Geri** | **GPIO 14** | Kanal 3 | Sağ BTS7960 `LPWM` | 20 kHz PWM (0–100%) |
| **Sürücü Yetkilendirme** | — | — | `R_EN` & `L_EN` | Donanımsal 5V / High |

* **PWM Frekansı:** **20.000 Hz (20 kHz)** — İnsan kulağının duyamayacağı ultrasonik anahtarlama frekansı. Motorlarda duyulabilir bobin vızıltısı oluşturmaz.

---

## 🌐 Ağ ve İletişim Protokolü

Kart açıldığında bağımsız bir Wi-Fi erişim noktası (SoftAP) ve WebSocket sunucusu başlatır:

* **Wi-Fi SSID:** `ESP32-Rover`
* **Şifre:** `RoverMark1-27`
* **Statik IP:** `http://192.168.4.1`
* **WebSocket Endpoint:** `ws://192.168.4.1/drive`

### İkili (Binary) Paket Formatı
İstemci (Web UI), her 100 ms'de bir 5 byte uzunluğunda `Uint8Array` gönderir:

```
[ Byte 0 ]  Throttle: 0..200 (100 = Nötr, >100 = İleri, <100 = Geri)
[ Byte 1 ]  Steering: 0..200 (100 = Nötr, >100 = Sağ,  <100 = Sol)
[ Byte 2 ]  İleri Hız Tavanı (PWM %): Varsayılan %35
[ Byte 3 ]  Geri Hız Tavanı (PWM %):  Varsayılan %25
[ Byte 4 ]  Dönüş Hız Tavanı (PWM %): Varsayılan %30
```

---

## 🛡 Dahili Güvenlik (Failsafe) Mekanizmaları

1. **Nötr Kilidi (Deadman Gate):** İlk bağlantı kurulduğunda nötr (`throttle=0, steering=0`) paketi görmeden motorlar devreye girmez.
2. **Watchdog Zaman Aşımı:** 350 ms boyunca yeni paket veya ACK alınmazsa tüm motor çıkışları anında sıfırlanır (`STOP`).
3. **Pencere / Sekme Odak Koruması:** Web arayüzü sekmesi arka plana atıldığında (`blur`, `visibilitychange hidden`, `pagehide`) soket kapatılır ve motorlar kilitlenir.
4. **Tek İstemci Koruması:** Aynı anda yalnızca 1 aktif operatör kabul edilir; ikinci bağlantılara `busy` döner.
5. **Acil Durdurma (E-STOP):** Arayüzde Space (Boşluk) tuşu ile anında nötre alınır.

---

## 🚀 Derleme ve Yükleme

### PlatformIO ile
```bash
pio run -t upload
```

### Arduino IDE ile
1. `ESPAsyncWebServer` ve `AsyncTCP` kütüphanelerini kurun.
2. Kart olarak **ESP32 Dev Module** seçin.
3. `src/main.cpp` dosyasını açıp flaşlayın.
