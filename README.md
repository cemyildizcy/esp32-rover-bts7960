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

## UART GNSS + harici pusula seri firmware'i

`arduino_ide/esp32_rover_serial_sensors/` ayrı bir Arduino IDE sketch'idir; yukarıdaki
Wi-Fi/web firmware'i (`src/main.cpp`) ve flash yedeği değiştirilmemiştir. Seri sketch
motor komutları için 115200 baud, 20 Hz JSON telemetri ve 500 ms motor watchdog kullanır.

Bu sketch, UART2 üzerinden NMEA 0183 GGA/RMC cümleleri bekler: modül TX → ESP32 GPIO16
(RX), modül RX ← ESP32 GPIO17 (TX, isteğe bağlı; yalnızca dinlemek için gerekmiyor), ortak
GND. GNSS UART varsayılanı 9600 baud'dur ([u-blox NEO-M8 veri sayfası](https://content.u-blox.com/sites/default/files/NEO-M8-FW3_DataSheet_UBX-15031086.pdf)). Kullanıcı modül VCC'sini 5 V olarak doğruladı;
modül kartının tam modeli bilinmiyor. Sinyal hatlarının ESP32 GPIO'larına 3.3 V uyumlu
olduğunu doğrulayın ve GPIO'lara 5 V uygulamayın.

QMC5883L veya HMC5883L pusula GPIO21 (SDA) ve GPIO19 (SCL) I²C hattında kalır. JSON'da `mx/my/mz` mikrotesla
(uT) cinsindedir. `gps_ok` ve `mag_ok`, sırasıyla 1500 ms ve 300 ms güncellik sınırlarını
belirtir; `gps_seq` ve `mag_seq` yalnızca yeni sensör örneğinde ilerler. `gps_age_ms` ve
`mag_age_ms` örnek yaşını verir, sensör hiç görülmediyse `4294967295` olur. `imu:0` ivme
ve jiroskop verisinin sağlanmadığını belirtir. Pusula ofset/ölçek, montaj açısı ve manyetik
sapma ayarları sketch'te adlandırılmış sabitlerdir; varsayılan ayarlar kalibrasyonsuzdur
ve `compass_calibrated` bu nedenle `0` döner. `MAG_OFFSET_*_UT` sensör ofsetini çıkarır, `MAG_SCALE_*` her ekseni çarpar; başlık hesabına `COMPASS_MOUNTING_OFFSET_DEG` ve ardından `MAGNETIC_DECLINATION_DEG` eklenir. Kurulumda kuzey=0°, doğu=90°, güney=180°, batı=270° yönlerini kontrol edin. Jiroskop ve tilt compensation yoktur; heading ölçümü için pusula yatay tutulmalıdır. GNSS COG başlık yönü yerine kullanılmaz.

Derleme: `~/.local/bin/arduino-cli compile --fqbn esp32:esp32:esp32
arduino_ide/esp32_rover_serial_sensors`. Host parser testi: `g++ -std=c++11 -Wall
-Wextra -Werror tests/test_nmea_gnss.cpp -o /tmp/test_nmea_gnss && /tmp/test_nmea_gnss`.
