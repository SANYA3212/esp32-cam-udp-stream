/*
  ESP32-CAM (AI-Thinker) — видео по UDP, без подтверждений

  Как работает:
    1. Плата подключается к Wi-Fi и слушает UDP-порт 5000.
    2. Программа-приёмник на ПК (udp_receiver.py) раз в секунду шлёт "HELLO".
       Так плата узнаёт, куда слать кадры. IP компьютера вписывать не нужно.
    3. Плата снимает кадр JPEG, режет его на куски по 1400 байт и шлёт,
       не дожидаясь ответа. Потерялся кусок — кадр пропускается, сразу идёт следующий.
    4. Если HELLO не приходит 5 секунд, плата перестаёт слать.

  Формат пакета: [frame_id: 2 байта LE][номер куска: 1 байт][всего кусков: 1 байт][данные JPEG]

  Arduino IDE: плата "AI Thinker ESP32-CAM", PSRAM: Enabled. Монитор порта 115200.
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ---------- Wi-Fi ----------
const char* WIFI_SSID = "YOUR_WIFI_SSID";      // <-- имя вашей сети (только 2.4 ГГц) / your network name (2.4 GHz only)
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";  // <-- пароль / password

// ---------- UDP ----------
const uint16_t UDP_PORT        = 5000;
const size_t   CHUNK_SIZE      = 1400;   // меньше MTU (1500), чтобы пакет не дробился
const uint32_t HELLO_TIMEOUT   = 5000;   // мс без HELLO — перестаём слать
const int      SEND_RETRIES    = 15;     // сколько раз повторить кусок, если буфер платы полон (по 2 мс)
const int      MAX_FPS         = 15;     // ограничение частоты кадров (0 = без ограничения)
const int      PACKET_GAP_US   = 700;    // пауза между пакетами, мкс — шлём ровным потоком, а не пачкой

// ---------- Камера ----------
#define FRAME_SIZE    FRAMESIZE_VGA      // 640x480. Для плавности при слабом сигнале — FRAMESIZE_CIF / QVGA
#define JPEG_QUALITY  14                 // 0..63, больше = сильнее сжатие = меньше пакетов

// ---------- Цветокоррекция (подбирайте под своё освещение) ----------
#define CAM_BRIGHTNESS   1     // яркость       -2..2
#define CAM_CONTRAST     0     // контраст      -2..2 (больше = заметнее шум в тенях)
#define CAM_SATURATION   0     // насыщенность  -2..2
#define CAM_AE_LEVEL     0     // поправка автоэкспозиции -2..2 (больше = светлее)
#define CAM_GAINCEILING  GAINCEILING_4X   // макс. усиление: 2X..128X. ГЛАВНЫЙ источник шума!
                                          // 4X — чисто, 8X — светлее и чуть шумнее, 16X+ — сильный шум
#define CAM_VFLIP        0     // 1 = перевернуть по вертикали
#define CAM_HMIRROR      0     // 1 = зеркально по горизонтали

// ---------- Пины камеры AI-Thinker ----------
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define STATUS_INTERVAL_MS 10000

WiFiUDP udp;
IPAddress clientIP;
uint16_t  clientPort = 0;               // 0 = приёмника нет
unsigned long lastHello = 0;

uint16_t frameId = 0;
uint32_t framesSent = 0, packetsSent = 0, sendErrors = 0, camErrors = 0;
uint32_t sendRetries = 0, framesDropped = 0;
uint32_t lastFrameSize = 0;
unsigned long maxFrameTime = 0;         // самый долгий кадр за период статуса, мс

// ---------- Настройка изображения ----------
void applySensorSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_brightness(s, CAM_BRIGHTNESS);
  s->set_contrast(s, CAM_CONTRAST);
  s->set_saturation(s, CAM_SATURATION);

  s->set_whitebal(s, 1);        // авто баланс белого
  s->set_awb_gain(s, 1);
  s->set_wb_mode(s, 0);         // 0 = авто

  s->set_exposure_ctrl(s, 1);   // автоэкспозиция
  s->set_aec2(s, 1);            // улучшенный (DSP) алгоритм — лучше в темноте
  s->set_ae_level(s, CAM_AE_LEVEL);

  s->set_gain_ctrl(s, 1);       // автоусиление
  s->set_gainceiling(s, (gainceiling_t)CAM_GAINCEILING);

  s->set_bpc(s, 1);             // коррекция «битых» пикселей
  s->set_wpc(s, 1);
  s->set_raw_gma(s, 1);         // гамма — светлее тени
  s->set_lenc(s, 1);            // коррекция затемнения по краям

  s->set_vflip(s, CAM_VFLIP);
  s->set_hmirror(s, CAM_HMIRROR);

  // Первые кадры после старта тёмные, пока подстраивается экспозиция — выбрасываем их
  for (int i = 0; i < 10; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
    delay(50);
  }
}

// ---------- Камера ----------
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;   // всегда самый свежий кадр

  if (psramFound()) {
    config.frame_size   = FRAME_SIZE;
    config.jpeg_quality = JPEG_QUALITY;
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size   = FRAMESIZE_QVGA;
    config.jpeg_quality = 12;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Ошибка инициализации камеры: 0x%x\n", err);
    return false;
  }
  applySensorSettings();
  return true;
}

// ---------- Приём HELLO от ПК ----------
void checkHello() {
  int len = udp.parsePacket();
  while (len > 0) {
    char buf[16];
    int n = udp.read(buf, sizeof(buf) - 1);
    buf[n > 0 ? n : 0] = 0;
    if (strncmp(buf, "HELLO", 5) == 0) {
      IPAddress ip = udp.remoteIP();
      uint16_t port = udp.remotePort();
      if (clientPort == 0 || ip != clientIP || port != clientPort) {
        Serial.printf("[UDP] Приёмник найден: %s:%u — начинаю передачу\n", ip.toString().c_str(), port);
      }
      clientIP = ip;
      clientPort = port;
      lastHello = millis();
    }
    len = udp.parsePacket();
  }

  if (clientPort != 0 && millis() - lastHello > HELLO_TIMEOUT) {
    Serial.println("[UDP] Приёмник пропал — передача остановлена");
    clientPort = 0;
  }
}

// ---------- Отправка одного кадра ----------
void sendFrame() {
  unsigned long t0 = millis();

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    camErrors++;
    return;
  }

  size_t chunks = (fb->len + CHUNK_SIZE - 1) / CHUNK_SIZE;
  if (chunks > 255) {                 // слишком большой кадр — пропускаем
    esp_camera_fb_return(fb);
    return;
  }

  bool frameOk = true;
  for (size_t i = 0; i < chunks; i++) {
    size_t offset = i * CHUNK_SIZE;
    size_t n = min(CHUNK_SIZE, fb->len - offset);
    uint8_t header[4] = {
      (uint8_t)(frameId & 0xFF), (uint8_t)(frameId >> 8),
      (uint8_t)i, (uint8_t)chunks
    };

    // Если очередь Wi-Fi в самой плате переполнена, ждём чуть-чуть и шлём ЭТОТ ЖЕ кусок снова.
    // Это не ожидание ответа от ПК — просто даём радио время освободить буфер.
    bool ok = false;
    for (int attempt = 0; attempt < SEND_RETRIES && !ok; attempt++) {
      udp.beginPacket(clientIP, clientPort);
      udp.write(header, sizeof(header));
      udp.write(fb->buf + offset, n);
      ok = udp.endPacket();
      if (!ok) {
        sendRetries++;
        delay(2);
      }
    }

    if (ok) {
      packetsSent++;
      // Ровный поток: очередь Wi-Fi не забивается пачкой из 20 пакетов разом
      if (PACKET_GAP_US > 0) delayMicroseconds(PACKET_GAP_US);
    } else {
      sendErrors++;
      framesDropped++;                // без этого куска кадр всё равно не соберётся — бросаем остаток
      frameOk = false;
      break;
    }
  }

  lastFrameSize = fb->len;
  esp_camera_fb_return(fb);
  frameId++;
  if (frameOk) framesSent++;

  unsigned long dt = millis() - t0;
  if (dt > maxFrameTime) maxFrameTime = dt;
  if (dt > 1000) {
    Serial.printf("[ЗАДЕРЖКА] Кадр #%u отправлялся %lu мс\n", (unsigned)(uint16_t)(frameId - 1), dt);
  }
}

// ---------- Статус ----------
void printStatus() {
  static uint32_t lastFrames = 0;
  static unsigned long lastTime = 0;
  unsigned long now = millis();
  float fps = (lastTime > 0 && now > lastTime) ? (framesSent - lastFrames) * 1000.0f / (now - lastTime) : 0;
  lastFrames = framesSent;
  lastTime = now;

  unsigned long sec = now / 1000;
  Serial.println("========== СТАТУС ESP32-CAM (UDP) ==========");
  Serial.printf("Время работы : %02lu:%02lu:%02lu\n", sec / 3600, (sec / 60) % 60, sec % 60);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("IP-адрес     : %s, UDP-порт %u\n", WiFi.localIP().toString().c_str(), UDP_PORT);
    Serial.printf("Сигнал       : %d dBm\n", WiFi.RSSI());
  } else {
    Serial.println("Wi-Fi        : НЕТ ПОДКЛЮЧЕНИЯ");
  }
  if (clientPort) {
    Serial.printf("Приёмник     : %s:%u\n", clientIP.toString().c_str(), clientPort);
  } else {
    Serial.println("Приёмник     : нет (запустите udp_receiver.py)");
  }
  Serial.printf("FPS          : %.1f, кадр %lu байт\n", fps, (unsigned long)lastFrameSize);
  Serial.printf("Самый долгий : %lu мс\n", maxFrameTime);
  Serial.printf("Пакетов      : %lu, повторов: %lu, не отправлено: %lu\n",
                (unsigned long)packetsSent, (unsigned long)sendRetries, (unsigned long)sendErrors);
  Serial.printf("Кадров брошено: %lu, ошибок камеры: %lu\n",
                (unsigned long)framesDropped, (unsigned long)camErrors);
  Serial.printf("Свободно RAM : %u байт, PSRAM: %u байт\n", ESP.getFreeHeap(), ESP.getFreePsram());
  Serial.println("============================================");
  maxFrameTime = 0;
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  Serial.println();

  pinMode(4, OUTPUT);           // вспышка выключена
  digitalWrite(4, LOW);

  if (!initCamera()) {
    Serial.println("Перезагрузка через 5 сек...");
    delay(5000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);         // без энергосбережения — меньше задержек
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Подключение к Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    if (millis() - start > 20000) {
      Serial.println("\nНе удалось подключиться, перезагрузка...");
      ESP.restart();
    }
  }
  Serial.println("\nWi-Fi подключён!");
  Serial.printf("IP платы: %s\n", WiFi.localIP().toString().c_str());

  udp.begin(UDP_PORT);
  Serial.printf("Жду приёмник на UDP-порту %u...\n", UDP_PORT);
  printStatus();
}

void loop() {
  static unsigned long lastStatus = millis();
  static bool wasConnected = true;

  bool connected = (WiFi.status() == WL_CONNECTED);
  if (!connected && wasConnected) {
    Serial.println("[WI-FI] Соединение потеряно, переподключение...");
    WiFi.reconnect();
    clientPort = 0;
  } else if (connected && !wasConnected) {
    Serial.printf("[WI-FI] Снова подключён, IP: %s\n", WiFi.localIP().toString().c_str());
    udp.stop();
    udp.begin(UDP_PORT);
  }
  wasConnected = connected;

  if (connected) {
    checkHello();
    static unsigned long lastFrameStart = 0;
    if (clientPort) {
      if (MAX_FPS > 0 && millis() - lastFrameStart < 1000UL / MAX_FPS) {
        delay(1);                     // ещё рано для следующего кадра
      } else {
        lastFrameStart = millis();
        sendFrame();
      }
    } else {
      delay(10);
    }
  } else {
    delay(100);
  }

  if (millis() - lastStatus >= STATUS_INTERVAL_MS) {
    lastStatus = millis();
    printStatus();
  }
}
