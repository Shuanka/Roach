/**
 * ==========================================================
 * Roach Study Monitor - ESP32 DevKit-C Arduino IDE Version
 * TCP Server + MAX30102 + OLED + SG90 Servo
 * ==========================================================
 *
 * Board: ESP32 DevKit-C (ESP32-WROOM-32 模组)
 *
 * Recommended Arduino IDE settings:
 *   Board: ESP32 Dev Module          ← DevKit-C 在 IDE 里选这项
 *   Upload Speed: 115200
 *   Flash Mode: DIO (default)
 *   Partition Scheme: Default
 *   (DevKit-C 自带 CP2102 串口芯片，无需 USB CDC On Boot)
 *
 * Wiring (DevKit-C):
 *   OLED SDA + MAX30102 SDA  -> GPIO4
 *   OLED SCL + MAX30102 SCL  -> GPIO5
 *   Servo signal             -> GPIO13  ★ 必须接 13，勿接 GPIO3（串口脚无 PWM）
 *   Servo red                -> external 5V
 *   Servo brown/black        -> external GND
 *   ESP32 GND                -> external GND（与舵机 GND 共地）
 *
 * DevKit-C 引脚注意:
 *   - 禁止使用 GPIO6~11（接 Flash）
 *   - GPIO1/3 为 USB 串口，不能接舵机
 *
 * Do NOT power the SG90 servo from the ESP32 3.3V pin.
 * ==========================================================
 */

#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include "MAX30105.h"

// ===================== USER CONFIG =====================

// Use a simple hotspot name. Avoid apostrophes, spaces, emojis, Chinese characters.
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// TCP server port
#define TCP_PORT 8080

// ===================== PIN CONFIG =====================

// DevKit-C: 舵机必须 GPIO13（GPIO3=串口，接了不动）
#define I2C_SDA     4
#define I2C_SCL     5
#define SERVO_PIN   13

// ===================== OLED CONFIG =====================

#define OLED_WIDTH     128
#define OLED_HEIGHT    64
#define OLED_RESET     -1
#define OLED_I2C_ADDR  0x3C   // Try 0x3D if OLED does not light

// ===================== SERVO CONFIG =====================

#define SERVO_REST       0
#define SERVO_TRIGGER    45
#define SERVO_STEP       3
#define SERVO_STEP_MS    15

// ===================== TIMING CONFIG =====================

#define HEARTBEAT_MS       1000
#define OLED_REFRESH_MS    1000
#define ROACH_FRAME_MS     200
#define WIFI_RETRY_MS      30000
#define CMD_BUF_SIZE       64

#define FIRMWARE_BUILD     "v3.5-servo-fix"

// ===================== GLOBAL OBJECTS =====================

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
MAX30105 particleSensor;
Servo roachServo;

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;

// ===================== STATE =====================

bool oled_ready = false;
bool sensor_ready = false;
bool wifi_connected = false;
bool tcp_server_started = false;
bool tcp_client_active = false;
bool wifi_needs_setup_retry = false;
bool wifi_scan_done = false;       // 扫描只做一次，避免重试时干扰连接

bool alert_active = false;
int alert_frame_idx = 0;

unsigned long alert_start_ms = 0;
unsigned long last_push_ms = 0;
unsigned long last_oled_ms = 0;
unsigned long last_wifi_retry_ms = 0;

char ip_display[32] = "N/A";

// ===================== HEART RATE STATE =====================

uint32_t lastIR = 0;
uint32_t peakMax = 0;
bool wasRising = false;
unsigned long lastPeakTime = 0;
int currentBPM = 0;

// ===================== ROACH BITMAP PLACEHOLDER =====================

#define ROACH_BITMAP_BYTES 128

const uint8_t roach_bitmap_placeholder[ROACH_BITMAP_BYTES] PROGMEM = {
  0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00, 0x00,0x7E,0x7E,0x00, 0x00,0x7E,0x7E,0x00,
  0x01,0xFF,0xFF,0x80, 0x03,0xFF,0xFF,0xC0, 0x07,0xC3,0xC3,0xE0, 0x0F,0x81,0x81,0xF0,
  0x1F,0x00,0x00,0xF8, 0x3E,0x00,0x00,0x7C, 0x3C,0x00,0x00,0x3C, 0x7C,0x00,0x00,0x3E,
  0x7C,0x00,0x00,0x3E, 0x3C,0x00,0x00,0x3C, 0x3E,0x00,0x00,0x7C, 0x1F,0x00,0x00,0xF8,
  0x0F,0x81,0x81,0xF0, 0x07,0xC3,0xC3,0xE0, 0x03,0xFF,0xFF,0xC0, 0x01,0xFF,0xFF,0x80,
  0x00,0x7E,0x7E,0x00, 0x00,0x7E,0x7E,0x00, 0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00,
  0x00,0x18,0x18,0x00, 0x00,0x3C,0x3C,0x00, 0x00,0x3C,0x3C,0x00, 0x00,0x18,0x18,0x00,
  0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00
};

const uint8_t* roach_frames[] = {
  roach_bitmap_placeholder,
  roach_bitmap_placeholder,
  roach_bitmap_placeholder,
  roach_bitmap_placeholder,
  roach_bitmap_placeholder,
  roach_bitmap_placeholder
};

#define ROACH_FRAME_COUNT 6

// ===================== FORWARD DECLARATIONS =====================

void oled_show_status(const char* line1, const char* line2, const char* line3);
void wifi_start_tcp_server();

// ===================== WIFI HELPERS =====================

void wifi_print_mac() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  Serial.printf("[WiFi] ESP32 MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

const char* wifiStatusText(wl_status_t s) {
  switch (s) {
    case WL_IDLE_STATUS:     return "IDLE";
    case WL_NO_SSID_AVAIL:   return "NO_SSID_AVAILABLE";
    case WL_SCAN_COMPLETED:  return "SCAN_COMPLETED";
    case WL_CONNECTED:       return "CONNECTED";
    case WL_CONNECT_FAILED:  return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED:    return "DISCONNECTED";
    default:                 return "UNKNOWN";
  }
}

/** 等待 WiFi 栈进入空闲，避免 "sta is connecting, cannot set config" */
void wifi_wait_idle() {
  int wait = 0;
  while (wait < 30) {
    wl_status_t st = WiFi.status();
    if (st == WL_DISCONNECTED || st == WL_IDLE_STATUS || st == WL_CONNECTED) {
      return;
    }
    delay(100);
    wait++;
  }
  // 超时则强制断开
  WiFi.disconnect(false);
  delay(300);
}

/** 连接前准备：先停掉进行中的连接，再设模式（绝不在 connecting 时 set config） */
void wifi_prepare_for_connect() {
  if (WiFi.status() == WL_CONNECTED) return;

  WiFi.disconnect(false);   // 停止当前连接尝试，不清除已存凭据
  wifi_wait_idle();

  if (WiFi.getMode() != WIFI_STA) {
    WiFi.mode(WIFI_STA);
    delay(100);
  }
  WiFi.setSleep(false);
}

void wifi_scan_diagnostic() {
  if (wifi_scan_done) return;
  wifi_scan_done = true;

  Serial.println();
  Serial.println("[WiFi] One-time network scan...");

  WiFi.disconnect(false);
  wifi_wait_idle();
  delay(500);

  // 同步扫描；必须在非 connecting 状态下调用
  int n = WiFi.scanNetworks(false, true);
  delay(100);

  Serial.print("[WiFi] Networks found: ");
  Serial.println(n);

  if (n == WIFI_SCAN_FAILED) {
    Serial.println("[WiFi] Scan failed (-2). Radio was busy — will retry connect without scan.");
    WiFi.scanDelete();
    return;
  }

  if (n <= 0) {
    Serial.println("[WiFi] No networks found.");
    Serial.println("[WiFi] iPhone: 设置 → 个人热点 → 打开「最大兼容性」");
    Serial.println("[WiFi] 热点名用纯英文，手机保持亮屏解锁");
    WiFi.scanDelete();
    return;
  }

  bool found = false;

  for (int i = 0; i < n; i++) {
    String name = WiFi.SSID(i);

    Serial.print("  ");
    Serial.print(i + 1);
    Serial.print(": ");
    Serial.print(name);
    Serial.print("  RSSI: ");
    Serial.print(WiFi.RSSI(i));
    Serial.print("  Encryption: ");
    Serial.println(WiFi.encryptionType(i));

    if (name == WIFI_SSID) {
      found = true;
    }
  }

  WiFi.scanDelete();

  if (found) {
    Serial.println("[WiFi] Target SSID found in scan.");
    Serial.println("[WiFi] If still failing: wrong password, or hotspot full.");
  } else {
    Serial.print("[WiFi] Target NOT in scan: ");
    Serial.println(WIFI_SSID);
    Serial.println("[WiFi] Check hotspot name matches exactly (case sensitive).");
  }
}

bool wifi_connect_blocking(bool run_scan_on_fail) {
  Serial.println();
  Serial.println("Connecting to WiFi hotspot...");
  Serial.print("[WiFi] SSID: ");
  Serial.println(WIFI_SSID);
  wifi_print_mac();

  wifi_prepare_for_connect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int tries = 0;

  while (WiFi.status() != WL_CONNECTED && tries < 60) {
    delay(500);
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) {
      Serial.println();
      Serial.print("[WiFi] Early fail: ");
      Serial.println(wifiStatusText(st));
      break;
    }
    Serial.print(".");
    tries++;
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifi_connected = true;
    WiFi.setAutoReconnect(true);

    WiFi.localIP().toString().toCharArray(ip_display, sizeof(ip_display));
    ip_display[sizeof(ip_display) - 1] = '\0';

    Serial.println("[WiFi] Connected!");
    Serial.print("[WiFi] ESP32 IP address: ");
    Serial.println(ip_display);

    Serial.print("[WiFi] Gateway IP: ");
    Serial.println(WiFi.gatewayIP());

    Serial.print("[WiFi] Signal RSSI: ");
    Serial.println(WiFi.RSSI());

    return true;
  }

  wifi_connected = false;
  strncpy(ip_display, "N/A", sizeof(ip_display));
  ip_display[sizeof(ip_display) - 1] = '\0';

  Serial.println("[WiFi] Failed to connect.");
  Serial.print("[WiFi] Status: ");
  Serial.println(wifiStatusText(WiFi.status()));

  if (run_scan_on_fail) {
    wifi_scan_diagnostic();
  }

  return false;
}

void wifi_start_tcp_server() {
  if (!wifi_connected) return;
  if (tcp_server_started) return;

  tcpServer.begin();
  tcpServer.setNoDelay(true);
  tcp_server_started = true;

  Serial.print("[TCP] Server started on port ");
  Serial.println(TCP_PORT);

  char portText[32];
  snprintf(portText, sizeof(portText), "Port %d", TCP_PORT);

  oled_show_status("TCP Server", portText, ip_display);
}

void wifi_maintain() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!wifi_connected) {
      wifi_connected = true;

      WiFi.localIP().toString().toCharArray(ip_display, sizeof(ip_display));
      ip_display[sizeof(ip_display) - 1] = '\0';

      Serial.print("[WiFi] Reconnected. IP: ");
      Serial.println(ip_display);

      wifi_start_tcp_server();
    }

    return;
  }

  if (wifi_connected) {
    wifi_connected = false;
    tcp_server_started = false;

    Serial.println("[WiFi] Connection lost.");
    oled_show_status("WiFi LOST", "Reconnecting...", nullptr);

    tcpClient.stop();
    tcp_client_active = false;

    return;
  }

  if (wifi_needs_setup_retry) {
    unsigned long now = millis();

    if (now - last_wifi_retry_ms >= WIFI_RETRY_MS) {
      last_wifi_retry_ms = now;

      Serial.println("[WiFi] Retrying connection...");
      oled_show_status("WiFi RETRY", WIFI_SSID, "Connecting...");

      // 重试时不做 scan，避免 scan + begin 互相打架
      if (wifi_connect_blocking(false)) {
        wifi_needs_setup_retry = false;
        wifi_start_tcp_server();
      }
    }
  }
}

// ===================== OLED FUNCTIONS =====================

void oled_init() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR)) {
    Serial.println("[OLED] SSD1306 init failed. Try OLED address 0x3D.");
    oled_ready = false;
    return;
  }

  oled_ready = true;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("OLED OK");
  display.display();

  Serial.println("[OLED] SSD1306 OK.");
}

void oled_show_status(const char* line1, const char* line2, const char* line3) {
  if (!oled_ready) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  if (line1) display.println(line1);

  display.setCursor(0, 16);
  if (line2) display.println(line2);

  display.setCursor(0, 32);
  if (line3) display.println(line3);

  display.display();
}

void oled_show_heart_rate(float hr, uint32_t ir, bool finger) {
  if (!oled_ready) return;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("HR: ");
  display.print((int)hr);
  display.println(" BPM");

  display.setCursor(0, 16);
  display.print("IR: ");
  display.println((unsigned long)ir);

  display.setCursor(0, 32);
  display.print("Finger: ");
  display.println(finger ? "Yes" : "No");

  display.setCursor(0, 48);
  display.print(ip_display);

  display.display();
}

void oled_show_alert(int frame_idx) {
  if (!oled_ready) return;

  display.clearDisplay();

  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 0);
  display.print("ALERT!");

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print("Focus lost!");

  display.drawBitmap(
    48,
    32,
    roach_frames[frame_idx % ROACH_FRAME_COUNT],
    32,
    32,
    SSD1306_WHITE
  );

  display.display();
}

void oled_show_alert_cleared() {
  if (!oled_ready) return;

  display.clearDisplay();

  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(10, 16);
  display.print("BACK");

  display.setCursor(10, 40);
  display.print("STUDY");

  display.display();
}

// ===================== SERVO FUNCTIONS =====================

bool servo_attach_active() {
  if (roachServo.attached()) {
    return true;
  }
  roachServo.setPeriodHertz(50);
  int ch = roachServo.attach(SERVO_PIN, 1000, 2000);
  if (ch == 0) {
    Serial.printf("[Servo] attach FAILED on GPIO%d — check wiring\n", SERVO_PIN);
    return false;
  }
  Serial.printf("[Servo] attach OK GPIO%d channel=%d\n", SERVO_PIN, ch);
  return true;
}

void servo_self_test() {
  Serial.println("[Servo] Boot self-test: 0 -> 90 -> 0");
  if (!servo_attach_active()) {
    Serial.println("[Servo] Self-test skipped (attach failed)");
    return;
  }
  for (int angle = SERVO_REST; angle <= 90; angle += 5) {
    roachServo.write(angle);
    delay(40);
  }
  delay(400);
  for (int angle = 90; angle >= SERVO_REST; angle -= 5) {
    roachServo.write(angle);
    delay(40);
  }
  roachServo.write(SERVO_REST);
  delay(200);
  roachServo.detach();
  Serial.println("[Servo] Self-test done (if it moved, wiring OK)");
}

void servo_init() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  delay(50);
  servo_self_test();
}

void servo_trigger_45() {
  Serial.println("[Servo] Trigger: 0 -> 45 -> 0");

  if (!servo_attach_active()) {
    return;
  }

  roachServo.write(SERVO_REST);
  delay(150);

  for (int angle = SERVO_REST; angle <= SERVO_TRIGGER; angle += SERVO_STEP) {
    roachServo.write(angle);
    delay(SERVO_STEP_MS);
  }

  roachServo.write(SERVO_TRIGGER);
  delay(600);

  for (int angle = SERVO_TRIGGER; angle >= SERVO_REST; angle -= SERVO_STEP) {
    roachServo.write(angle);
    delay(SERVO_STEP_MS);
  }

  roachServo.write(SERVO_REST);
  delay(200);

  // 警报期间保持 attach，供 servo_wiggle 使用；alert 结束再 detach
  Serial.println("[Servo] Trigger done, staying attached for alert wiggle");
}

void servo_wiggle() {
  static bool dir = true;
  static int angle = 45;

  if (!servo_attach_active()) {
    return;
  }

  if (dir) {
    angle += 5;
    if (angle >= 50) dir = false;
  } else {
    angle -= 5;
    if (angle <= 40) dir = true;
  }

  roachServo.write(angle);
}

// ===================== TCP FUNCTIONS =====================

void tcp_accept_clients() {
  if (!wifi_connected || !tcp_server_started) return;

  if (tcp_client_active && !tcpClient.connected()) {
    Serial.println("[TCP] Client disconnected.");
    tcpClient.stop();
    tcp_client_active = false;
  }

  if (!tcp_client_active) {
    WiFiClient incoming = tcpServer.available();

    if (incoming) {
      tcpClient.stop();
      tcpClient = incoming;
      tcpClient.setNoDelay(true);
      tcp_client_active = true;

      char client_ip[32];
      tcpClient.remoteIP().toString().toCharArray(client_ip, sizeof(client_ip));
      client_ip[sizeof(client_ip) - 1] = '\0';

      Serial.print("[TCP] Client connected from ");
      Serial.println(client_ip);

      tcpClient.println("ESP32 Roach Monitor connected.");
    }
  }
}

bool tcp_check_command(char* cmdBuf, int bufSize) {
  if (!wifi_connected || !tcp_client_active || !tcpClient.connected()) {
    if (tcp_client_active) {
      tcpClient.stop();
      tcp_client_active = false;
    }
    return false;
  }

  if (!tcpClient.available()) {
    return false;
  }

  int len = tcpClient.readBytesUntil('\n', cmdBuf, bufSize - 1);
  cmdBuf[len] = '\0';

  while (len > 0 && (cmdBuf[len - 1] == '\r' || cmdBuf[len - 1] == '\n' || cmdBuf[len - 1] == ' ')) {
    cmdBuf[--len] = '\0';
  }

  if (len > 0) {
    Serial.print("[TCP] Received command: ");
    Serial.println(cmdBuf);
    return true;
  }

  return false;
}

void tcp_push_heart_rate(float hr, uint32_t ir, bool finger) {
  if (!wifi_connected || !tcp_client_active || !tcpClient.connected()) {
    return;
  }

  char json[128];

  snprintf(
    json,
    sizeof(json),
    "{\"hr\":%.0f,\"ir\":%lu,\"finger\":%s}",
    hr,
    (unsigned long)ir,
    finger ? "true" : "false"
  );

  tcpClient.println(json);
}

// ===================== MAX30102 FUNCTIONS =====================

bool init_heart_sensor() {
  Serial.println("[MAX30102] Checking sensor...");

  Wire.beginTransmission(0x57);
  byte error = Wire.endTransmission();

  if (error != 0) {
    Serial.println("[MAX30102] Not found at I2C address 0x57. Continuing without sensor.");
    return false;
  }

  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("[MAX30102] Found on bus but library init failed. Continuing without sensor.");
    return false;
  }

  particleSensor.setup();
  particleSensor.setPulseAmplitudeRed(0x1F);
  particleSensor.setPulseAmplitudeIR(0x1F);
  particleSensor.setPulseAmplitudeGreen(0);

  Serial.println("[MAX30102] Sensor OK.");
  return true;
}

void read_heart_sensor(float* hrOut, uint32_t* irOut, bool* fingerOut) {
  float hr = 0;
  uint32_t ir = 0;
  bool finger = false;

  if (sensor_ready) {
    particleSensor.check();

    if (particleSensor.available()) {
      ir = particleSensor.getIR();
      finger = (ir > 50000);

      if (ir > lastIR) {
        wasRising = true;
        if (ir > peakMax) {
          peakMax = ir;
        }
      } else if (wasRising && ir < peakMax * 0.8) {
        wasRising = false;

        unsigned long now = millis();

        if (lastPeakTime > 0 && (now - lastPeakTime) > 300) {
          int bpm = 60000 / (now - lastPeakTime);

          if (bpm > 40 && bpm < 200) {
            currentBPM = bpm;
          }
        }

        lastPeakTime = now;
        peakMax = 0;
      }

      lastIR = ir;
      hr = currentBPM;

      particleSensor.nextSample();
    }
  }

  *hrOut = hr;
  *irOut = ir;
  *fingerOut = finger;
}

// ===================== SETUP =====================

void setup() {
  Serial.begin(115200);
  delay(3000);

  Serial.println();
  Serial.println("====================================");
  Serial.println("Roach Monitor ESP32 DevKit-C");
  Serial.print("[Chip] ");
  Serial.println(ESP.getChipModel());
  Serial.print("Build: ");
  Serial.println(FIRMWARE_BUILD);
  Serial.printf("[Pins] I2C SDA=%d SCL=%d Servo=GPIO%d\n", I2C_SDA, I2C_SCL, SERVO_PIN);
  Serial.println("====================================");

  // ★ WiFi 最先连（与 wifi.ino 相同，避免舵机/I2C 干扰射频）
  if (!wifi_connect_blocking(true)) {
    wifi_needs_setup_retry = true;
    last_wifi_retry_ms = millis();
  }

  // I2C + OLED
  Wire.begin(I2C_SDA, I2C_SCL);
  delay(100);

  oled_init();

  // Servo（WiFi 之后 attach，减少 PWM 干扰）
  servo_init();

  if (wifi_connected) {
    oled_show_status("WiFi Connected", ip_display, FIRMWARE_BUILD);
  } else {
    oled_show_status("WiFi FAILED", "Will retry", WIFI_SSID);
  }

  // Heart sensor
  sensor_ready = init_heart_sensor();

  if (!sensor_ready) {
    Serial.println("[MAX30102] WARNING: running without heart sensor.");
  }

  // TCP server
  if (wifi_connected) {
    wifi_start_tcp_server();
  } else {
    Serial.println("[TCP] Not started because WiFi is not connected.");
  }

  Serial.println("[OK] setup() complete. Entering loop.");
}

// ===================== LOOP =====================

void loop() {
  wifi_maintain();
  tcp_accept_clients();

  char cmdBuf[CMD_BUF_SIZE];

  if (tcp_check_command(cmdBuf, sizeof(cmdBuf))) {
    Serial.println("[ALERT] TCP command received. Triggering servo and alert.");

    alert_active = true;
    alert_start_ms = millis();
    alert_frame_idx = 0;

    servo_trigger_45();
  }

  float hr = 0;
  uint32_t ir = 0;
  bool finger = false;

  read_heart_sensor(&hr, &ir, &finger);

  unsigned long now = millis();

  if (now - last_push_ms >= HEARTBEAT_MS) {
    last_push_ms = now;

    if (wifi_connected) {
      tcp_push_heart_rate(hr, ir, finger);
    }

    Serial.print("[HR] hr=");
    Serial.print((int)hr);
    Serial.print(" ir=");
    Serial.print((unsigned long)ir);
    Serial.print(" finger=");
    Serial.println(finger ? "true" : "false");
  }

  if (alert_active) {
    if (now - last_oled_ms >= ROACH_FRAME_MS) {
      last_oled_ms = now;

      oled_show_alert(alert_frame_idx);
      alert_frame_idx = (alert_frame_idx + 1) % ROACH_FRAME_COUNT;

      servo_wiggle();
    }

    if (now - alert_start_ms > 10000) {
      alert_active = false;

      if (roachServo.attached()) {
        roachServo.write(SERVO_REST);
        delay(100);
        roachServo.detach();
      }

      oled_show_alert_cleared();
      last_oled_ms = now;
    }
  } else {
    if (now - last_oled_ms >= OLED_REFRESH_MS) {
      last_oled_ms = now;
      oled_show_heart_rate(hr, ir, finger);
    }
  }

  delay(50);
}