#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "secrets.h"

#define BUZZER_PIN 13
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// message from the sensing TTGO
typedef struct __attribute__((packed)) {
  uint8_t msg_type;     // 0 = status only, 1 = pothole warning
  uint16_t distance_m;  // distance to nearest confirmed pothole
  uint8_t wifi_ok;      // 1 = connected to the server
  uint8_t gps_ok;       // 1 = GPS fix
  uint8_t queued;       // reports waiting to be sent
} RiderMsg;

RiderMsg lastMsg = {};
unsigned long lastMsgTime = 0;
unsigned long lastBeep = 0;
unsigned long lastDraw = 0;

// called every time a message arrives from the sensing board
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(RiderMsg)) {
    memcpy(&lastMsg, data, sizeof(RiderMsg));
    lastMsgTime = millis();
  }
}

// use the same channel as the hotspot, otherwise ESP-NOW messages don't arrive
void matchHotspotChannel() {
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) == WIFI_NAME) {
      int ch = WiFi.channel(i);
      esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
      Serial.println("Hotspot found on channel " + String(ch));
      return;
    }
  }
  Serial.println("Hotspot not found, using default channel");
}

void drawScreen() {
  bool linkOk = lastMsgTime > 0 && millis() - lastMsgTime < 3000;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  if (!linkOk) {
    display.setTextSize(1);
    display.println("No link to");
    display.println("sensing board");
  } else {
    display.setTextSize(2);
    if (lastMsg.msg_type == 1) {
      display.println("POTHOLE!");
      display.println(String(lastMsg.distance_m) + " m");
    } else {
      display.println("Road OK");
      display.println();
    }
    display.setTextSize(1);
    display.println();
    display.println(String("WiFi: ") + (lastMsg.wifi_ok ? "OK" : "OFF") +
                    "  GPS: " + (lastMsg.gps_ok ? "OK" : "LOST"));
    display.println("Waiting reports: " + String(lastMsg.queued));
  }
  display.display();
}

void beepIfNeeded() {
  bool linkOk = lastMsgTime > 0 && millis() - lastMsgTime < 3000;
  if (!linkOk || lastMsg.msg_type != 1) return;

  // beep faster when the pothole is closer
  unsigned long gap = 1500;
  if (lastMsg.distance_m < 150) gap = 700;
  if (lastMsg.distance_m < 50) gap = 300;

  if (millis() - lastBeep > gap) {
    tone(BUZZER_PIN, 2000, 100);
    lastBeep = millis();
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  delay(200);
  Serial.println("Handlebar MAC: " + WiFi.macAddress());

  // this board's screen: power on, reset, then pins 4 (SDA) and 15 (SCL)
  pinMode(21, OUTPUT);
  digitalWrite(21, LOW);
  pinMode(16, OUTPUT);
  digitalWrite(16, LOW);
  delay(20);
  digitalWrite(16, HIGH);
  delay(50);
  Wire.begin(4, 15);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("Screen not found");
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Starting...");
  display.display();

  matchHotspotChannel();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed to start");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  pinMode(BUZZER_PIN, OUTPUT);
  tone(BUZZER_PIN, 2000, 150);   // short beep to test the buzzer
  Serial.println("Handlebar ready");
}

void loop() {
  if (millis() - lastDraw > 200) {
    drawScreen();
    lastDraw = millis();
  }
  beepIfNeeded();
}
