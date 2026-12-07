#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// LILYGO T3 V1.6.1: the OLED uses I2C and has no GPIO reset pin.
const char* WIFI_NAME = "Leon";
const char* WIFI_PASSWORD = "limikeli";

constexpr int OLED_SDA_PIN = 21;
constexpr int OLED_SCL_PIN = 22;
constexpr uint8_t OLED_ADDRESS = 0x3C;
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// message from the sensing TTGO
typedef struct __attribute__((packed)) {
  uint8_t msg_type;     // 0 = status only, 1 = pothole warning
  uint16_t distance_m;  // distance to nearest confirmed pothole
  uint8_t wifi_ok;      // 1 = the sensing board is connected to Wi-Fi
  uint8_t gps_ok;       // 1 = GPS fix
  uint8_t queued;       // reports waiting to be sent
} RiderMsg;
static_assert(sizeof(RiderMsg) == 6, "RiderMsg must match the sensing TTGO");

struct RiderUpdate {
  RiderMsg message;
  unsigned long receivedAt;
};

QueueHandle_t riderUpdates = nullptr;
RiderMsg lastMsg = {};
unsigned long lastMsgTime = 0;
unsigned long lastDraw = 0;
bool haveRiderMsg = false;
bool displayReady = false;

// The Wi-Fi task publishes the newest packet; only loop() reads the display state.
void onDataRecv(const esp_now_recv_info_t *, const uint8_t *data, int len) {
  if (len == sizeof(RiderMsg)) {
    RiderUpdate update;
    memcpy(&update.message, data, sizeof(RiderMsg));
    update.receivedAt = millis();
    xQueueOverwrite(riderUpdates, &update);
  }
}

bool initDisplay() {
  if (!Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN, 100000)) {
    Serial.println("Could not start OLED I2C");
    return false;
  }
  Wire.beginTransmission(OLED_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("No OLED response at 0x3C");
    return false;
  }
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS, false, false)) {
    Serial.println("Could not allocate OLED framebuffer");
    return false;
  }
  return true;
}

void drawScreen() {
  const bool linkOk = haveRiderMsg && millis() - lastMsgTime < 3000;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  if (!linkOk) {
    display.setTextSize(1);
    if (WiFi.status() == WL_CONNECTED) {
      display.println("No link to");
      display.println("sensing board");
    } else {
      display.println("Joining hotspot...");
    }
  } else {
    display.setTextSize(2);
    if (lastMsg.msg_type == 1) {
      display.println("POTHOLE!");
      display.println(String(lastMsg.distance_m) + " m");
    } else if (lastMsg.wifi_ok && lastMsg.gps_ok) {
      display.println("Road OK");
      display.println();
    } else {
      display.println("Hazard");
      display.println("data N/A");
    }
    display.setTextSize(1);
    display.println();
    display.println(String("WiFi: ") + (lastMsg.wifi_ok ? "OK" : "OFF") +
                    "  GPS: " + (lastMsg.gps_ok ? "OK" : "LOST"));
    display.println("Waiting reports: " + String(lastMsg.queued));
  }
  display.display();
}

void setup() {
  Serial.begin(115200);
  displayReady = initDisplay();
  if (displayReady) drawScreen();
  riderUpdates = xQueueCreate(1, sizeof(RiderUpdate));
  if (!riderUpdates) {
    Serial.println("Could not allocate rider message queue");
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  Serial.println("Handlebar MAC: " + WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed to start");
    return;
  }
  if (esp_now_register_recv_cb(onDataRecv) != ESP_OK) {
    Serial.println("Could not register ESP-NOW receiver");
    return;
  }
  // Association keeps this board on the sensing TTGO's hotspot channel.
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  Serial.println("Handlebar receiver ready; joining hotspot");
}

void loop() {
  RiderUpdate update;
  if (riderUpdates && xQueueReceive(riderUpdates, &update, 0) == pdTRUE) {
    lastMsg = update.message;
    lastMsgTime = update.receivedAt;
    if (!haveRiderMsg) Serial.println("Received rider status from sensing TTGO");
    haveRiderMsg = true;
  }

  static bool wasConnected = false;
  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected && !wasConnected) {
    Serial.printf("Hotspot connected on channel %d\n", WiFi.channel());
  }
  wasConnected = connected;

  if (displayReady && millis() - lastDraw > 200) {
    drawScreen();
    lastDraw = millis();
  }
  delay(10);
}
