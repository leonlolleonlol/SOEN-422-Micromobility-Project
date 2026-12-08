#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stddef.h>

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
  uint8_t satellites;   // satellites used by the GPS receiver
  int32_t lat_e6;       // millionths of a degree, valid when gps_ok is set
  int32_t lon_e6;
} RiderMsg;
constexpr size_t LEGACY_RIDER_MSG_SIZE = offsetof(RiderMsg, satellites);
constexpr uint8_t SATELLITES_NOT_REPORTED = UINT8_MAX;
static_assert(LEGACY_RIDER_MSG_SIZE == 6 && sizeof(RiderMsg) == 15,
              "RiderMsg must match the sensing TTGO");

// Immediate detection event from the sensing TTGO, independent of GPS or HTTPS.
enum class RiderEvidence : uint8_t { None = 0, Range, Vision, Both };
constexpr uint8_t RIDER_DETECTION_TAG = 0xD1;
constexpr unsigned long DETECTION_DISPLAY_MS = 1000;
struct RiderDetectionMsg {
  uint8_t tag;
  RiderEvidence evidence;
};
static_assert(sizeof(RiderDetectionMsg) == 2, "RiderDetectionMsg must match the sensing TTGO");

struct RiderUpdate {
  RiderMsg message;
  unsigned long receivedAt;
};

QueueHandle_t riderUpdates = nullptr;
QueueHandle_t riderDetections = nullptr;
RiderMsg lastMsg = {};
unsigned long lastMsgTime = 0;
unsigned long lastDraw = 0;
unsigned long alertStartedAt = 0;
RiderEvidence alertEvidence = RiderEvidence::None;
bool haveRiderMsg = false;
bool displayReady = false;

// Keep detections in their own mailbox so a status update cannot overwrite an alert.
void onDataRecv(const esp_now_recv_info_t *, const uint8_t *data, int len) {
  if (len == sizeof(RiderDetectionMsg)) {
    RiderDetectionMsg event;
    memcpy(&event, data, sizeof(event));
    if (event.tag == RIDER_DETECTION_TAG &&
        event.evidence >= RiderEvidence::Range && event.evidence <= RiderEvidence::Both) {
      xQueueOverwrite(riderDetections, &event.evidence);
    }
  } else if (len == sizeof(RiderMsg) || len == LEGACY_RIDER_MSG_SIZE) {
    RiderUpdate update = {};
    update.message.satellites = SATELLITES_NOT_REPORTED;
    memcpy(&update.message, data, len);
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

  if (alertEvidence != RiderEvidence::None) {
    display.setTextSize(2);
    display.println("POTHOLE!");
    if (alertEvidence == RiderEvidence::Both) display.println("BOTH");
    else if (alertEvidence == RiderEvidence::Vision) display.println("VISION");
    else display.println("RANGE");
  } else if (!linkOk) {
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
  }

  if (linkOk) {
    display.setTextSize(1);
    display.setCursor(0, 32);
    display.print(lastMsg.wifi_ok ? "WiFi: OK" : "WiFi: OFF");
    display.print(lastMsg.gps_ok ? "  GPS OK " : "  GPS L ");
    const bool hasGpsDetails = lastMsg.satellites != SATELLITES_NOT_REPORTED;
    if (hasGpsDetails) display.println(lastMsg.satellites);
    else display.println("--");
    display.print("Waiting reports: ");
    display.println(lastMsg.queued);
    if (hasGpsDetails && lastMsg.gps_ok) {
      display.print("Lat: ");
      display.println(lastMsg.lat_e6 / 1000000.0, 6);
      display.print("Lon: ");
      display.println(lastMsg.lon_e6 / 1000000.0, 6);
    }
  }
  display.display();
}

void setup() {
  Serial.begin(115200);
  displayReady = initDisplay();
  if (displayReady) drawScreen();
  riderUpdates = xQueueCreate(1, sizeof(RiderUpdate));
  riderDetections = xQueueCreate(1, sizeof(RiderEvidence));
  if (!riderUpdates || !riderDetections) {
    Serial.println("Could not allocate rider message queues");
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

  const unsigned long now = millis();
  const bool alertExpired = alertEvidence != RiderEvidence::None &&
                            now - alertStartedAt >= DETECTION_DISPLAY_MS;
  if (alertExpired) alertEvidence = RiderEvidence::None;

  RiderEvidence evidence;
  const bool detectionReceived = riderDetections && xQueueReceive(riderDetections, &evidence, 0) == pdTRUE;
  if (detectionReceived) {
    alertEvidence = evidence;
    alertStartedAt = now;
  }

  if (displayReady && (detectionReceived || alertExpired || now - lastDraw > 200)) {
    drawScreen();
    lastDraw = millis();
  }
  delay(10);
}
