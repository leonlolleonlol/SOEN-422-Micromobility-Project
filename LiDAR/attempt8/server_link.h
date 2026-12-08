// server_link.h
// Sends pothole reports from the ESP32-TTGO to the server, and passes nearby confirmed
// potholes to the handlebar board. Adapted from the team's sensing_sender.ino.
//
// HTTPS runs in a FreeRTOS task on core 0, so it cannot stall sensing or the
// periodic ESP-NOW rider updates in loop() (core 1).
// report_pothole() builds the JSON and drops it in a queue without waiting.
// When the server acknowledges a report, the network task puts it in ackQueue; loop() checks it
// with server_report_acked() (never blocks) and beeps the buzzer.
//
// Requires: ArduinoJson (v7) and the hotspot credentials below.
//           Include gps.h BEFORE this file (uses GpsSample and gpsAt()).

#pragma once
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <esp_now.h>
#include <time.h>

// ------------------------------------------------------------ settings ------------------------------------------------------------
const char *SERVER_URL = "https://pothole-server-u98r.onrender.com";

// Indoor testing: when there is no valid GPS fix, use these coordinates instead
const bool   USE_FAKE_GPS = false;          // set to false for real outdoor rides
const double FAKE_LAT = 45.5626;
const double FAKE_LON = -73.7442;

// LILYGO T3 V1.6.1 handlebar display (Wi-Fi station MAC).
uint8_t handlebarAddress[] = {0x90, 0x15, 0x06, 0xD8, 0xC2, 0x2C};

const uint32_t SEND_RETRY_MS     = 2000;   // retry an unacknowledged report every 2 s
const uint32_t HAZARD_CHECK_MS   = 5000;   // ask the server for nearby potholes every 5 s
const uint32_t HANDLEBAR_MSG_MS  = 500;    // send fresh rider status twice per second
const int      REPORT_QUEUE_SIZE = 20;     // reports kept while offline
const int      ACK_QUEUE_SIZE    = 10;     // acknowledgements waiting for loop()
const uint8_t  MAX_SEND_ATTEMPTS = 5;      // give up on a report the server keeps rejecting

// ------------------------------------------------------------ types ------------------------------------------------------------
typedef struct {
  char id[48];        // event_id, used to check the server's acknowledgement
  char json[400];     // the full report
  uint32_t eventMs;   // millis() when the pothole was seen, used to fill the timestamp before sending
} ReportMsg;

// Message to the handlebar board (must match the handlebar board's code)
typedef struct __attribute__((packed)) {
  uint8_t  msg_type;     // 0 = status only, 1 = pothole warning
  uint16_t distance_m;   // distance to nearest confirmed pothole
  uint8_t  wifi_ok;      // 1 = connected
  uint8_t  gps_ok;       // 1 = GPS fix
  uint8_t  queued;       // reports waiting to be sent
  uint8_t  satellites;   // satellites used, even if the fix is rejected
  int32_t  lat_e6;       // latitude in millionths of a degree, valid when gps_ok is set
  int32_t  lon_e6;       // longitude in millionths of a degree
} RiderMsg;
static_assert(sizeof(RiderMsg) == 15, "RiderMsg must match the handlebar receiver");

// Immediate detection event, separate from the periodic server-hazard status.
enum class RiderEvidence : uint8_t { None = 0, Range, Vision, Both };
constexpr uint8_t RIDER_DETECTION_TAG = 0xD1;
struct RiderDetectionMsg {
  uint8_t tag;
  RiderEvidence evidence;
};
static_assert(sizeof(RiderDetectionMsg) == 2, "RiderDetectionMsg must match the handlebar receiver");

// ------------------------------------------------------------ shared state ------------------------------------------------------------
static QueueHandle_t reportQueue = nullptr;   // loop() -> network task: reports to send
static QueueHandle_t ackQueue    = nullptr;   // network task -> loop(): reports the server acknowledged
static char rideId[16];
static uint16_t reportCounter = 0;

// Current position, written by loop() (core 1), read by the network task (core 0)
static portMUX_TYPE posMux = portMUX_INITIALIZER_UNLOCKED;
static double curLat = 0, curLon = 0;
static bool   curGpsOk = false;

static int nearestHazardM = -1;             // protected by posMux
static bool handlebarReady = false;         // written in setup(), used in loop()
static volatile bool timeSynced = false;

const char* WIFI_NAME = "Leon";
const char* WIFI_PASSWORD = "limikeli";

// ------------------------------------------------------------ helpers ------------------------------------------------------------
// distance in meters between two GPS points (haversine)
static double distanceM(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000;
  double p1 = radians(lat1), p2 = radians(lat2);
  double dp = p2 - p1, dl = radians(lon2 - lon1);
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2 * R * asin(sqrt(a));
}

// UTC time of an event that happened at eventMs (millis clock), as "2026-12-02T23:58:12Z".
// Uses internet time (NTP) once Wi-Fi is up. Returns false if the time isn't known yet.
static bool eventTimestamp(uint32_t eventMs, char *out, size_t len) {
  if (!timeSynced) return false;
  time_t nowSec = time(nullptr);
  time_t evSec = nowSec - (time_t)((millis() - eventMs) / 1000);
  struct tm t;
  gmtime_r(&evSec, &t);
  strftime(out, len, "%Y-%m-%dT%H:%M:%SZ", &t);
  return true;
}

// Replaces "timestamp":null with the real UTC time of the event (the server requires a timestamp).
// Returns false if the clock isn't set yet.
static bool fillTimestamp(ReportMsg &r) {
  if (!strstr(r.json, "\"timestamp\":null")) return true;        // already has a timestamp
  char ts[24];
  if (!eventTimestamp(r.eventMs, ts, sizeof(ts))) return false;   // internet time not known yet
  String s(r.json);
  s.replace("\"timestamp\":null", String("\"timestamp\":\"") + ts + "\"");
  if (s.length() >= sizeof(r.json)) return false;                 // wouldn't fit (shouldn't happen)
  strcpy(r.json, s.c_str());
  return true;
}

// ------------------------------------------------------------ called from loop() ------------------------------------------------------------
// Keep the network task's position up to date (call every loop pass, after updateGps()).
void server_update_position() {
  GpsSample g;
  bool ok = gpsAt(millis(), &g) && g.valid;
  double lat = ok ? g.lat : (USE_FAKE_GPS ? FAKE_LAT : 0);
  double lon = ok ? g.lon : (USE_FAKE_GPS ? FAKE_LON : 0);
  portENTER_CRITICAL(&posMux);
  curLat = lat; curLon = lon; curGpsOk = ok || USE_FAKE_GPS;
  portEXIT_CRITICAL(&posMux);
}

// Send separately from the HTTPS task so GPS updates continue during slow requests.
void server_update_handlebar(TinyGPSPlus *gpsSource) {
  static uint32_t lastRider = 0;
  const uint32_t now = millis();
  if (!handlebarReady || now - lastRider < HANDLEBAR_MSG_MS) return;
  lastRider = now;

  portENTER_CRITICAL(&posMux);
  const int hazardM = nearestHazardM;
  portEXIT_CRITICAL(&posMux);

  // The position fields are written by this same loop, never by the network task.
  RiderMsg m = {};
  m.msg_type = hazardM >= 0 ? 1 : 0;
  m.distance_m = hazardM >= 0 ? hazardM : 0;
  m.wifi_ok = WiFi.status() == WL_CONNECTED;
  m.gps_ok = curGpsOk;
  m.queued = reportQueue ? uxQueueMessagesWaiting(reportQueue) : 0;
  m.satellites = gpsSource ? currentSatelliteCount(*gpsSource) : 0;
  if (m.gps_ok) {
    m.lat_e6 = static_cast<int32_t>(lround(curLat * 1000000.0));
    m.lon_e6 = static_cast<int32_t>(lround(curLon * 1000000.0));
  }
  esp_now_send(handlebarAddress, reinterpret_cast<const uint8_t *>(&m), sizeof(m));
}

// Called on local detection, before waiting for fusion or a server acknowledgment.
void notifyRiderDetection(RiderEvidence evidence) {
  if (!handlebarReady) return;
  const RiderDetectionMsg alert = {RIDER_DETECTION_TAG, evidence};
  esp_now_send(handlebarAddress, reinterpret_cast<const uint8_t *>(&alert), sizeof(alert));
}

// Builds the JSON report and queues it for sending. Never blocks.
// evidence: "range" (LiDAR), "vision" (camera) or "both". eventMs: millis() when the pothole was seen.
// hasLidar: LiDAR saw it (range_delta_cm + lidar_confidence). hasVision: camera saw it (vision_confidence).
// Values a sensor didn't provide are sent as null.
bool report_pothole(const char *evidence, uint32_t eventMs,
                    bool hasLidar, float rangeDeltaCm, float lidarConf,
                    bool hasVision, float visionConf) {
  GpsSample g;
  bool realFix = gpsAt(eventMs, &g) && g.valid;
  if (realFix) {
    Serial.printf("  GPS: %.6f, %.6f  sats %u  speed %.1f m/s\n", g.lat, g.lon, g.sats, g.speedMps);
  } else if (!USE_FAKE_GPS) {
    Serial.println("  report skipped: no valid GPS position");
    return false;
  }

  ReportMsg r;
  r.eventMs = eventMs;
  reportCounter++;
  snprintf(r.id, sizeof(r.id), "%s-%u", rideId, reportCounter);

  JsonDocument doc;
  doc["event_id"] = r.id;
  doc["ride_id"]  = rideId;

  char ts[24];
  if (eventTimestamp(eventMs, ts, sizeof(ts))) doc["timestamp"] = ts;
  else                                         doc["timestamp"] = nullptr;

  doc["lat"]        = realFix ? g.lat : FAKE_LAT;
  doc["lon"]        = realFix ? g.lon : FAKE_LON;
  doc["gps_fix"]    = true;                   // real fix, or fake coordinates for indoor tests
  doc["satellites"] = realFix ? g.sats : 0;   // 0 = fake position
  doc["evidence"]   = evidence;

  if (hasLidar) {
    doc["range_delta_cm"]   = serialized(String(rangeDeltaCm, 1));   // 1 decimal, e.g. 4.1
    doc["lidar_confidence"] = serialized(String(lidarConf, 2));      // 2 decimals, e.g. 0.87
  } else {
    doc["range_delta_cm"]   = nullptr;
    doc["lidar_confidence"] = nullptr;
  }
  if (hasVision) doc["vision_confidence"] = serialized(String(visionConf, 2));
  else           doc["vision_confidence"] = nullptr;

  size_t n = serializeJson(doc, r.json, sizeof(r.json));
  if (n == 0 || n >= sizeof(r.json) - 1) {
    Serial.println("  report too large for buffer");
    return false;
  }

  if (xQueueSend(reportQueue, &r, 0) != pdTRUE) {
    Serial.println("  report queue full - dropped");
    return false;
  }
  Serial.printf("  queued %s%s\n", r.id, realFix ? "" : " (fake GPS)");
  return true;
}

// Call every loop() pass: returns true once for each report the server acknowledged. Never blocks.
// eventMs (optional) receives the millis() time of the acknowledged pothole.
bool server_report_acked(uint32_t *eventMs = nullptr) {
  uint32_t ms;
  if (!ackQueue || xQueueReceive(ackQueue, &ms, 0) != pdTRUE) return false;
  if (eventMs) *eventMs = ms;
  return true;
}

// ------------------------------------------------------------ network task (core 0) ------------------------------------------------------------
static bool postReport(const ReportMsg &r) {
  WiFiClientSecure client;
  client.setInsecure();   // skips the certificate check, fine for testing
  HTTPClient http;
  String url = String(SERVER_URL) + "/reports";
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(20000);

  int code = http.POST((uint8_t *)r.json, strlen(r.json));
  bool acked = false;
  if (code == 200) {
    String reply = http.getString();
    acked = reply.indexOf(String("\"") + r.id + "\"") >= 0;   // server echoes the event_id
    Serial.printf("[net] %s -> %s\n", r.id, acked ? "acked" : "reply without ack");
  } else {
    // code > 0: the server answered with an error status; code < 0: connection/TLS problem
    String body = (code > 0) ? http.getString() : http.errorToString(code);
    Serial.printf("[net] %s failed: HTTP %d %s\n", r.id, code, body.substring(0, 120).c_str());
    Serial.printf("[net] sent: %s\n", r.json);   // the exact JSON, to share with the server team
  }
  http.end();
  return acked;
}

static void checkNearbyHazards(double lat, double lon) {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String url = String(SERVER_URL) + "/hazards?lat=" + String(lat, 6) + "&lon=" + String(lon, 6);
  http.begin(client, url);
  http.setTimeout(20000);

  if (http.GET() == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      int best = -1;
      for (JsonObject h : doc.as<JsonArray>()) {
        int d = (int)distanceM(lat, lon, h["lat"].as<double>(), h["lon"].as<double>());
        if (best < 0 || d < best) best = d;
      }
      portENTER_CRITICAL(&posMux);
      nearestHazardM = best;
      portEXIT_CRITICAL(&posMux);
    }
  }
  http.end();
}

static void networkTask(void *arg) {
  ReportMsg current;
  bool haveCurrent = false;          // a report taken from the queue, not yet acknowledged
  uint8_t attempts = 0;              // failed attempts for the current report
  uint32_t lastSendTry = 0, lastHazard = 0;
  bool wasConnected = false;

  for (;;) {
    uint32_t now = millis();
    bool connected = WiFi.status() == WL_CONNECTED;

    if (connected && !wasConnected) {
      Serial.printf("[net] Wi-Fi connected (channel %d)\n", WiFi.channel());
      configTime(0, 0, "pool.ntp.org", "time.nist.gov");   // UTC time from the internet
    }
    wasConnected = connected;
    if (!timeSynced && time(nullptr) > 1700000000) timeSynced = true;   // clock is set (after 2023)

    double lat, lon; bool gpsOk;
    portENTER_CRITICAL(&posMux);
    lat = curLat; lon = curLon; gpsOk = curGpsOk;
    portEXIT_CRITICAL(&posMux);

    // 1. send the oldest waiting report, retry until the server acknowledges it
    if (!haveCurrent) {
      haveCurrent = xQueueReceive(reportQueue, &current, 0) == pdTRUE;
      attempts = 0;
    }
    if (haveCurrent && connected && timeSynced && now - lastSendTry >= SEND_RETRY_MS) {
      lastSendTry = now;
      if (fillTimestamp(current)) {                   // never send a null timestamp
        if (postReport(current)) {
          xQueueSend(ackQueue, &current.eventMs, 0);  // tell loop(): the server confirmed it -> beep
          haveCurrent = false;
        } else if (++attempts >= MAX_SEND_ATTEMPTS) {
          Serial.printf("[net] %s dropped after %u failed attempts\n", current.id, attempts);
          haveCurrent = false;
        }
      }
    }

    // status while not connected (every 5 s)
    static uint32_t lastStatus = 0;
    if (!connected && now - lastStatus >= 5000) {
      lastStatus = now;
      Serial.printf("[net] not connected yet (status %d) - check hotspot (Maximize Compatibility ON)\n",
                    WiFi.status());
    }

    // 2. ask for confirmed potholes near us
    if (connected && gpsOk && now - lastHazard >= HAZARD_CHECK_MS) {
      lastHazard = now;
      checkNearbyHazards(lat, lon);
    }

    vTaskDelay(pdMS_TO_TICKS(20));   // let other tasks run
  }
}

// ------------------------------------------------------------ setup ------------------------------------------------------------
// Call in setup() BEFORE esp_now_init(): starts Wi-Fi (non-blocking) and the network task.
void server_begin() {
  snprintf(rideId, sizeof(rideId), "ride-%08lx", (unsigned long)esp_random());
  Serial.printf("Ride ID: %s\n", rideId);

  reportQueue = xQueueCreate(REPORT_QUEUE_SIZE, sizeof(ReportMsg));
  ackQueue    = xQueueCreate(ACK_QUEUE_SIZE, sizeof(uint32_t));
  if (!reportQueue || !ackQueue) Serial.println("Could not allocate the report/ack queues");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);              // connects in the background
  Serial.println("Wi-Fi connecting in the background...");

  BaseType_t ok = xTaskCreatePinnedToCore(networkTask, "network", 16384, nullptr, 1, nullptr, 0);   // core 0
  Serial.println(ok == pdPASS ? "Network task started" : "NETWORK TASK FAILED TO START");
}

// Call in setup() AFTER esp_now_init(): lets the TTGO send to the handlebar board.
void server_add_handlebar_peer() {
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, handlebarAddress, 6);
  peer.channel = 0;          // 0 = same channel as the hotspot
  peer.encrypt = false;
  handlebarReady = esp_now_add_peer(&peer) == ESP_OK;
  if (!handlebarReady) Serial.println("Failed to add handlebar board");
  else Serial.println("Handlebar board added");
}
