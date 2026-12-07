#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <ArduinoJson.h>
#include "secrets.h"

const String SERVER = "https://pothole-server-u98r.onrender.com";

// handlebar board MAC address
uint8_t handlebarAddress[] = {0xC8, 0xC9, 0xA3, 0xFB, 0xDF, 0x70};

// message sent to the handlebar board
typedef struct __attribute__((packed)) {
  uint8_t msg_type;     // 0 = status only, 1 = pothole warning
  uint16_t distance_m;  // distance to nearest confirmed pothole
  uint8_t wifi_ok;      // 1 = connected to the server
  uint8_t gps_ok;       // 1 = GPS fix
  uint8_t queued;       // reports waiting to be sent
} RiderMsg;

// fake position until the GPS is connected
double myLat = 45.4975;
double myLon = -73.5785;
bool gpsOk = true;

int nearestHazardM = -1;   // -1 = no confirmed pothole nearby

// waiting list of reports not yet confirmed by the server
const int QUEUE_SIZE = 20;
String queueIds[QUEUE_SIZE];
String queueJson[QUEUE_SIZE];
int queueCount = 0;

String rideId;
int reportNumber = 0;
unsigned long lastFakeDetection = 0;
unsigned long lastSendTry = 0;
unsigned long lastHazardCheck = 0;
unsigned long lastRiderMsg = 0;

// ---------- waiting list ----------

void removeFirst() {
  for (int i = 1; i < queueCount; i++) {
    queueIds[i - 1] = queueIds[i];
    queueJson[i - 1] = queueJson[i];
  }
  queueCount--;
}

void addToQueue(String id, String json) {
  if (queueCount == QUEUE_SIZE) {
    Serial.println("List full, dropping oldest: " + queueIds[0]);
    removeFirst();
  }
  queueIds[queueCount] = id;
  queueJson[queueCount] = json;
  queueCount++;
  Serial.println("New report " + id + " (" + String(queueCount) + " waiting)");
}

// fake pothole report (Viktor's real values will replace these)
String makeFakeReport(String id) {
  return "{\"event_id\":\"" + id + "\","
         "\"ride_id\":\"" + rideId + "\","
         "\"timestamp\":\"2026-11-29T19:30:00Z\","
         "\"lat\":" + String(myLat, 6) + ",\"lon\":" + String(myLon, 6) + ","
         "\"gps_fix\":true,\"satellites\":7,"
         "\"evidence\":\"range\",\"range_delta_cm\":4.0,"
         "\"lidar_confidence\":0.9,\"vision_confidence\":null}";
}

// ---------- talking to the server ----------

bool sendOldest() {
  WiFiClientSecure client;
  client.setInsecure();   // skips the certificate check, fine for testing
  HTTPClient http;
  http.begin(client, SERVER + "/reports");
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(20000);

  int code = http.POST(queueJson[0]);
  bool acked = false;
  if (code == 200) {
    String reply = http.getString();
    Serial.println(reply);
    acked = reply.indexOf("\"" + queueIds[0] + "\"") >= 0;
  } else {
    Serial.println("Failed: " + http.errorToString(code));
  }
  http.end();
  return acked;
}

// distance in meters between two GPS points
double distanceM(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000;
  double p1 = radians(lat1), p2 = radians(lat2);
  double dp = p2 - p1, dl = radians(lon2 - lon1);
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2 * R * asin(sqrt(a));
}

// ask the server for confirmed potholes near us
void checkNearbyHazards() {
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.begin(client, SERVER + "/hazards?lat=" + String(myLat, 6) + "&lon=" + String(myLon, 6));
  http.setTimeout(20000);

  if (http.GET() == 200) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      int best = -1;
      for (JsonObject h : doc.as<JsonArray>()) {
        int d = (int) distanceM(myLat, myLon, h["lat"].as<double>(), h["lon"].as<double>());
        if (best < 0 || d < best) best = d;
      }
      nearestHazardM = best;
      if (best < 0) Serial.println("No confirmed pothole nearby");
      else Serial.println("Nearest confirmed pothole: " + String(best) + " m");
    }
  }
  http.end();
}

// ---------- talking to the handlebar board ----------

void sendToHandlebar() {
  RiderMsg m;
  m.msg_type = nearestHazardM >= 0 ? 1 : 0;
  m.distance_m = nearestHazardM >= 0 ? nearestHazardM : 0;
  m.wifi_ok = WiFi.status() == WL_CONNECTED ? 1 : 0;
  m.gps_ok = gpsOk ? 1 : 0;
  m.queued = queueCount;
  esp_now_send(handlebarAddress, (uint8_t *) &m, sizeof(m));
}

// ---------- main ----------

void setup() {
  Serial.begin(115200);
  rideId = "ride-" + String(esp_random(), HEX);
  delay(1000);

  Serial.println("Connecting to Wi-Fi...");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected! Ride: " + rideId);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW failed to start");
  } else {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, handlebarAddress, 6);
    peer.channel = 0;      // 0 = same channel as the hotspot
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("Failed to add handlebar board");
    else Serial.println("Handlebar board added");
  }
}

void loop() {
  unsigned long now = millis();

  // fake pothole every 5 seconds, 30 total
  if (reportNumber < 30 && now - lastFakeDetection > 5000) {
    lastFakeDetection = now;
    reportNumber++;
    String id = rideId + "-" + String(reportNumber);
    addToQueue(id, makeFakeReport(id));
  }

  // send the oldest waiting report every 2 seconds
  if (queueCount > 0 && now - lastSendTry > 2000) {
    lastSendTry = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("No Wi-Fi, " + String(queueCount) + " report(s) waiting");
    } else {
      Serial.println("Sending " + queueIds[0] + "...");
      if (sendOldest()) {
        Serial.println("Acked, removed from list");
        removeFirst();
      } else {
        Serial.println("Not acked, will retry");
      }
    }
  }

  // check for confirmed potholes nearby every 5 seconds
  if (WiFi.status() == WL_CONNECTED && now - lastHazardCheck > 5000) {
    lastHazardCheck = now;
    checkNearbyHazards();
  }

  // update the handlebar board every second
  if (now - lastRiderMsg > 1000) {
    lastRiderMsg = now;
    sendToHandlebar();
  }
}
