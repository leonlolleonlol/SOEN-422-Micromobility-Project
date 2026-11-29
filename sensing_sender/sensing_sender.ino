#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "secrets.h"

const char* SERVER_URL = "https://pothole-server-u98r.onrender.com/reports";

// waiting list of reports not yet confirmed by the server
const int QUEUE_SIZE = 20;
String queueIds[QUEUE_SIZE];
String queueJson[QUEUE_SIZE];
int queueCount = 0;

String rideId;
int reportNumber = 0;
unsigned long lastFakeDetection = 0;
unsigned long lastSendTry = 0;

// remove the oldest report from the list
void removeFirst() {
  for (int i = 1; i < queueCount; i++) {
    queueIds[i - 1] = queueIds[i];
    queueJson[i - 1] = queueJson[i];
  }
  queueCount--;
}

// add a new report to the end of the list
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
         "\"lat\":45.4975,\"lon\":-73.5785,"
         "\"gps_fix\":true,\"satellites\":7,"
         "\"evidence\":\"range\",\"range_delta_cm\":4.0,"
         "\"lidar_confidence\":0.9,\"vision_confidence\":null}";
}

// send the oldest report, return true if the server acked it
bool sendOldest() {
  WiFiClientSecure client;
  client.setInsecure();   // skips the certificate check, fine for testing
  HTTPClient http;
  http.begin(client, SERVER_URL);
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

void setup() {
  Serial.begin(115200);
  rideId = "ride-" + String(esp_random(), HEX);
  delay(1000);

  Serial.println("Connecting to Wi-Fi...");
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected! Ride: " + rideId);
}

void loop() {
  // fake pothole every 5 seconds, 30 total
  if (reportNumber < 30 && millis() - lastFakeDetection > 5000) {
    lastFakeDetection = millis();
    reportNumber++;
    String id = rideId + "-" + String(reportNumber);
    addToQueue(id, makeFakeReport(id));
  }

  // try to send the oldest waiting report every 2 seconds
  if (queueCount > 0 && millis() - lastSendTry > 2000) {
    lastSendTry = millis();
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
}
