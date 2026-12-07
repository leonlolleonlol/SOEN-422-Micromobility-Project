#pragma once
#include <WiFi.h>
#include <HTTPClient.h>

// The Pi is the gateway on its own hotspot. The camera web server runs in a separate task.
static void updateRoadPiLink() {
  static uint32_t lastAttemptMs = 0;
  static uint32_t intervalMs = 0;
  static int lastState = -3;
  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED || now - lastAttemptMs < intervalMs) return;
  lastAttemptMs = now;
  intervalMs = 2500;

  WiFiClient client;
  HTTPClient http;
  const String url = "http://" + WiFi.gatewayIP().toString() + ":8080/api/camera";
  http.setConnectTimeout(400);
  http.setTimeout(600);
  if (!http.begin(client, url)) return;
  const char *keys[] = {"X-Road-Alert"};
  http.collectHeaders(keys, 1);
  const int status = http.POST("");
  int state = -2;
  if (status == HTTP_CODE_OK) {
    intervalMs = 1000;
    const String alert = http.header("X-Road-Alert");
    state = alert == "1" ? 1 : (alert == "0" ? 0 : -1);
  }
  http.end();
  if (state != lastState) {
    const char *states[] = {"Pi offline", "Pi connected, waiting for a fresh result",
                            "Pi inspected frame: clear", "Pi inspected frame: pothole candidate"};
    Serial.println(states[state + 2]);
    lastState = state;
  }
}
