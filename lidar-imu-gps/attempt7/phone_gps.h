// phone_gps.h - phone GPS over Wi-Fi (GPS2IP app, "Socket" mode)
// A background task on core 0 connects to the phone (the hotspot gateway) and receives NMEA text.
// loop() parses it with updatePhoneGps() and adds positions to the same gpsHist as the Neo-7M.
// Include AFTER gps.h.
#pragma once
#include <WiFi.h>
#include <TinyGPSPlus.h>

const uint16_t PHONE_GPS_PORT       = 11123; // port shown in the GPS2IP app - check it
const uint32_t PHONE_GPS_TIMEOUT_MS = 5000;  // no data for this long -> reconnect
const uint32_t PHONE_GPS_RETRY_MS   = 2000;  // wait between connection attempts
const bool DEBUG_PHONE_GPS = false;

struct PhoneChunk {
  uint8_t len;
  char data[63];
};

static QueueHandle_t phoneQueue = nullptr;
static TinyGPSPlus phoneParser;               // separate parser from the Neo-7M one
volatile bool phoneConnected = false;

// ---- background task (core 0): connect, receive, hand bytes to loop() ----
static void phoneGpsTask(void *) {
  WiFiClient client;
  uint32_t lastData = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {      // wait for the hotspot
      phoneConnected = false;
      vTaskDelay(pdMS_TO_TICKS(500));         // waits in this task only, loop() keeps running
      continue;
    }

    if (!client.connected()) {
      phoneConnected = false;
      IPAddress phone = WiFi.gatewayIP();     // on a hotspot, the phone is the gateway
      if (client.connect(phone, PHONE_GPS_PORT, 2000)) {
        phoneConnected = true;
        lastData = millis();
        Serial.printf("[phone-gps] connected to %s:%u\n", phone.toString().c_str(), PHONE_GPS_PORT);
      } else {
        vTaskDelay(pdMS_TO_TICKS(PHONE_GPS_RETRY_MS));
        continue;
      }
    }

    int n = client.available();
    if (n > 0) {
      PhoneChunk chunk;
      int want = n < (int)sizeof(chunk.data) ? n : (int)sizeof(chunk.data);
      int got = client.read((uint8_t *)chunk.data, want);
      if (got > 0) {
        chunk.len = got;
        xQueueSend(phoneQueue, &chunk, 0);    // never wait: if loop() is behind, drop the chunk
        lastData = millis();
      }
    } else if (millis() - lastData > PHONE_GPS_TIMEOUT_MS) {
      Serial.println("[phone-gps] no data for 5 s - reconnecting");
      client.stop();
      phoneConnected = false;
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));          // nothing waiting: let other tasks run
    }
  }
}

// Call once in setup(), after server_begin()
void phone_gps_begin() {
  phoneQueue = xQueueCreate(16, sizeof(PhoneChunk));
  if (!phoneQueue) {
    Serial.println("[phone-gps] could not create queue");
    return;
  }
  xTaskCreatePinnedToCore(phoneGpsTask, "phoneGps", 4096, nullptr, 1, nullptr, 0);
  Serial.println("[phone-gps] task started");
}

// Call every loop() pass: parses received text, adds each new position to gpsHist
void updatePhoneGps() {
  PhoneChunk chunk;
  while (phoneQueue && xQueueReceive(phoneQueue, &chunk, 0) == pdTRUE) {
    if (DEBUG_PHONE_GPS) Serial.write((const uint8_t *)chunk.data, chunk.len);
    for (uint8_t k = 0; k < chunk.len; k++) {
      if (!phoneParser.encode(chunk.data[k])) continue;          // sentence not finished yet
      if (!phoneParser.location.isUpdated()) continue;           // no new position in it

      GpsSample &s = gpsHist[gpsHead];
      s.ms       = millis();
      s.lat      = phoneParser.location.lat();
      s.lon      = phoneParser.location.lng();
      s.sats     = phoneParser.satellites.isValid() ? phoneParser.satellites.value() : 0;
      s.hdop     = phoneParser.hdop.isValid() ? phoneParser.hdop.hdop() : 0;
      s.speedMps = phoneParser.speed.isValid() ? phoneParser.speed.mps() : 0;
      s.valid    = phoneParser.location.isValid();
      gpsHead = (gpsHead + 1) % GPS_HIST;
      if (gpsCount < GPS_HIST) gpsCount++;
    }
  }
}