#include "RoadPiEspNow.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_timer.h>

#include "CameraMessage.h"

namespace {
constexpr uint8_t TTGO_MAC[] = {0xC8, 0xC9, 0xA3, 0xFB, 0xDE, 0xA0};
constexpr uint16_t RELAY_PORT = 32106;
constexpr uint32_t MAX_AGE_MS = 3000;
constexpr size_t MAX_BOXES = 16;

struct PiFrame {
  char magic[4];
  uint32_t id;
  uint64_t captureUs;
};

struct PiBox {
  float score;
  float centerY;
};

struct PiDatagram {
  PiFrame frame;
  PiBox boxes[MAX_BOXES];
};

static_assert(sizeof(PiFrame) == 16 && sizeof(PiBox) == 8, "Pi relay wire format changed");

TaskHandle_t relayTaskHandle = nullptr;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void onSend(const esp_now_send_info_t *, esp_now_send_status_t status) {
#else
void onSend(const uint8_t *, esp_now_send_status_t status) {
#endif
  xTaskNotify(relayTaskHandle, status, eSetValueWithOverwrite);
}

esp_err_t startRadio() {
  esp_err_t err = esp_now_init();
  if (err != ESP_OK) return err;

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, TTGO_MAC, sizeof(TTGO_MAC));
  peer.ifidx = WIFI_IF_STA;
  peer.channel = 0;  // Follow the hotspot channel already in use by the S3.
  err = esp_now_add_peer(&peer);
  if (err == ESP_OK) err = esp_now_register_send_cb(onSend);
  if (err != ESP_OK) esp_now_deinit();
  return err;
}

void relayTask(void *) {
  relayTaskHandle = xTaskGetCurrentTaskHandle();
  WiFiUDP udp;
  bool radioReady = false;
  bool socketReady = false;
  int lastChannel = 0;
  uint32_t lastLogMs = 0;
  bool lastDelivered = false;
  bool logged = false;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      lastChannel = 0;
      delay(50);
      continue;
    }
    if (!radioReady) {
      esp_err_t err = startRadio();
      if (err != ESP_OK) {
        Serial.printf("RoadPi ESP-NOW init: %s\n", esp_err_to_name(err));
        delay(1000);
        continue;
      }
      radioReady = true;
    }
    if (!socketReady) {
      socketReady = udp.begin(RELAY_PORT);
      if (!socketReady) {
        Serial.println("RoadPi ESP-NOW could not bind relay socket");
        delay(1000);
        continue;
      }
    }
    const int channel = WiFi.channel();
    if (channel != lastChannel) {
      Serial.printf("RoadPi ESP-NOW ready for %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
                    TTGO_MAC[0], TTGO_MAC[1], TTGO_MAC[2], TTGO_MAC[3], TTGO_MAC[4], TTGO_MAC[5], channel);
      lastChannel = channel;
    }

    int size = udp.parsePacket();
    if (!size) {
      delay(5);
      continue;
    }
    const int boxBytes = size - static_cast<int>(sizeof(PiFrame));
    PiDatagram incoming;
    if (udp.remoteIP() != WiFi.gatewayIP() || boxBytes <= 0 ||
        boxBytes % sizeof(PiBox) != 0 || size > sizeof(incoming)) {
      udp.clear();
      continue;
    }
    if (udp.read(reinterpret_cast<uint8_t *>(&incoming), size) != size ||
        memcmp(incoming.frame.magic, "RPN1", 4) != 0 || !incoming.frame.id) continue;

    const size_t count = boxBytes / sizeof(PiBox);
    for (size_t i = 0; i < count; ++i) {
      const PiBox &box = incoming.boxes[i];
      if (!(box.score >= 0 && box.score <= 1 && box.centerY >= 0 && box.centerY <= 1)) continue;
      const uint64_t nowUs = esp_timer_get_time();
      const uint64_t captureUs = incoming.frame.captureUs;
      if (captureUs > nowUs || nowUs - captureUs > uint64_t(MAX_AGE_MS) * 1000) break;

      const CameraMsg message{incoming.frame.id, 1, box.score, box.centerY,
                              static_cast<uint32_t>((nowUs - captureUs) / 1000)};
      const esp_err_t err = esp_now_send(TTGO_MAC, reinterpret_cast<const uint8_t *>(&message), sizeof(message));
      uint32_t status = ESP_NOW_SEND_FAIL;
      const bool gotStatus = err == ESP_OK &&
                             xTaskNotifyWait(0, 0, &status, pdMS_TO_TICKS(150)) == pdTRUE;
      if (err == ESP_OK && !gotStatus) {
        esp_now_deinit();
        xTaskNotifyStateClear(nullptr);
        radioReady = false;
      }
      const bool delivered = gotStatus && status == ESP_NOW_SEND_SUCCESS;
      const uint32_t nowMs = millis();
      if (!logged || nowMs - lastLogMs >= 1000 || delivered != lastDelivered) {
        Serial.printf("ESP-NOW TX frame %lu conf %.2f y %.2f age %lu ms, %s\n",
                      static_cast<unsigned long>(message.frame_id), message.confidence, message.frame_y,
                      static_cast<unsigned long>(message.age_ms), delivered ? "MAC ACK" : "no MAC ACK");
        lastLogMs = nowMs;
        lastDelivered = delivered;
        logged = true;
      }
      if (!radioReady) break;
    }
    taskYIELD();
  }
}
}  // namespace

void startRoadPiEspNow() {
  if (xTaskCreate(relayTask, "RoadPiEspNow", 4096, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("Could not start the RoadPi ESP-NOW task");
  }
}
