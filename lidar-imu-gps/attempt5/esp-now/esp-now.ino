#include <WiFi.h>
#include <esp_now.h>
#include <stdio.h>

// camera data struct -> how the ESP32-S3 will send the data to the TTGO
typedef struct __attribute__((packed)){
  uint32_t frame_id; // unique ID of each frame
  uint8_t detected; // yes or no
  float confidence; // confidence score 0-100
  float frame_y; // at which height in the camera frame it was detected
  uint32_t age_ms; // how many ms ago the frame was captured
} CameraMsg;

// uint32_t random32() {
//   uint32_t high = random(0, 65536); // Upper 16 bits
//   uint32_t low  = random(0, 65536); // Lower 16 bits
//   return (high << 16) | low;
// }

// variables
unsigned long previousMillis = 0;
uint8_t broadcastAddress[] = {0xC8, 0xC9, 0xA3, 0xFB, 0xDE, 0xA0}; // MAC address of ESP32-TTGO board
uint32_t frameCounter = 0;
CameraMsg myCamera;
esp_now_peer_info_t peerInfo = {};
const unsigned long SEND_INTERVAL_MS  = 150;
bool espNowReady = false;

//helper function to know whether data was sent or not
void OnDataSent (const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("\r\nLast Packet Send Status: \t");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Successful delivery" : "Delivery failed");
}

void sendFakeDetection() {
  //creating a 1 fake camera frame for testing
  uint32_t test = ++frameCounter;
  myCamera.frame_id = test;
  myCamera.detected = 1;
  myCamera.confidence = 0.86;
  myCamera.frame_y = 0.30;
  myCamera.age_ms = 4;

  //if (frameCounter % 5 == 0) {}
  esp_err_t  result = esp_now_send(broadcastAddress, (uint8_t *)&myCamera, sizeof(myCamera)); //sending data to ESP32-TTGP
  Serial.printf("Frame %lu: %s\n", (unsigned long)myCamera.frame_id, result == ESP_OK ? "Detection Sent" : "Sent Error");
  

  // if (result == ESP_OK) { 
  //   Serial.println("Sent with success");
  // }
  // else {
  //   Serial.print("Error sending the data");
  // }
}

bool setupEspNow() {
  WiFi.mode(WIFI_MODE_STA);
  // unsigned char currentMillis = millis();
  // while (currentMillis - previousMillis >= 100) {
  //   previousMillis = currentMillis;
  // }

  if (esp_now_init() != ESP_OK) {
    Serial.print("Failed to initialize ESP-NOW");
    return false;
  }

  esp_now_register_send_cb(OnDataSent); // get status of sent packet
  memcpy(peerInfo.peer_addr, broadcastAddress, 6); // broadcast address is 6 bytes long -> put in peer_addr in memory
  peerInfo.channel = 0; // must have both ESPs on same channel and 2.4 GHz frequency
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return false;
  }
  return true;
}


void setup() {

  Serial.begin(115200);
  espNowReady = setupEspNow();
  Serial.printf("Sender %s, message size = %u bytes \n", espNowReady ? "Ready" : "Not ready", sizeof(CameraMsg));
}

void loop() {
  // Serial.println(WiFi.macAddress());
  const unsigned long BURST_PAUSE_MS = 4000;
  const uint8_t BURST_LEN = 6;
  static uint8_t sentInBurst = 0;
  static unsigned long pauseStart = 0;

  unsigned long now = millis();
  if (sentInBurst >= BURST_LEN) {
    if (now - pauseStart >= BURST_PAUSE_MS) sentInBurst = 0; // re-initializing for next iteration
  }
  else if (espNowReady && now - previousMillis >= SEND_INTERVAL_MS) {
    previousMillis = now;
    sendFakeDetection();
    if (++sentInBurst == BURST_LEN) pauseStart = now;
  } // end of while

} // end of void loop