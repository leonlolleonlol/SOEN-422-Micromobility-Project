#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include "RoadPiLink.h"
#include "RoadPiEspNow.h"

// ===========================
// Select the camera models in board_config.h
// ===========================
#include "board_config.h"
#include "wifi_config.h"


// ===========================
// Enter your WiFi credentials
// ===========================
const char *ssid = CAMERA_WIFI_SSID;
const char *password = CAMERA_WIFI_PASSWORD;

void startCameraServer();
void setupLedFlash();

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  camera_config_t config{};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  // camera init
  const bool hasPsram = psramFound();
  Serial.printf("PSRAM: %s\n", hasPsram ? "available" : "unavailable");

  // Allocate at HVGA with PSRAM, then switch the OV5640 stream to CIF.
  config.frame_size = hasPsram ? FRAMESIZE_HVGA : FRAMESIZE_CIF;
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = 11;
  config.fb_count = hasPsram ? 2 : 1;
  config.fb_location = hasPsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = hasPsram ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  Serial.printf("Camera PID: 0x%04X\n", static_cast<unsigned>(s->id.PID));
  if (s->id.PID == OV5640_PID) {
    if (s->set_framesize(s, FRAMESIZE_CIF) == 0) {
      if (hasPsram && s->set_quality(s, 5) != 0) {
        Serial.println("Could not set JPEG quality 5");
      }
    } else {
      Serial.println("Could not set CIF frame size");
    }
    if (s->set_brightness(s, -1) != 0) {
      Serial.println("Could not set brightness -1");
    }
  }
  // initial sensors are flipped vertically and colors are a bit saturated
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);        // flip it back
    s->set_brightness(s, 1);   // up the brightness just a bit
    s->set_saturation(s, -2);  // lower the saturation
  }
#if defined(CAMERA_MODEL_M5STACK_WIDE) || defined(CAMERA_MODEL_M5STACK_ESP32CAM)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#endif

#if defined(CAMERA_MODEL_ESP32S3_EYE)
  s->set_vflip(s, 1);
#endif

// Setup LED FLash if LED pin is defined in camera_pins.h
#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif
  delay(250);
  camera_fb_t *testFrame = esp_camera_fb_get();

  if (testFrame) {
    Serial.printf("CAM TEST: %u x %u, %u bytes\n",
                  (unsigned)testFrame->width,
                  (unsigned)testFrame->height,
                  (unsigned)testFrame->len);
    esp_camera_fb_return(testFrame);
  } else {
    Serial.println("CAM TEST: no frame");
  }

  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);

  Serial.print("WiFi connecting");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.println("WiFi connected");

  startCameraServer();
  startRoadPiEspNow();

  Serial.print("Camera Ready! Use 'http://");
  Serial.print(WiFi.localIP());
  Serial.println("' to connect");
}


void loop() {
  updateRoadPiLink();
  delay(50);
}
