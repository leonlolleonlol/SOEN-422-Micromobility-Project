// Viktor Dimitrov
// Attempt 8: original sensing TTGO with a separate ESP-NOW rider display.

// This code is about TFMini Single Point LiDAR with ESP32 TTGO, MPU-6050 IMU and GPS Neo-7m
//
// The objective of this part of the project is to be able to detect potholes using the LiDAR
// and send the GPS coordinates to our server over hotspot through the ESP32-TTGO microcontroller.
// The IMU (gyroscope) rejects false positives caused by bumps: when the vehicle pitches nose-up,
// the LiDAR beam lands further away and the distance increases even though there is no pothole.
//
// Rule used when the distance rises into the pothole range:
//   pitch change  >  +BUMP_PITCH_DEG  -> bump (vehicle tilted nose-up), rejected
//   pitch change  <= +BUMP_PITCH_DEG  -> pothole (vehicle level or tilting down)
//   no pitch data                     -> skipped (never assumed to be a pothole)
//
// Each pothole is reported once to the server (server_link.h), with evidence:
//   "range"  = LiDAR only, "vision" = camera only, "both" = LiDAR + camera
//
// Camera results can arrive AFTER the LiDAR detection (inference takes time), so a LiDAR-only
// detection is held for LIDAR_LATE_MS before being reported as "range": if a camera frame captured
// before it arrives in the meantime, it is reported as "both" instead.
//
// The buzzer beeps only once the server has acknowledged a report ("acked"):
// detection -> GPS position attached -> report sent -> server confirms -> beep.

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <esp_now.h>
#include <WiFi.h>
#include "CameraMessage.h"
#include "gps.h"
#include "phone_gps.h"
#include "server_link.h"   // must come after gps.h

// ------------------------------------------------------------ settings ------------------------------------------------------------
#define HISTORY_SIZE 21

const int HEADER = 0x59; // TFMini frame header byte
const uint8_t  BASE_SAMPLES = 51; // valid readings used to measure the floor at startup (odd -> single median)
const uint16_t MIN_RISE  = 8; // ~5 cm depth x 1.6
const uint16_t MAX_RISE  = 32; // ~20 cm depth x 1.6
const uint8_t  N_CONSECUTIVE = 3; // readings in a row needed to call it a pothole
const uint8_t  N_REARM = 3; // floor readings in a row (after a detection) needed to re-arm
const int buzzerPin = 25; // free pin on the TTGO
const unsigned long BEEP_MS = 300; // beep length after a server acknowledgement

// IMU settings
const int   PITCH_AXIS = 1; // 0 = x, 1 = y, 2 = z  -> find with the axis test
const float PITCH_SIGN = -1.0; // lifting the stick gave a NEGATIVE pitch, so flip it
const float BUMP_PITCH_DEG = 1.0; // pitch rise (deg) that means "going over a bump"
const unsigned long PITCH_SAMPLE_MS = 10;     // pitch is stored every 10 ms, independent of the LiDAR
const unsigned long PITCH_LOOKBACK_MS = 400;  // compare with the pitch 0.4 s before the event

// Camera / fusion settings
const float    CAMERA_MIN_CONF  = 0.40;  // ignore detections below this confidence
const uint32_t CAMERA_MERGE_MS  = 800;   // frames closer than this = same pothole
const uint32_t FUSION_WINDOW_MS = 3000;  // how long a camera detection waits for the LiDAR
const uint32_t LIDAR_LATE_MS    = 1000;  // how long a LiDAR detection waits for a late camera result

// Debug prints
const bool DEBUG_LIDAR = false; // true = print every LiDAR reading (distance, strength, pitch)

// GPS source: FAKE_GPS = fixed test position (indoors); else PHONE_GPS = phone over Wi-Fi (GPS2IP);
// else the Neo-7M on Serial1.
const bool   FAKE_GPS  = false;
const bool   PHONE_GPS = false;     // false = Neo-7M
const double FAKE_GPS_LAT = 45.5702;   // fixed test position
const double FAKE_GPS_LON = -73.7519;
const uint32_t FAKE_GPS_PERIOD_MS = 200; // fake fix every 200 ms (5 Hz, like a configured Neo-7M)

// ------------------------------------------------------------ variables ------------------------------------------------------------
int dist;
int strength;
int check;
int i;
int uart[9];

// Circular Buffer definition
typedef struct {
  uint16_t buffer[HISTORY_SIZE];
  uint8_t head;
  uint8_t count;
} HistoryBuffer;

// Pothole variables
HistoryBuffer history;
uint16_t baseDist = 0; // floor distance, measured automatically at startup (cm)
bool armed = false; // true once the reading has been back near the floor
bool wasPothole = false;
bool buzzing = false;
unsigned long buzzerStart = 0;
uint8_t floorCount = 0;

// IMU variables
Adafruit_MPU6050 mpu;
bool imuOk = false;
float gyroBias = 0; // gyro offset measured at startup (rad/s)
float pitchDeg = 0; // relative pitch angle, integrated from the gyro
unsigned long lastImuMicros = 0;

// Pitch history: one sample every PITCH_SAMPLE_MS, NOT tied to valid LiDAR readings
#define PITCH_HIST 64  // 64 x 10 ms = 0.64 s of pitch history
float pitchHist[PITCH_HIST];
uint8_t pitchHead = 0;
uint8_t pitchCount = 0;
unsigned long lastPitchSampleMs = 0;

// ESP-NOW: camera messages (CameraMsg is defined in CameraMessage.h, shared with the S3)
struct ReceivedCamera {
  CameraMsg message;
  uint32_t receivedMs; // millis() when it arrived, stamped in the callback
};
QueueHandle_t camQueue;

// Camera records: several frames of the same pothole merged into one
typedef struct {
  uint32_t firstMs; // capture time of the first frame that saw it
  uint32_t lastMs; // capture time of the latest frame
  float maxConf; // highest confidence amongst those frames
  uint32_t lastFrameId;
  uint32_t frames; // how many distinct frames were merged
  bool active; // true = waiting for LiDAR / not reported yet
  bool matched; // already reported as "both": absorbs the rest of the burst, then freed silently
} PendingCamera;

#define PENDING_MAX 8
PendingCamera pending[PENDING_MAX];

// LiDAR detections waiting for a possible late camera result
struct RecentLidar {
  uint32_t timeMs; // when the LiDAR detected it
  int riseCm;
  float lidarConf;
  float pitchChange;
  bool waiting; // true = not reported yet
};
RecentLidar recentLidar[PENDING_MAX];
size_t nextLidar = 0;

// ------------------------------------------------------------ Buffer functions ------------------------------------------------------------
void history_init(HistoryBuffer *hb) {
  hb->head = 0;
  hb->count = 0;
}

void history_push(HistoryBuffer *hb, uint16_t value) { // always succeeds
  hb->buffer[hb->head] = value; // overwrites oldest value when buffer is full
  hb->head = (hb->head + 1) % HISTORY_SIZE;
  if (hb->count < HISTORY_SIZE) hb->count++;
}

bool history_is_full(HistoryBuffer *hb) {
  return hb->count == HISTORY_SIZE;
}

// k = 0 -> newest, 1 -> the one before, ...
bool history_get_recent(HistoryBuffer *hb, uint8_t k, uint16_t *out) {
  if (k >= hb->count) return false; // not enough readings yet
  uint8_t idx = (hb->head + HISTORY_SIZE - 1 - k) % HISTORY_SIZE;
  *out = hb->buffer[idx];
  return true;
}

bool detectPothole(HistoryBuffer *hb) {
  for (uint8_t k = 0; k < N_CONSECUTIVE; k++) {
    uint16_t d;
    if (!history_get_recent(hb, k, &d)) return false; // not enough data yet
    if (d < baseDist + MIN_RISE || d > baseDist + MAX_RISE) return false;
  }
  return true; // last N readings are in pothole range
}

// ------------------------------------------------------------ TFMini functions ------------------------------------------------------------
// Reads one TFMini frame if a full one is waiting. Returns true with dist/strength filled in.
bool readFrame(int *d, int *s) {
  if (Serial2.available() < 9) return false;
  if (Serial2.read() != HEADER) return false;
  if (Serial2.read() != HEADER) return false;
  uart[0] = HEADER;
  uart[1] = HEADER;
  for (i = 2; i < 9; i++) uart[i] = Serial2.read();
  check = uart[0] + uart[1] + uart[2] + uart[3] + uart[4] + uart[5] + uart[6] + uart[7];
  if (uart[8] != (check & 0xff)) return false;
  *d = uart[2] + uart[3] * 256;
  *s = uart[4] + uart[5] * 256;
  return true;
}

bool isValid(int d, int s) {
  return s >= 100 && s != 65535 && d >= 10;
}

// LiDAR confidence for the report (0.55 - 1.0), from the signal strength of the detecting reading:
// a stronger return = a more reliable distance. Strength 100 (minimum valid) -> 0.55, 1000+ -> 1.0.
float lidarConfidence(int s) {
  float f = constrain(s, 0, 1000) / 1000.0;
  return 0.5 + 0.5 * f;
}

// Measures the floor distance: median of BASE_SAMPLES valid readings (rig must be still, over flat floor)
uint16_t calibrateBaseline() {
  uint16_t samples[BASE_SAMPLES];
  uint8_t n = 0;
  int d, s;
  unsigned long start = millis();
  while (n < BASE_SAMPLES && millis() - start < 5000) {
    if (readFrame(&d, &s) && isValid(d, s)) samples[n++] = d;
  }
  if (n == 0) return 0; // no valid readings: aim at a matte surface
  for (uint8_t a = 1; a < n; a++) { // insertion sort, then take the middle value
    uint16_t v = samples[a];
    int b = a - 1;
    while (b >= 0 && samples[b] > v) { samples[b + 1] = samples[b]; b--; }
    samples[b + 1] = v;
  }
  return samples[n / 2];
}

// ------------------------------------------------------------ IMU functions ------------------------------------------------------------
float readPitchRate() { // rad/s on the chosen axis
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float rates[3] = {g.gyro.x, g.gyro.y, g.gyro.z};
  return rates[PITCH_AXIS];
}

void pitch_push(float p) {
  pitchHist[pitchHead] = p;
  pitchHead = (pitchHead + 1) % PITCH_HIST;
  if (pitchCount < PITCH_HIST) pitchCount++;
}

// pitch stored k samples ago (k = 0 -> newest); each sample is PITCH_SAMPLE_MS apart
bool getPitchAgo(uint8_t k, float *out) {
  if (k >= pitchCount) return false;
  uint8_t idx = (pitchHead + PITCH_HIST - 1 - k) % PITCH_HIST;
  *out = pitchHist[idx];
  return true;
}

// Called every loop pass: integrates the gyro (~400 Hz) and stores the pitch every 10 ms
void updatePitch() {
  if (!imuOk) return;

  unsigned long now = micros();
  if (now - lastImuMicros >= 2500) { // integrate at ~400 Hz
    float dt = (now - lastImuMicros) / 1e6;
    lastImuMicros = now;
    float rateDeg = (readPitchRate() - gyroBias) * PITCH_SIGN * 57.2958; // rad/s -> deg/s
    pitchDeg += rateDeg * dt; // angle = sum of (rate x time)
  }

  if (millis() - lastPitchSampleMs >= PITCH_SAMPLE_MS) { // store a sample every 10 ms
    lastPitchSampleMs = millis();
    pitch_push(pitchDeg);
  }
}

// ------------------------------------------------------------ Fake GPS ------------------------------------------------------------
// Indoor testing: adds the same fixed position to the GPS history every FAKE_GPS_PERIOD_MS,
// exactly as if the Neo-7M had a good fix. Everything downstream (gpsAt, reports) works unchanged.
void updateFakeGps() {
  static uint32_t lastFake = 0;
  if (millis() - lastFake < FAKE_GPS_PERIOD_MS) return;
  lastFake = millis();

  GpsSample &s = gpsHist[gpsHead];
  s.ms       = millis();
  s.lat      = FAKE_GPS_LAT;
  s.lon      = FAKE_GPS_LON;
  s.sats     = 8;
  s.hdop     = 1.0;
  s.speedMps = 0.0;
  s.valid    = true;
  gpsHead = (gpsHead + 1) % GPS_HIST;
  if (gpsCount < GPS_HIST) gpsCount++;
}

// ------------------------------------------------------------ ESP-NOW functions ------------------------------------------------------------
// Runs in the Wi-Fi task: stamp the arrival time, copy into the queue, no printing
void dataOnReceive(const esp_now_recv_info_t *, const uint8_t *incomingData, int dataLength) {
  if (!camQueue || dataLength != sizeof(CameraMsg)) return;
  ReceivedCamera sample;
  sample.receivedMs = millis();
  memcpy(&sample.message, incomingData, sizeof(sample.message));
  xQueueSend(camQueue, &sample, 0);
}

// --------------------------------------------------------- Camera / fusion functions --------------------------------------------------------------
// Adds a camera detection: merges it into an existing record if it's the same pothole,
// otherwise starts a new record.
PendingCamera *addCameraDetection(uint32_t captureMs, const CameraMsg &cam, bool &newRecord) {
  newRecord = false;
  // Same pothole? -> a frame captured within CAMERA_MERGE_MS of an active record
  for (int k = 0; k < PENDING_MAX; k++) {
    PendingCamera &p = pending[k];
    if (!p.active) continue;
    int32_t diff = (int32_t)(captureMs - p.lastMs); // signed: frames can arrive slightly out of order
    if (diff > -(int32_t)CAMERA_MERGE_MS && diff <= (int32_t)CAMERA_MERGE_MS) {
      if (diff > 0) p.lastMs = captureMs;
      if ((int32_t)(captureMs - p.firstMs) < 0) p.firstMs = captureMs;
      if (cam.confidence > p.maxConf) p.maxConf = cam.confidence;
      if (cam.frame_id != p.lastFrameId) {
        p.lastFrameId = cam.frame_id;
        p.frames++;
      }
      return &p;
    }
  }
  // New pothole -> first free slot
  for (int k = 0; k < PENDING_MAX; k++) {
    if (!pending[k].active) {
      pending[k] = {captureMs, captureMs, cam.confidence, cam.frame_id, 1, true, false};
      newRecord = true;
      Serial.printf("Camera: new pothole record (slot %d, conf %.2f)\n", k, cam.confidence);
      return &pending[k];
    }
  }
  Serial.println("Camera: all records busy - detection dropped");
  return nullptr;
} // end of addCameraDetection()

// Reports camera records the LiDAR never confirmed within FUSION_WINDOW_MS as "vision", then frees them.
void expireCameraDetections(uint32_t now) {
  for (int k = 0; k < PENDING_MAX; k++) {
    PendingCamera &p = pending[k];
    if (p.active && now - p.lastMs > FUSION_WINDOW_MS) {
      if (!p.matched) {
        Serial.printf("Pothole: evidence \"vision\" (%lu frames, conf %.2f)\n",
                      static_cast<unsigned long>(p.frames), p.maxConf);
        report_pothole("vision", p.firstMs, false, 0, 0, true, p.maxConf);
      }
      p.active = false;
    }
  }
} // end of expireCameraDetections()

// Called when the LiDAR detects a pothole. Looks for a camera record that saw the same pothole:
// active, started before now, and seen within FUSION_WINDOW_MS. Returns its slot, or -1 if none.
int findCameraMatch(uint32_t now) {
  int match = -1;
  for (int k = 0; k < PENDING_MAX; k++) {
    PendingCamera &p = pending[k];
    if (!p.active || p.matched) continue;
    if ((int32_t)(now - p.firstMs) < 0) continue; // camera saw it after the LiDAR -> not the same
    if (now - p.lastMs > FUSION_WINDOW_MS) continue; // too old
    if (match < 0 || (int32_t)(p.lastMs - pending[match].lastMs) > 0) match = k; // keep the most recent
  }
  return match;
}

// Called when a camera result arrives: a frame captured BEFORE a waiting LiDAR detection
// (but delivered after it) is the same pothole -> report "both".
void matchRecentLidar(PendingCamera &camera, uint32_t captureMs, uint32_t now) {
  if (camera.matched) return;
  RecentLidar *match = nullptr;
  int32_t bestDelta = FUSION_WINDOW_MS + 1;
  for (RecentLidar &lidar : recentLidar) {
    if (!lidar.waiting || now - lidar.timeMs > FUSION_WINDOW_MS) continue;
    const int32_t delta = (int32_t)(lidar.timeMs - captureMs);
    if (delta >= 0 && delta < bestDelta) {
      match = &lidar;
      bestDelta = delta;
    }
  }
  if (match) {
    notifyRiderDetection(RiderEvidence::Both);
    Serial.printf("Pothole: evidence \"both\" - late camera (LiDAR rise %d cm, camera conf %.2f, pitch %+.1f deg)\n",
                  match->riseCm, camera.maxConf, match->pitchChange);
    report_pothole("both", match->timeMs, true, match->riseCm, match->lidarConf, true, camera.maxConf);
    match->waiting = false;
    camera.matched = true;
  }
}

// Reports LiDAR detections that no camera result matched within LIDAR_LATE_MS as "range".
void expireRecentLidar(uint32_t now) {
  for (RecentLidar &lidar : recentLidar) {
    if (lidar.waiting && now - lidar.timeMs > LIDAR_LATE_MS) {
      Serial.printf("Pothole: evidence \"range\" (LiDAR rise %d cm, pitch %+.1f deg)\n",
                    lidar.riseCm, lidar.pitchChange);
      report_pothole("range", lidar.timeMs, true, lidar.riseCm, lidar.lidarConf, false, 0);
      lidar.waiting = false;
    }
  }
}

// ------------------------------------------------------------ Buzzer ------------------------------------------------------------
// Beeps once for each report the server acknowledged (non-blocking: the beep is stopped later in loop()).
void updateBuzzer() {
  uint32_t ackedEventMs;
  if (server_report_acked(&ackedEventMs)) {
    Serial.printf("Beep: server acknowledged the report (%lu ms after detection)\n",
                  static_cast<unsigned long>(millis() - ackedEventMs));
    tone(buzzerPin, 1000);
    buzzing = true;
    buzzerStart = millis();
  }

  if (buzzing && millis() - buzzerStart > BEEP_MS) {
    noTone(buzzerPin);
    buzzing = false;
  }
}

// ------------------------------------------------------------ initializations ------------------------------------------------------------
void setup() {
  Serial.begin(115200); // USB serial monitor
  Serial1.begin(9600, SERIAL_8N1, 35, 13); // GPS: RX=35, TX=13
  Serial2.begin(115200, SERIAL_8N1, 34, 17); // TFMini-S: RX=34, TX=17
  history_init(&history);
  if (FAKE_GPS)       Serial.println("GPS source: FAKE (same test position for every report)");
  else if (PHONE_GPS) Serial.println("GPS source: phone (GPS2IP over Wi-Fi)");
  else                Serial.println("GPS source: Neo-7M");

  if (!mpu.begin()) {
    Serial.println("MPU6050 NOT FOUND - check wiring (SDA 21, SCL 22). Bump rejection disabled.");
  } else {
    imuOk = true;
    Serial.println("MPU6050 Found!");
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Wire.setClock(400000); // faster I2C reads

    // Gyro calibration: keep the rig still for ~1 s at power-on
    Serial.println("Calibrating gyro - keep still...");
    float sum = 0;
    for (int n = 0; n < 200; n++) {
      sum += readPitchRate();
      delay(5);
    }
    gyroBias = sum / 200;
    lastImuMicros = micros();
    lastPitchSampleMs = millis();
    Serial.println("Gyro calibrated");
  }

  // Floor calibration: keep the rig still, aimed at flat floor
  Serial.println("Measuring floor distance - keep still...");
  baseDist = calibrateBaseline();
  if (baseDist == 0) {
    Serial.println("No valid LiDAR readings - check aim/surface, then press RST");
  } else {
    Serial.printf("Floor distance = %u cm -> pothole range %u to %u cm\n",
                  baseDist, baseDist + MIN_RISE, baseDist + MAX_RISE);
  }

  // Camera queue first, so loop() always has a valid queue
  camQueue = xQueueCreate(32, sizeof(ReceivedCamera));
  if (!camQueue) Serial.println("Could not allocate ESP-NOW receive queue");

  // Wi-Fi + server (background task). Joining the hotspot also sets the radio channel:
  // the S3 must be on the same hotspot so ESP-NOW uses the same channel.
  server_begin();
  if (!FAKE_GPS && PHONE_GPS) phone_gps_begin();
  WiFi.setSleep(false); // keep the radio always listening for ESP-NOW

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
  } else {
    esp_now_register_recv_cb(dataOnReceive);
    server_add_handlebar_peer();
    Serial.printf("ESP-NOW initialized, TTGO MAC %s\n", WiFi.macAddress().c_str());
  }
} // end of void setup()

// ------------------------------------------------------------ main code ------------------------------------------------------------
void loop() {
  if (FAKE_GPS)       updateFakeGps();   // indoor: same position every time
  else if (PHONE_GPS) updatePhoneGps();  // phone over Wi-Fi
  else {
    updateGps();                         // outdoor: real Neo-7M
    logGpsStatus();
  }
  server_update_position();              // share the current position with the network task
  server_update_handlebar(FAKE_GPS ? nullptr : (PHONE_GPS ? &phoneParser : &gps));
  updatePitch();                         // keep the pitch angle current, every pass

  // ---- camera results received over ESP-NOW ----
  static uint32_t lastCameraLogMs = 0;
  static bool cameraLogged = false;
  ReceivedCamera sample;
  while (camQueue && xQueueReceive(camQueue, &sample, 0) == pdTRUE) {
    const CameraMsg &cam = sample.message;
    const uint32_t now = millis();
    if (cam.detected != 1 || !(cam.confidence >= 0 && cam.confidence <= 1 &&
        cam.frame_y >= 0 && cam.frame_y <= 1)) continue;                     // not a valid detection
    if (cam.age_ms > FUSION_WINDOW_MS || now - sample.receivedMs > FUSION_WINDOW_MS - cam.age_ms) continue; // too old
    if (!cameraLogged || now - lastCameraLogMs >= 1000) {                    // log at most once per second
      Serial.printf("ESP-NOW RX frame %lu conf %.2f y %.2f age %lu ms\n",
                    static_cast<unsigned long>(cam.frame_id), cam.confidence, cam.frame_y,
                    static_cast<unsigned long>(cam.age_ms));
      lastCameraLogMs = now;
      cameraLogged = true;
    }
    if (cam.confidence < CAMERA_MIN_CONF) continue;
    const uint32_t captureMs = sample.receivedMs - cam.age_ms; // capture time on the TTGO clock
    bool newRecord;
    if (PendingCamera *p = addCameraDetection(captureMs, cam, newRecord)) {
      matchRecentLidar(*p, captureMs, now);
      if (newRecord && !p->matched) notifyRiderDetection(RiderEvidence::Vision);
    }
  }

  expireCameraDetections(millis());
  expireRecentLidar(millis());

  // ---- LiDAR: read ALL waiting frames ----
  while (baseDist > 0 && readFrame(&dist, &strength))
  {
    if (DEBUG_LIDAR) {
      Serial.printf("d=%d s=%d p=%.2f %s\n", dist, strength, pitchDeg,
                    isValid(dist, strength) ? "" : "(INVALID)");
    }

    if (isValid(dist, strength)) {
      history_push(&history, dist);

      // A pothole must start from the floor: the reading has to RISE into the range.
      // Coming back DOWN into the range (e.g. lowering the stick from a high reading) is ignored.
      if (dist < baseDist + MIN_RISE) {
        if (++floorCount >= N_REARM) armed = true; // back near the floor -> ready
      } else {
        floorCount = 0;
        if (dist > baseDist + MAX_RISE) armed = false; // too high -> wait until back at floor level
      }
    }

    bool isPothole = detectPothole(&history);
    if (isPothole && !wasPothole && armed) { // only when a rise from the floor starts
      float pitchBefore;
      uint8_t lookback = PITCH_LOOKBACK_MS / PITCH_SAMPLE_MS;
      bool havePitch = imuOk && getPitchAgo(lookback, &pitchBefore);

      if (!imuOk) {
        Serial.println("Skipped: IMU not running, cannot tell bump from pothole");
      } else if (!havePitch) {
        Serial.println("Skipped: not enough pitch history yet");
      } else {
        float pitchChange = pitchDeg - pitchBefore; // + = nose up
        if (pitchChange > BUMP_PITCH_DEG) {
          // distance rose because the vehicle tilted nose-up: bump, not a pothole
          Serial.printf("Rejected: bump (pitch %+.1f deg)\n", pitchChange);
        } else {
          uint32_t eventMs = millis();   // the buzzer waits for the server's acknowledgement
          int riseCm = dist - baseDist;
          float lConf = lidarConfidence(strength);

          int m = findCameraMatch(eventMs);
          notifyRiderDetection(m >= 0 ? RiderEvidence::Both : RiderEvidence::Range);
          if (m >= 0) {
            // camera already saw it -> report "both" now
            Serial.printf("Pothole: evidence \"both\" (LiDAR rise %d cm, camera %lu frames, conf %.2f, pitch %+.1f deg)\n",
                          riseCm, static_cast<unsigned long>(pending[m].frames), pending[m].maxConf, pitchChange);
            report_pothole("both", eventMs, true, riseCm, lConf, true, pending[m].maxConf);
            pending[m].matched = true; // keep absorbing this pothole's remaining frames
          } else {
            // no camera result yet -> wait LIDAR_LATE_MS for a late one, else report "range"
            if (recentLidar[nextLidar].waiting) {            // slot still waiting: report it before reuse
              RecentLidar &old = recentLidar[nextLidar];
              report_pothole("range", old.timeMs, true, old.riseCm, old.lidarConf, false, 0);
            }
            recentLidar[nextLidar] = {eventMs, riseCm, lConf, pitchChange, true};
            nextLidar = (nextLidar + 1) % PENDING_MAX;
          }
        }
      }
    }
    wasPothole = isPothole;
  }

  updateBuzzer();   // beep when the server has confirmed a report
} // end of void loop()
