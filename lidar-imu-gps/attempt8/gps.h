#include <TinyGPSPlus.h>
TinyGPSPlus gps;

typedef struct {
  uint32_t ms;            // millis() when this fix was received
  double   lat, lon;
  uint8_t  sats;
  float    hdop;
  float    speedMps;
  bool     valid;         // fix good enough to trust
} GpsSample;

#define GPS_HIST 50       // 50 samples: 50 s at 1 Hz, 10 s at 5 Hz
GpsSample gpsHist[GPS_HIST];
uint8_t gpsHead = 0, gpsCount = 0;

constexpr uint8_t GPS_MIN_SATELLITES = 3;
const uint32_t GPS_MAX_AGE_MS = 3000;

// GGA reports the satellite count even when the position is not usable.
uint8_t currentSatelliteCount(TinyGPSPlus &receiver) {
  if (!receiver.satellites.isValid() || receiver.satellites.age() > GPS_MAX_AGE_MS) return 0;
  return static_cast<uint8_t>(receiver.satellites.value());
}

// Every loop pass: feed bytes to the parser; store a sample when a new fix arrives
void updateGps() {
  while (Serial1.available()) gps.encode(Serial1.read());

  if (gps.location.isUpdated()) {                  // a new position was just decoded
    GpsSample &s = gpsHist[gpsHead];
    s.ms       = millis();
    s.lat      = gps.location.lat();
    s.lon      = gps.location.lng();
    s.sats     = currentSatelliteCount(gps);
    s.hdop     = gps.hdop.hdop();
    s.speedMps = gps.speed.mps();
    // The Neo-7M computes the position; a valid 2D fix is enough for mapping.
    s.valid    = gps.location.isValid() && s.sats >= GPS_MIN_SATELLITES &&
                 gps.hdop.isValid() && gps.hdop.age() <= GPS_MAX_AGE_MS && s.hdop < 5.0;
    gpsHead = (gpsHead + 1) % GPS_HIST;
    if (gpsCount < GPS_HIST) gpsCount++;
  }
}

// Sample closest in time to ms. Returns false if there's no GPS data yet.
// bool gpsAt(uint32_t ms, GpsSample *out) {
//   if (gpsCount == 0) return false;
//   int best = -1;
//   uint32_t bestDiff = UINT32_MAX;
//   for (uint8_t k = 0; k < gpsCount; k++) {
//     uint8_t idx = (gpsHead + GPS_HIST - 1 - k) % GPS_HIST;
//     uint32_t diff = (gpsHist[idx].ms > ms) ? gpsHist[idx].ms - ms : ms - gpsHist[idx].ms;
//     if (diff < bestDiff) { bestDiff = diff; best = idx; }
//   }
//   *out = gpsHist[best];
//   return true;
// }
bool gpsAt(uint32_t ms, GpsSample *out) {
  if (gpsCount == 0) return false;
  int best = -1;
  uint32_t bestDiff = UINT32_MAX;
  for (uint8_t k = 0; k < gpsCount; k++) {
    uint8_t idx = (gpsHead + GPS_HIST - 1 - k) % GPS_HIST;
    uint32_t diff = (gpsHist[idx].ms > ms) ? gpsHist[idx].ms - ms : ms - gpsHist[idx].ms;
    if (diff < bestDiff) { bestDiff = diff; best = idx; }
  }
  if (bestDiff > GPS_MAX_AGE_MS) return false; // GPS stopped: don't reuse an old position
  *out = gpsHist[best];
  return true;
}

// Report UART activity separately from satellite reception and fix quality.
void logGpsStatus() {
  static uint32_t lastLog = 0;
  static uint32_t lastBytes = 0;
  static uint32_t lastSentences = 0;
  const uint32_t now = millis();
  if (now - lastLog < 5000) return;

  const uint32_t bytes = gps.charsProcessed();
  const uint32_t sentences = gps.passedChecksum();
  Serial.printf("[GPS] last %lu ms: UART bytes=%lu, valid NMEA=%lu",
                static_cast<unsigned long>(now - lastLog),
                static_cast<unsigned long>(bytes - lastBytes),
                static_cast<unsigned long>(sentences - lastSentences));
  lastLog = now;
  lastBytes = bytes;
  lastSentences = sentences;

  if (gps.satellites.isValid() && gps.satellites.age() <= GPS_MAX_AGE_MS) {
    Serial.printf(", satellites used=%u", static_cast<unsigned>(currentSatelliteCount(gps)));
    if (gps.hdop.isValid() && gps.hdop.age() <= GPS_MAX_AGE_MS) {
      Serial.printf(", HDOP=%.1f", gps.hdop.hdop());
    }
  } else {
    Serial.print(", no fresh GGA");
  }
  GpsSample fix;
  Serial.println(gpsAt(now, &fix) && fix.valid ? ", fix=usable" : ", fix=unavailable");
}
