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

// Every loop pass: feed bytes to the parser; store a sample when a new fix arrives
void updateGps() {
  while (Serial1.available()) gps.encode(Serial1.read());

  if (gps.location.isUpdated()) {                  // a new position was just decoded
    GpsSample &s = gpsHist[gpsHead];
    s.ms       = millis();
    s.lat      = gps.location.lat();
    s.lon      = gps.location.lng();
    s.sats     = gps.satellites.value();
    s.hdop     = gps.hdop.hdop();
    s.speedMps = gps.speed.mps();
    s.valid    = gps.location.isValid() && s.sats >= 4 && s.hdop < 5.0;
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
const uint32_t GPS_MAX_AGE_MS = 3000;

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