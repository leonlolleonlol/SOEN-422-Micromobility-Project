#pragma once

#include <stdint.h>

// Keep this in sync with the TTGO sketch and the original CameraMsg wire format.
struct __attribute__((packed)) CameraMsg {
  uint32_t frame_id;
  uint8_t detected;
  float confidence;  // 0.0 to 1.0
  float frame_y;     // Box center, 0.0 at the top to 1.0 at the bottom
  uint32_t age_ms;   // Age since camera capture at the time of transmission
};
static_assert(sizeof(CameraMsg) == 17, "CameraMsg wire format changed");
