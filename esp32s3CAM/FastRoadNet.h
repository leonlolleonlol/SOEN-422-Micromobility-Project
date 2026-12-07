#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include "RoadDetection.h"

namespace fast_road {
struct Layer {
    int width, height, inputs, outputs, kernel, stride;
    const int8_t *weights;
    const int32_t *bias, *shift, *multiplier;
    bool rectify;
};
// The largest two non-overlapping activations share storage across all seven layers.
struct alignas(16) Workspace {
    alignas(16) int8_t a[40*24*16];
    alignas(16) int8_t b[20*12*40];
    alignas(16) int8_t skip[20*12*16];
};
size_t scratchBytes();
road_model::Detections detect(Workspace &work, void *scratch, const uint8_t *rgb565,
                              int width, int height, int threshold);
int defaultScore();
}  // namespace fast_road
