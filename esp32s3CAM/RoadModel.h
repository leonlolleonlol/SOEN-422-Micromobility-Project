#pragma once

#include <cstddef>
#include <cstdint>

namespace road_model {

using Activation = int16_t;
constexpr int kActivationRange = 4095;

struct ImageWindow {
    int left, top, width, height;
    float sourceSplit;
};

struct Output {
    const Activation *head;
    int width, height, channels;
    float scale;
    float sceneLogit;
};

size_t tensorWorkspaceBytes();
unsigned modelMacs();
unsigned modelWeightBytes();
int defaultConfidence();
const char *modelVersion();
ImageWindow prepareRgb565(Activation *arena, const uint8_t *pixels, int width, int height);
Output infer(Activation *arena);

}  // namespace road_model
