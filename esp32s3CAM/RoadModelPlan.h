#pragma once

#include <cstddef>
#include <cstdint>
#include "RoadModel.h"

namespace road_model {

enum class Op : uint8_t { Conv, Depthwise, Relu, HardSwish, HardSigmoid, Mean, Add, Mul, Resize };

struct Tensor {
    size_t offset;
    int width;
    int height;
    int channels;
    float scale;

    int elements() const { return width * height * channels; }
};

struct Step {
    Op op;
    unsigned input, other, output;
    int kernel, stride, pad;
    const int8_t *weights;
    const int32_t *bias;
    const float *multiplier;
};

}  // namespace road_model
