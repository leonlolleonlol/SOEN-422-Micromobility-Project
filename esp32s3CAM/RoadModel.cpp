#include "RoadModel.h"
#include "RoadModelWeights.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace road_model {

namespace {

Activation requantize(float x) {
    if (x >= kActivationRange) return kActivationRange;
    if (x <= -kActivationRange) return -kActivationRange;
    return static_cast<Activation>(x + (x < 0 ? -0.5f : 0.5f));
}

int32_t dot(const Activation *a, const int8_t *b, int count) {
    int32_t sum = 0;
    for (int i = 0; i < count; ++i) sum += int32_t(a[i]) * b[i];
    return sum;
}

void convolution(const Step &step, const Tensor &input, const Tensor &output,
                 const Activation *src, Activation *dst) {
    const int channels = input.channels;
    const int filters = output.channels;
    if (step.kernel == 1 && step.stride == 1 && step.pad == 0) {
        // Four input pixels share the same weights, bias and multiplier for each
        // output channel. Keep the integer accumulation order for each pixel.
        const int points = output.width * output.height;
        int point = 0;
        for (; point + 4 <= points; point += 4) {
            const Activation *p0 = src + point * channels;
            const Activation *p1 = p0 + channels;
            const Activation *p2 = p1 + channels;
            const Activation *p3 = p2 + channels;
            for (int filter = 0; filter < filters; ++filter) {
                const int8_t *weights = step.weights + filter * channels;
                int32_t s0 = step.bias[filter], s1 = s0, s2 = s0, s3 = s0;
                for (int c = 0; c < channels; ++c) {
                    const int32_t w = weights[c];
                    s0 += p0[c] * w;
                    s1 += p1[c] * w;
                    s2 += p2[c] * w;
                    s3 += p3[c] * w;
                }
                const float scale = step.multiplier[filter];
                dst[filter] = requantize(s0 * scale);
                dst[filters + filter] = requantize(s1 * scale);
                dst[2 * filters + filter] = requantize(s2 * scale);
                dst[3 * filters + filter] = requantize(s3 * scale);
            }
            dst += 4 * filters;
        }
        for (; point < points; ++point) {
            const Activation *cell = src + point * channels;
            for (int filter = 0; filter < filters; ++filter) {
                int32_t sum = step.bias[filter] + dot(cell, step.weights + filter * channels, channels);
                *dst++ = requantize(sum * step.multiplier[filter]);
            }
        }
        return;
    }

    const int kernel = step.kernel;
    const int perFilter = kernel * kernel * channels;
    for (int y = 0; y < output.height; ++y) {
        const int y0 = y * step.stride - step.pad;
        for (int x = 0; x < output.width; ++x) {
            const int x0 = x * step.stride - step.pad;
            for (int filter = 0; filter < filters; ++filter) {
                int32_t sum = step.bias[filter];
                for (int ky = 0; ky < kernel; ++ky) {
                    const int iy = y0 + ky;
                    if (iy < 0 || iy >= input.height) continue;
                    for (int kx = 0; kx < kernel; ++kx) {
                        const int ix = x0 + kx;
                        if (ix < 0 || ix >= input.width) continue;
                        const Activation *cell = src + (iy * input.width + ix) * channels;
                        const int8_t *kernelCell = step.weights + filter * perFilter +
                                                   (ky * kernel + kx) * channels;
                        sum += dot(cell, kernelCell, channels);
                    }
                }
                *dst++ = requantize(sum * step.multiplier[filter]);
            }
        }
    }
}

void depthwise(const Step &step, const Tensor &input, const Tensor &output,
               const Activation *src, Activation *dst) {
    const int channels = output.channels;
    const int kernel = step.kernel;
    const int tile = 16;
    for (int y = 0; y < output.height; ++y) {
        const int y0 = y * step.stride - step.pad;
        for (int x = 0; x < output.width; ++x) {
            const int x0 = x * step.stride - step.pad;
            for (int base = 0; base < channels; base += tile) {
                const int count = channels - base < tile ? channels - base : tile;
                int32_t sum[tile];
                for (int c = 0; c < count; ++c) sum[c] = step.bias[base + c];
                for (int ky = 0; ky < kernel; ++ky) {
                    const int iy = y0 + ky;
                    if (iy < 0 || iy >= input.height) continue;
                    for (int kx = 0; kx < kernel; ++kx) {
                        const int ix = x0 + kx;
                        if (ix < 0 || ix >= input.width) continue;
                        const Activation *source = src + (iy * input.width + ix) * channels + base;
                        const int8_t *weight = step.weights + (ky * kernel + kx) * channels + base;
                        for (int c = 0; c < count; ++c) sum[c] += int32_t(source[c]) * weight[c];
                    }
                }
                for (int c = 0; c < count; ++c) {
                    *dst++ = requantize(sum[c] * step.multiplier[base + c]);
                }
            }
        }
    }
}

void multiply(const Tensor &a, const Tensor &b, const Tensor &out,
              const Activation *lhs, const Activation *rhs, Activation *dst) {
    const float scale = a.scale * b.scale / out.scale;
    const int channels = a.channels;
    for (int y = 0; y < out.height; ++y) {
        const int aRow = (a.height == 1 ? 0 : y) * a.width;
        const int bRow = (b.height == 1 ? 0 : y) * b.width;
        for (int x = 0; x < out.width; ++x) {
            const Activation *p = lhs + (aRow + (a.width == 1 ? 0 : x)) * channels;
            const Activation *q = rhs + (bRow + (b.width == 1 ? 0 : x)) * channels;
            for (int c = 0; c < channels; ++c) *dst++ = requantize(int32_t(p[c]) * q[c] * scale);
        }
    }
}

}  // namespace

size_t tensorWorkspaceBytes() { return kTensorElements * sizeof(Activation); }
unsigned modelMacs() { return kKernelMacs; }
unsigned modelWeightBytes() { return kWeightBytes; }
int defaultConfidence() { return kDefaultConfidence; }
const char *modelVersion() { return kModelVersion; }

ImageWindow prepareRgb565(Activation *arena, const uint8_t *pixels, int width, int height) {
    if (!arena || !pixels || width < 4 || height < 4) return {};
    // Give the lower part of the image more sampling rows and preserve the entire view.
    constexpr int outputSplit = kInputHeight * 19 / 100;
    const int sourceSplit = (std::max)(1, height * 35 / 100);
    const ImageWindow window{0, 0, kInputWidth, kInputHeight, float(sourceSplit) / height};
    Activation *output = arena + kTensors[0].offset;
    for (int y = 0; y < kInputHeight; ++y) {
        const int sourceY = y < outputSplit
            ? y * sourceSplit / outputSplit
            : sourceSplit + (y - outputSplit) * (height - sourceSplit) / (kInputHeight - outputSplit);
        const uint8_t *src = pixels + 2 * sourceY * width;
        Activation *dst = output + 3 * y * kInputWidth;
        for (int x = 0; x < kInputWidth; ++x) {
            const int offset = 2 * (x * width / kInputWidth);
            const unsigned rgb = unsigned(src[offset]) | (unsigned(src[offset + 1]) << 8);
            const unsigned r = rgb >> 11, g = (rgb >> 5) & 63u, b = rgb & 31u;
            const unsigned red = (r << 3) | (r >> 2), green = (g << 2) | (g >> 4);
            const unsigned blue = (b << 3) | (b >> 2);
            *dst++ = static_cast<int>((red * (2 * kActivationRange) + 127) / 255) - kActivationRange;
            *dst++ = static_cast<int>((green * (2 * kActivationRange) + 127) / 255) - kActivationRange;
            *dst++ = static_cast<int>((blue * (2 * kActivationRange) + 127) / 255) - kActivationRange;
        }
    }
    return window;
}

Output infer(Activation *arena) {
    for (const Step &step : kSteps) {
        const Tensor &a = kTensors[step.input];
        const Tensor &b = kTensors[step.other];
        const Tensor &out = kTensors[step.output];
        const Activation *lhs = arena + a.offset;
        const Activation *rhs = arena + b.offset;
        Activation *dst = arena + out.offset;
        switch (step.op) {
            case Op::Conv:
                convolution(step, a, out, lhs, dst);
                break;
            case Op::Depthwise:
                depthwise(step, a, out, lhs, dst);
                break;
            case Op::Relu: {
                const float scale = a.scale / out.scale;
                for (int i = 0; i < out.elements(); ++i) {
                    dst[i] = lhs[i] > 0 ? requantize(lhs[i] * scale) : 0;
                }
                break;
            }
            case Op::HardSwish:
            case Op::HardSigmoid: {
                const bool swish = step.op == Op::HardSwish;
                const float inverse = 1.0f / out.scale;
                for (int i = 0; i < out.elements(); ++i) {
                    const float x = lhs[i] * a.scale;
                    const float gate = x <= -3 ? 0 : (x >= 3 ? 1 : x / 6 + 0.5f);
                    dst[i] = requantize((swish ? x * gate : gate) * inverse);
                }
                break;
            }
            case Op::Mean: {
                const int count = a.width * a.height;
                const float scale = a.scale / (count * out.scale);
                for (int channel = 0; channel < a.channels; ++channel) {
                    int32_t sum = 0;
                    for (int i = 0; i < count; ++i) sum += lhs[i * a.channels + channel];
                    dst[channel] = requantize(sum * scale);
                }
                break;
            }
            case Op::Add: {
                const float aScale = a.scale / out.scale;
                const float bScale = b.scale / out.scale;
                for (int i = 0; i < out.elements(); ++i) {
                    dst[i] = requantize(lhs[i] * aScale + rhs[i] * bScale);
                }
                break;
            }
            case Op::Mul:
                multiply(a, b, out, lhs, rhs, dst);
                break;
            case Op::Resize: {
                const float scale = a.scale / out.scale;
                for (int y = 0; y < out.height; ++y) {
                    const int row = y * a.height / out.height * a.width;
                    for (int x = 0; x < out.width; ++x) {
                        const int src = (row + x * a.width / out.width) * a.channels;
                        for (int c = 0; c < a.channels; ++c) *dst++ = requantize(lhs[src + c] * scale);
                    }
                }
                break;
            }
        }
    }
    const Tensor &head = kTensors[kHeadTensor];
    const Tensor &scene = kTensors[kSceneTensor];
    return {arena + head.offset, head.width, head.height, head.channels, head.scale,
            arena[scene.offset] * scene.scale};
}

}  // namespace road_model
