#pragma once

#include "RoadModel.h"
#include "RoadProfile.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace road_model {

constexpr int kMaximumBoxes = 8;

struct Box {
    float left, top, right, bottom, confidence;
};

struct Detections {
    Box boxes[kMaximumBoxes];
    int count = 0;
};

inline float clamp(float x, float low, float high) {
    return (std::min)(high, (std::max)(low, x));
}

inline float sigmoid(float x) {
    return 1.0f / (1.0f + std::exp(-clamp(x, -25.0f, 25.0f)));
}

inline float overlap(const Box &a, const Box &b) {
    const float width = (std::max)(0.0f, (std::min)(a.right, b.right) - (std::max)(a.left, b.left));
    const float height = (std::max)(0.0f, (std::min)(a.bottom, b.bottom) - (std::max)(a.top, b.top));
    const float intersection = width * height;
    if (intersection == 0) return 0;
    const float areaA = (a.right - a.left) * (a.bottom - a.top);
    const float areaB = (b.right - b.left) * (b.bottom - b.top);
    return intersection / (areaA + areaB - intersection);
}

inline bool isLocalPeak(const Output &output, int cell) {
    const int row = cell / output.width;
    const int column = cell % output.width;
    const Activation score = output.head[cell * 5];
    for (int y = (std::max)(0, row - 1); y <= (std::min)(output.height - 1, row + 1); ++y) {
        for (int x = (std::max)(0, column - 1); x <= (std::min)(output.width - 1, column + 1); ++x) {
            const int neighbor = y * output.width + x;
            const Activation nearScore = output.head[neighbor * 5];
            if (nearScore > score || (nearScore == score && neighbor < cell)) return false;
        }
    }
    return true;
}

inline float sourceYForBox(float y, const ImageWindow &window) {
    const int split = window.height * 19 / 100;
    if (y <= split) return (y / split) * window.sourceSplit;
    return window.sourceSplit + (y - split) / (window.height - split) * (1.0f - window.sourceSplit);
}

inline Detections boxesForFrame(const Output &output, const ImageWindow &window, float cutoff, bool neutral = false) {
    Detections detections;
    const int cells = output.width * output.height;
    constexpr int maxCells = (256 / kHeadStride) * (160 / kHeadStride);
    if (cells < 1 || cells > maxCells || output.channels != 5 ||
        window.width < 1 || window.height < 1) return detections;

    // Keep only one index per candidate. Current frame metadata stays bounded
    // even in cluttered scenes.
    uint32_t considered[(maxCells + 31) / 32]{};
    if (kRequireLocalMaximum) {
        for (int cell = 0; cell < cells; ++cell) {
            if (!isLocalPeak(output, cell)) {
                considered[cell / 32] |= uint32_t(1) << (cell % 32);
            }
        }
    }
    const float sceneWeight = neutral ? 1.0f : 1.0f - kSceneInfluence + kSceneInfluence * sigmoid(output.sceneLogit);
    for (int attempt = 0; attempt < 120 && detections.count < kMaximumBoxes; ++attempt) {
        int candidate = -1;
        int best = -kActivationRange - 1;
        for (int i = 0; i < cells; ++i) {
            const int logit = output.head[i * 5];
            const bool visited = (considered[i / 32] & (uint32_t(1) << (i % 32))) != 0;
            if (!visited && logit > best) {
                best = logit;
                candidate = i;
            }
        }
        if (candidate < 0) break;
        const float score = sigmoid(best * output.scale) * sceneWeight;
        if (score < cutoff ||
            (!neutral && detections.count > 0 && score < kRelativeConfidence * detections.boxes[0].confidence)) {
            break;
        }
        considered[candidate / 32] |= uint32_t(1) << (candidate % 32);

        const int x = candidate % output.width;
        const int y = candidate / output.width;
        const Activation *offsets = output.head + candidate * 5 + 1;
        const float centerX = (x + 0.5f + clamp(offsets[0] * output.scale, -2, 2)) * kHeadStride - window.left;
        const float centerY = (y + 0.5f + clamp(offsets[1] * output.scale, -2, 2)) * kHeadStride - window.top;
        if (centerX < 0 || centerX >= window.width || centerY < 0 || centerY >= window.height) {
            continue;
        }
        constexpr float maxLogSize = kHeadStride == 4 ? 4.3f : 3.6f;
        const float radiusX = std::exp(clamp(offsets[2] * output.scale, -2.1f, maxLogSize)) * (kHeadStride / 2);
        const float radiusY = std::exp(clamp(offsets[3] * output.scale, -2.1f, maxLogSize)) * (kHeadStride / 2);
        const float left = clamp(centerX - radiusX, 0, window.width);
        const float right = clamp(centerX + radiusX, 0, window.width);
        const float top = clamp(centerY - radiusY, 0, window.height);
        const float bottom = clamp(centerY + radiusY, 0, window.height);
        if (right - left < 2.0f || bottom - top < 2.0f) continue;
        const Box box{left / window.width, sourceYForBox(top, window), right / window.width,
                      sourceYForBox(bottom, window), score};
        bool duplicate = false;
        for (int i = 0; i < detections.count; ++i) {
            if (overlap(box, detections.boxes[i]) > kOverlapSuppression) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) detections.boxes[detections.count++] = box;
    }
    return detections;
}

}  // namespace road_model
