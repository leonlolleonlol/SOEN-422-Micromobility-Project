#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "RoadDetection.h"

namespace road_model {

constexpr int kEvidenceFeatures = 20;

inline void sampleRegionalEvidence(const Box &box, float scene, const uint8_t *pixels,
                                   int width, int height, float *features) {
    const float w = box.right - box.left, h = box.bottom - box.top;
    const float cx = (box.right + box.left) * 0.5f, cy = (box.top + box.bottom) * 0.5f;
    features[0] = box.confidence;
    features[1] = scene;
    features[2] = cx;
    features[3] = cy;
    features[4] = w;
    features[5] = h;
    features[6] = w / (h + 0.004f);
    features[7] = w * h;
    float total[2]{}, squares[2]{}, red[2]{}, blue[2]{}, edge[2]{};
    int counts[2]{}, edges[2]{};
    float minimum = 2, maximum = -1, last[9]{};
    // The central five-by-five sample grid covers the candidate. The surrounding
    // two rings sample the nearby pavement. All positions use full-frame coordinates.
    for (int row = -4; row <= 4; ++row) {
        float left = 0;
        for (int col = -4; col <= 4; ++col) {
            const int x = static_cast<int>(clamp((cx + col * w * 0.19f) * width, 0, width - 1));
            const int y = static_cast<int>(clamp((cy + row * h * 0.19f) * height, 0, height - 1));
            const uint8_t *at = pixels + 2 * (y * width + x);
            const unsigned packed = unsigned(at[0]) | (unsigned(at[1]) << 8);
            const float r = (packed >> 11) / 31.0f, g = ((packed >> 5) & 63u) / 63.0f;
            const float b = (packed & 31u) / 31.0f, lum = .299f*r + .587f*g + .114f*b;
            const int band = (std::abs(row) <= 2 && std::abs(col) <= 2) ? 0 : 1;
            ++counts[band];
            total[band] += lum;
            squares[band] += lum * lum;
            red[band] += r - g;
            blue[band] += b - g;
            if (!band) { minimum = (std::min)(minimum, lum); maximum = (std::max)(maximum, lum); }
            if (col > -4) { edge[band] += std::fabs(lum - left); ++edges[band]; }
            if (row > -4) { edge[band] += std::fabs(lum - last[col+4]); ++edges[band]; }
            left = lum;
            last[col+4] = lum;
        }
    }
    for (int i = 0; i < 2; ++i) {
        total[i] /= counts[i];
        squares[i] = std::sqrt((std::max)(0.0f, squares[i] / counts[i] - total[i]*total[i]));
        red[i] /= counts[i]; blue[i] /= counts[i]; edge[i] /= edges[i];
    }
    features[8] = total[0]; features[9] = total[1];
    features[10] = total[0] - total[1];
    features[11] = squares[0]; features[12] = squares[1];
    features[13] = edge[0]; features[14] = edge[1];
    features[15] = minimum; features[16] = maximum;
    features[17] = red[0]-red[1]; features[18] = blue[0]-blue[1];
    features[19] = edge[0]-edge[1];
}
}  // namespace road_model
