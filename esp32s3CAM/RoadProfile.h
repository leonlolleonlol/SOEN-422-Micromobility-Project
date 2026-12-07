#pragma once

namespace road_model {

// Selected using the calibration set before testing.
constexpr int kHeadStride = 4;
constexpr float kSceneInfluence = 0.75f;
constexpr float kRelativeConfidence = 0.80f;
constexpr float kOverlapSuppression = 0.40f;
constexpr bool kRequireLocalMaximum = true;

}  // namespace road_model
