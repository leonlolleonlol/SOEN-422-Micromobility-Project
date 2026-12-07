#pragma once

#include "RegionalEvidence.h"
#include "RoadVerificationWeights.h"

namespace road_model {

inline float verificationProbability(const float *features) {
    float logit = kVerifierPrior;
    for (auto root : kVerifierRoots) {
        const VerifierNode *node = &kVerifierNodes[root];
        while (node->feature >= 0) {
            const auto next = features[node->feature] <= node->value ? node->left : node->right;
            node = &kVerifierNodes[next];
        }
        logit += node->value;
    }
    return sigmoid(logit);
}

inline Detections verifiedBoxesForFrame(const Output &output, const ImageWindow &window,
                                        float cutoff, const uint8_t *pixels, int width, int height) {
    Detections candidates = boxesForFrame(output, window, 0.0f, true);
    const float scene = sigmoid(output.sceneLogit);
    const float sceneWeight = 1.0f - kSceneInfluence + kSceneInfluence * scene;
    for (int i = 0; i < candidates.count; ++i) {
        Box &box = candidates.boxes[i];
        float cues[kEvidenceFeatures];
        sampleRegionalEvidence(box, scene, pixels, width, height, cues);
        box.confidence = sceneWeight * ((1 - kVerifierMix) * box.confidence
                                        + kVerifierMix * verificationProbability(cues));
    }
    // Stable insertion sort on at most eight boxes; the ESP32 uses no heap here.
    for (int i = 1; i < candidates.count; ++i) {
        const Box box = candidates.boxes[i];
        int j = i;
        while (j > 0 && candidates.boxes[j-1].confidence < box.confidence) {
            candidates.boxes[j] = candidates.boxes[j-1];
            --j;
        }
        candidates.boxes[j] = box;
    }
    Detections kept;
    for (int i = 0; i < candidates.count; ++i) {
        Box box = candidates.boxes[i];
        if (box.confidence < cutoff || box.confidence < kRelativeConfidence * candidates.boxes[0].confidence) break;
        const float cx = (box.left + box.right) * .5f, cy = (box.top + box.bottom) * .5f;
        const float rx = (box.right - box.left) * (.5f*kVerifierBoxScale);
        const float ry = (box.bottom - box.top) * (.5f*kVerifierBoxScale);
        box.left = clamp(cx-rx, 0, 1); box.right = clamp(cx+rx, 0, 1);
        box.top = clamp(cy-ry, 0, 1); box.bottom = clamp(cy+ry, 0, 1);
        kept.boxes[kept.count++] = box;
    }
    return kept;
}

}  // namespace road_model
