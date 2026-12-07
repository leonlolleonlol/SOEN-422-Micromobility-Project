#pragma once
#include <cstdint>

namespace camera_pothole {
// Each HTTP session owns its window. The clock includes waits for capture, inference and transport.
class InspectionRate {
public:
    explicit InspectionRate(int64_t now) : start_(now) {}
    void capture(int64_t timestamp) {
        if (timestamp != lastCapture_) { ++captures_; lastCapture_ = timestamp; }
    }
    void inspection(int64_t timestamp, int64_t jpegUs, int64_t scanUs) {
        if (timestamp == lastInspection_) return;
        ++inspections_; lastInspection_ = timestamp;
        jpegUs_ += jpegUs; scanUs_ += scanUs;
    }
    bool update(int64_t now) {
        const int64_t elapsed = now-start_;
        if (elapsed < 5000000) return false;
        elapsedMs = static_cast<uint32_t>(elapsed/1000);
        done = inspections_; seen = captures_;
        jpegMs = done ? jpegUs_/(1000.f*done) : 0.f;
        scanMs = done ? scanUs_/(1000.f*done) : 0.f;
        captures_ = inspections_ = 0;
        jpegUs_ = scanUs_ = 0;
        start_ = now;
        return true;
    }
    uint32_t done=0, seen=0, elapsedMs=0;
    float jpegMs=0, scanMs=0;
private:
    int64_t start_, lastCapture_=-1, lastInspection_=-1, jpegUs_=0, scanUs_=0;
    uint32_t captures_=0, inspections_=0;
};
}  // namespace camera_pothole
