#pragma once

#include "RoadDetection.h"
#include "RoadVerifier.h"
#include "FastRoadNet.h"

#include <atomic>
#include <cstring>
#include <new>

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_camera.h>
#include <esp_heap_caps.h>
#include <jpeg_decoder.h>
#include <esp_timer.h>
#endif

namespace camera_pothole {

constexpr size_t kHeaderCapacity = 360;

// Preserve CameraWebServer's compact overlay format. A learned detection
// produces four vertices, normalized to the full displayed frame.
inline void formatHeader(const road_model::Detections &detections, char *header, size_t size) {
    if (size == 0) return;
    constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    char *out = header;
    char *const end = header + size - 1;
    for (int i = 0; i < detections.count; ++i) {
        const auto &box = detections.boxes[i];
        const int score = int(box.confidence * 100 + 0.5f);
        const int digits = score >= 100 ? 3 : (score >= 10 ? 2 : 1);
        if (end - out < (out != header ? 1 : 0) + digits + 1 + 12) break;
        if (out != header) *out++ = '|';
        if (digits == 3) *out++ = '1';
        if (digits >= 2) *out++ = '0' + score / 10 % 10;
        *out++ = '0' + score % 10;
        *out++ = ':';
        const float x[] = {box.left, box.right, box.right, box.left};
        const float y[] = {box.top, box.top, box.bottom, box.bottom};
        for (unsigned corner = 0; corner < 4; ++corner) {
            const unsigned cx = unsigned(road_model::clamp(x[corner], 0, 1) * 511 + 0.5f);
            const unsigned cy = unsigned(road_model::clamp(y[corner], 0, 1) * 511 + 0.5f);
            const unsigned encoded = (cx << 9) | cy;
            *out++ = alphabet[encoded >> 12];
            *out++ = alphabet[(encoded >> 6) & 63];
            *out++ = alphabet[encoded & 63];
        }
    }
    *out = '\0';
}

enum class Engine { Previous, Fast };
struct InspectionTiming { int64_t jpegUs = 0, scanUs = 0; };

class Detector {
public:
    Detector() : cutoff_(road_model::defaultConfidence()), fastCutoff_(fast_road::defaultScore()) {}
    Detector(const Detector &) = delete;
    Detector &operator=(const Detector &) = delete;

    int scoreCutoff(Engine engine = Engine::Previous) const {
        return (engine == Engine::Fast ? fastCutoff_ : cutoff_).load(std::memory_order_relaxed);
    }

    bool setScoreCutoff(int value, Engine engine = Engine::Previous) {
        if (value < 0 || value > 100) return false;
        (engine == Engine::Fast ? fastCutoff_ : cutoff_).store(value, std::memory_order_relaxed);
        return true;
    }

#if defined(ARDUINO_ARCH_ESP32)
    ~Detector() {
        heap_caps_free(arena_);
        heap_caps_free(fast_);
        heap_caps_free(scratch_);
        heap_caps_free(pixels_);
    }

    bool writeHeader(const camera_fb_t *frame, char *header, size_t size,
                     Engine engine = Engine::Previous, InspectionTiming *timing = nullptr) {
        if (!size) return false;
        constexpr char unavailable[] = "unavailable";
        header[0] = 0;
        if (size >= sizeof(unavailable)) std::memcpy(header, unavailable, sizeof(unavailable));
        if (!frame || !frame->buf || !frame->len || frame->format != PIXFORMAT_JPEG ||
            !frame->width || !frame->height) return false;
        if (engine == Engine::Fast) {
            heap_caps_free(arena_); arena_ = nullptr;
            if (!fast_) {
                void *p = alignedMemory(sizeof(fast_road::Workspace));
                if (p) fast_ = new (p) fast_road::Workspace;
            }
            if (!scratch_) scratch_ = alignedMemory(fast_road::scratchBytes());
            if (!fast_ || !scratch_) return false;
        } else {
            heap_caps_free(fast_); fast_ = nullptr;
            heap_caps_free(scratch_); scratch_ = nullptr;
            if (!arena_) arena_ = static_cast<road_model::Activation *>(allocate(road_model::tensorWorkspaceBytes()));
            if (!arena_) return false;
        }
        const esp_jpeg_image_scale_t scales[] = {
            JPEG_IMAGE_SCALE_0, JPEG_IMAGE_SCALE_1_2, JPEG_IMAGE_SCALE_1_4, JPEG_IMAGE_SCALE_1_8,
        };
        const size_t edge = (std::max)(frame->width, frame->height);
        const int first = engine == Engine::Previous ? 0 : (edge >= 800 ? 3 : edge >= 300 ? 2 : edge >= 160 ? 1 : 0);
        for (int level = first; level < 4; ++level) {
            const unsigned div = 1U << level;
            const size_t w = (frame->width + div - 1) / div, h = (frame->height + div - 1) / div;
            if (w < 4 || h < 4 || w > kMaxDecodePixels / h || !ensureDecodeBuffer(2*w*h, engine)) continue;
            esp_jpeg_image_cfg_t jpeg{};
            jpeg.indata = frame->buf; jpeg.indata_size = frame->len;
            jpeg.outbuf = pixels_; jpeg.outbuf_size = 2*w*h;
            jpeg.out_format = JPEG_IMAGE_FORMAT_RGB565; jpeg.out_scale = scales[level];
            esp_jpeg_image_output_t decoded{};
            const int64_t start = esp_timer_get_time();
            if (esp_jpeg_decode(&jpeg, &decoded) != ESP_OK || !decoded.width || !decoded.height ||
                decoded.width > w || decoded.height > h ||
                size_t(decoded.width)*decoded.height*2 > decoded.output_len) return false;
            const int64_t decodedAt = esp_timer_get_time();
            if (engine == Engine::Fast) {
                const auto boxes = fast_road::detect(*fast_, scratch_, pixels_, decoded.width, decoded.height, scoreCutoff(engine));
                formatHeader(boxes, header, size);
            } else {
                const auto window = road_model::prepareRgb565(arena_, pixels_, decoded.width, decoded.height);
                if (window.width < 1 || window.height < 1) return false;
                const auto output = road_model::infer(arena_);
                const auto boxes = road_model::verifiedBoxesForFrame(output, window, scoreCutoff() / 100.0f,
                                                                     pixels_, decoded.width, decoded.height);
                formatHeader(boxes, header, size);
            }
            if (timing) {
                timing->jpegUs = decodedAt - start;
                timing->scanUs = esp_timer_get_time() - decodedAt;
            }
            return true;
        }
        return false;
    }
#endif

private:
    std::atomic<int> cutoff_, fastCutoff_;

#if defined(ARDUINO_ARCH_ESP32)
    static constexpr size_t kMaxDecodePixels = 153600;
    road_model::Activation *arena_ = nullptr;
    fast_road::Workspace *fast_ = nullptr;
    void *scratch_ = nullptr;
    uint8_t *pixels_ = nullptr;
    size_t decodeCapacity_ = 0;

    static void *alignedMemory(size_t bytes) {
        void *p = heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        return p ? p : heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    static void *allocate(size_t bytes) {
        void *memory = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        return memory ? memory : heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
    }

    bool ensureDecodeBuffer(size_t bytes, Engine engine) {
        if (bytes <= decodeCapacity_) return true;
        // At HVGA the fast RGB565 image is 19,200 bytes. Prefer internal memory for this hot buffer.
        void *memory = nullptr;
        if (engine == Engine::Fast && bytes <= 32*1024) {
            memory = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        auto *buffer = static_cast<uint8_t *>(memory ? memory : allocate(bytes));
        if (!buffer) return false;
        heap_caps_free(pixels_);
        pixels_ = buffer;
        decodeCapacity_ = bytes;
        return true;
    }
#endif
};

}  // namespace camera_pothole
