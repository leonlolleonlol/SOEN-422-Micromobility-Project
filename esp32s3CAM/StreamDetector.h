#pragma once

#include "CameraPotholeOverlay.h"
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace camera_pothole {

struct CompletedFrame {
    uint32_t session = 0;
    uint32_t id = 0;
    int64_t finishedUs = 0;
    uint32_t durationMs = 0;
    int64_t capturedUs = 0;
    InspectionTiming timing{};
    char regions[kHeaderCapacity]{};
};

// The stream and worker pass ownership of one private JPEG and result through idle_.
// The HTTP task alone acquires camera frame buffers and returns them to the driver.
class StreamDetector {
public:
    explicit StreamDetector(Detector &detector) : detector_(detector) {}

    void begin() {
        if (worker_ || heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0) return;
        idle_ = xSemaphoreCreateBinary();
        if (!idle_) return;
        xSemaphoreGive(idle_);
        const BaseType_t core = portNUM_PROCESSORS > 1 ? 1 : 0;
        if (xTaskCreatePinnedToCore(run, "pothole", 8192, this, tskIDLE_PRIORITY + 1,
                                    &worker_, core) != pdPASS) {
            vSemaphoreDelete(idle_);
            idle_ = nullptr;
            worker_ = nullptr;
        }
    }

    // Returns true only if this particular frame was accepted for analysis.
    bool offer(const camera_fb_t *frame, uint32_t session, uint32_t id, CompletedFrame &result, Engine engine = Engine::Previous) {
        if (!worker_) {
            std::strcpy(result.regions, "unavailable");
            return false;
        }
        if (xSemaphoreTake(idle_, 0) != pdTRUE) return false;
        if (completed_.id && completed_.session == session) result = completed_;
        completed_.id = 0;
        const int64_t now = esp_timer_get_time();
        if (result.id && std::strcmp(result.regions, "unavailable") == 0) retryAtUs_ = now + 1000000;
        if (!frame || !frame->buf || !frame->len || frame->format != PIXFORMAT_JPEG || now < retryAtUs_) {
            if (!result.id) std::strcpy(result.regions, "unavailable");
            xSemaphoreGive(idle_);
            return false;
        }
        if (frame->len > capacity_) {
            size_t bytes = frame->len;
            if (bytes <= SIZE_MAX - 4095) bytes = (bytes + 4095) & ~size_t(4095);
            auto *larger = static_cast<uint8_t *>(heap_caps_realloc(jpeg_, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            if (!larger) {
                retryAtUs_ = now + 1000000;
                if (!result.id) std::strcpy(result.regions, "unavailable");
                xSemaphoreGive(idle_);
                return false;
            }
            jpeg_ = larger;
            capacity_ = bytes;
        }
        std::memcpy(jpeg_, frame->buf, frame->len);
        engine_ = engine;
        frame_ = *frame;
        frame_.buf = jpeg_;
        completed_.id = id;
        completed_.session = session;
        xTaskNotifyGive(worker_);
        return true;
    }

    // The original /stream API supplies boxes for every JPEG. An earlier live
    // stream can still have a job finishing when an exact-frame client connects.
    void inspectExact(const camera_fb_t *frame, CompletedFrame &result, Engine engine = Engine::Previous) {
        if (worker_) xSemaphoreTake(idle_, portMAX_DELAY);
        const int64_t start = esp_timer_get_time();
        result.capturedUs = frame ? int64_t(frame->timestamp.tv_sec)*1000000 + frame->timestamp.tv_usec : 0;
        detector_.writeHeader(frame, result.regions, sizeof(result.regions), engine, &result.timing);
        result.finishedUs = esp_timer_get_time();
        result.durationMs = static_cast<uint32_t>((result.finishedUs - start) / 1000);
        if (worker_) xSemaphoreGive(idle_);
    }

private:
    static void run(void *argument) {
        auto &self = *static_cast<StreamDetector *>(argument);
        for (;;) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            const int64_t start = esp_timer_get_time();
            auto &done = self.completed_;
            done.capturedUs = int64_t(self.frame_.timestamp.tv_sec)*1000000 + self.frame_.timestamp.tv_usec;
            self.detector_.writeHeader(&self.frame_, done.regions, sizeof(done.regions), self.engine_, &done.timing);
            done.finishedUs = esp_timer_get_time();
            done.durationMs = static_cast<uint32_t>((done.finishedUs - start) / 1000);
            xSemaphoreGive(self.idle_);
            vTaskDelay(1);
        }
    }

    Detector &detector_;
    SemaphoreHandle_t idle_ = nullptr;
    TaskHandle_t worker_ = nullptr;
    uint8_t *jpeg_ = nullptr;
    size_t capacity_ = 0;
    camera_fb_t frame_{};
    Engine engine_ = Engine::Previous;
    CompletedFrame completed_{};
    int64_t retryAtUs_ = 0;
};

}  // namespace camera_pothole
