module;

#include <cinttypes>
#include <cstdint>

#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

export module hello;

namespace {
constexpr auto tag = "hello-esp";
constexpr auto interval_ms = 1000;
}

export void run_hello()
{
    ESP_LOGI(tag, "Hello, ESP32-S3!");
    ESP_LOGI(tag, "ESP-IDF: %s; C++: %ld", esp_get_idf_version(), __cplusplus);

    for (std::uint32_t count = 0;; ++count) {
        ESP_LOGI(tag, "Tick %" PRIu32 "; free heap: %" PRIu32 " bytes",
                 count, esp_get_free_heap_size());
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }
}
