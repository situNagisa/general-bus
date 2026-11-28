module;
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
extern "C" void check_dependencies();

export module hello;

export void run_hello()
{
    check_dependencies();
    ESP_LOGI("hello-jy901b", "JY901B demo started; sensor transport is not configured");
    for (;;) {
        ESP_LOGI("hello-jy901b", "Waiting for sensor configuration");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
