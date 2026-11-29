#include "esp_err.h"
#include "nvs_flash.h"

import stream_wifi;
import stream_bt;

extern "C" void app_main()
{
    auto result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
    start_bt();
    run_wifi();
}
