module;

#include <cstddef>
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

export module hello;

extern "C" void check_dependencies();

namespace {
constexpr auto tag = "hello-jy901b";
constexpr std::uint8_t address = 0x50;
constexpr std::uint8_t acceleration_register = 0x34;

int signed_word(const std::uint8_t* bytes)
{
    const int value = bytes[0] | (static_cast<int>(bytes[1]) << 8);
    return value >= 0x8000 ? value - 0x10000 : value;
}

esp_err_t read(i2c_master_dev_handle_t device, std::uint8_t reg,
               std::uint8_t* bytes, std::size_t size)
{
    return i2c_master_transmit_receive(device, &reg, 1, bytes, size, 100);
}
}

export void run_hello()
{
    check_dependencies();
    i2c_master_bus_config_t config{};
    config.i2c_port = -1;
    config.sda_io_num = GPIO_NUM_9;
    config.scl_io_num = GPIO_NUM_10;
    config.clk_source = I2C_CLK_SRC_DEFAULT;
    config.glitch_ignore_cnt = 7;
    config.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&config, &bus));
    i2c_device_config_t sensor{};
    sensor.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    sensor.device_address = address;
    sensor.scl_speed_hz = 400000;
    i2c_master_dev_handle_t device;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &sensor, &device));
    ESP_LOGI(tag, "WIT I2C: SDA=9 SCL=10 address=0x50 speed=400kHz");
    vTaskDelay(pdMS_TO_TICKS(500));
    bool ready = false;
    for (;;) {
        if (!ready) {
            auto result = i2c_master_probe(bus, address, 100);
            if (result != ESP_OK) {
                ESP_LOGW(tag, "Sensor not responding: %s; retry in 1s", esp_err_to_name(result));
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            ready = true;
            ESP_LOGI(tag, "Sensor connected");
        }
        // WIT registers are 16-bit words: 0x34..0x3f, little endian.
        std::uint8_t bytes[24];
        const auto result = read(device, acceleration_register, bytes, sizeof(bytes));
        if (result != ESP_OK) {
            ESP_LOGW(tag, "Read failed: %s; reconnecting", esp_err_to_name(result));
            ready = false;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        float accel[3], gyro[3], angle[3];
        for (int axis = 0; axis < 3; ++axis) {
            accel[axis] = signed_word(bytes + axis * 2) * 16.0f / 32768.0f;
            gyro[axis] = signed_word(bytes + 6 + axis * 2) * 2000.0f / 32768.0f;
            angle[axis] = signed_word(bytes + 18 + axis * 2) * 180.0f / 32768.0f;
        }
        ESP_LOGI(tag, "acc[g] %.3f %.3f %.3f | gyro[deg/s] %.2f %.2f %.2f | RPY[deg] %.2f %.2f %.2f",
                 accel[0], accel[1], accel[2], gyro[0], gyro[1], gyro[2], angle[0], angle[1], angle[2]);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
