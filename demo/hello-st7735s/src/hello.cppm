module;

#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "font5x7.h"
#include "init_commands.h"

export module hello;

namespace {
constexpr auto tag = "hello-st7735s";
constexpr int width = 160;
constexpr int height = 128;
constexpr auto dc = GPIO_NUM_7;
constexpr auto reset = GPIO_NUM_16;
constexpr std::uint16_t black = 0x0000;
constexpr std::uint16_t white = 0xffff;
spi_device_handle_t spi;
DMA_ATTR std::uint16_t pixels[width * 16];

constexpr std::uint16_t wire_color(std::uint16_t rgb565)
{
    return static_cast<std::uint16_t>((rgb565 >> 8) | (rgb565 << 8));
}

void command(std::uint8_t value)
{
    ESP_ERROR_CHECK(gpio_set_level(dc, 0));
    spi_transaction_t transaction{};
    transaction.flags = SPI_TRANS_USE_TXDATA;
    transaction.length = 8;
    transaction.tx_data[0] = value;
    ESP_ERROR_CHECK(spi_device_polling_transmit(spi, &transaction));
}

void data(const void* bytes, int size)
{
    if (size == 0) {
        return;
    }
    ESP_ERROR_CHECK(gpio_set_level(dc, 1));
    spi_transaction_t transaction{};
    transaction.length = size * 8;
    transaction.tx_buffer = bytes;
    ESP_ERROR_CHECK(spi_device_polling_transmit(spi, &transaction));
}

void window(int x, int y, int w, int h)
{
    const std::uint8_t columns[]{0, static_cast<std::uint8_t>(x),
                               0, static_cast<std::uint8_t>(x + w - 1)};
    const std::uint8_t rows[]{0, static_cast<std::uint8_t>(y),
                            0, static_cast<std::uint8_t>(y + h - 1)};
    command(0x2a);
    data(columns, sizeof(columns));
    command(0x2b);
    data(rows, sizeof(rows));
    command(0x2c);
}

void fill_rect(int x, int y, int w, int h, std::uint16_t color)
{
    if (x < 0 || y < 0 || x >= width || y >= height || w <= 0 || h <= 0) {
        return;
    }
    w = std::min(w, width - x);
    h = std::min(h, height - y);
    const int strip_rows = std::min(h, static_cast<int>(sizeof(pixels) / sizeof(pixels[0])) / w);
    std::fill_n(pixels, w * strip_rows, wire_color(color));
    window(x, y, w, h);
    for (int row = 0; row < h; row += strip_rows) {
        data(pixels, w * std::min(strip_rows, h - row) * 2);
    }
}

void text_line(int row, const char* text, std::uint16_t foreground = white)
{
    if (row < 0 || row >= height / 8) {
        return;
    }
    const int length = std::min(static_cast<int>(std::strlen(text)), width / 6);
    std::fill_n(pixels, width * 8, wire_color(black));
    for (int i = 0; i < length; ++i) {
        const auto ch = static_cast<unsigned char>(text[i]);
        const auto* glyph = font5x7[(ch >= 0x20 && ch <= 0x7e ? ch : '?') - 0x20];
        for (int y = 0; y < 7; ++y) {
            for (int x = 0; x < 5; ++x) {
                if (glyph[x] & (1 << y)) {
                    pixels[y * width + i * 6 + x] = wire_color(foreground);
                }
            }
        }
    }
    window(0, row * 8, width, 8);
    data(pixels, width * 8 * 2);
}

void initialize()
{
    gpio_config_t gpio{};
    gpio.pin_bit_mask = (1ULL << dc) | (1ULL << reset);
    gpio.mode = GPIO_MODE_OUTPUT;
    gpio.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&gpio));

    spi_bus_config_t bus{};
    bus.mosi_io_num = GPIO_NUM_5;
    bus.miso_io_num = -1;
    bus.sclk_io_num = GPIO_NUM_4;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = sizeof(pixels) + 8;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t device{};
    device.mode = 0;
    device.clock_speed_hz = 26 * 1000 * 1000;
    device.spics_io_num = GPIO_NUM_15;
    device.queue_size = 7;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device, &spi));
    ESP_ERROR_CHECK(gpio_set_level(reset, 0));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    vTaskDelay(pdMS_TO_TICKS(100));
    for (const auto& entry : st_init_cmds) {
        if (entry.databytes == 0xff) {
            break;
        }
        command(entry.cmd);
        data(entry.data, entry.databytes & 0x1f);
        if (entry.databytes & 0x80) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}
}

export void run_hello()
{
    initialize();
    fill_rect(0, 0, width, height, black);
    text_line(0, "hello-st7735s", 0x07ff);
    text_line(2, "ESP32-S3  160x128");
    text_line(4, "SPI2 26MHz RGB565");
    fill_rect(0, 48, 53, 24, 0xf800);
    fill_rect(53, 48, 54, 24, 0x07e0);
    fill_rect(107, 48, 53, 24, 0x001f);
    ESP_LOGI(tag, "Display initialized: MOSI=5 CLK=4 CS=15 DC=7 RST=6");
    for (std::uint32_t count = 0;; ++count) {
        char line[27];
        std::snprintf(line, sizeof(line), "Count: %" PRIu32, count);
        text_line(10, line);
        std::snprintf(line, sizeof(line), "Heap: %" PRIu32 " bytes", esp_get_free_heap_size());
        text_line(12, line);
        fill_rect(0, 112, width, 16, 0x4208);
        fill_rect(0, 112, static_cast<int>(count % (width + 1)), 16, 0xffe0);
        ESP_LOGI(tag, "Count: %" PRIu32, count);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
