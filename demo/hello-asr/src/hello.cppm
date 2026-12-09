module;

#include <cerrno>
#include <cstdint>
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include <cstddef>
#include <cstdint>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/repeat_until.hpp>

#include <nagisa/txrx/port.h>

export module hello;
import asr_bt;

namespace {
constexpr auto tag = "hello-asr";
constexpr auto ssid = "gbus-hello-asr";
constexpr auto password = "gbus-demo-123";
constexpr int port = 3333;

i2s_chan_handle_t microphone;
QueueHandle_t audio_queue;
struct audio_block {
    std::uint32_t index;
    std::uint16_t samples;
    std::uint8_t pcm[640];
};

void capture(void*)
{
    std::int32_t raw[120];
    std::uint32_t index = 0;
    for (;;) {
        std::size_t received = 0;
        ESP_ERROR_CHECK(i2s_channel_read(microphone, raw, audio_samples_per_block() * sizeof(raw[0]), &received, 1000));
        if (received == 0 || received % 4 != 0) {
            continue;
        }
        audio_block block{};
        block.index = index;
        block.samples = received / 4;
        for (int i = 0; i < block.samples; ++i) {
            const auto sample = static_cast<std::uint16_t>(raw[i] >> 16);
            block.pcm[i * 2] = sample & 0xff;
            block.pcm[i * 2 + 1] = sample >> 8;
        }
        publish_audio(index, block.pcm, block.samples);
        index += block.samples;
        if (xQueueSend(audio_queue, &block, 0) != pdTRUE) {
            audio_block discarded;
            xQueueReceive(audio_queue, &discarded, 0);
            xQueueSend(audio_queue, &block, 0);
        }
    }
}

struct lwip_socket_port
{
	int client;

	constexpr auto send(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
	{
		return ::exec::create<::stdexec::set_value_t(ssize_t), ::stdexec::set_error_t(int)>([this, data](auto& context) noexcept{
			auto result = ::send(client, data.data(), data.size(), 0);
			if (result < 0)
			{
				::stdexec::set_error(::std::move(context.receiver), errno);
				return;
			}
			::stdexec::set_value(::std::move(context.receiver), result);
		});
	}

	constexpr auto send_retry(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
	{
		// 1. 外层 just(data) | let_value：把 remaining 存在外层 operation_state 中，生命周期覆盖整个循环
		return ::stdexec::just(data)
			| ::stdexec::let_value([this](::std::span<char const>& remaining) noexcept {
				// 2. 内层 just() | let_value：每次 repeat 时重新求值，读取最新的 remaining
				return ::stdexec::just()
					| ::stdexec::let_value([this, &remaining]() noexcept { return send(::nagisa::txrx::range, remaining); })
					| ::stdexec::then([&remaining](ssize_t sent) noexcept -> bool {
						remaining = remaining.subspan(static_cast<::std::size_t>(sent));
						return remaining.empty(); // true = 结束循环，false = 继续发
					})
					| ::stdexec::let_error([](int err) noexcept {
						return ::exec::create<::stdexec::set_value_t(bool), ::stdexec::set_error_t(int)>(
							[err](auto& context) noexcept {
								if (err == EINTR)
								{
									// 转回值通道返回 false，让 repeat_until 用未推进的 remaining 重试
									::stdexec::set_value(::std::move(context.receiver), false);
									return;
								}
								// 其他错误原样透传给 repeat_until，立即终止循环并向外传播
								::stdexec::set_error(::std::move(context.receiver), err);
							});
					})
					| ::exec::repeat_until();
			});
	}
};

bool send_all(int client, const void* data, int size)
{
    auto* bytes = static_cast<const char*>(data);
    while (size > 0) {
        const int sent = send(client, bytes, size, 0);
        if (sent < 0 && errno == EINTR) {
            continue;
        }
        if (sent <= 0) {
            return false;
        }
        bytes += sent;
        size -= sent;
    }
    return true;
}

void serve_client(int client)
{
    timeval timeout{2, 0};
    if (setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) != 0) {
        return;
    }
    // ASR1, uint32 sample rate, uint16 channels, uint16 sample bits; little endian.
    const std::uint8_t format[]{'A', 'S', 'R', '1', 0x80, 0x3e, 0, 0, 1, 0, 16, 0};
    xQueueReset(audio_queue);
    if (!send_all(client, format, sizeof(format))) {
        return;
    }
    audio_block block;
    while (xQueueReceive(audio_queue, &block, pdMS_TO_TICKS(2000)) == pdTRUE) {
        std::uint8_t header[6];
        for (int i = 0; i < 4; ++i) {
            header[i] = static_cast<std::uint8_t>(block.index >> (8 * i));
        }
        header[4] = block.samples & 0xff;
        header[5] = block.samples >> 8;
        if (!send_all(client, header, sizeof(header)) ||
            !send_all(client, block.pcm, block.samples * 2)) {
            return;
        }
    }
}

}

export void run_hello()
{
    auto result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
    start_bt();
    i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    channel.dma_frame_num = 120;
    ESP_ERROR_CHECK(i2s_new_channel(&channel, nullptr, &microphone));
    i2s_std_config_t audio_config{};
    audio_config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000);
    audio_config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
    audio_config.slot_cfg.slot_mask = GBUS_INMP441_RIGHT ? I2S_STD_SLOT_RIGHT : I2S_STD_SLOT_LEFT;
    audio_config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    audio_config.gpio_cfg.bclk = GPIO_NUM_8;
    audio_config.gpio_cfg.ws = GPIO_NUM_18;
    audio_config.gpio_cfg.dout = I2S_GPIO_UNUSED;
    audio_config.gpio_cfg.din = GPIO_NUM_6;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(microphone, &audio_config));
    ESP_ERROR_CHECK(i2s_channel_enable(microphone));
    audio_queue = xQueueCreate(25, sizeof(audio_block));
    ESP_ERROR_CHECK(audio_queue ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(capture, "microphone", 4096, nullptr, 5, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    auto* netif = esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t config{};
    std::memcpy(config.ap.ssid, ssid, std::strlen(ssid));
    config.ap.ssid_len = std::strlen(ssid);
    std::memcpy(config.ap.password, password, std::strlen(password));
    config.ap.channel = 1;
    config.ap.max_connection = 1;
    config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_netif_ip_info_t ip{};
    ESP_ERROR_CHECK(esp_netif_get_ip_info(netif, &ip));
    ESP_LOGI(tag, "Connect to %s; PCM stream at " IPSTR ":%d", ssid, IP2STR(&ip.ip), port);

    const int server = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    ESP_ERROR_CHECK(server >= 0 ? ESP_OK : ESP_FAIL);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    ESP_ERROR_CHECK(bind(server, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(listen(server, 1) == 0 ? ESP_OK : ESP_FAIL);
    for (;;) {
        const int client = accept(server, nullptr, nullptr);
        if (client < 0) {
            ESP_LOGW(tag, "accept failed: %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        ESP_LOGI(tag, "Computer connected");
        serve_client(client);
        close(client);
        ESP_LOGI(tag, "Computer disconnected");
    }
}
