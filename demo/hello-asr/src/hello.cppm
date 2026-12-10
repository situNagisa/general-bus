module;

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <ranges>
#include <span>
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
#include <exec/sequence_senders.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/ignore_all_values.hpp>
#include <exec/start_detached.hpp>

#include <nagisa/txrx/port.h>

#include <esp/run_loop.h>

export module hello;
import asr_bt;
import inmp441;

namespace {
constexpr auto tag = "hello-asr";
constexpr auto ssid = "gbus-hello-asr";
constexpr auto password = "gbus-demo-123";
constexpr int port = 3333;

struct audio_block {
    std::uint32_t index;
    std::uint16_t samples;
    std::uint8_t pcm[640];
};

void capture(void* arg)
{
	::i2s mic{ static_cast<::i2s_chan_handle_t>(arg) };
	auto receive = mic.start_receive(xTaskGetCurrentTaskHandle());
	::std::uint32_t index = 0;

	::stdexec::sync_wait(
		mic.receive_sequence()
		| ::exec::transform_each(::stdexec::then([&](::std::span<::std::byte const> block) noexcept
		{
			auto const pcm = block
				| ::std::views::chunk(sizeof(::std::uint32_t))
				| ::std::views::transform(::inmp441::range_to_uint32)
				| ::std::views::transform(::inmp441::extract_sample)
				| ::std::views::transform(::inmp441::sample_to_pcm);
			audio_block frame{};
			frame.index = index;
			frame.samples = static_cast<::std::uint16_t>(::std::ranges::size(pcm));
			::std::ranges::copy(pcm | ::std::views::join, reinterpret_cast<::std::byte*>(frame.pcm));
			publish_audio(index, frame.pcm, frame.samples);
			index += frame.samples;
		}))
		| ::exec::ignore_all_values());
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
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>([this, data](auto& context) noexcept{
			auto remaining = data;
			while (!remaining.empty())
			{
				auto result = ::send(client, remaining.data(), remaining.size(), 0);
				if (result < 0)
				{
					if (errno == EINTR)
						continue;
					::stdexec::set_error(::std::move(context.receiver), errno);
					return;
				}
				remaining = remaining.subspan(static_cast<::std::size_t>(result));
			}
			::stdexec::set_value(::std::move(context.receiver));
		});
	}

	constexpr auto _send_retry(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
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

inline constexpr struct format_t {} format{};

struct package_t
{
	::std::uint32_t index;
	::std::uint16_t samples;
	::std::vector<::std::byte> pcm;
};

struct wifi_port
{
	lwip_socket_port _inner;

	constexpr auto send(package_t pkg) const noexcept
	{
		return
			_inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(&pkg.index), sizeof(pkg.index)})
			| ::stdexec::let_value([this, pkg] noexcept
			{
				return _inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(&pkg.samples), sizeof(pkg.samples)});
			})
			| ::stdexec::let_value([this, pkg] noexcept
			{
				return _inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(pkg.pcm.data()), pkg.pcm.size()});
			})
			;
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

struct server_t
{
	int socket;

	struct client_gurad
	{
		int client;
		constexpr client_gurad(int c) noexcept : client(c) {}
		constexpr ~client_gurad() noexcept { ::close(client); }
	};

	constexpr auto accept() const noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::let_value([this](::std::size_t) noexcept
			{
				return ::exec::create<::stdexec::set_value_t(int), ::stdexec::set_error_t(int)>([this](auto& context) noexcept{
					auto client = ::accept(socket, nullptr, nullptr);
					if (client < 0)
					{
						::stdexec::set_error(::std::move(context.receiver), errno);
						return;
					}
					::stdexec::set_value(::std::move(context.receiver), client_gurad{ client });
				});
			}));
	}
};

export void run_hello()
{
    auto result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
    start_bt();

	i2s_chan_handle_t microphone = nullptr;
	::gbus::esp::run_loop<0> audio_scheduler{};
	::TaskHandle_t audio_task = nullptr;
	{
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

		ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept{
			auto&& run_loop = *static_cast<::gbus::esp::run_loop<0>*>(arg);
			run_loop.run();
		}, "microphone", 4096, &audio_scheduler, 5, &audio_task) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	}
	i2s mic{ microphone };

	::gbus::esp::run_loop<0> accept_scheduler{};
	::TaskHandle_t accept_task = nullptr;
	{
		ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept{
			auto&& run_loop = *static_cast<::gbus::esp::run_loop<0>*>(arg);
			run_loop.run();
		}, "accept", 4096, &accept_scheduler, 1, &accept_task) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	}
	::gbus::esp::run_loop<0> server_scheduler{};
	{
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
	}

	const int server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	ESP_ERROR_CHECK(server_socket >= 0 ? ESP_OK : ESP_FAIL);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_port = htons(port);
	address.sin_addr.s_addr = htonl(INADDR_ANY);
	ESP_ERROR_CHECK(bind(server_socket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 ? ESP_OK : ESP_FAIL);
	ESP_ERROR_CHECK(listen(server_socket, 1) == 0 ? ESP_OK : ESP_FAIL);

	server_t server{ server_socket };
	auto accept_workflow =
		server.accept()
		| ::exec::transform_each(
			::stdexec::let_value([&](server_t::client_gurad client) noexcept{
				wifi_port port{ ._inner{client.client} };
				::std::uint32_t index = 0;
				auto workflow =
					mic.receive_sequence()
					| ::exec::transform_each(
						::stdexec::then([&](::std::span<::std::byte const> block) noexcept
						{
							assert(::std::ranges::size(block) % sizeof(::std::uint32_t) == 0);
							return block
								| ::std::views::chunk(sizeof(::std::uint32_t))
								| ::std::views::transform(::inmp441::range_to_uint32)
								| ::std::views::transform(::inmp441::extract_sample)
								| ::std::views::transform(::inmp441::sample_to_pcm)
								| ::std::views::join
								| ::std::ranges::to<::std::vector<::std::byte>>();
						})
						| ::stdexec::continues_on(server_scheduler.get_scheduler())
						| ::stdexec::let_value([&](::std::vector<::std::byte> pcm) noexcept
						{
							return port.send({
								.index = index,
								.samples = static_cast<::std::uint16_t>(pcm.size() / 2),
								.pcm = ::std::move(pcm),
							});
						})
					)
					| ::exec::ignore_all_values();
				::stdexec::sync_wait(workflow);
			})
			| ::stdexec::upon_error([&](int err) noexcept{
				ESP_LOGW(tag, "accept failed: %d", errno);
				vTaskDelay(pdMS_TO_TICKS(1000));
			})
		)
		| ::exec::ignore_all_values();

	::exec::start_detached(::stdexec::starts_on(accept_scheduler.get_scheduler(), ::std::move(accept_workflow)));
	server_scheduler.run();
}
