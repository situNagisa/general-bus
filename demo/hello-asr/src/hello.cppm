module;

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdint>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>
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
import asr.inmp441;
import asr.wifi;

namespace {
constexpr auto tag = "hello-asr";
constexpr auto ssid = "gbus-hello-asr";
constexpr auto password = "gbus-demo-123";
constexpr int port = 3333;
constexpr ::std::uint16_t samples_per_block = 120;

inline constexpr struct format_t {} format{};
// ASR1, uint32 sample rate, uint16 channels, uint16 sample bits; little endian.
constexpr std::uint8_t format_header[]{'A', 'S', 'R', '1', 0x80, 0x3e, 0, 0, 1, 0, 16, 0};

struct package_t
{
	::std::uint32_t index;
	::std::uint16_t samples;
	::std::array<::std::byte, samples_per_block * 2> pcm;
};

struct wifi_port
{
	lwip_socket_port _inner;

	constexpr auto send(format_t) const noexcept
	{
		return _inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(format_header), sizeof(format_header)});
	}
	constexpr auto send(package_t& pkg) const noexcept
	{
		return
			_inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(&pkg.index), sizeof(pkg.index)})
			| ::stdexec::let_value([this, &pkg] noexcept
			{
				return _inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(&pkg.samples), sizeof(pkg.samples)});
			})
			| ::stdexec::let_value([this, &pkg] noexcept
			{
				return _inner.send_retry(::nagisa::txrx::range, ::std::span{reinterpret_cast<char const*>(pkg.pcm.data()), pkg.pcm.size()});
			})
			;
	}
};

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

	i2s_chan_handle_t microphone = nullptr;
	::gbus::esp::run_loop<0> audio_scheduler{};
	::TaskHandle_t audio_task = nullptr;
	{
		i2s_chan_config_t channel = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
		channel.dma_frame_num = samples_per_block;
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
	auto receive = mic.start_receive(audio_task);

	::gbus::esp::run_loop<0> accept_scheduler{};
	::TaskHandle_t accept_task = nullptr;
	{
		ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept{
			auto&& run_loop = *static_cast<::gbus::esp::run_loop<0>*>(arg);
			run_loop.run();
		}, "accept", 4096, &accept_scheduler, 1, &accept_task) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	}
	::gbus::esp::run_loop<0> server_scheduler{};
	::TaskHandle_t server_task = nullptr;
	{
		ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept{
			auto&& run_loop = *static_cast<::gbus::esp::run_loop<0>*>(arg);
			run_loop.run();
		}, "server", 4096, &server_scheduler, 5, &server_task) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	}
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
			::stdexec::let_value([&](server_t::client_gurad& client) noexcept{
				return ::stdexec::just(wifi_port{ ._inner{client.client} }, ::std::uint32_t{})
					| ::stdexec::let_value([&](wifi_port& port, ::std::uint32_t& index) noexcept
					{
						return port.send(format)
							| ::stdexec::let_value([&]() noexcept
							{
								return ::stdexec::starts_on(audio_scheduler.get_scheduler(),
									mic.receive_sequence()
									| ::exec::transform_each(
										::stdexec::then([&](::std::span<::std::byte const> block) noexcept
										{
											auto pkg = package_t{ .index = 0, .samples = samples_per_block, .pcm = {} };
											::std::ranges::copy(block
												| ::std::views::chunk(sizeof(::std::uint32_t))
												| ::std::views::transform(::inmp441::range_to_uint32)
												| ::std::views::transform(::inmp441::extract_sample)
												| ::std::views::transform(::inmp441::sample_to_pcm)
												| ::std::views::join, pkg.pcm.begin());
											return pkg;
										})
										| ::stdexec::continues_on(server_scheduler.get_scheduler())
										| ::stdexec::let_value([&](package_t& pkg) noexcept
										{
											pkg.index = index;
											index += pkg.samples;
											return port.send(pkg);
										})
										| ::stdexec::continues_on(audio_scheduler.get_scheduler())
									)
									| ::exec::ignore_all_values())
									| ::stdexec::continues_on(accept_scheduler.get_scheduler());
							});
					});
			})
			| ::stdexec::upon_error([](auto&& err) noexcept{
				if constexpr (::std::is_same_v<::std::remove_cvref_t<decltype(err)>, int>)
				{
					ESP_LOGW(tag, "accept failed: %d", err);
				}
				else
				{
					ESP_LOGE(tag, "workflow exception");
				}
				vTaskDelay(pdMS_TO_TICKS(1000));
			})
		)
		| ::exec::ignore_all_values();

	::stdexec::simple_counting_scope scope;
	::exec::start_detached(::stdexec::associate(::stdexec::starts_on(accept_scheduler.get_scheduler(), ::std::move(accept_workflow)), scope.get_token()));
	scope.close();
	::stdexec::sync_wait(scope.join());
}
