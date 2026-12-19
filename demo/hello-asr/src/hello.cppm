module;

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>

#include "driver/i2s_std.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/ignore_all_values.hpp>
#include <exec/variant_sender.hpp>

#include <esp/run_loop.h>

#include "trigger.h"

export module hello;
import asr_bt;
import asr.inmp441;
import asr.wifi;

namespace {
constexpr auto tag = "hello-asr";
constexpr int port = 3333;
constexpr auto ssid = "gbus-hello-asr";
constexpr auto password = "gbus-demo-123";
ESP_EVENT_DEFINE_BASE(ASR_CONFIG);
::std::atomic<::std::uint32_t> station_ip{};

bool configure_station(::std::span<::std::uint8_t const> network, ::std::span<::std::uint8_t const> key)
{
	wifi_config_t config{};
	::std::memcpy(config.sta.ssid, network.data(), network.size());
	::std::memcpy(config.sta.password, key.data(), key.size());
	config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	station_ip.store(0);
	return esp_event_post(ASR_CONFIG, 0, &config, sizeof(config), 0) == ESP_OK;
}

void station_event(void*, esp_event_base_t base, ::std::int32_t id, void* data)
{
	if (base == ASR_CONFIG) {
		station_ip.store(0);
		auto result = esp_wifi_stop();
		if (result == ESP_OK)
			result = esp_wifi_set_mode(WIFI_MODE_STA);
		if (result == ESP_OK)
			result = esp_wifi_set_config(WIFI_IF_STA, static_cast<wifi_config_t*>(data));
		if (result == ESP_OK)
			result = esp_wifi_start();
		ESP_ERROR_CHECK_WITHOUT_ABORT(result);
		return;
	}
	if (base == IP_EVENT) {
		auto const* event = static_cast<ip_event_got_ip_t const*>(data);
		station_ip.store(event->ip_info.ip.addr);
		ESP_LOGI(tag, "STA connected; PCM stream at " IPSTR ":%d", IP2STR(&event->ip_info.ip), port);
		return;
	}
	if (id == WIFI_EVENT_STA_DISCONNECTED) {
		auto const* event = static_cast<wifi_event_sta_disconnected_t const*>(data);
		station_ip.store(0);
		ESP_LOGW(tag, "STA disconnected (reason %u); reconnecting", static_cast<unsigned>(event->reason));
	}
	ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
}

constexpr ::std::uint16_t samples_per_block = 120;

struct pcm_frame
{
	::std::uint32_t index;
	::std::array<::std::byte, samples_per_block * 2> pcm;
};

struct route_port
{
	wifi_port& _wifi;
	bt_port& _bt;

	[[nodiscard]] auto send(pcm_frame const& frame) const noexcept
	{
		auto const pcm = ::std::span<::std::byte const>{ frame.pcm };
		using wifi_sender = decltype(_wifi.send(frame.index, pcm));
		using bt_sender = decltype(_bt.send(frame.index, pcm));
		using skip_sender = decltype(::stdexec::just_error(ENOTCONN));
		using sender_t = ::exec::variant_sender<wifi_sender, bt_sender, skip_sender>;

		return ::stdexec::just()
			| ::stdexec::let_value([this, &frame, pcm]() noexcept -> sender_t
			{
				// 启动时才选路：主机 auto 同时只拉一路，WiFi 就绪优先，否则 BT；都没就绪明确报 ENOTCONN
				if (_wifi.ready())
					return sender_t{ _wifi.send(frame.index, pcm) };
				if (_bt.ready())
					return sender_t{ _bt.send(frame.index, pcm) };
				return sender_t{ ::stdexec::just_error(ENOTCONN) };
			});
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

	auto launch = [](auto& loop, char const* name, ::UBaseType_t priority) noexcept
	{
		ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept
		{
			static_cast<::std::remove_reference_t<decltype(loop)>*>(arg)->run();
		}, name, 4096, &loop, priority, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	};

	i2s_chan_handle_t microphone = nullptr;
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
	}
	::gbus::esp::isr_run_loop<0> audio_scheduler{};
	launch(audio_scheduler, "microphone", 5);
	i2s<samples_per_block> mic{ microphone, audio_scheduler.get_scheduler() };

	::gbus::esp::run_loop<0> accept_scheduler{};
	launch(accept_scheduler, "accept", 1);
	::gbus::esp::run_loop<0> server_scheduler{};
	launch(server_scheduler, "server", 5);

	{
		ESP_ERROR_CHECK(esp_netif_init());
		ESP_ERROR_CHECK(esp_event_loop_create_default());
		ESP_ERROR_CHECK(esp_netif_create_default_wifi_sta() ? ESP_OK : ESP_FAIL);
		auto* netif = esp_netif_create_default_wifi_ap();
		ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);
		wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
		ESP_ERROR_CHECK(esp_wifi_init(&init));
		ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
		wifi_config_t config{};
		ESP_ERROR_CHECK(esp_event_handler_register(ASR_CONFIG, 0, station_event, nullptr));
		ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_START, station_event, nullptr));
		ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, station_event, nullptr));
		ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, station_event, nullptr));
		::std::memcpy(config.ap.ssid, ssid, ::std::strlen(ssid));
		config.ap.ssid_len = ::std::strlen(ssid);
		::std::memcpy(config.ap.password, password, ::std::strlen(password));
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

	wifi_port wifi{ server_socket };
	bt_port bt{};
	bt.configure = configure_station;
	bt.address = [] { return station_ip.load(); };
	route_port route{ wifi, bt };

	pcm_frame frame{};
	int last_send_error = 0;

	auto audio = mic.receive_sequence()
		| ::exec::transform_each(
			::stdexec::then([&](auto&& block) noexcept
			{
				frame.index = block.index;
				::std::ranges::copy(
					block.data
						| ::std::views::chunk(sizeof(::std::uint32_t))
						| ::std::views::transform(::inmp441::range_to_uint32)
						| ::std::views::transform(::inmp441::extract_sample)
						| ::std::views::transform(::inmp441::sample_to_pcm)
						| ::std::views::join,
					frame.pcm.begin());
			})
			| ::stdexec::continues_on(server_scheduler.get_scheduler())
			| ::stdexec::let_value([&]() noexcept
			{
				return route.send(frame);
			})
			| ::stdexec::then([&]() noexcept
			{
				last_send_error = 0;
			})
			| ::stdexec::upon_error([&](auto&& error) noexcept
			{
				using error_type = ::std::remove_cvref_t<decltype(error)>;
				if constexpr (::std::same_as<error_type, int>)
				{
					if (error == ENOTCONN)
					{
						last_send_error = 0;
						return;
					}
					if (error != last_send_error)
						ESP_LOGW(tag, "PCM send failed: %d", error);
					last_send_error = error;
				}
				else if constexpr (::std::same_as<error_type, ::std::exception_ptr>)
				{
					ESP_LOGE(tag, "PCM pipeline failed");
				}
			}))
		| ::exec::ignore_all_values();

	// 服务级无可恢复错误：立即结束，不等待 when_all 里仍在无限等待的其他根
	auto fatal = [](auto&&) noexcept
	{
		ESP_LOGE(tag, "service failed");
		::std::terminate();
	};

	auto services = ::stdexec::when_all(
		bt.serve()
			| ::stdexec::upon_error(fatal),
		wifi.serve(accept_scheduler.get_scheduler(), server_scheduler.get_scheduler())
			| ::stdexec::upon_error(fatal),
		::std::move(audio)
			| ::stdexec::upon_error(fatal));

	::stdexec::simple_counting_scope scope;
	::stdexec::spawn(::std::move(services), scope.get_token());
	scope.close();
	::stdexec::sync_wait(scope.join());


}
