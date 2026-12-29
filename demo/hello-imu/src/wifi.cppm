module;

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

export module imu.wifi;

export namespace wifi
{
void init(char const* ap_ssid, char const* ap_password, int stream_port) noexcept;
[[nodiscard]] bool configure_station(::std::span<::std::uint8_t const> network, ::std::span<::std::uint8_t const> key) noexcept;
[[nodiscard]] ::std::uint32_t station_ip() noexcept;
} // namespace wifi

module : private;

namespace
{
constexpr auto tag = "wifi";

ESP_EVENT_DEFINE_BASE(IMU_CONFIG);
::std::atomic<::std::uint32_t> current_station_ip{};
int configured_stream_port = 0;

void station_event(void*, esp_event_base_t base, ::std::int32_t id, void* data) noexcept
{
	if (base == IMU_CONFIG)
	{
		current_station_ip.store(0, ::std::memory_order_release);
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
	if (base == IP_EVENT)
	{
		auto const* event = static_cast<ip_event_got_ip_t const*>(data);
		current_station_ip.store(event->ip_info.ip.addr, ::std::memory_order_release);
		ESP_LOGI(tag, "STA connected; IMU stream at " IPSTR ":%d", IP2STR(&event->ip_info.ip), configured_stream_port);
		return;
	}
	if (id == WIFI_EVENT_STA_DISCONNECTED)
	{
		auto const* event = static_cast<wifi_event_sta_disconnected_t const*>(data);
		current_station_ip.store(0, ::std::memory_order_release);
		ESP_LOGW(tag, "STA disconnected (reason %u); reconnecting", static_cast<unsigned>(event->reason));
	}
	ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
}
} // namespace

void ::wifi::init(char const* ap_ssid, char const* ap_password, int stream_port) noexcept
{
	configured_stream_port = stream_port;

	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	ESP_ERROR_CHECK(esp_netif_create_default_wifi_sta() ? ESP_OK : ESP_FAIL);
	auto* netif = esp_netif_create_default_wifi_ap();
	ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);

	wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

	ESP_ERROR_CHECK(esp_event_handler_register(IMU_CONFIG, 0, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_START, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, station_event, nullptr));

	wifi_config_t config{};
	::std::memcpy(config.ap.ssid, ap_ssid, ::std::strlen(ap_ssid));
	config.ap.ssid_len = ::std::strlen(ap_ssid);
	::std::memcpy(config.ap.password, ap_password, ::std::strlen(ap_password));
	config.ap.channel = 1;
	config.ap.max_connection = 1;
	config.ap.authmode = WIFI_AUTH_WPA2_PSK;
	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
	ESP_ERROR_CHECK(esp_wifi_start());

	esp_netif_ip_info_t ip{};
	ESP_ERROR_CHECK(esp_netif_get_ip_info(netif, &ip));
	ESP_LOGI(tag, "Connect to %s; IMU stream at " IPSTR ":%d", ap_ssid, IP2STR(&ip.ip), stream_port);
}

bool ::wifi::configure_station(::std::span<::std::uint8_t const> network, ::std::span<::std::uint8_t const> key) noexcept
{
	wifi_config_t config{};
	::std::memcpy(config.sta.ssid, network.data(), network.size());
	::std::memcpy(config.sta.password, key.data(), key.size());
	config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	current_station_ip.store(0, ::std::memory_order_release);
	return esp_event_post(IMU_CONFIG, 0, &config, sizeof(config), 0) == ESP_OK;
}

auto ::wifi::station_ip() noexcept -> ::std::uint32_t
{
	return current_station_ip.load(::std::memory_order_acquire);
}
