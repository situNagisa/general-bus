module;

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cerrno>
#include <concepts>
#include <coroutine>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <fcntl.h>
#include <optional>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>

#include "driver/i2c_master.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "host/ble_hs_mbuf.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#include <stdexec/execution.hpp>

#include <nagisa/concurrency/simple_task.h>

#include <nagisa/concurrency/schedulers/freertos_run_loop.h>

export module hello;
import imu.bt;
import imu.i2c;
import imu.jy901b;
import imu.port;
import imu.wifi;

namespace
{
constexpr auto tag = "hello-imu";
constexpr int port = 3333;
constexpr auto ssid = "gbus-hello-imu";
constexpr auto password = "gbus-demo-123";
constexpr ::std::uint32_t poll_hz = GBUS_JY901B_POLL_HZ;
static_assert(poll_hz >= 1 && poll_hz <= 200, "GBUS_JY901B_POLL_HZ must be in 1..200");

const ble_uuid128_t ble_service_uuid = BLE_UUID128_INIT(
	0x01, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x04, 0x00, 0x75, 0x67);
const ble_uuid128_t ble_imu_uuid = BLE_UUID128_INIT(
	0x02, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x04, 0x00, 0x75, 0x67);
const ble_uuid128_t ble_wifi_uuid = BLE_UUID128_INIT(
	0x03, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x04, 0x00, 0x75, 0x67);

::std::uint16_t ble_imu_handle = 0;

ESP_EVENT_DEFINE_BASE(IMU_CONFIG);
::std::atomic<::std::uint32_t> station_ip{};

constexpr ::std::size_t imu_raw_bytes = 24;
constexpr ::std::size_t payload_bytes = sizeof(::std::uint64_t) + imu_raw_bytes;
using frame_t = ::std::array<::std::byte, payload_bytes>;

template <class T>
constexpr auto to_le(T value) noexcept -> T
{
	if constexpr (::std::endian::native != ::std::endian::little)
		value = ::std::byteswap(value);
	return value;
}

template <class T>
constexpr auto to_le_bytes(T value) noexcept -> ::std::array<::std::byte, sizeof(T)>
{
	return ::std::bit_cast<::std::array<::std::byte, sizeof(T)>>(to_le(value));
}

constexpr auto make_wifi_header(::std::uint32_t hz) noexcept -> ::std::array<::std::byte, 12>
{
	::std::array<::std::byte, 12> header{
		::std::byte{ 'I' }, ::std::byte{ 'M' }, ::std::byte{ 'U' }, ::std::byte{ '1' },
	};
	auto next = ::std::ranges::copy(to_le_bytes(hz), header.begin() + 4).out;
	next = ::std::ranges::copy(to_le_bytes(::std::uint16_t{ 12 }), next).out;
	::std::ranges::copy(to_le_bytes(::std::uint16_t{ 16 }), next);
	return header;
}

static_assert(payload_bytes == 32);
static_assert([]() consteval {
	auto const header = make_wifi_header(50);
	return header[0] == ::std::byte{ 'I' }
		&& header[4] == ::std::byte{ 50 }
		&& header[8] == ::std::byte{ 12 }
		&& header[10] == ::std::byte{ 16 };
}());

bool configure_station(::std::span<::std::uint8_t const> network, ::std::span<::std::uint8_t const> key) noexcept
{
	wifi_config_t config{};
	::std::memcpy(config.sta.ssid, network.data(), network.size());
	::std::memcpy(config.sta.password, key.data(), key.size());
	config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
	station_ip.store(0);
	return esp_event_post(IMU_CONFIG, 0, &config, sizeof(config), 0) == ESP_OK;
}

int notify_access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt*, void*) noexcept
{
	return BLE_ATT_ERR_READ_NOT_PERMITTED;
}

int wifi_access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt* ctx, void*) noexcept
{
	if (ctx->op == BLE_GATT_ACCESS_OP_READ_CHR)
	{
		auto const ip = station_ip.load();
		return os_mbuf_append(ctx->om, &ip, sizeof(ip)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
	}
	if (ctx->op != BLE_GATT_ACCESS_OP_WRITE_CHR)
		return BLE_ATT_ERR_WRITE_NOT_PERMITTED;

	// One byte SSID length, followed by UTF-8 SSID and passphrase.
	::std::uint8_t packet[1 + 32 + 63];
	::std::uint16_t size = 0;
	if (ble_hs_mbuf_to_flat(ctx->om, packet, sizeof(packet), &size) != 0 || size < 10)
		return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
	auto const n = packet[0];
	if (n == 0 || n > 32 || size < 1 + n + 8 || size > 1 + n + 63 || ::std::memchr(packet + 1, 0, size - 1) != nullptr)
		return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
	auto const payload = ::std::span{ packet + 1, static_cast<::std::size_t>(size - 1) };
	return configure_station(payload.first(n), payload.subspan(n)) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

const ble_gatt_chr_def ble_characteristics[3]{
	{
		.uuid = &ble_imu_uuid.u,
		.access_cb = notify_access,
		.arg = nullptr,
		.descriptors = nullptr,
		.flags = BLE_GATT_CHR_F_NOTIFY,
		.min_key_size = 0,
		.val_handle = &ble_imu_handle,
		.cpfd = nullptr,
	},
	{
		.uuid = &ble_wifi_uuid.u,
		.access_cb = wifi_access,
		.arg = nullptr,
		.descriptors = nullptr,
		.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN
			| BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN,
		.min_key_size = 0,
		.val_handle = nullptr,
		.cpfd = nullptr,
	},
	{},
};

const ble_gatt_svc_def ble_services[2]{
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = &ble_service_uuid.u,
		.includes = nullptr,
		.characteristics = ble_characteristics,
	},
	{},
};

void station_event(void*, esp_event_base_t base, ::std::int32_t id, void* data)
{
	if (base == IMU_CONFIG)
	{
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
	if (base == IP_EVENT)
	{
		auto const* event = static_cast<ip_event_got_ip_t const*>(data);
		station_ip.store(event->ip_info.ip.addr);
		ESP_LOGI(tag, "STA connected; IMU stream at " IPSTR ":%d", IP2STR(&event->ip_info.ip), port);
		return;
	}
	if (id == WIFI_EVENT_STA_DISCONNECTED)
	{
		auto const* event = static_cast<wifi_event_sta_disconnected_t const*>(data);
		station_ip.store(0);
		ESP_LOGW(tag, "STA disconnected (reason %u); reconnecting", static_cast<unsigned>(event->reason));
	}
	ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
}

void init_nvs() noexcept
{
	auto result = nvs_flash_init();
	if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND)
	{
		ESP_ERROR_CHECK(nvs_flash_erase());
		result = nvs_flash_init();
	}
	ESP_ERROR_CHECK(result);
}

void launch(auto& loop, char const* name, ::UBaseType_t priority) noexcept
{
	ESP_ERROR_CHECK(xTaskCreate(+[](void* arg) noexcept
	{
		static_cast<::std::remove_reference_t<decltype(loop)>*>(arg)->run();
	}, name, 4096, &loop, priority, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

auto init_i2c() noexcept -> ::std::pair<i2c_master_bus, i2c_master_dev>
{
	::i2c_master_bus_handle_t bus_handle = nullptr;
	i2c_master_bus_config_t bus_config{};
	bus_config.i2c_port = -1;
	bus_config.sda_io_num = GPIO_NUM_9;
	bus_config.scl_io_num = GPIO_NUM_10;
	bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
	bus_config.glitch_ignore_cnt = 7;
	bus_config.trans_queue_depth = 4;
	bus_config.flags.enable_internal_pullup = true;
	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

	::i2c_master_dev_handle_t dev_handle = nullptr;
	i2c_device_config_t device_config{};
	device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
	device_config.device_address = ::jy901b::i2c_address;
	device_config.scl_speed_hz = 400000;
	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &device_config, &dev_handle));

	ESP_LOGI(tag, "WIT I2C: SDA=9 SCL=10 address=0x%02x speed=400kHz poll=%uHz",
		static_cast<unsigned>(::jy901b::i2c_address), static_cast<unsigned>(poll_hz));
	return { i2c_master_bus{ bus_handle }, i2c_master_dev{ dev_handle } };
}

void init_wifi() noexcept
{
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	ESP_ERROR_CHECK(esp_netif_create_default_wifi_sta() ? ESP_OK : ESP_FAIL);
	auto* netif = esp_netif_create_default_wifi_ap();
	ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);

	wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
	ESP_ERROR_CHECK(esp_wifi_init(&init));
	ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

	ESP_ERROR_CHECK(esp_event_handler_register(IMU_CONFIG, 0, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_START, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, station_event, nullptr));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, station_event, nullptr));

	wifi_config_t config{};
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
	ESP_LOGI(tag, "Connect to %s; IMU stream at " IPSTR ":%d", ssid, IP2STR(&ip.ip), port);
}

auto open_listener(int listen_port) noexcept -> ::wifi::listener
{
	int const fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	ESP_ERROR_CHECK(fd >= 0 ? ESP_OK : ESP_FAIL);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_port = htons(listen_port);
	address.sin_addr.s_addr = htonl(INADDR_ANY);
	ESP_ERROR_CHECK(bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 ? ESP_OK : ESP_FAIL);
	ESP_ERROR_CHECK(listen(fd, 1) == 0 ? ESP_OK : ESP_FAIL);
	ESP_ERROR_CHECK(fcntl(fd, F_SETFL, O_NONBLOCK) == 0 ? ESP_OK : ESP_FAIL);
	return ::wifi::listener{ fd };
}

// Xtensa backend in esp-clang does not implement LLVM musttail calls, so convert
// symmetric-transfer awaiters (returning coroutine_handle<>) to bool-returning ones.
template <class Awaiter>
struct xtensa_awaiter
{
	Awaiter _inner;

	bool await_ready() noexcept(noexcept(_inner.await_ready()))
	{
		return _inner.await_ready();
	}

	template <class Promise>
	bool await_suspend(::std::coroutine_handle<Promise> h) noexcept(noexcept(_inner.await_suspend(h)))
	{
		if constexpr (::std::convertible_to<decltype(_inner.await_suspend(h)), ::std::coroutine_handle<>>)
		{
			auto next = static_cast<::std::coroutine_handle<>>(_inner.await_suspend(h));
			if (next.address() == h.address())
				return false;
			if (next && next != ::std::noop_coroutine())
				next.resume();
			return true;
		}
		else if constexpr (::std::is_void_v<decltype(_inner.await_suspend(h))>)
		{
			_inner.await_suspend(h);
			return true;
		}
		else
		{
			return _inner.await_suspend(h);
		}
	}

	decltype(auto) await_resume() noexcept(noexcept(_inner.await_resume()))
	{
		return _inner.await_resume();
	}
};

using coro_base_promise = ::nagisa::concurrency::simple_task<void, false>::promise_type;

struct coro_promise : coro_base_promise
{
	using base_t = coro_base_promise;
	using base_t::base_t;

	auto get_return_object() noexcept
	{
		return ::nagisa::concurrency::basic_task<coro_promise, ::nagisa::concurrency::simple_awaitable>{
			::std::coroutine_handle<coro_promise>::from_promise(*this)
		};
	}

	auto final_suspend() const noexcept
	{
		using awaiter_t = decltype(base_t::final_suspend());
		return xtensa_awaiter<awaiter_t>{ base_t::final_suspend() };
	}

	auto await_transform(auto&& val) noexcept
	{
		using awaiter_t = decltype(::stdexec::as_awaitable(::std::forward<decltype(val)>(val), *this));
		return xtensa_awaiter<awaiter_t>{ ::stdexec::as_awaitable(::std::forward<decltype(val)>(val), *this) };
	}
};

using coro_task = ::nagisa::concurrency::basic_task<coro_promise, ::nagisa::concurrency::simple_awaitable>;

auto run_imu(
	auto sched,
	i2c_master_bus const& bus,
	::jy901b::sensor const& imu) noexcept
	-> coro_task
{
	co_await ::stdexec::schedule(sched);

	auto const wifi_header = make_wifi_header(poll_hz);
	auto listener = open_listener(port);
	::wifi::client client{};
	route_port route{};

	auto read_imu = [&]() noexcept
	{
		return ::stdexec::just(frame_t{})
			| ::stdexec::let_value([&](frame_t& frame) noexcept
			{
				auto const now = static_cast<::std::uint64_t>(esp_timer_get_time());
				::std::ranges::copy(to_le_bytes(now), frame.begin());
				return imu.ax(::std::span{ frame }.subspan(sizeof(::std::uint64_t)))
					| ::stdexec::continues_on(sched)
					| ::stdexec::then([&frame]() noexcept -> ::std::expected<frame_t, esp_err_t>
					{
						return frame;
					})
					| ::stdexec::upon_error([](auto&& err) noexcept -> ::std::expected<frame_t, esp_err_t>
					{
						if constexpr (::std::same_as<::std::remove_cvref_t<decltype(err)>, esp_err_t>)
							return ::std::unexpected(err);
						else
							return ::std::unexpected(ESP_FAIL);
					});
			});
	};

	auto acquire_tcp = [&]() noexcept
	{
		return ::stdexec::just()
			| ::stdexec::then([&]() noexcept
			{
				if (!client)
				{
					if (auto accepted = listener.accept(wifi_header); accepted.has_value())
					{
						client = ::std::move(*accepted);
						route._tcp.emplace(client);
					}
					else if (accepted.error() != EAGAIN && accepted.error() != EWOULDBLOCK)
						ESP_LOGW(tag, "accept failed: %d", accepted.error());
				}
			});
	};

	vTaskDelay(pdMS_TO_TICKS(500));

	for (;;)
	{
		for (;;)
		{
			auto const res = bus.probe(::jy901b::i2c_address);
			if (res == ESP_OK)
				break;
			ESP_LOGW(tag, "Sensor not responding: %s; retry in 1s", esp_err_to_name(res));
			vTaskDelay(pdMS_TO_TICKS(1000));
		}
		ESP_LOGI(tag, "Sensor connected");

		for (;;)
		{
			auto frame_res = co_await ::stdexec::when_all(read_imu(), acquire_tcp());
			if (!frame_res.has_value())
			{
				ESP_LOGW(tag, "Read failed: %s; reconnecting", esp_err_to_name(frame_res.error()));
				vTaskDelay(pdMS_TO_TICKS(1000));
				break;
			}

			auto const err = co_await (
				route.send(*frame_res)
				| ::stdexec::then([]() noexcept { return 0; })
				| ::stdexec::upon_error([](auto&& e) noexcept -> int
				{
					if constexpr (::std::same_as<::std::remove_cvref_t<decltype(e)>, int>)
						return e;
					else
						return EIO;
				}));
			if (err != 0)
			{
				route._tcp.reset();
				client.close();
			}

			vTaskDelay(::std::max<::TickType_t>(1, pdMS_TO_TICKS(1000 / poll_hz)));
		}
	}
}
} // namespace

export void run_hello()
{
	init_nvs();
	init_wifi();

	::bt::init(ssid);
	::bt::add_services(ble_services);
	::bt::start(&ble_service_uuid, &ble_imu_handle);

	// i2c_master_dev_observer::execute completes from ESP-IDF's I2C ISR (i2c_master.c:848).
	::nagisa::concurrency::freertos_isr_run_loop<0> loop{};
	launch(loop, "imu", 5);

	auto [i2c_bus, i2c_device] = init_i2c();
	::jy901b::sensor imu{ i2c_device };

	(void)::stdexec::sync_wait(run_imu(loop.get_scheduler(), i2c_bus, imu));
}
