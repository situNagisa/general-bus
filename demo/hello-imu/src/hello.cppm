module;

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "lwip/err.h"
#include "lwip/tcp.h"
#include "nvs_flash.h"

#include <stdexec/execution.hpp>
#include <exec/repeat_until.hpp>

#include <esp/txrx.h>

#include <nagisa/concurrency/schedulers/freertos_run_loop.h>
#include <nagisa/concurrency/schedulers/trigger.h>

export module hello;
import imu.bt;
import imu.i2c;
import imu.jy901b;
import imu.port;
import imu.tcp;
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

constexpr auto wifi_header = make_wifi_header(poll_hz);

static_assert(payload_bytes == 32);
static_assert([]() consteval {
	auto const header = make_wifi_header(50);
	return header[0] == ::std::byte{ 'I' }
		&& header[4] == ::std::byte{ 50 }
		&& header[8] == ::std::byte{ 12 }
		&& header[10] == ::std::byte{ 16 };
}());

int notify_access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt*, void*) noexcept
{
	return BLE_ATT_ERR_READ_NOT_PERMITTED;
}

int wifi_access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt* ctx, void*) noexcept
{
	if (ctx->op == BLE_GATT_ACCESS_OP_READ_CHR)
	{
		auto const ip = ::wifi::station_ip();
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
	return ::wifi::configure_station(payload.first(n), payload.subspan(n)) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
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

// ==================== 零堆白盒异步原语 ====================

struct mux_lock
{
	portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

	void lock() noexcept { portENTER_CRITICAL(&_mux); }
	void unlock() noexcept { portEXIT_CRITICAL(&_mux); }
};

// 单等待者一次性异步定时器（替代阻塞 vTaskDelay）。
struct oneshot_timer
{
	::esp_timer_handle_t _handle = nullptr;
	void* _waiter = nullptr;
	void (*_complete)(void*) noexcept = nullptr;

	oneshot_timer() noexcept
	{
		esp_timer_create_args_t args{};
		args.callback = &oneshot_timer::on_fire;
		args.arg = this;
		args.dispatch_method = ESP_TIMER_TASK;
		args.name = "imu-oneshot";
		ESP_ERROR_CHECK(::esp_timer_create(&args, &_handle));
	}

	oneshot_timer(oneshot_timer const&) = delete;
	oneshot_timer& operator=(oneshot_timer const&) = delete;

	~oneshot_timer() noexcept
	{
		if (_handle != nullptr)
		{
			(void)::esp_timer_stop(_handle);
			(void)::esp_timer_delete(_handle);
		}
	}

	static void on_fire(void* arg) noexcept
	{
		auto& self = *static_cast<oneshot_timer*>(arg);
		auto* waiter = ::std::exchange(self._waiter, nullptr);
		auto complete = ::std::exchange(self._complete, nullptr);
		if (waiter != nullptr && complete != nullptr)
			complete(waiter);
	}

	struct wait_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<::stdexec::set_value_t()>;

		oneshot_timer* _timer;
		::std::uint64_t _us;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			oneshot_timer* _timer;
			::std::uint64_t _us;
			Rcvr _rcvr;

			static void on_done(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_value(::std::move(self._rcvr));
			}

			void start() & noexcept
			{
				if (_us == 0)
				{
					::stdexec::set_value(::std::move(_rcvr));
					return;
				}
				_timer->_waiter = this;
				_timer->_complete = &op_state::on_done;
				ESP_ERROR_CHECK(::esp_timer_start_once(_timer->_handle, _us));
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _timer, _us, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto after_us(::std::uint64_t us) noexcept -> wait_sender
	{
		return wait_sender{ this, us };
	}
};

// 基于 nagisa::concurrency::basic_trigger + esp_timer 的周期采样节拍器。
struct periodic_ticker
{
	::nagisa::concurrency::basic_trigger<mux_lock> _trigger{};
	::esp_timer_handle_t _handle = nullptr;

	explicit periodic_ticker(::std::uint64_t period_us) noexcept
	{
		esp_timer_create_args_t args{};
		args.callback = &periodic_ticker::on_tick;
		args.arg = this;
		args.dispatch_method = ESP_TIMER_TASK;
		args.name = "imu-tick";
		ESP_ERROR_CHECK(::esp_timer_create(&args, &_handle));
		ESP_ERROR_CHECK(::esp_timer_start_periodic(_handle, period_us));
	}

	periodic_ticker(periodic_ticker const&) = delete;
	periodic_ticker& operator=(periodic_ticker const&) = delete;

	~periodic_ticker() noexcept
	{
		if (_handle != nullptr)
		{
			(void)::esp_timer_stop(_handle);
			(void)::esp_timer_delete(_handle);
		}
	}

	static void on_tick(void* arg) noexcept
	{
		static_cast<periodic_ticker*>(arg)->_trigger.run_one();
	}

	[[nodiscard]] constexpr auto next() noexcept
	{
		return _trigger.get_scheduler().schedule();
	}
};

// 单线程（仅在 run_loop 上访问）固定容量环形缓冲，满时覆盖最旧帧以解耦采集与发送。
template <::std::size_t Capacity = 8>
struct frame_channel
{
	::std::array<frame_t, Capacity> _buf{};
	::std::size_t _head = 0;
	::std::size_t _count = 0;
	frame_t* _waiter_out = nullptr;
	void* _waiter = nullptr;
	void (*_complete)(void*) noexcept = nullptr;

	void push(frame_t const& frame) noexcept
	{
		if (_waiter != nullptr)
		{
			*_waiter_out = frame;
			_waiter_out = nullptr;
			auto* waiter = ::std::exchange(_waiter, nullptr);
			auto complete = ::std::exchange(_complete, nullptr);
			complete(waiter);
			return;
		}
		if (_count == Capacity)
		{
			_head = (_head + 1) % Capacity;
			--_count;
		}
		_buf[(_head + _count) % Capacity] = frame;
		++_count;
	}

	struct pop_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<::stdexec::set_value_t()>;

		frame_channel* _chan;
		frame_t* _out;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			frame_channel* _chan;
			frame_t* _out;
			Rcvr _rcvr;

			static void on_done(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_value(::std::move(self._rcvr));
			}

			void start() & noexcept
			{
				if (_chan->_count > 0)
				{
					*_out = _chan->_buf[_chan->_head];
					_chan->_head = (_chan->_head + 1) % Capacity;
					--_chan->_count;
					::stdexec::set_value(::std::move(_rcvr));
					return;
				}
				_chan->_waiter_out = _out;
				_chan->_waiter = this;
				_chan->_complete = &op_state::on_done;
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _chan, _out, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto pop(frame_t& out) noexcept -> pop_sender
	{
		return pop_sender{ this, &out };
	}
};

struct fatal_receiver
{
	using receiver_concept = ::stdexec::receiver_t;

	void set_value(auto&&...) && noexcept
	{
		ESP_LOGE(tag, "Top-level pipeline unexpectedly exited");
		::std::abort();
	}

	void set_error(auto&&) && noexcept
	{
		ESP_LOGE(tag, "Top-level pipeline failed");
		::std::abort();
	}

	void set_stopped() && noexcept
	{
		ESP_LOGE(tag, "Top-level pipeline stopped");
		::std::abort();
	}

	[[nodiscard]] constexpr auto get_env() const noexcept -> ::stdexec::env<>
	{
		return {};
	}
};
} // namespace

export void run_hello()
{
	init_nvs();
	::wifi::init(ssid, password, port);

	::bt::init(ssid);
	::bt::add_services(ble_services);
	::bt::start(&ble_service_uuid, &ble_imu_handle);

	// i2c_master_dev_observer::execute completes from ESP-IDF's I2C ISR (i2c_master.c:848).
	::nagisa::concurrency::freertos_isr_run_loop<0> loop{};
	auto const sched = loop.get_scheduler();

	auto [i2c_bus, i2c_device] = init_i2c();
	::jy901b::sensor imu{ i2c_device };

	oneshot_timer timer{};
	periodic_ticker ticker{ 1'000'000ULL / poll_hz };
	frame_channel<8> channel{};
	frame_t rx_frame{};
	frame_t tx_frame{};

	::tcp::session active_tcp{};
	::tcp::session staging_tcp{};
	route_port route{ tcp_port{ active_tcp }, span_bt_port{} };

	// 1. 控制面：在 lwIP tcpip_thread 上异步监听、接管连接并发送连接头，完成后切换至 active_tcp。
	auto accept_pipeline =
		::tcp::listen(static_cast<::std::uint16_t>(port))
		| ::stdexec::let_value([&](::tcp_pcb* listen_pcb) noexcept
		{
			ESP_LOGI(tag, "TCP Raw 监听端口 %d", port);
			return ::exec::repeat(
				::tcp::listener_observer{ listen_pcb }.accept()
				| ::stdexec::let_value([&](::tcp_pcb* new_pcb) noexcept
				{
					staging_tcp.adopt_on_tcpip(new_pcb);
					return staging_tcp.write_on_tcpip(wifi_header)
						| ::stdexec::then([&]() noexcept
						{
							active_tcp.adopt_on_tcpip(staging_tcp.release_on_tcpip());
							ESP_LOGI(tag, "TCP 客户端已连接");
						})
						| ::stdexec::upon_error([&](::err_t e) noexcept
						{
							staging_tcp.close_on_tcpip();
							ESP_LOGW(tag, "TCP 连接头发送失败: %d", static_cast<int>(e));
						});
				})
				| ::stdexec::upon_error([](::err_t e) noexcept
				{
					ESP_LOGW(tag, "TCP accept 失败: %d", static_cast<int>(e));
				}));
		});

	// 2. 采集面：由 esp_timer 周期触发，异步 I2C 读取完成后写入环形缓冲，与发送解耦。
	auto wait_sensor = ::exec::repeat_until(
		::stdexec::just()
		| ::stdexec::let_value([&]() noexcept
		{
			auto const res = i2c_bus.probe(::jy901b::i2c_address, 10);
			bool const found = (res == ESP_OK);
			if (found)
				ESP_LOGI(tag, "Sensor connected");
			else
				ESP_LOGW(tag, "Sensor not responding: %s; retry in 1s", esp_err_to_name(res));
			return timer.after_us(found ? 0 : 1'000'000)
				| ::stdexec::then([found]() noexcept { return found; });
		})
		| ::stdexec::continues_on(sched));

	auto poll_until_lost = ::exec::repeat_until(
		ticker.next()
		| ::stdexec::continues_on(sched)
		| ::stdexec::let_value([&]() noexcept
		{
			auto const now = static_cast<::std::uint64_t>(esp_timer_get_time());
			::std::ranges::copy(to_le_bytes(now), rx_frame.begin());
			return imu.ax(::std::span{ rx_frame }.subspan(sizeof(::std::uint64_t)));
		})
		| ::stdexec::continues_on(sched)
		| ::stdexec::then([&]() noexcept -> bool
		{
			channel.push(rx_frame);
			return false;
		})
		| ::stdexec::let_error([&](auto err) noexcept
		{
			if constexpr (::std::same_as<::std::remove_cvref_t<decltype(err)>, esp_err_t>)
				ESP_LOGW(tag, "Read failed: %s; reconnecting", esp_err_to_name(err));
			else
				ESP_LOGW(tag, "Read failed; reconnecting");
			return timer.after_us(1'000'000)
				| ::stdexec::continues_on(sched)
				| ::stdexec::then([]() noexcept -> bool { return true; });
		}));

	auto sample_pipeline = ::stdexec::starts_on(
		sched,
		timer.after_us(500'000)
		| ::stdexec::continues_on(sched)
		| ::stdexec::let_value([wait_sensor, poll_until_lost]() noexcept
		{
			return ::exec::repeat(
				wait_sensor
				| ::stdexec::let_value([poll_until_lost]() noexcept
				{
					return poll_until_lost;
				}));
		}));

	// 3. 发送面：从环形缓冲取出帧，经 route_port 发送（显式 require_ordered 激活 BT 惰性序号）。
	auto send_pipeline = ::stdexec::starts_on(
		sched,
		::exec::repeat(
			channel.pop(tx_frame)
			| ::stdexec::let_value([&]() noexcept
			{
				return route.send(tx_frame)
					| ::stdexec::write_env(::stdexec::prop{ ::gbus::esp::txrx::require_ordered, ::std::true_type{} });
			})
			| ::stdexec::let_error([&](auto) noexcept
			{
				return active_tcp.close()
					| ::stdexec::upon_error([](auto) noexcept {});
			})
			| ::stdexec::continues_on(sched)));

	auto root_op = ::stdexec::connect(
		::stdexec::when_all(
			::std::move(accept_pipeline),
			::std::move(sample_pipeline),
			::std::move(send_pipeline)),
		fatal_receiver{});
	::stdexec::start(root_op);

	vTaskPrioritySet(nullptr, 5);
	loop.run();
}
