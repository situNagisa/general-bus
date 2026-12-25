module;

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ranges>
#include <span>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/ignore_all_values.hpp>

#include <nagisa/concurrency/incite_on.h>
#include <nagisa/concurrency/schedulers/trigger.h>

#include "esp_err.h"
#include "esp_random.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs_mbuf.h"
#include "os/os_mbuf.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "send_stats.h"

extern "C" void ble_store_config_init(void);

export module asr_bt;

export struct bt_port
{
	bool (*configure)(::std::span<::std::uint8_t const>, ::std::span<::std::uint8_t const>);
	::std::uint32_t (*address)();

	struct mux_lock
	{
		::portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

		void lock() noexcept { portENTER_CRITICAL(&_mux); }
		void unlock() noexcept { portEXIT_CRITICAL(&_mux); }
	};

	struct sync_waiter
	{
		void* context = nullptr;
		void (*complete)(void*, int) noexcept = nullptr;
	};

	// Low 16 bits: subscribed connection handle, or BLE_HS_CONN_HANDLE_NONE.
	// High 16 bits: generation, bumped whenever that snapshot changes.
	::std::atomic<::std::uint32_t> _link{ static_cast<::std::uint32_t>(BLE_HS_CONN_HANDLE_NONE) };
	::nagisa::concurrency::basic_trigger<mux_lock, ::ble_gap_event const*> _gap{};
	::std::uint16_t _value_handle = 0;
	::std::uint16_t _connection = BLE_HS_CONN_HANDLE_NONE;
	::std::uint16_t _generation = 0;
	::std::uint32_t _stats_link = 0;
	::asr::send_stats _stats{};

	[[nodiscard]] auto _on_sync() noexcept
	{
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[this](auto& context) noexcept {
				if (auto const result = _start(); result != 0) {
					::stdexec::set_error(::std::move(context.receiver), result);
					return;
				}
				using receiver = ::std::remove_reference_t<decltype(context.receiver)>;
				auto& slot = ::std::get<0>(context.args);
				slot = sync_waiter{
					.context = &context.receiver,
					.complete = +[](void* that, int result) noexcept {
						if (result != 0) {
							::stdexec::set_error(::std::move(*static_cast<receiver*>(that)), result);
							return;
						}
						::stdexec::set_value(::std::move(*static_cast<receiver*>(that)));
					},
				};
				// 发布后另一核可能立即回调 _sync() 并销毁 operation state，之后不得再访问 context
				_sync_pending.store(&slot, ::std::memory_order_release);
				nimble_port_freertos_init(&bt_port::_host_task);
			},
			sync_waiter{});
	}

	// Borrowed pointers only; the item is consumed synchronously inside _gap.run().
	[[nodiscard]] auto _gap_events() noexcept
	{
		constexpr auto ignore = ::stdexec::then([](auto&&...) noexcept{});

		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(
				ignore
				| ::stdexec::continues_on(_gap.get_scheduler())
			);
	}

	[[nodiscard]] auto serve() noexcept
	{
		return _on_sync()
			| ::stdexec::let_value([this]() noexcept {
				return ::stdexec::just([this]() noexcept { _advertise(); })
					| ::nagisa::concurrency::incite_on(_gap.get_scheduler());
			})
			| ::stdexec::let_value([this](::ble_gap_event const* event) noexcept {
				_handle(*event);
				return _gap_events()
					| ::exec::transform_each(::stdexec::then([this](::ble_gap_event const* next) noexcept {
						_handle(*next);
					}))
					| ::exec::ignore_all_values();
			});
	}

	[[nodiscard]] auto ready() const noexcept -> bool;

	[[nodiscard]] auto send(::std::uint32_t index, ::std::span<::std::byte const> pcm) noexcept
	{
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[this, index, pcm](auto& context) noexcept {
				auto const state = _link.load(::std::memory_order_acquire);
				if (state != _stats_link) {
					_stats_link = state;
					_stats = {};
				}
				auto remaining = pcm;
				auto const before = esp_timer_get_time();
				auto const result = _submit(state, index, remaining);
				_stats.record("BLE", before, pcm.size() - remaining.size(), result);
				if (result != 0) {
					::stdexec::set_error(::std::move(context.receiver), result);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver));
			});
	}

	inline static ::std::atomic<sync_waiter*> _sync_pending{ nullptr };

	int _start() noexcept;
	static int _resolve_address() noexcept;
	void _handle(ble_gap_event const& event) noexcept;
	void _publish(bool subscribed) noexcept;
	void _advertise() noexcept;
	int _submit(::std::uint32_t state, ::std::uint32_t index, ::std::span<::std::byte const>& pcm) const noexcept;
	static int _on_gap(ble_gap_event* event, void* arg) noexcept;
	static void _sync() noexcept;
	static void _host_task(void*) noexcept;
};

module : private;

namespace
{
constexpr auto tag = "hello-asr";
constexpr auto name = "gbus-hello-asr";
const ble_uuid128_t service_uuid = BLE_UUID128_INIT(
	0x01, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x03, 0x00, 0x75, 0x67);
const ble_uuid128_t audio_uuid = BLE_UUID128_INIT(
	0x02, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x03, 0x00, 0x75, 0x67);
const ble_uuid128_t wifi_uuid = BLE_UUID128_INIT(
	0x03, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
	0x88, 0x4c, 0xc1, 0x48, 0x03, 0x00, 0x75, 0x67);
::std::uint8_t own_address_type;
ble_gatt_chr_def characteristics[3]{};
ble_gatt_svc_def services[2]{};

void check(int result)
{
	if (result != 0) {
		ESP_LOGE(tag, "NimBLE error: %d", result);
		::std::abort();
	}
}

int wifi_access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt* ctx, void* arg)
{
	auto& port = *static_cast<bt_port*>(arg);
	if (ctx->op == BLE_GATT_ACCESS_OP_READ_CHR) {
		auto ip = port.address();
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
	if (n == 0 || n > 32 || size < 1 + n + 8 || size > 1 + n + 63 || ::std::memchr(packet + 1, 0, size - 1))
		return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
	auto payload = ::std::span{ packet + 1, static_cast<::std::size_t>(size - 1) };
	return port.configure(payload.first(n), payload.subspan(n)) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

int access(::std::uint16_t, ::std::uint16_t, ble_gatt_access_ctxt*, void*)
{
	return BLE_ATT_ERR_READ_NOT_PERMITTED;
}
}

auto bt_port::ready() const noexcept -> bool
{
	return static_cast<::std::uint16_t>(_link.load(::std::memory_order_acquire))
		!= BLE_HS_CONN_HANDLE_NONE;
}

int bt_port::_start() noexcept
{
	if (auto const result = nimble_port_init(); result != ESP_OK) {
		return static_cast<int>(result);
	}
	ble_svc_gap_init();
	ble_svc_gatt_init();
	if (auto const result = ble_svc_gap_device_name_set(name); result != 0) {
		return result;
	}
	characteristics[0].uuid = &audio_uuid.u;
	characteristics[0].access_cb = access;
	characteristics[0].flags = BLE_GATT_CHR_F_NOTIFY;
	characteristics[0].val_handle = &_value_handle;
	characteristics[1].uuid = &wifi_uuid.u;
	characteristics[1].access_cb = wifi_access;
	characteristics[1].arg = this;
	characteristics[1].flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN
		| BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN;
	services[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
	services[0].uuid = &service_uuid.u;
	services[0].characteristics = characteristics;
	if (auto const result = ble_gatts_count_cfg(services); result != 0) {
		return result;
	}
	if (auto const result = ble_gatts_add_svcs(services); result != 0) {
		return result;
	}
	ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
	ble_hs_cfg.sm_mitm = 1;
	ble_hs_cfg.sm_sc = 1;
	ble_hs_cfg.sm_sc_only = 1;
	ble_hs_cfg.sm_bonding = 1;
	ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ble_store_config_init();
	ble_hs_cfg.sync_cb = &bt_port::_sync;
	return 0;
}

void bt_port::_handle(ble_gap_event const& event) noexcept
{
	switch (event.type)
	{
	case BLE_GAP_EVENT_CONNECT:
		if (event.connect.status != 0) {
			_connection = BLE_HS_CONN_HANDLE_NONE;
			_publish(false);
			_advertise();
			break;
		}
		_connection = event.connect.conn_handle;
		_publish(false);
		{
			ble_gap_upd_params params{};
			params.itvl_min = 12;
			params.itvl_max = 24;
			params.supervision_timeout = 400;
			ble_gap_update_params(_connection, &params);
		}
		ESP_LOGI(tag, "Computer connected");
		break;
	case BLE_GAP_EVENT_DISCONNECT:
		_connection = BLE_HS_CONN_HANDLE_NONE;
		_publish(false);
		ESP_LOGI(tag, "Computer disconnected");
		_advertise();
		break;
	case BLE_GAP_EVENT_PASSKEY_ACTION:
		if (event.passkey.params.action == BLE_SM_IOACT_DISP) {
			ble_sm_io io{};
			io.action = BLE_SM_IOACT_DISP;
			io.passkey = esp_random() % 1000000;
			auto const result = ble_sm_inject_io(event.passkey.conn_handle, &io);
			if (result == 0)
				ESP_LOGI(tag, "Bluetooth pairing PIN: %06u", static_cast<unsigned>(io.passkey));
			else if (result == BLE_HS_EALREADY)
				ESP_LOGI(tag, "Pairing input already accepted; keep the previous PIN");
			else
				ESP_LOGW(tag, "Pairing input rejected: %d", result);
		}
		break;
	case BLE_GAP_EVENT_PAIRING_COMPLETE:
		ESP_LOGI(tag, "Pairing complete: status=%d", event.pairing_complete.status);
		break;
	case BLE_GAP_EVENT_MTU:
		ESP_LOGI(tag, "ATT MTU: %u", static_cast<unsigned>(event.mtu.value));
		break;
	case BLE_GAP_EVENT_SUBSCRIBE:
		if (event.subscribe.conn_handle != _connection
			|| event.subscribe.attr_handle != _value_handle) {
			break;
		}
		_publish(event.subscribe.cur_notify != 0);
		break;
	case BLE_GAP_EVENT_ADV_COMPLETE:
		_advertise();
		break;
	default:
		break;
	}
}

void bt_port::_publish(bool subscribed) noexcept
{
	++_generation;
	auto const handle = subscribed
		? _connection
		: static_cast<::std::uint16_t>(BLE_HS_CONN_HANDLE_NONE);
	_link.store((static_cast<::std::uint32_t>(_generation) << 16) | handle,
				::std::memory_order_release);
}

void bt_port::_advertise() noexcept
{
	ble_hs_adv_fields fields{};
	fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	fields.uuids128 = &service_uuid;
	fields.num_uuids128 = 1;
	fields.uuids128_is_complete = 1;
	check(ble_gap_adv_set_fields(&fields));
	ble_hs_adv_fields response{};
	response.name = reinterpret_cast<const ::std::uint8_t*>(name);
	response.name_len = ::std::strlen(name);
	response.name_is_complete = 1;
	check(ble_gap_adv_rsp_set_fields(&response));
	ble_gap_adv_params params{};
	params.conn_mode = BLE_GAP_CONN_MODE_UND;
	params.disc_mode = BLE_GAP_DISC_MODE_GEN;
	check(ble_gap_adv_start(own_address_type, nullptr, BLE_HS_FOREVER,
							&params, &bt_port::_on_gap, this));
	ESP_LOGI(tag, "Advertising as %s", name);
}

int bt_port::_submit(::std::uint32_t state, ::std::uint32_t index, ::std::span<::std::byte const>& pcm) const noexcept
{
	auto const connection = static_cast<::std::uint16_t>(state);
	if (connection == BLE_HS_CONN_HANDLE_NONE) {
		return BLE_HS_ENOTCONN;
	}
	if ((pcm.size() & 1u) != 0) {
		return BLE_HS_EINVAL;
	}
	while (!pcm.empty()) {
		auto const mtu = ::ble_att_mtu(connection);
		if (mtu < 9) {
			return BLE_HS_ENOTCONN;
		}
		auto const room = (static_cast<::std::size_t>(mtu) - 3 - 4) & ~::std::size_t{ 1 };
		auto const chunk = ::std::min(room, pcm.size());
		auto little_index = index;
		if constexpr (::std::endian::native != ::std::endian::little) {
			little_index = ::std::byteswap(little_index);
		}
		auto* buffer = ::ble_hs_mbuf_from_flat(&little_index,
			static_cast<::std::uint16_t>(sizeof little_index));
		if (buffer == nullptr) {
			return BLE_HS_ENOMEM;
		}
		if (::os_mbuf_append(buffer, pcm.data(), static_cast<::std::uint16_t>(chunk)) != 0) {
			::os_mbuf_free_chain(buffer);
			return BLE_HS_ENOMEM;
		}
		// Do not steer the rest of the frame at a handle from an older snapshot.
		if (_link.load(::std::memory_order_acquire) != state) {
			::os_mbuf_free_chain(buffer);
			return BLE_HS_ENOTCONN;
		}
		// NimBLE consumes buffer regardless of the result; ownership stops here.
		auto const result = ::ble_gatts_notify_custom(connection, _value_handle, buffer);
		if (result != 0) {
			return result;
		}
		pcm = pcm.subspan(chunk);
		index += static_cast<::std::uint32_t>(chunk / 2);
	}
	return 0;
}

int bt_port::_on_gap(ble_gap_event* event, void* arg) noexcept
{
	auto& self = *static_cast<bt_port*>(arg);
	if (event->type != BLE_GAP_EVENT_NOTIFY_TX) {
		self._gap.run(static_cast<::ble_gap_event const*>(event));
	}
	return 0;
}

int bt_port::_resolve_address() noexcept
{
	if (auto const result = ble_hs_util_ensure_addr(0); result != 0) {
		return result;
	}
	return ble_hs_id_infer_auto(0, &own_address_type);
}

void bt_port::_sync() noexcept
{
	if (auto* pending = _sync_pending.exchange(nullptr, ::std::memory_order_acquire)) {
		pending->complete(pending->context, _resolve_address());
	}
}

void bt_port::_host_task(void*) noexcept
{
	nimble_port_run();
	nimble_port_freertos_deinit();
}
