module;

#include <atomic>
#include <bit>
#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

#include <esp/txrx.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "os/os_mbuf.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

extern "C" void ble_store_config_init(void);

export module imu.bt;

namespace bt::detail
{
template <class T>
constexpr auto to_le(T value) noexcept -> T
{
	if constexpr (::std::endian::native != ::std::endian::little)
		value = ::std::byteswap(value);
	return value;
}

template <class Rcvr>
struct ref_rcvr
{
	using receiver_concept = ::stdexec::receiver_t;

	Rcvr* _rcvr;

	template <class... Args>
	void set_value(Args&&... args) && noexcept
	{
		::stdexec::set_value(::std::move(*_rcvr), ::std::forward<Args>(args)...);
	}

	template <class Err>
	void set_error(Err&& err) && noexcept
	{
		::stdexec::set_error(::std::move(*_rcvr), ::std::forward<Err>(err));
	}

	void set_stopped() && noexcept
	{
		::stdexec::set_stopped(::std::move(*_rcvr));
	}

	[[nodiscard]] constexpr auto get_env() const noexcept -> decltype(::stdexec::get_env(*_rcvr))
	{
		return ::stdexec::get_env(*_rcvr);
	}
};

template <class InnerSndr>
struct append_seq_sender
{
	using sender_concept = ::stdexec::sender_t;

	InnerSndr _inner;
	::std::uint32_t* _index;
	::os_mbuf* _buf;

	[[nodiscard]] constexpr auto get_env() const noexcept -> decltype(::stdexec::get_env(_inner))
	{
		return ::stdexec::get_env(_inner);
	}

	template <class Self, class... Env>
	static consteval auto get_completion_signatures()
	{
		return ::stdexec::get_completion_signatures<::std::remove_cvref_t<InnerSndr>, Env...>();
	}

	template <class Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;
		using inner_op_t = ::stdexec::connect_result_t<InnerSndr, ref_rcvr<Rcvr>>;

		::std::uint32_t* _index;
		::os_mbuf* _buf;
		Rcvr _rcvr;
		inner_op_t _inner_op;

		constexpr op_state(InnerSndr&& inner, ::std::uint32_t* index, ::os_mbuf* buf, Rcvr&& rcvr) noexcept
			: _index{ index }
			, _buf{ buf }
			, _rcvr{ ::std::move(rcvr) }
			, _inner_op{ ::stdexec::connect(::std::move(inner), ref_rcvr<Rcvr>{ &_rcvr }) }
		{}

		op_state(op_state const&) = delete;
		op_state& operator=(op_state const&) = delete;
		op_state(op_state&&) = delete;
		op_state& operator=(op_state&&) = delete;

		void start() & noexcept
		{
			++(*_index);
			auto const index_le = to_le(*_index);
			if (::os_mbuf_append(_buf, &index_le, sizeof(index_le)) != 0)
			{
				::os_mbuf_free_chain(_buf);
				::stdexec::set_error(::std::move(_rcvr), ENOMEM);
				return;
			}
			::stdexec::start(_inner_op);
		}
	};

	template <class Self, ::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(this Self&& self, Rcvr&& rcvr) noexcept
		-> op_state<::std::remove_cvref_t<Rcvr>>
	{
		return op_state<::std::remove_cvref_t<Rcvr>>{
			InnerSndr(::std::forward_like<Self>(self._inner)),
			self._index,
			self._buf,
			::std::forward<Rcvr>(rcvr)
		};
	}
};

struct append_seq_fn
{
	::std::uint32_t* _index;
	::os_mbuf* _buf;

	template <class InnerSndr>
	[[nodiscard]] constexpr auto operator()(InnerSndr&& inner) const noexcept
		-> append_seq_sender<::std::remove_cvref_t<InnerSndr>>
	{
		return append_seq_sender<::std::remove_cvref_t<InnerSndr>>{
			::std::forward<InnerSndr>(inner),
			_index,
			_buf
		};
	}
};
} // namespace bt::detail

export namespace bt
{
void init(char const* name) noexcept;
void add_services(ble_gatt_svc_def const* svcs) noexcept;
void start(ble_uuid128_t const* adv_service_uuid, ::std::uint16_t const* notify_val_handle) noexcept;

[[nodiscard]] bool subscribed() noexcept;
[[nodiscard]] int notify(::os_mbuf* buf) noexcept;
}

export struct bt_port
{
	static constexpr auto attrs = ::stdexec::env{
		::stdexec::prop{ ::gbus::esp::txrx::get_intact, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_ordered, ::std::false_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_localized, ::std::integral_constant<::std::size_t, 1>{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_gapless, ::std::false_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_authentic, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_unique, ::std::true_type{} },
	};

	using attrs_t = ::std::remove_cvref_t<decltype(attrs)>;

	struct send_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(int)>;

		::os_mbuf* _buf;

		[[nodiscard]] constexpr auto get_env() const noexcept -> attrs_t
		{
			return attrs;
		}

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::os_mbuf* _buf;
			Rcvr _rcvr;

			void start() & noexcept
			{
				if (auto const result = ::bt::notify(_buf); result != 0)
				{
					::stdexec::set_error(::std::move(_rcvr), result);
					return;
				}
				::stdexec::set_value(::std::move(_rcvr));
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			using env_t = ::stdexec::env_of_t<Rcvr const&>;
			::gbus::esp::txrx::check_requirements<attrs_t, env_t>();
			return op_state<::std::remove_cvref_t<Rcvr>>{ _buf, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto send(::os_mbuf* buf) const noexcept -> send_sender
	{
		assert(buf != nullptr);
		return send_sender{ buf };
	}
};

export struct ordered_bt_port
{
	bt_port _port{};
	::std::uint32_t _index = 0;

	template <class = void>
	[[nodiscard]] auto send(::os_mbuf* buf) noexcept
	{
		assert(buf != nullptr);
		return _port.send(buf)
			| ::gbus::esp::txrx::lazy_provide(
				::gbus::esp::txrx::get_ordered,
				::std::true_type{},
				::stdexec::prop{ ::gbus::esp::txrx::require_intact, ::std::true_type{} },
				bt::detail::append_seq_fn{ &_index, buf });
	}
};

module : private;

namespace
{
constexpr auto tag = "bt";

ble_uuid128_t const* adv_uuid = nullptr;
::std::uint16_t const* notify_handle = nullptr;
::std::uint8_t own_address_type = 0;
::std::uint16_t connection = BLE_HS_CONN_HANDLE_NONE;
::std::uint16_t generation = 0;
// Low 16 bits: subscribed connection handle, or BLE_HS_CONN_HANDLE_NONE.
// High 16 bits: generation, bumped whenever that snapshot changes.
::std::atomic<::std::uint32_t> link_state{ static_cast<::std::uint32_t>(BLE_HS_CONN_HANDLE_NONE) };

void check(int result) noexcept
{
	if (result != 0)
	{
		ESP_LOGE(tag, "NimBLE error: %d", result);
		::std::abort();
	}
}

void publish(bool is_subscribed) noexcept
{
	++generation;
	auto const handle = is_subscribed
		? connection
		: static_cast<::std::uint16_t>(BLE_HS_CONN_HANDLE_NONE);
	link_state.store((static_cast<::std::uint32_t>(generation) << 16) | handle,
		::std::memory_order_release);
}

int on_gap(ble_gap_event* event, void*) noexcept;

void advertise() noexcept
{
	auto const* device_name = ble_svc_gap_device_name();

	ble_hs_adv_fields fields{};
	fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	if (adv_uuid != nullptr)
	{
		fields.uuids128 = adv_uuid;
		fields.num_uuids128 = 1;
		fields.uuids128_is_complete = 1;
	}
	check(ble_gap_adv_set_fields(&fields));

	ble_hs_adv_fields response{};
	response.name = reinterpret_cast<::std::uint8_t const*>(device_name);
	response.name_len = static_cast<::std::uint8_t>(::std::strlen(device_name));
	response.name_is_complete = 1;
	check(ble_gap_adv_rsp_set_fields(&response));

	ble_gap_adv_params params{};
	params.conn_mode = BLE_GAP_CONN_MODE_UND;
	params.disc_mode = BLE_GAP_DISC_MODE_GEN;
	check(ble_gap_adv_start(own_address_type, nullptr, BLE_HS_FOREVER, &params, &on_gap, nullptr));
	ESP_LOGI(tag, "Advertising as %s", device_name);
}

int on_gap(ble_gap_event* event, void*) noexcept
{
	switch (event->type)
	{
	case BLE_GAP_EVENT_REPEAT_PAIRING:
	{
		ble_gap_conn_desc desc{};
		if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
			ble_store_util_delete_peer(&desc.peer_id_addr);
		ESP_LOGI(tag, "Cleared stale bond; retrying pairing");
		return BLE_GAP_REPEAT_PAIRING_RETRY;
	}
	case BLE_GAP_EVENT_CONNECT:
		if (event->connect.status != 0)
		{
			connection = BLE_HS_CONN_HANDLE_NONE;
			publish(false);
			advertise();
			break;
		}
		connection = event->connect.conn_handle;
		publish(false);
		{
			ble_gap_upd_params params{};
			params.itvl_min = 12;
			params.itvl_max = 24;
			params.supervision_timeout = 400;
			ble_gap_update_params(connection, &params);
		}
		ESP_LOGI(tag, "Connected");
		break;
	case BLE_GAP_EVENT_DISCONNECT:
		connection = BLE_HS_CONN_HANDLE_NONE;
		publish(false);
		ESP_LOGI(tag, "Disconnected (reason=%d)", event->disconnect.reason);
		advertise();
		break;
	case BLE_GAP_EVENT_ENC_CHANGE:
		ESP_LOGI(tag, "Encryption changed: status=%d", event->enc_change.status);
		break;
	case BLE_GAP_EVENT_PASSKEY_ACTION:
		if (event->passkey.params.action == BLE_SM_IOACT_DISP)
		{
			ble_sm_io io{};
			io.action = BLE_SM_IOACT_DISP;
			io.passkey = esp_random() % 1000000;
			auto const result = ble_sm_inject_io(event->passkey.conn_handle, &io);
			if (result == 0)
				ESP_LOGI(tag, "Bluetooth pairing PIN: %06u", static_cast<unsigned>(io.passkey));
			else if (result == BLE_HS_EALREADY)
				ESP_LOGI(tag, "Pairing input already accepted; keep the previous PIN");
			else
				ESP_LOGW(tag, "Pairing input rejected: %d", result);
		}
		break;
	case BLE_GAP_EVENT_PAIRING_COMPLETE:
		ESP_LOGI(tag, "Pairing complete: status=%d", event->pairing_complete.status);
		break;
	case BLE_GAP_EVENT_MTU:
		ESP_LOGI(tag, "ATT MTU: %u", static_cast<unsigned>(event->mtu.value));
		break;
	case BLE_GAP_EVENT_SUBSCRIBE:
		if (notify_handle != nullptr
			&& event->subscribe.conn_handle == connection
			&& event->subscribe.attr_handle == *notify_handle)
		{
			publish(event->subscribe.cur_notify != 0);
		}
		break;
	case BLE_GAP_EVENT_ADV_COMPLETE:
		advertise();
		break;
	default:
		break;
	}
	return 0;
}

void on_sync() noexcept
{
	check(ble_hs_util_ensure_addr(0));
	check(ble_hs_id_infer_auto(0, &own_address_type));
	advertise();
}

void host_task(void*) noexcept
{
	nimble_port_run();
	nimble_port_freertos_deinit();
}
}

void ::bt::init(char const* name) noexcept
{
	ESP_ERROR_CHECK(nimble_port_init());
	ble_svc_gap_init();
	ble_svc_gatt_init();
	check(ble_svc_gap_device_name_set(name));

	ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
	ble_hs_cfg.sm_mitm = 1;
	ble_hs_cfg.sm_sc = 1;
	ble_hs_cfg.sm_sc_only = 1;
	ble_hs_cfg.sm_bonding = 1;
	ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ble_store_config_init();
	ble_hs_cfg.sync_cb = on_sync;
}

void ::bt::add_services(ble_gatt_svc_def const* svcs) noexcept
{
	check(ble_gatts_count_cfg(svcs));
	check(ble_gatts_add_svcs(svcs));
}

void ::bt::start(ble_uuid128_t const* adv_service_uuid, ::std::uint16_t const* notify_val_handle) noexcept
{
	adv_uuid = adv_service_uuid;
	notify_handle = notify_val_handle;
	nimble_port_freertos_init(host_task);
}

bool ::bt::subscribed() noexcept
{
	return static_cast<::std::uint16_t>(link_state.load(::std::memory_order_acquire))
		!= BLE_HS_CONN_HANDLE_NONE;
}

int ::bt::notify(::os_mbuf* buf) noexcept
{
	assert(buf != nullptr);
	assert(notify_handle != nullptr);

	auto const state = link_state.load(::std::memory_order_acquire);
	auto const conn = static_cast<::std::uint16_t>(state);
	if (conn == BLE_HS_CONN_HANDLE_NONE)
	{
		::os_mbuf_free_chain(buf);
		return BLE_HS_ENOTCONN;
	}
	if (::ble_att_mtu(conn) < 3u + OS_MBUF_PKTLEN(buf))
	{
		::os_mbuf_free_chain(buf);
		return BLE_HS_EMSGSIZE;
	}
	if (link_state.load(::std::memory_order_acquire) != state)
	{
		::os_mbuf_free_chain(buf);
		return BLE_HS_ENOTCONN;
	}
	// NimBLE consumes buf regardless of the result; ownership stops here.
	return ::ble_gatts_notify_custom(conn, *notify_handle, buf);
}
