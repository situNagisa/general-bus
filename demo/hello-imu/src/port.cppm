module;

#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/completion_signatures.hpp>

#include <esp/txrx.h>

#include "host/ble_hs_mbuf.h"
#include "lwip/err.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "os/os_mbuf.h"

export module imu.port;
import imu.bt;
import imu.tcp;
import imu.udp;

namespace port_detail
{
template <class AttrsA, class AttrsB>
struct route_attrs
{
	[[no_unique_address]] AttrsA _a{};
	[[no_unique_address]] AttrsB _b{};

	template <::gbus::esp::txrx::is_capability_query Q>
	[[nodiscard]] constexpr auto query(Q q) const noexcept
	{
		constexpr auto va = decltype(q(::std::declval<AttrsA const&>()))::value;
		constexpr auto vb = decltype(q(::std::declval<AttrsB const&>()))::value;
		return ::std::integral_constant<
			typename Q::value_type,
			::gbus::esp::txrx::intersect_capability_value<Q>(va, vb)>{};
	}

	template <::gbus::esp::txrx::is_capability_query Q, class Env>
	[[nodiscard]] constexpr auto query(Q q, Env const&) const noexcept
	{
		constexpr auto va = decltype(q(::std::declval<AttrsA const&>(), ::std::declval<Env const&>()))::value;
		constexpr auto vb = decltype(q(::std::declval<AttrsB const&>(), ::std::declval<Env const&>()))::value;
		return ::std::integral_constant<
			typename Q::value_type,
			::gbus::esp::txrx::intersect_capability_value<Q>(va, vb)>{};
	}
};

using ordered_bt_inner_sndr_t = decltype(::std::declval<ordered_bt_port&>().send(static_cast<::os_mbuf*>(nullptr)));
using ordered_bt_attrs_t = ::std::remove_cvref_t<decltype(::stdexec::get_env(::std::declval<ordered_bt_inner_sndr_t const&>()))>;
static_assert(::std::is_empty_v<ordered_bt_attrs_t> && ::std::is_default_constructible_v<ordered_bt_attrs_t>);
} // namespace port_detail

// 非拥有 lwIP Raw TCP 端口：直接借用固定地址 ::tcp::session，零拷贝写入并等待对端 ACK。
// 不私自注入长度头，保留原生 ::std::span<::std::byte const> 语义。
export struct tcp_port
{
	static constexpr auto attrs = ::stdexec::env{
		::stdexec::prop{ ::gbus::esp::txrx::get_intact, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_ordered, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_localized, ::std::integral_constant<::std::size_t, 1>{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_gapless, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_authentic, ::std::true_type{} },
		::stdexec::prop{ ::gbus::esp::txrx::get_unique, ::std::true_type{} },
	};

	using attrs_t = ::std::remove_cvref_t<decltype(attrs)>;

	struct send_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using inner_sndr_t = ::tcp::session::write_sender<false>;
		using completion_signatures = ::tcp::session::write_sender<false>::completion_signatures;

		::tcp::session* _session;
		::std::span<::std::byte const> _data;

		[[nodiscard]] constexpr auto get_env() const noexcept -> attrs_t
		{
			return attrs;
		}

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> ::stdexec::connect_result_t<inner_sndr_t, ::std::remove_cvref_t<Rcvr>>
		{
			using env_t = ::stdexec::env_of_t<Rcvr const&>;
			::gbus::esp::txrx::check_requirements<attrs_t, env_t>();
			return _session->write(_data).connect(::std::move(rcvr));
		}
	};

	::tcp::session* _session = nullptr;

	constexpr tcp_port() noexcept = default;

	explicit constexpr tcp_port(::tcp::session& session) noexcept
		: _session{ &session }
	{}

	[[nodiscard]] bool ready() const noexcept
	{
		return _session != nullptr && _session->ready();
	}

	[[nodiscard]] constexpr auto send(::std::span<::std::byte const> data) const noexcept -> send_sender
	{
		assert(_session != nullptr);
		assert(data.size() <= ::std::numeric_limits<::std::uint16_t>::max());
		return send_sender{ _session, data };
	}
};

// 非拥有 lwIP Raw UDP 端口：接管原生 ::pbuf* 所有权（无论成功失败均释放）。
export struct udp_port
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
		using inner_sndr_t = ::udp::pcb_observer::send_sender;
		using completion_signatures = ::udp::pcb_observer::send_sender::completion_signatures;

		::udp_pcb* _pcb;
		::pbuf* _buf;

		[[nodiscard]] constexpr auto get_env() const noexcept -> attrs_t
		{
			return attrs;
		}

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> ::stdexec::connect_result_t<inner_sndr_t, ::std::remove_cvref_t<Rcvr>>
		{
			using env_t = ::stdexec::env_of_t<Rcvr const&>;
			::gbus::esp::txrx::check_requirements<attrs_t, env_t>();
			return ::udp::pcb_observer{ _pcb }.send(_buf).connect(::std::move(rcvr));
		}
	};

	::udp_pcb* _pcb = nullptr;

	constexpr udp_port() noexcept = default;

	explicit constexpr udp_port(::udp_pcb* pcb) noexcept
		: _pcb{ pcb }
	{
		assert(_pcb != nullptr);
	}

	[[nodiscard]] constexpr auto send(::pbuf* buf) const noexcept -> send_sender
	{
		assert(_pcb != nullptr);
		assert(buf != nullptr);
		return send_sender{ _pcb, buf };
	}
};

// 将业务侧 ::std::span<::std::byte const> 适配到 NimBLE ordered_bt_port（无损转发 1 参/2 参惰性属性）。
export struct span_bt_port
{
	ordered_bt_port _port{};

	struct send_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using inner_sndr_t = port_detail::ordered_bt_inner_sndr_t;
		using attrs_t = port_detail::ordered_bt_attrs_t;

		ordered_bt_port* _port;
		::std::span<::std::byte const> _data;

		[[nodiscard]] constexpr auto get_env() const noexcept -> attrs_t
		{
			return attrs_t{};
		}

		template <class Self, class... Env>
		static consteval auto get_completion_signatures()
		{
			if constexpr (sizeof...(Env) == 0)
			{
				return ::stdexec::dependent_sender_error{};
			}
			else
			{
				return ::exec::concat_completion_signatures(
					::stdexec::get_completion_signatures<inner_sndr_t, Env...>(),
					::stdexec::completion_signatures<::stdexec::set_error_t(int)>{});
			}
		}

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;
			using inner_op_t = ::stdexec::connect_result_t<inner_sndr_t, Rcvr>;

			ordered_bt_port* _port;
			::std::span<::std::byte const> _data;
			Rcvr _rcvr;
			bool _armed = false;
			union
			{
				inner_op_t _inner_op;
			};

			constexpr op_state(ordered_bt_port* port, ::std::span<::std::byte const> data, Rcvr&& rcvr) noexcept
				: _port{ port }
				, _data{ data }
				, _rcvr{ ::std::move(rcvr) }
			{}

			op_state(op_state const&) = delete;
			op_state& operator=(op_state const&) = delete;
			op_state(op_state&&) = delete;
			op_state& operator=(op_state&&) = delete;

			constexpr ~op_state() noexcept
			{
				if (_armed)
					_inner_op.~inner_op_t();
			}

			void start() & noexcept
			{
				assert(_data.size() <= ::std::numeric_limits<::std::uint16_t>::max());
				auto* buf = ::ble_hs_mbuf_from_flat(_data.data(), static_cast<::std::uint16_t>(_data.size()));
				if (buf == nullptr)
				{
					::stdexec::set_error(::std::move(_rcvr), ENOMEM);
					return;
				}
				::new (&_inner_op) inner_op_t(::stdexec::connect(_port->send(buf), ::std::move(_rcvr)));
				_armed = true;
				::stdexec::start(_inner_op);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			using env_t = ::stdexec::env_of_t<Rcvr const&>;
			::gbus::esp::txrx::check_requirements<attrs_t, env_t>();
			return op_state<::std::remove_cvref_t<Rcvr>>{ _port, _data, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto send(::std::span<::std::byte const> data) noexcept -> send_sender
	{
		return send_sender{ &_port, data };
	}
};

// 运行时路由端口（TCP 优先，回退 BLE）：能力查询按格交集（meet）无损合成，
// 确保下游 require_* 通过编译期检查时所有可能分支均满足契约。
export struct route_port
{
	tcp_port _tcp{};
	span_bt_port _bt{};

	struct send_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using tcp_sndr_t = tcp_port::send_sender;
		using bt_sndr_t = span_bt_port::send_sender;
		using attrs_t = port_detail::route_attrs<tcp_port::attrs_t, span_bt_port::send_sender::attrs_t>;

		route_port* _port;
		::std::span<::std::byte const> _data;

		[[nodiscard]] constexpr auto get_env() const noexcept -> attrs_t
		{
			return attrs_t{};
		}

		template <class Self, class... Env>
		static consteval auto get_completion_signatures()
		{
			if constexpr (sizeof...(Env) == 0)
			{
				return ::stdexec::dependent_sender_error{};
			}
			else
			{
				return ::exec::concat_completion_signatures(
					::stdexec::get_completion_signatures<tcp_sndr_t, Env...>(),
					::stdexec::get_completion_signatures<bt_sndr_t, Env...>(),
					::stdexec::completion_signatures<::stdexec::set_error_t(int)>{});
			}
		}

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;
			using tcp_op_t = ::stdexec::connect_result_t<tcp_sndr_t, Rcvr>;
			using bt_op_t = ::stdexec::connect_result_t<bt_sndr_t, Rcvr>;

			enum class branch : ::std::uint8_t
			{
				none,
				tcp,
				bt,
			};

			route_port* _port;
			::std::span<::std::byte const> _data;
			Rcvr _rcvr;
			branch _active = branch::none;
			union
			{
				tcp_op_t _tcp_op;
				bt_op_t _bt_op;
			};

			constexpr op_state(route_port* port, ::std::span<::std::byte const> data, Rcvr&& rcvr) noexcept
				: _port{ port }
				, _data{ data }
				, _rcvr{ ::std::move(rcvr) }
			{}

			op_state(op_state const&) = delete;
			op_state& operator=(op_state const&) = delete;
			op_state(op_state&&) = delete;
			op_state& operator=(op_state&&) = delete;

			constexpr ~op_state() noexcept
			{
				if (_active == branch::tcp)
					_tcp_op.~tcp_op_t();
				else if (_active == branch::bt)
					_bt_op.~bt_op_t();
			}

			void start() & noexcept
			{
				if (_port->_tcp.ready())
				{
					::new (&_tcp_op) tcp_op_t(::stdexec::connect(_port->_tcp.send(_data), ::std::move(_rcvr)));
					_active = branch::tcp;
					::stdexec::start(_tcp_op);
					return;
				}
				if (::bt::subscribed())
				{
					::new (&_bt_op) bt_op_t(::stdexec::connect(_port->_bt.send(_data), ::std::move(_rcvr)));
					_active = branch::bt;
					::stdexec::start(_bt_op);
					return;
				}
				::stdexec::set_error(::std::move(_rcvr), ENOTCONN);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			using env_t = ::stdexec::env_of_t<Rcvr const&>;
			::gbus::esp::txrx::check_requirements<attrs_t, env_t>();
			return op_state<::std::remove_cvref_t<Rcvr>>{ _port, _data, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto send(::std::span<::std::byte const> data) noexcept -> send_sender
	{
		return send_sender{ this, data };
	}
};

module : private;

namespace
{
namespace txrx = ::gbus::esp::txrx;

using route_attrs_t = route_port::send_sender::attrs_t;
using req_none_t = ::stdexec::env<>;
using req_ordered_t = ::stdexec::prop<txrx::require_ordered_t, ::std::true_type>;

// 1 参无条件能力：TCP 与 BT 交集（ordered=false, gapless=false, intact=true, localized=1）
static_assert(decltype(txrx::get_ordered(route_attrs_t{}))::value == false);
static_assert(decltype(txrx::get_gapless(route_attrs_t{}))::value == false);
static_assert(decltype(txrx::get_intact(route_attrs_t{}))::value == true);
static_assert(decltype(txrx::get_localized(route_attrs_t{}))::value == 1);
static_assert(decltype(txrx::get_authentic(route_attrs_t{}))::value == true);
static_assert(decltype(txrx::get_unique(route_attrs_t{}))::value == true);

// 2 参惰性能力：下游 require_ordered=true 时，TCP 原生满足、BT 通过 lazy_provide 激活，交集为 ordered=true
static_assert(decltype(txrx::get_ordered(route_attrs_t{}, req_none_t{}))::value == false);
static_assert(decltype(txrx::get_ordered(route_attrs_t{}, req_ordered_t{}))::value == true);
static_assert(txrx::satisfies_all<route_attrs_t, req_none_t>());
static_assert(txrx::satisfies_all<route_attrs_t, req_ordered_t>());
} // namespace
