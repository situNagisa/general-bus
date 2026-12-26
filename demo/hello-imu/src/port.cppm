module;

#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/variant_sender.hpp>

#include "lwip/sockets.h"
#include "host/ble_hs_mbuf.h"
#include "os/os_mbuf.h"

export module imu.port;
import imu.bt;
import imu.wifi;

export struct span_bt_port
{
	ordered_bt_port _port{};

	[[nodiscard]] auto send(::std::span<::std::byte const> data) noexcept
	{
		assert(data.size() <= ::std::numeric_limits<::std::uint16_t>::max());
		return ::exec::create<::stdexec::set_value_t(::os_mbuf*), ::stdexec::set_error_t(int)>(
			[data](auto& context) noexcept
			{
				auto* buf = ::ble_hs_mbuf_from_flat(data.data(), static_cast<::std::uint16_t>(data.size()));
				if (buf == nullptr)
				{
					::stdexec::set_error(::std::move(context.receiver), ENOMEM);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver), buf);
			})
			| ::stdexec::let_value([this](::os_mbuf* buf) noexcept
			{
				return this->_port.send(buf);
			});
	}
};

export struct route_port
{
	::std::optional<tcp_port> _tcp{};
	span_bt_port _bt{};

	// Avoid Clang 22.1.4 PCM ASTReader ICE on variant_sender's noexcept concept spec.
	template <class = void>
	[[nodiscard]] auto send(::std::span<::std::byte const> data) noexcept
	{
		return ::stdexec::just(::iovec{})
			| ::stdexec::let_value([this, data](::iovec& vec) noexcept
			{
				using tcp_sender = decltype(this->_tcp->send(::std::span<::iovec>{}));
				using bt_sender = decltype(this->_bt.send(data));
				using err_sender = decltype(::stdexec::just_error(0));
				using sender_t = ::exec::variant_sender<tcp_sender, bt_sender, err_sender>;

				if (this->_tcp.has_value())
				{
					vec = { const_cast<::std::byte*>(data.data()), data.size() };
					return sender_t{ this->_tcp->send(::std::span<::iovec>{ &vec, 1 }) };
				}
				if (::bt::subscribed())
					return sender_t{ this->_bt.send(data) };
				return sender_t{ ::stdexec::just_error(ENOTCONN) };
			});
	}
};

module : private;
