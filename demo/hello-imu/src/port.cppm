module;

#include <array>
#include <bit>
#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/variant_sender.hpp>

#include "lwip/sockets.h"
#include "os/os_mbuf.h"

export module imu.port;
import imu.bt;
import imu.txrx;
import imu.wifi;

namespace port_detail
{
template <class>
inline constexpr bool always_false = false;

template <class T>
constexpr auto to_le(T value) noexcept -> T
{
	if constexpr (::std::endian::native != ::std::endian::little)
		value = ::std::byteswap(value);
	return value;
}

template <class Env>
consteval void check_requirements() noexcept
{
	constexpr bool cap_intact = true;
	constexpr bool cap_ordered = false;
	constexpr ::std::size_t cap_localized = 1;
	constexpr bool cap_gapless = false;
	constexpr bool cap_authentic = true;
	constexpr bool cap_unique = true;

	constexpr bool req_intact = decltype(::txrx::get_intact(::std::declval<Env const&>()))::value;
	constexpr bool req_ordered = decltype(::txrx::get_ordered(::std::declval<Env const&>()))::value;
	constexpr ::std::size_t req_localized = decltype(::txrx::get_localized(::std::declval<Env const&>()))::value;
	constexpr bool req_gapless = decltype(::txrx::get_gapless(::std::declval<Env const&>()))::value;
	constexpr bool req_authentic = decltype(::txrx::get_authentic(::std::declval<Env const&>()))::value;
	constexpr bool req_unique = decltype(::txrx::get_unique(::std::declval<Env const&>()))::value;

	if constexpr (req_intact && !cap_intact)
		static_assert(always_false<Env>, "txrx requirement not satisfied: intact");
	if constexpr (req_ordered && !cap_ordered)
		static_assert(always_false<Env>, "txrx requirement not satisfied: ordered");
	if constexpr (req_gapless && !cap_gapless)
		static_assert(always_false<Env>, "txrx requirement not satisfied: gapless");
	if constexpr (req_authentic && !cap_authentic)
		static_assert(always_false<Env>, "txrx requirement not satisfied: authentic");
	if constexpr (req_unique && !cap_unique)
		static_assert(always_false<Env>, "txrx requirement not satisfied: unique");
	if constexpr (req_localized != 0 && (cap_localized == 0 || cap_localized > req_localized))
		static_assert(always_false<Env>, "txrx requirement not satisfied: localized");
}
} // namespace port_detail

export struct tcp_port
{
	::wifi::client const& _client;

	constexpr explicit tcp_port(::wifi::client const& client) noexcept
		: _client{ client }
	{}

	[[nodiscard]] auto send(::std::span<::iovec> vectors) const noexcept
	{
		assert(_client);
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[&client = _client, vectors](auto& context) noexcept
			{
				using env_t = ::stdexec::env_of_t<decltype(context.receiver)>;
				port_detail::check_requirements<env_t>();

				::std::size_t total = 0;
				for (auto const& vec : vectors)
					total += vec.iov_len;
				if (total > ::std::numeric_limits<::std::uint16_t>::max())
				{
					::stdexec::set_error(::std::move(context.receiver), EMSGSIZE);
					return;
				}
				auto len_le = port_detail::to_le(static_cast<::std::uint16_t>(total));
				::iovec len_vec{ &len_le, sizeof(len_le) };
				if (auto const error = client.send(::std::span{ &len_vec, 1 }); error != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), error);
					return;
				}
				if (auto const error = client.send(vectors); error != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), error);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver));
			});
	}
};

export struct udp_port
{
	::wifi::client const& _client;

	[[nodiscard]] auto send(::std::span<::iovec> vectors) const noexcept
	{
		assert(_client);
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[&client = _client, vectors](auto& context) noexcept
			{
				using env_t = ::stdexec::env_of_t<decltype(context.receiver)>;
				port_detail::check_requirements<env_t>();

				if (auto const error = client.send(vectors); error != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), error);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver));
			});
	}
};

export struct ordered_udp_port
{
	udp_port _port;
	::std::uint32_t _index = 0;

	template <class = void>
	[[nodiscard]] auto send(::std::span<::std::byte const> data) noexcept
	{
		return ::txrx::get_ordered()
			| ::stdexec::let_value([this, data](auto ordered) noexcept
			{
				constexpr bool is_ordered = ::std::remove_cvref_t<decltype(ordered)>::value;
				return ::stdexec::just(::std::uint32_t{}, ::std::array<::iovec, 2>{})
					| ::stdexec::let_value([this, data](::std::uint32_t& index_le, ::std::array<::iovec, 2>& vecs) noexcept
					{
						if constexpr (is_ordered)
						{
							++this->_index;
							index_le = port_detail::to_le(this->_index);
							vecs[0] = { &index_le, sizeof(index_le) };
							vecs[1] = { const_cast<::std::byte*>(data.data()), data.size() };
							return this->_port.send(vecs);
						}
						else
						{
							vecs[0] = { const_cast<::std::byte*>(data.data()), data.size() };
							return this->_port.send(::std::span<::iovec>{ vecs.data(), 1 });
						}
					})
					| ::stdexec::write_env(::stdexec::prop{ ::txrx::get_ordered, ::std::false_type{} });
			});
	}
};

export struct bt_port
{
	[[nodiscard]] auto send(::os_mbuf* buf) const noexcept
	{
		assert(buf != nullptr);
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[buf](auto& context) noexcept
			{
				using env_t = ::stdexec::env_of_t<decltype(context.receiver)>;
				port_detail::check_requirements<env_t>();

				if (auto const result = ::bt::notify(buf); result != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), result);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver));
			});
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
		return ::exec::create<::stdexec::set_value_t(::os_mbuf*), ::stdexec::set_error_t(int)>([this, buf](auto& context) noexcept
			{
				++this->_index;
				auto const index_le = port_detail::to_le(this->_index);
				if (::bt::append(buf, ::std::as_bytes(::std::span{ &index_le, 1 })) != 0)
				{
					::bt::free(buf);
					::stdexec::set_error(::std::move(context.receiver), ENOMEM);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver), buf);
			})
		| ::stdexec::let_value([this](::os_mbuf* ready) noexcept
		{
			return this->_port.send(ready);
		})
		| ::stdexec::write_env(::stdexec::prop{ ::txrx::get_ordered, ::std::false_type{} });
	}
};

export struct route_port
{
	ordered_bt_port _bt{};

	// Avoid Clang 22.1.4 PCM ASTReader ICE on variant_sender's noexcept concept spec.
	template <class = void>
	[[nodiscard]] auto send(::std::span<::std::byte const> data, ::std::optional<tcp_port> tcp) noexcept
	{
		return ::stdexec::just(::iovec{})
			| ::stdexec::let_value([this, data, tcp](::iovec& vec) noexcept
			{
				using tcp_sender = decltype(tcp->send(::std::span<::iovec>{}));
				using bt_sender = decltype(this->_bt.send(::std::declval<::os_mbuf*>()));
				using err_sender = decltype(::stdexec::just_error(0));
				using sender_t = ::exec::variant_sender<tcp_sender, bt_sender, err_sender>;

				if (tcp.has_value())
				{
					vec = { const_cast<::std::byte*>(data.data()), data.size() };
					return sender_t{ tcp->send(::std::span<::iovec>{ &vec, 1 }) };
				}
				if (::bt::subscribed())
				{
					if (data.size() > ::std::numeric_limits<::std::uint16_t>::max())
						return sender_t{ ::stdexec::just_error(EMSGSIZE) };
					auto* buf = ::bt::allocate_head(static_cast<::std::uint16_t>(data.size()));
					if (buf == nullptr)
						return sender_t{ ::stdexec::just_error(ENOMEM) };
					if (::bt::append(buf, data) != 0)
					{
						::bt::free(buf);
						return sender_t{ ::stdexec::just_error(ENOMEM) };
					}
					return sender_t{ this->_bt.send(buf) };
				}
				return sender_t{ ::stdexec::just_error(ENOTCONN) };
			});
	}
};

module : private;
