module;

#include <array>
#include <bit>
#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>

#include "lwip/sockets.h"

export module imu.wifi;
import imu.txrx;

namespace wifi::detail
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

	constexpr bool req_intact = decltype(::txrx::require_intact(::std::declval<Env const&>()))::value;
	constexpr bool req_ordered = decltype(::txrx::require_ordered(::std::declval<Env const&>()))::value;
	constexpr ::std::size_t req_localized = decltype(::txrx::require_localized(::std::declval<Env const&>()))::value;
	constexpr bool req_gapless = decltype(::txrx::require_gapless(::std::declval<Env const&>()))::value;
	constexpr bool req_authentic = decltype(::txrx::require_authentic(::std::declval<Env const&>()))::value;
	constexpr bool req_unique = decltype(::txrx::require_unique(::std::declval<Env const&>()))::value;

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
} // namespace wifi::detail

export namespace wifi
{
struct client
{
	int _fd = -1;

	explicit constexpr client(int fd = -1) noexcept : _fd{ fd } {}

	client(client const&) = delete;
	client& operator=(client const&) = delete;

	constexpr client(client&& other) noexcept : _fd{ ::std::exchange(other._fd, -1) } {}

	client& operator=(client&& other) noexcept
	{
		if (this != &other)
		{
			close();
			_fd = ::std::exchange(other._fd, -1);
		}
		return *this;
	}

	~client() noexcept { close(); }

	[[nodiscard]] constexpr int fd() const noexcept { return _fd; }

	[[nodiscard]] constexpr explicit operator bool() const noexcept{ return _fd >= 0; }

	void close() noexcept
	{
		if (_fd >= 0)
			::close(::std::exchange(_fd, -1));
	}

	[[nodiscard]] int send(::std::span<::iovec> vectors) const noexcept;
};

struct listener
{
	int _fd = -1;

	explicit constexpr listener(int fd = -1) noexcept : _fd{ fd } {}

	listener(listener const&) = delete;
	listener& operator=(listener const&) = delete;

	constexpr listener(listener&& other) noexcept : _fd{ ::std::exchange(other._fd, -1) } {}

	listener& operator=(listener&& other) noexcept
	{
		if (this != &other)
		{
			close();
			_fd = ::std::exchange(other._fd, -1);
		}
		return *this;
	}

	~listener() noexcept { close(); }

	[[nodiscard]] constexpr int fd() const noexcept { return _fd; }

	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _fd >= 0; }

	void close() noexcept
	{
		if (_fd >= 0)
			::close(::std::exchange(_fd, -1));
	}

	[[nodiscard]] auto accept(::std::span<::std::byte const> header = {}) const noexcept -> ::std::expected<client, int>;
};
}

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
				wifi::detail::check_requirements<env_t>();

				::std::size_t total = 0;
				for (auto const& vec : vectors)
					total += vec.iov_len;
				if (total > ::std::numeric_limits<::std::uint16_t>::max())
				{
					::stdexec::set_error(::std::move(context.receiver), EMSGSIZE);
					return;
				}
				auto len_le = wifi::detail::to_le(static_cast<::std::uint16_t>(total));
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
				wifi::detail::check_requirements<env_t>();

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
		return ::stdexec::just(::std::uint32_t{}, ::std::array<::iovec, 2>{})
			| ::stdexec::let_value([this, data](::std::uint32_t& index_le, ::std::array<::iovec, 2>& vecs) noexcept
			{
				++this->_index;
				index_le = wifi::detail::to_le(this->_index);
				vecs[0] = { &index_le, sizeof(index_le) };
				vecs[1] = { const_cast<::std::byte*>(data.data()), data.size() };
				return this->_port.send(vecs);
			})
			| ::stdexec::write_env(::stdexec::prop{ ::txrx::require_ordered, ::std::false_type{} });
	}
};

module : private;

int ::wifi::client::send(::std::span<::iovec> vectors) const noexcept
{
	assert(_fd >= 0);
	while (!vectors.empty())
	{
		::msghdr message{};
		message.msg_iov = vectors.data();
		message.msg_iovlen = static_cast<int>(vectors.size());
		auto const result = ::sendmsg(_fd, &message, 0);
		if (result < 0)
		{
			if (errno == EINTR)
				continue;
			return errno;
		}
		if (result == 0)
			return ECONNRESET;
		auto written = static_cast<::std::size_t>(result);
		while (!vectors.empty() && written >= vectors.front().iov_len)
		{
			written -= vectors.front().iov_len;
			vectors = vectors.subspan(1);
		}
		if (!vectors.empty())
		{
			auto& front = vectors.front();
			front.iov_base = static_cast<::std::byte*>(front.iov_base) + written;
			front.iov_len -= written;
		}
	}
	return 0;
}

auto ::wifi::listener::accept(::std::span<::std::byte const> header) const noexcept -> ::std::expected<client, int>
{
	assert(_fd >= 0);
	auto const fd = ::accept(_fd, nullptr, nullptr);
	if (fd < 0)
		return ::std::unexpected(errno);

	client conn{ fd };
	int nodelay = 1;
	timeval timeout{ 2, 0 };
	if (::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay)) != 0
		|| ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) != 0)
	{
		return ::std::unexpected(errno);
	}

	if (!header.empty())
	{
		::iovec vec{ const_cast<::std::byte*>(header.data()), header.size() };
		if (auto const error = conn.send(::std::span{ &vec, 1 }); error != 0)
			return ::std::unexpected(error);
	}

	return conn;
}
