module;

#include <cassert>
#include <cerrno>
#include <cstddef>
#include <expected>
#include <span>
#include <utility>

#include "lwip/sockets.h"

export module imu.wifi;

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

	~client() noexcept
	{
		close();
	}

	[[nodiscard]] constexpr int fd() const noexcept
	{
		return _fd;
	}

	[[nodiscard]] constexpr explicit operator bool() const noexcept
	{
		return _fd >= 0;
	}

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

	~listener() noexcept
	{
		close();
	}

	[[nodiscard]] constexpr int fd() const noexcept
	{
		return _fd;
	}

	[[nodiscard]] constexpr explicit operator bool() const noexcept
	{
		return _fd >= 0;
	}

	void close() noexcept
	{
		if (_fd >= 0)
			::close(::std::exchange(_fd, -1));
	}

	[[nodiscard]] auto accept(::std::span<::std::byte const> header = {}) const noexcept
		-> ::std::expected<client, int>;
};
}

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

auto ::wifi::listener::accept(::std::span<::std::byte const> header) const noexcept
	-> ::std::expected<client, int>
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
