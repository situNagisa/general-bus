module;

#include <cerrno>
#include <cstddef>
#include <span>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/repeat_until.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/iterate.hpp>

#include "lwip/sockets.h"

#include <nagisa/txrx/port.h>

export module asr.wifi;

export struct lwip_socket_port
{
	int client;

	constexpr auto send(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
	{
		return ::exec::create<::stdexec::set_value_t(ssize_t), ::stdexec::set_error_t(int)>([this, data](auto& context) noexcept{
			auto result = ::send(client, data.data(), data.size(), 0);
			if (result < 0)
			{
				::stdexec::set_error(::std::move(context.receiver), errno);
				return;
			}
			::stdexec::set_value(::std::move(context.receiver), result);
		});
	}
	constexpr auto send_retry(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
	{
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>([this, data](auto& context) noexcept{
			auto remaining = data;
			while (!remaining.empty())
			{
				auto result = ::send(client, remaining.data(), remaining.size(), 0);
				if (result < 0)
				{
					if (errno == EINTR)
						continue;
					::stdexec::set_error(::std::move(context.receiver), errno);
					return;
				}
				remaining = remaining.subspan(static_cast<::std::size_t>(result));
			}
			::stdexec::set_value(::std::move(context.receiver));
		});
	}

	constexpr auto _send_retry(::nagisa::txrx::range_t, ::std::span<char const> data) const noexcept
	{
		// 1. 外层 just(data) | let_value：把 remaining 存在外层 operation_state 中，生命周期覆盖整个循环
		return ::stdexec::just(data)
			| ::stdexec::let_value([this](::std::span<char const>& remaining) noexcept {
				// 2. 内层 just() | let_value：每次 repeat 时重新求值，读取最新的 remaining
				return ::stdexec::just()
					| ::stdexec::let_value([this, &remaining]() noexcept { return send(::nagisa::txrx::range, remaining); })
					| ::stdexec::then([&remaining](ssize_t sent) noexcept -> bool {
						remaining = remaining.subspan(static_cast<::std::size_t>(sent));
						return remaining.empty(); // true = 结束循环，false = 继续发
					})
					| ::stdexec::let_error([](int err) noexcept {
						return ::exec::create<::stdexec::set_value_t(bool), ::stdexec::set_error_t(int)>(
							[err](auto& context) noexcept {
								if (err == EINTR)
								{
									// 转回值通道返回 false，让 repeat_until 用未推进的 remaining 重试
									::stdexec::set_value(::std::move(context.receiver), false);
									return;
								}
								// 其他错误原样透传给 repeat_until，立即终止循环并向外传播
								::stdexec::set_error(::std::move(context.receiver), err);
							});
					})
					| ::exec::repeat_until();
			});
	}
};

export struct server_t
{
	int socket;

	struct client_gurad
	{
		int client;
		constexpr client_gurad(int c) noexcept : client(c) {}
		constexpr client_gurad(client_gurad const&) = delete;
		constexpr client_gurad& operator=(client_gurad const&) = delete;
		constexpr client_gurad(client_gurad&& other) noexcept : client{ ::std::exchange(other.client, -1) } {}
		constexpr client_gurad& operator=(client_gurad&& other) noexcept
		{
			if (this != &other)
			{
				if (client >= 0) ::close(client);
				client = ::std::exchange(other.client, -1);
			}
			return *this;
		}
		constexpr ~client_gurad() noexcept { if (client >= 0) ::close(client); }
	};

	constexpr auto accept() const noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::let_value([this](::std::size_t) noexcept
			{
				return ::exec::create<::stdexec::set_value_t(client_gurad), ::stdexec::set_error_t(int)>([this](auto& context) noexcept{
					auto client = ::accept(socket, nullptr, nullptr);
					if (client < 0)
					{
						::stdexec::set_error(::std::move(context.receiver), errno);
						return;
					}
					timeval timeout{2, 0};
					if (::setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) != 0)
					{
						::close(client);
						::stdexec::set_error(::std::move(context.receiver), errno);
						return;
					}
					::stdexec::set_value(::std::move(context.receiver), client_gurad{ client });
				});
			}));
	}
};

module : private;

