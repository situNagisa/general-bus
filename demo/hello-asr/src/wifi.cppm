module;

#include <array>
#include <bit>
#include <cerrno>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence/ignore_all_values.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/transform_each.hpp>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "send_stats.h"
#include "trigger.h"

export module asr.wifi;

export struct wifi_port
{
	// 会话内唯一的 fd 所有者：会话结束（fire 之后）才关闭。
	struct client_guard
	{
		int _socket;

		explicit constexpr client_guard(int socket) noexcept : _socket{ socket } {}

		constexpr client_guard(client_guard const&) = delete;
		constexpr client_guard& operator=(client_guard const&) = delete;

		constexpr client_guard(client_guard&& other) noexcept : _socket{ ::std::exchange(other._socket, -1) } {}

		constexpr client_guard& operator=(client_guard&& other) noexcept
		{
			if (this != &other)
			{
				if (_socket >= 0) ::close(_socket);
				_socket = ::std::exchange(other._socket, -1);
			}
			return *this;
		}

		constexpr ~client_guard() noexcept
		{
			if (_socket >= 0) ::close(_socket);
		}
	};

	int _listen;
	int _client = -1;
	::asr::send_stats _stats{};
	::asr::trigger<> _trigger{};

	explicit wifi_port(int server_socket) noexcept : _listen{ server_socket } {}

	// 只在 server 任务访问活动 fd，无锁。
	bool ready() const noexcept
	{
		return _client >= 0;
	}

	static auto _write_all(int connection, ::std::span<::iovec> vectors) noexcept -> int
	{
		while (!vectors.empty())
		{
			::msghdr message{};
			message.msg_iov = vectors.data();
			message.msg_iovlen = static_cast<int>(vectors.size());
			auto result = ::sendmsg(connection, &message, 0);
			if (result < 0)
			{
				if (errno == EINTR) continue;
				return errno;
			}
			if (result == 0) return ECONNRESET;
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

	// accept、SO_SNDTIMEO、ASR1 头都在 accept 任务完成；失败由 guard 关闭 fd。
	auto _accept() const noexcept
	{
		return ::exec::create<::stdexec::set_value_t(client_guard), ::stdexec::set_error_t(int)>(
			[this](auto& context) noexcept
			{
				constexpr auto header = ::std::array<::std::uint8_t, 12>{
					'A', 'S', 'R', '1', 0x80, 0x3e, 0, 0, 1, 0, 16, 0,
				};
				auto accepted = ::accept(_listen, nullptr, nullptr);
				if (accepted < 0)
				{
					::stdexec::set_error(::std::move(context.receiver), errno);
					return;
				}
				auto client = client_guard{ accepted };
				timeval timeout{ 2, 0 };
				if (::setsockopt(accepted, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), errno);
					return;
				}
				::iovec vector[]{ ::iovec{ const_cast<::std::uint8_t*>(header.data()), header.size() } };
				if (auto error = _write_all(accepted, vector); error != 0)
				{
					::stdexec::set_error(::std::move(context.receiver), error);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver), ::std::move(client));
			});
	}

	// 帧：index(4B LE) + count(2B LE) + pcm，无 padding；只在 server 任务启动。
	auto send(::std::uint32_t index, ::std::span<::std::byte const> pcm) noexcept
	{
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(int)>(
			[this, index, pcm](auto& context) noexcept
			{
				auto connection = _client;
				if (connection < 0)
				{
					::stdexec::set_error(::std::move(context.receiver), ENOTCONN);
					return;
				}
				// A one-byte probe is echoed as a zero-sample frame before the next PCM frame.
				::std::uint8_t probe{};
				auto const echo = ::recv(connection, &probe, 1, MSG_DONTWAIT) == 1;
				::std::uint8_t reply[6]{ probe };
				auto index_le = index;
				auto count_le = static_cast<::std::uint16_t>(pcm.size() / 2);
				if constexpr (::std::endian::native != ::std::endian::little)
				{
					index_le = ::std::byteswap(index_le);
					count_le = ::std::byteswap(count_le);
				}
				::iovec vectors[]{
					::iovec{ reply, sizeof(reply) },
					::iovec{ &index_le, sizeof(index_le) },
					::iovec{ &count_le, sizeof(count_le) },
					::iovec{ const_cast<::std::byte*>(pcm.data()), pcm.size() },
				};
				auto const before = esp_timer_get_time();
				auto const error = _write_all(connection, ::std::span{ vectors }.subspan(echo ? 0 : 1));
				_stats.record("Wi-Fi", before, error ? 0 : pcm.size(), error);
				if (error != 0)
				{
					_client = -1;
					_trigger.fire();
					::stdexec::set_error(::std::move(context.receiver), error);
					return;
				}
				::stdexec::set_value(::std::move(context.receiver));
			});
	}

	template <class AcceptScheduler, class ServerScheduler>
	auto serve(AcceptScheduler accept_scheduler, ServerScheduler server_scheduler) noexcept
	{
		return ::stdexec::starts_on(accept_scheduler,
			::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::let_value([this, accept_scheduler, server_scheduler](unsigned) noexcept
			{
				return _accept()
					| ::stdexec::let_value([this, accept_scheduler, server_scheduler](client_guard& client) noexcept
					{
						// incite 先挂 waiter 再发布 fd；send 失败 fire 时一定已有接收者。
						auto socket = client._socket;
						return ::stdexec::starts_on(server_scheduler, _trigger.incite([this, socket]() noexcept { _stats = {}; _client = socket; }))
							| ::stdexec::continues_on(accept_scheduler);
					})
					| ::stdexec::upon_error([](auto&& error) noexcept
					{
						if constexpr (::std::same_as<::std::remove_cvref_t<decltype(error)>, int>)
						{
							ESP_LOGW("hello-asr", "accept failed: %d", error);
						}
						else
						{
							ESP_LOGE("hello-asr", "workflow exception");
						}
						vTaskDelay(pdMS_TO_TICKS(1000));
					});
			}))
			| ::exec::ignore_all_values());
	}
};

module : private;
