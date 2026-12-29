module;

#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

#include "lwip/err.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"

export module imu.tcp;

// 本模块仅保留与业务、txrx、esp_wifi 完全解耦的 lwIP Raw TCP 异步 P2300 原语。
// 所有自定义 sender 均使用具名 struct 与显式 connect() 返回类型，避免 Clang 22.1.4
// (-fmodules-reduced-bmi) 与 stdexec P4394 let_value 不完整 __state 的推导问题。

export namespace tcp
{
// 调度到 lwIP tcpip_thread 的最小 P2300 scheduler。
struct scheduler
{
	using scheduler_concept = ::stdexec::scheduler_t;

	struct env
	{
		[[nodiscard]] constexpr auto query(::stdexec::get_completion_scheduler_t<::stdexec::set_value_t>) const noexcept
			-> scheduler
		{
			return {};
		}
	};

	struct schedule_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		[[nodiscard]] constexpr auto get_env() const noexcept -> env
		{
			return {};
		}

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			Rcvr _rcvr;

			static void on_run(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_value(::std::move(self._rcvr));
			}

			void start() & noexcept
			{
				if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
					::stdexec::set_error(::std::move(_rcvr), err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto schedule() const noexcept -> schedule_sender
	{
		return {};
	}

	[[nodiscard]] friend constexpr auto operator==(scheduler const&, scheduler const&) noexcept -> bool = default;
};

static_assert(::stdexec::scheduler<scheduler>);

// 切换执行流至 lwIP tcpip_thread 上下文。
[[nodiscard]] constexpr auto ip() noexcept -> scheduler::schedule_sender
{
	return scheduler{}.schedule();
}

// 非拥有 LISTEN 态 ::tcp_pcb* 观察者（所有成员均要求已在 tcpip_thread 上调用）。
struct listener_observer
{
	struct accept_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(::tcp_pcb*),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			Rcvr _rcvr;

			static auto on_accept(void* arg, ::tcp_pcb* newpcb, ::err_t err) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				::tcp_arg(self._pcb, nullptr);
				::tcp_accept(self._pcb, nullptr);
				if (err != ERR_OK || newpcb == nullptr)
				{
					::stdexec::set_error(::std::move(self._rcvr),
						err != ERR_OK ? err : static_cast<::err_t>(ERR_VAL));
				}
				else
				{
					::stdexec::set_value(::std::move(self._rcvr), newpcb);
				}
				return ERR_OK;
			}

			void start() & noexcept
			{
				::tcp_arg(_pcb, this);
				::tcp_accept(_pcb, &op_state::on_accept);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, ::std::move(rcvr) };
		}
	};

	::tcp_pcb* _pcb;

	explicit constexpr listener_observer(::tcp_pcb* pcb) noexcept
		: _pcb{ pcb }
	{
		assert(_pcb != nullptr);
	}

	[[nodiscard]] constexpr auto handle() const noexcept -> ::tcp_pcb* { return _pcb; }
	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _pcb != nullptr; }

	// 等待一次 tcp_accept 回调（LISTEN 态 PCB 按 lwIP 契约不能注册 tcp_err）。
	[[nodiscard]] constexpr auto accept() const noexcept -> accept_sender
	{
		return accept_sender{ _pcb };
	}
};

// 非拥有非 LISTEN 态 ::tcp_pcb* 观察者（所有成员均要求已在 tcpip_thread 上调用）。
// 注意：同一 PCB 共享 callback_arg，同一时刻不得并发挂起多个回调 sender。
struct pcb_observer
{
	struct connect_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(::tcp_pcb*),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;
		::ip_addr_t _remote_ip;
		::std::uint16_t _remote_port;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			::ip_addr_t _remote_ip;
			::std::uint16_t _remote_port;
			Rcvr _rcvr;

			static auto on_connected(void* arg, ::tcp_pcb* tpcb, ::err_t err) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				::tcp_arg(tpcb, nullptr);
				::tcp_err(tpcb, nullptr);
				if (err != ERR_OK)
				{
					::tcp_close(tpcb);
					::stdexec::set_error(::std::move(self._rcvr), err);
					return ERR_OK;
				}
				::stdexec::set_value(::std::move(self._rcvr), tpcb);
				return ERR_OK;
			}

			static void on_err(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				::tcp_arg(_pcb, this);
				::tcp_err(_pcb, &op_state::on_err);
				if (auto const err = ::tcp_connect(_pcb, &_remote_ip, _remote_port, &op_state::on_connected); err != ERR_OK)
				{
					::tcp_arg(_pcb, nullptr);
					::tcp_err(_pcb, nullptr);
					::tcp_close(_pcb);
					::stdexec::set_error(::std::move(_rcvr), err);
				}
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, _remote_ip, _remote_port, ::std::move(rcvr) };
		}
	};

	struct recv_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(::pbuf*),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			Rcvr _rcvr;

			static auto on_recv(void* arg, ::tcp_pcb* tpcb, ::pbuf* p, ::err_t err) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				::tcp_arg(tpcb, nullptr);
				::tcp_recv(tpcb, nullptr);
				::tcp_err(tpcb, nullptr);
				if (err != ERR_OK)
				{
					if (p != nullptr)
						::pbuf_free(p);
					::stdexec::set_error(::std::move(self._rcvr), err);
				}
				else
				{
					// p == nullptr 表示对端发送 FIN/EOF。
					::stdexec::set_value(::std::move(self._rcvr), p);
				}
				return ERR_OK;
			}

			static void on_err(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				::tcp_arg(_pcb, this);
				::tcp_recv(_pcb, &op_state::on_recv);
				::tcp_err(_pcb, &op_state::on_err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, ::std::move(rcvr) };
		}
	};

	struct sent_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(::u16_t),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			Rcvr _rcvr;

			static auto on_sent(void* arg, ::tcp_pcb* tpcb, ::u16_t len) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				::tcp_arg(tpcb, nullptr);
				::tcp_sent(tpcb, nullptr);
				::tcp_err(tpcb, nullptr);
				::stdexec::set_value(::std::move(self._rcvr), len);
				return ERR_OK;
			}

			static void on_err(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				::tcp_arg(_pcb, this);
				::tcp_sent(_pcb, &op_state::on_sent);
				::tcp_err(_pcb, &op_state::on_err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, ::std::move(rcvr) };
		}
	};

	struct poll_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;
		::u8_t _interval;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			::u8_t _interval;
			Rcvr _rcvr;

			static auto on_poll(void* arg, ::tcp_pcb* tpcb) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				::tcp_arg(tpcb, nullptr);
				::tcp_poll(tpcb, nullptr, 0);
				::tcp_err(tpcb, nullptr);
				::stdexec::set_value(::std::move(self._rcvr));
				return ERR_OK;
			}

			static void on_err(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				::tcp_arg(_pcb, this);
				::tcp_poll(_pcb, &op_state::on_poll, _interval);
				::tcp_err(_pcb, &op_state::on_err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, _interval, ::std::move(rcvr) };
		}
	};

	struct write_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		::tcp_pcb* _pcb;
		::std::span<::std::byte const> _data;
		::u8_t _apiflags;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::tcp_pcb* _pcb;
			::std::span<::std::byte const> _data;
			::u8_t _apiflags;
			::u16_t _remaining = 0;
			Rcvr _rcvr;

			static auto on_sent(void* arg, ::tcp_pcb* tpcb, ::u16_t acked) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				if (acked < self._remaining)
				{
					self._remaining = static_cast<::u16_t>(self._remaining - acked);
					return ERR_OK;
				}
				::tcp_arg(tpcb, nullptr);
				::tcp_sent(tpcb, nullptr);
				::tcp_err(tpcb, nullptr);
				self._remaining = 0;
				::stdexec::set_value(::std::move(self._rcvr));
				return ERR_OK;
			}

			static void on_err(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				assert(_data.size() <= ::std::numeric_limits<::u16_t>::max());
				auto const len = static_cast<::u16_t>(_data.size());
				if (len == 0)
				{
					::stdexec::set_value(::std::move(_rcvr));
					return;
				}
				if (auto const err = ::tcp_write(_pcb, _data.data(), len, _apiflags); err != ERR_OK)
				{
					::stdexec::set_error(::std::move(_rcvr), err);
					return;
				}
				_remaining = len;
				::tcp_arg(_pcb, this);
				::tcp_sent(_pcb, &op_state::on_sent);
				::tcp_err(_pcb, &op_state::on_err);
				(void)::tcp_output(_pcb);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, _data, _apiflags, 0, ::std::move(rcvr) };
		}
	};

	::tcp_pcb* _pcb;

	explicit constexpr pcb_observer(::tcp_pcb* pcb) noexcept
		: _pcb{ pcb }
	{
		assert(_pcb != nullptr);
	}

	[[nodiscard]] constexpr auto handle() const noexcept -> ::tcp_pcb* { return _pcb; }
	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _pcb != nullptr; }

	[[nodiscard]] constexpr auto connect(::ip_addr_t const& remote_ip, ::std::uint16_t remote_port) const noexcept
		-> connect_sender
	{
		return connect_sender{ _pcb, remote_ip, remote_port };
	}

	[[nodiscard]] constexpr auto recv() const noexcept -> recv_sender
	{
		return recv_sender{ _pcb };
	}

	[[nodiscard]] constexpr auto sent() const noexcept -> sent_sender
	{
		return sent_sender{ _pcb };
	}

	[[nodiscard]] constexpr auto poll(::u8_t interval) const noexcept -> poll_sender
	{
		return poll_sender{ _pcb, interval };
	}

	[[nodiscard]] constexpr auto write(::std::span<::std::byte const> data, ::u8_t apiflags = 0) const noexcept
		-> write_sender
	{
		return write_sender{ _pcb, data, apiflags };
	}
};

// ==================== 跨线程异步 lwIP 辅助 sender ====================

struct listen_sender
{
	using sender_concept = ::stdexec::sender_t;
	using completion_signatures = ::stdexec::completion_signatures<
		::stdexec::set_value_t(::tcp_pcb*),
		::stdexec::set_error_t(::err_t)>;

	::std::uint16_t _port;
	::u8_t _backlog;

	template <::stdexec::receiver Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;

		::std::uint16_t _port;
		::u8_t _backlog;
		Rcvr _rcvr;

		static void on_run(void* arg) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			auto* pcb = ::tcp_new_ip_type(IPADDR_TYPE_ANY);
			if (pcb == nullptr)
			{
				::stdexec::set_error(::std::move(self._rcvr), static_cast<::err_t>(ERR_MEM));
				return;
			}
			if (auto const err = ::tcp_bind(pcb, IP_ANY_TYPE, self._port); err != ERR_OK)
			{
				::tcp_close(pcb);
				::stdexec::set_error(::std::move(self._rcvr), err);
				return;
			}
			auto* listening = ::tcp_listen_with_backlog(pcb, self._backlog);
			if (listening == nullptr)
			{
				::tcp_close(pcb);
				::stdexec::set_error(::std::move(self._rcvr), static_cast<::err_t>(ERR_MEM));
				return;
			}
			::stdexec::set_value(::std::move(self._rcvr), listening);
		}

		void start() & noexcept
		{
			if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
				::stdexec::set_error(::std::move(_rcvr), err);
		}
	};

	template <::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
		-> op_state<::std::remove_cvref_t<Rcvr>>
	{
		return op_state<::std::remove_cvref_t<Rcvr>>{ _port, _backlog, ::std::move(rcvr) };
	}
};

struct dial_sender
{
	using sender_concept = ::stdexec::sender_t;
	using completion_signatures = ::stdexec::completion_signatures<
		::stdexec::set_value_t(::tcp_pcb*),
		::stdexec::set_error_t(::err_t)>;

	::ip_addr_t _remote_ip;
	::std::uint16_t _remote_port;

	template <::stdexec::receiver Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;

		::ip_addr_t _remote_ip;
		::std::uint16_t _remote_port;
		Rcvr _rcvr;

		static auto on_connected(void* arg, ::tcp_pcb* tpcb, ::err_t err) noexcept -> ::err_t
		{
			auto& self = *static_cast<op_state*>(arg);
			::tcp_arg(tpcb, nullptr);
			::tcp_err(tpcb, nullptr);
			if (err != ERR_OK)
			{
				::tcp_close(tpcb);
				::stdexec::set_error(::std::move(self._rcvr), err);
				return ERR_OK;
			}
			::stdexec::set_value(::std::move(self._rcvr), tpcb);
			return ERR_OK;
		}

		static void on_err(void* arg, ::err_t err) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			::stdexec::set_error(::std::move(self._rcvr), err);
		}

		static void on_run(void* arg) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			auto* pcb = ::tcp_new_ip_type(IP_GET_TYPE(&self._remote_ip));
			if (pcb == nullptr)
			{
				::stdexec::set_error(::std::move(self._rcvr), static_cast<::err_t>(ERR_MEM));
				return;
			}
			tcp_nagle_disable(pcb);
			::tcp_arg(pcb, &self);
			::tcp_err(pcb, &op_state::on_err);
			if (auto const err = ::tcp_connect(pcb, &self._remote_ip, self._remote_port, &op_state::on_connected); err != ERR_OK)
			{
				::tcp_arg(pcb, nullptr);
				::tcp_err(pcb, nullptr);
				::tcp_close(pcb);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}
		}

		void start() & noexcept
		{
			if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
				::stdexec::set_error(::std::move(_rcvr), err);
		}
	};

	template <::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
		-> op_state<::std::remove_cvref_t<Rcvr>>
	{
		return op_state<::std::remove_cvref_t<Rcvr>>{ _remote_ip, _remote_port, ::std::move(rcvr) };
	}
};

struct close_pcb_sender
{
	using sender_concept = ::stdexec::sender_t;
	using completion_signatures = ::stdexec::completion_signatures<
		::stdexec::set_value_t(),
		::stdexec::set_error_t(::err_t)>;

	::tcp_pcb* _pcb;

	template <::stdexec::receiver Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;

		::tcp_pcb* _pcb;
		Rcvr _rcvr;

		static void on_run(void* arg) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			auto* p = self._pcb;
			::tcp_arg(p, nullptr);
			::tcp_recv(p, nullptr);
			::tcp_sent(p, nullptr);
			::tcp_err(p, nullptr);
			::tcp_poll(p, nullptr, 0);
			if (::tcp_close(p) != ERR_OK)
				::tcp_abort(p);
			::stdexec::set_value(::std::move(self._rcvr));
		}

		void start() & noexcept
		{
			if (_pcb == nullptr)
			{
				::stdexec::set_value(::std::move(_rcvr));
				return;
			}
			if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
				::stdexec::set_error(::std::move(_rcvr), err);
		}
	};

	template <::stdexec::receiver Rcvr>
	[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
		-> op_state<::std::remove_cvref_t<Rcvr>>
	{
		return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, ::std::move(rcvr) };
	}
};

[[nodiscard]] constexpr auto listen(::std::uint16_t port, ::u8_t backlog = 1) noexcept -> listen_sender
{
	return listen_sender{ port, backlog };
}

[[nodiscard]] constexpr auto connect(::ip_addr_t const& remote_ip, ::std::uint16_t remote_port) noexcept -> dial_sender
{
	return dial_sender{ remote_ip, remote_port };
}

[[nodiscard]] constexpr auto close(::tcp_pcb* pcb) noexcept -> close_pcb_sender
{
	return close_pcb_sender{ pcb };
}

// ==================== 固定地址 TCP 会话槽（零堆分配，安全处理 on_err 与 FIN） ====================

struct session
{
	::std::atomic<::tcp_pcb*> _pcb{ nullptr };
	void* _waiter = nullptr;
	void (*_fail_waiter)(void*, ::err_t) noexcept = nullptr;

	constexpr session() noexcept = default;
	session(session const&) = delete;
	session& operator=(session const&) = delete;
	session(session&&) = delete;
	session& operator=(session&&) = delete;

	[[nodiscard]] bool ready() const noexcept
	{
		return _pcb.load(::std::memory_order_acquire) != nullptr;
	}

	static void on_err(void* arg, ::err_t err) noexcept
	{
		// lwIP 调用 err 回调时 PCB 已被释放，禁止再访问原 PCB。
		auto& self = *static_cast<session*>(arg);
		self._pcb.store(nullptr, ::std::memory_order_release);
		auto* waiter = ::std::exchange(self._waiter, nullptr);
		auto fail = ::std::exchange(self._fail_waiter, nullptr);
		if (waiter != nullptr && fail != nullptr)
			fail(waiter, err != ERR_OK ? err : static_cast<::err_t>(ERR_ABRT));
	}

	static auto on_recv(void* arg, ::tcp_pcb* tpcb, ::pbuf* p, ::err_t) noexcept -> ::err_t
	{
		if (p != nullptr)
		{
			::tcp_recved(tpcb, p->tot_len);
			::pbuf_free(p);
			return ERR_OK;
		}
		// 对端发送 FIN：清理回调、关闭 PCB 并通知等待中的发送者。
		auto& self = *static_cast<session*>(arg);
		::tcp_arg(tpcb, nullptr);
		::tcp_err(tpcb, nullptr);
		::tcp_recv(tpcb, nullptr);
		::tcp_sent(tpcb, nullptr);
		self._pcb.store(nullptr, ::std::memory_order_release);
		auto* waiter = ::std::exchange(self._waiter, nullptr);
		auto fail = ::std::exchange(self._fail_waiter, nullptr);
		::err_t ret = ERR_OK;
		if (::tcp_close(tpcb) != ERR_OK)
		{
			::tcp_abort(tpcb);
			// lwIP 契约：在 tcp_recv 回调内调用 tcp_abort 后必须返回 ERR_ABRT。
			ret = ERR_ABRT;
		}
		if (waiter != nullptr && fail != nullptr)
			fail(waiter, static_cast<::err_t>(ERR_CLSD));
		return ret;
	}

	// 仅在 tcpip_thread 上调用：接管新连接 PCB，若已有旧连接则先关闭并中止其等待者。
	void adopt_on_tcpip(::tcp_pcb* new_pcb) noexcept
	{
		if (auto* old = _pcb.exchange(nullptr, ::std::memory_order_release); old != nullptr)
		{
			::tcp_arg(old, nullptr);
			::tcp_err(old, nullptr);
			::tcp_recv(old, nullptr);
			::tcp_sent(old, nullptr);
			if (::tcp_close(old) != ERR_OK)
				::tcp_abort(old);
		}
		if (auto* waiter = ::std::exchange(_waiter, nullptr); waiter != nullptr)
		{
			if (auto fail = ::std::exchange(_fail_waiter, nullptr); fail != nullptr)
				fail(waiter, static_cast<::err_t>(ERR_ABRT));
		}
		if (new_pcb != nullptr)
		{
			tcp_nagle_disable(new_pcb);
			::tcp_arg(new_pcb, this);
			::tcp_err(new_pcb, &session::on_err);
			::tcp_recv(new_pcb, &session::on_recv);
			_pcb.store(new_pcb, ::std::memory_order_release);
		}
	}

	// 仅在 tcpip_thread 上调用：剥离并返还底层 PCB（调用前不得有在途发送）。
	[[nodiscard]] auto release_on_tcpip() noexcept -> ::tcp_pcb*
	{
		assert(_waiter == nullptr);
		auto* p = _pcb.exchange(nullptr, ::std::memory_order_release);
		if (p != nullptr)
		{
			::tcp_arg(p, nullptr);
			::tcp_err(p, nullptr);
			::tcp_recv(p, nullptr);
			::tcp_sent(p, nullptr);
		}
		return p;
	}

	// 仅在 tcpip_thread 上调用：关闭当前连接并唤醒任何在途发送者。
	void close_on_tcpip() noexcept
	{
		if (auto* p = _pcb.exchange(nullptr, ::std::memory_order_release); p != nullptr)
		{
			::tcp_arg(p, nullptr);
			::tcp_err(p, nullptr);
			::tcp_recv(p, nullptr);
			::tcp_sent(p, nullptr);
			if (::tcp_close(p) != ERR_OK)
				::tcp_abort(p);
		}
		if (auto* waiter = ::std::exchange(_waiter, nullptr); waiter != nullptr)
		{
			if (auto fail = ::std::exchange(_fail_waiter, nullptr); fail != nullptr)
				fail(waiter, static_cast<::err_t>(ERR_CLSD));
		}
	}

	struct adopt_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		session* _session;
		::tcp_pcb* _pcb;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			session* _session;
			::tcp_pcb* _pcb;
			Rcvr _rcvr;

			static void on_run(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				self._session->adopt_on_tcpip(self._pcb);
				::stdexec::set_value(::std::move(self._rcvr));
			}

			void start() & noexcept
			{
				if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
					::stdexec::set_error(::std::move(_rcvr), err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _session, _pcb, ::std::move(rcvr) };
		}
	};

	struct close_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		session* _session;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			session* _session;
			Rcvr _rcvr;

			static void on_run(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				self._session->close_on_tcpip();
				::stdexec::set_value(::std::move(self._rcvr));
			}

			void start() & noexcept
			{
				if (!_session->ready())
				{
					::stdexec::set_value(::std::move(_rcvr));
					return;
				}
				if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
					::stdexec::set_error(::std::move(_rcvr), err);
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _session, ::std::move(rcvr) };
		}
	};

	template <bool OnTcpip>
	struct write_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		session* _session;
		::std::span<::std::byte const> _data;
		::u8_t _apiflags;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			session* _session;
			::std::span<::std::byte const> _data;
			::u8_t _apiflags;
			::u16_t _remaining = 0;
			Rcvr _rcvr;

			static void on_fail(void* arg, ::err_t err) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::stdexec::set_error(::std::move(self._rcvr), err);
			}

			static auto on_sent(void* arg, ::tcp_pcb* tpcb, ::u16_t acked) noexcept -> ::err_t
			{
				auto& self = *static_cast<op_state*>(arg);
				if (acked < self._remaining)
				{
					self._remaining = static_cast<::u16_t>(self._remaining - acked);
					return ERR_OK;
				}
				self._session->_waiter = nullptr;
				self._session->_fail_waiter = nullptr;
				::tcp_sent(tpcb, nullptr);
				self._remaining = 0;
				::stdexec::set_value(::std::move(self._rcvr));
				return ERR_OK;
			}

			void begin_write() noexcept
			{
				auto* pcb = _session->_pcb.load(::std::memory_order_acquire);
				if (pcb == nullptr)
				{
					::stdexec::set_error(::std::move(_rcvr), static_cast<::err_t>(ERR_CLSD));
					return;
				}
				if (_session->_waiter != nullptr)
				{
					::stdexec::set_error(::std::move(_rcvr), static_cast<::err_t>(ERR_INPROGRESS));
					return;
				}
				assert(_data.size() <= ::std::numeric_limits<::u16_t>::max());
				auto const len = static_cast<::u16_t>(_data.size());
				if (len == 0)
				{
					::stdexec::set_value(::std::move(_rcvr));
					return;
				}
				if (auto const err = ::tcp_write(pcb, _data.data(), len, _apiflags); err != ERR_OK)
				{
					::stdexec::set_error(::std::move(_rcvr), err);
					return;
				}
				_remaining = len;
				_session->_waiter = this;
				_session->_fail_waiter = &op_state::on_fail;
				::tcp_sent(pcb, &op_state::on_sent);
				(void)::tcp_output(pcb);
			}

			static void on_run(void* arg) noexcept
			{
				static_cast<op_state*>(arg)->begin_write();
			}

			void start() & noexcept
			{
				if constexpr (OnTcpip)
				{
					begin_write();
				}
				else
				{
					if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
						::stdexec::set_error(::std::move(_rcvr), err);
				}
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _session, _data, _apiflags, 0, ::std::move(rcvr) };
		}
	};

	[[nodiscard]] constexpr auto adopt(::tcp_pcb* new_pcb) noexcept -> adopt_sender
	{
		return adopt_sender{ this, new_pcb };
	}

	[[nodiscard]] constexpr auto close() noexcept -> close_sender
	{
		return close_sender{ this };
	}

	[[nodiscard]] constexpr auto write(::std::span<::std::byte const> data, ::u8_t apiflags = 0) noexcept
		-> write_sender<false>
	{
		return write_sender<false>{ this, data, apiflags };
	}

	[[nodiscard]] constexpr auto write_on_tcpip(::std::span<::std::byte const> data, ::u8_t apiflags = 0) noexcept
		-> write_sender<true>
	{
		return write_sender<true>{ this, data, apiflags };
	}
};
} // namespace tcp
