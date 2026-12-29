module;

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>

#include "lwip/err.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"

export module imu.udp;

// 本模块仅保留与业务、txrx、esp_wifi 完全解耦的 lwIP Raw UDP 异步 P2300 原语。

export namespace udp
{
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

// 分配用于 UDP 发送的 PBUF_TRANSPORT 缓冲（预留传输层头部空间）。
[[nodiscard]] inline auto alloc(::std::uint16_t payload_len) noexcept -> ::pbuf*
{
	return ::pbuf_alloc(PBUF_TRANSPORT, payload_len, PBUF_RAM);
}

struct open_sender
{
	using sender_concept = ::stdexec::sender_t;
	using completion_signatures = ::stdexec::completion_signatures<
		::stdexec::set_value_t(::udp_pcb*),
		::stdexec::set_error_t(::err_t)>;

	::ip_addr_t _remote_ip;
	::std::uint16_t _remote_port;
	::std::uint16_t _local_port;

	template <::stdexec::receiver Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;

		::ip_addr_t _remote_ip;
		::std::uint16_t _remote_port;
		::std::uint16_t _local_port;
		Rcvr _rcvr;

		static void on_run(void* arg) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			auto* pcb = ::udp_new_ip_type(IP_GET_TYPE(&self._remote_ip));
			if (pcb == nullptr)
			{
				::stdexec::set_error(::std::move(self._rcvr), static_cast<::err_t>(ERR_MEM));
				return;
			}
			if (auto const err = ::udp_bind(pcb, IP_ANY_TYPE, self._local_port); err != ERR_OK)
			{
				::udp_remove(pcb);
				::stdexec::set_error(::std::move(self._rcvr), err);
				return;
			}
			if (auto const err = ::udp_connect(pcb, &self._remote_ip, self._remote_port); err != ERR_OK)
			{
				::udp_remove(pcb);
				::stdexec::set_error(::std::move(self._rcvr), err);
				return;
			}
			::stdexec::set_value(::std::move(self._rcvr), pcb);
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
		return op_state<::std::remove_cvref_t<Rcvr>>{ _remote_ip, _remote_port, _local_port, ::std::move(rcvr) };
	}
};

struct close_sender
{
	using sender_concept = ::stdexec::sender_t;
	using completion_signatures = ::stdexec::completion_signatures<
		::stdexec::set_value_t(),
		::stdexec::set_error_t(::err_t)>;

	::udp_pcb* _pcb;

	template <::stdexec::receiver Rcvr>
	struct op_state
	{
		using operation_state_concept = ::stdexec::operation_state_t;

		::udp_pcb* _pcb;
		Rcvr _rcvr;

		static void on_run(void* arg) noexcept
		{
			auto& self = *static_cast<op_state*>(arg);
			::udp_recv(self._pcb, nullptr, nullptr);
			::udp_remove(self._pcb);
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

[[nodiscard]] constexpr auto open(
	::ip_addr_t const& remote_ip,
	::std::uint16_t remote_port,
	::std::uint16_t local_port = 0) noexcept -> open_sender
{
	return open_sender{ remote_ip, remote_port, local_port };
}

[[nodiscard]] constexpr auto close(::udp_pcb* pcb) noexcept -> close_sender
{
	return close_sender{ pcb };
}

// 非拥有 ::udp_pcb* 观察者，封装跨线程异步发送与单次接收。
struct pcb_observer
{
	struct send_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(),
			::stdexec::set_error_t(::err_t)>;

		::udp_pcb* _pcb;
		::pbuf* _buf;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::udp_pcb* _pcb;
			::pbuf* _buf;
			Rcvr _rcvr;

			static void on_run(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				auto const err = ::udp_send(self._pcb, self._buf);
				::pbuf_free(self._buf);
				if (err == ERR_OK)
					::stdexec::set_value(::std::move(self._rcvr));
				else
					::stdexec::set_error(::std::move(self._rcvr), err);
			}

			void start() & noexcept
			{
				if (auto const err = ::tcpip_callback(&op_state::on_run, this); err != ERR_OK)
				{
					::pbuf_free(_buf);
					::stdexec::set_error(::std::move(_rcvr), err);
				}
			}
		};

		template <::stdexec::receiver Rcvr>
		[[nodiscard]] constexpr auto connect(Rcvr rcvr) const noexcept
			-> op_state<::std::remove_cvref_t<Rcvr>>
		{
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, _buf, ::std::move(rcvr) };
		}
	};

	struct recv_sender
	{
		using sender_concept = ::stdexec::sender_t;
		using completion_signatures = ::stdexec::completion_signatures<
			::stdexec::set_value_t(::pbuf*, ::ip_addr_t, ::std::uint16_t),
			::stdexec::set_error_t(::err_t)>;

		::udp_pcb* _pcb;

		template <::stdexec::receiver Rcvr>
		struct op_state
		{
			using operation_state_concept = ::stdexec::operation_state_t;

			::udp_pcb* _pcb;
			Rcvr _rcvr;

			static void on_recv(void* arg, ::udp_pcb* upcb, ::pbuf* p, ::ip_addr_t const* addr, ::u16_t port) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::udp_recv(upcb, nullptr, nullptr);
				if (p == nullptr)
				{
					::stdexec::set_error(::std::move(self._rcvr), static_cast<::err_t>(ERR_VAL));
					return;
				}
				auto const src_ip = addr != nullptr ? *addr : ::ip_addr_t{};
				::stdexec::set_value(::std::move(self._rcvr), p, src_ip, static_cast<::std::uint16_t>(port));
			}

			static void on_run(void* arg) noexcept
			{
				auto& self = *static_cast<op_state*>(arg);
				::udp_recv(self._pcb, &op_state::on_recv, &self);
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
			return op_state<::std::remove_cvref_t<Rcvr>>{ _pcb, ::std::move(rcvr) };
		}
	};

	::udp_pcb* _pcb;

	explicit constexpr pcb_observer(::udp_pcb* pcb) noexcept
		: _pcb{ pcb }
	{
		assert(_pcb != nullptr);
	}

	[[nodiscard]] constexpr auto handle() const noexcept -> ::udp_pcb* { return _pcb; }
	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _pcb != nullptr; }

	// 接管原生 pbuf 所有权（无论成功失败均释放）。
	[[nodiscard]] constexpr auto send(::pbuf* buf) const noexcept -> send_sender
	{
		assert(buf != nullptr);
		return send_sender{ _pcb, buf };
	}

	[[nodiscard]] constexpr auto recv() const noexcept -> recv_sender
	{
		return recv_sender{ _pcb };
	}
};
} // namespace udp
