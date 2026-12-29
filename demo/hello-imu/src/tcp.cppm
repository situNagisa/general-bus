module;

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>

#include "lwip/err.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"

export module imu.tcp;

// 本模块仅保留真正异步的 lwIP Raw TCP 回调薄封装 sender。
// 除 tcp::ip() 外，listener_observer 的所有成员函数均要求已在 tcpip_thread 上下文中调用。
// 注意：lwIP 的 tcp_pcb 仅有一个共享 callback_arg（通过 tcp_arg 设置），
// 因此同一 PCB 上的回调薄 sender（accept / connect / recv / sent / poll）不能并发挂起，
// 并且各连接态回调（connect / recv / sent / poll）内置 tcp_err 并通过 error 通道上报。
// 注意：带有 ::err_t* result 出参的回调原语均透传栈上未初始化变量，
// 强制约束下游必须在切换上下文（如 continues_on）或异步挂起前同步向 *result 赋值，否则程序未定义。

export namespace tcp
{
// 切换执行流至 lwIP tcpip_thread 上下文。
[[nodiscard]] constexpr auto ip() noexcept
{
	return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(::err_t)>(
		[](auto& context) noexcept -> void
		{
			using context_t = ::std::remove_reference_t<decltype(context)>;
			constexpr auto callback = +[](void* ctx) noexcept -> void
			{
				auto& c = *static_cast<context_t*>(ctx);
				::stdexec::set_value(::std::move(c.receiver));
			};
			if (auto const err = ::tcpip_callback(callback, &context); err != ERR_OK)
				::stdexec::set_error(::std::move(context.receiver), err);
		});
}

// 非所有权持有 ::tcp_pcb* 的观察者类，提供 lwIP Raw TCP 异步回调薄封装（禁止 nullptr 默认构造）。
struct listener_observer
{
	::tcp_pcb* _pcb;

	explicit constexpr listener_observer(::tcp_pcb* pcb) noexcept
		: _pcb{ pcb }
	{
		assert(_pcb != nullptr);
	}

	[[nodiscard]] constexpr ::tcp_pcb* handle() const noexcept { return _pcb; }

	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _pcb != nullptr; }

	// 等待一次 tcp_accept 回调（要求已在 tcpip_thread；LISTEN 态 PCB 按 lwIP 契约不能注册 tcp_err）。
	// 强制约束：下游必须在切换上下文前同步给 *result 赋值。
	[[nodiscard]] auto accept() const noexcept
	{
		assert(_pcb != nullptr);
		return ::exec::create<::stdexec::set_value_t(::err_t*, ::tcp_pcb*, ::err_t)>(
			[](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				auto const [pcb] = context.args;
				constexpr auto on_accept = +[](void* arg, ::tcp_pcb* newpcb, ::err_t err) noexcept -> ::err_t
				{
					auto& ac = *static_cast<context_t*>(arg);
					auto const [accepted_lp] = ac.args;
					::tcp_arg(accepted_lp, nullptr);
					::tcp_accept(accepted_lp, nullptr);
					::err_t result;
					::stdexec::set_value(::std::move(ac.receiver), &result, newpcb, err);
					return result;
				};
				::tcp_arg(pcb, &context);
				::tcp_accept(pcb, on_accept);
			},
			_pcb);
	}

	// 在当前 PCB 上发起 TCP 连接（要求已在 tcpip_thread）。
	// 强制约束：set_value 路径下游必须在切换上下文前同步给 *result 赋值。
	// 后置条件：set_error 路径统一保证 PCB 已被释放（同步失败由本原语关闭，异步失败由 lwIP 释放）。
	[[nodiscard]] auto connect(::ip_addr_t const& remote_ip, ::std::uint16_t remote_port) const noexcept
	{
		assert(_pcb != nullptr);
		return ::exec::create<::stdexec::set_value_t(::err_t*, ::tcp_pcb*, ::err_t), ::stdexec::set_error_t(::err_t)>(
			[](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				auto const& [p, rip, rport] = context.args;
				constexpr auto on_connected = +[](void* arg, ::tcp_pcb* tpcb, ::err_t err) noexcept -> ::err_t
				{
					auto& cc = *static_cast<context_t*>(arg);
					::tcp_arg(tpcb, nullptr);
					::tcp_err(tpcb, nullptr);
					::err_t result;
					::stdexec::set_value(::std::move(cc.receiver), &result, tpcb, err);
					return result;
				};
				constexpr auto on_err = +[](void* arg, ::err_t err) noexcept -> void
				{
					// lwIP 调用 err 回调时 PCB 已被释放，禁止再访问原 PCB。
					auto& cc = *static_cast<context_t*>(arg);
					::stdexec::set_error(::std::move(cc.receiver), err);
				};
				::tcp_arg(p, &context);
				::tcp_err(p, on_err);
				if (auto const err = ::tcp_connect(p, &rip, rport, on_connected); err != ERR_OK)
				{
					::tcp_arg(p, nullptr);
					::tcp_err(p, nullptr);
					::tcp_close(p);
					::stdexec::set_error(::std::move(context.receiver), err);
				}
			},
			_pcb, remote_ip, remote_port);
	}

	// 等待一次 tcp_recv 回调（要求已在 tcpip_thread，不做 tcp_recved/pbuf_free 策略）。
	// 强制约束：set_value 路径下游必须在切换上下文前同步给 *result 赋值。
	// 后置条件：set_error 路径触发时 PCB 已被 lwIP 释放，禁止再访问原 PCB。
	[[nodiscard]] auto recv() const noexcept
	{
		assert(_pcb != nullptr);
		return ::exec::create<::stdexec::set_value_t(::err_t*, ::tcp_pcb*, ::pbuf*, ::err_t), ::stdexec::set_error_t(::err_t)>(
			[](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				auto const [p_pcb] = context.args;
				constexpr auto on_recv = +[](void* arg, ::tcp_pcb* tpcb, ::pbuf* p, ::err_t err) noexcept -> ::err_t
				{
					auto& rc = *static_cast<context_t*>(arg);
					::tcp_arg(tpcb, nullptr);
					::tcp_recv(tpcb, nullptr);
					::tcp_err(tpcb, nullptr);
					::err_t result;
					::stdexec::set_value(::std::move(rc.receiver), &result, tpcb, p, err);
					return result;
				};
				constexpr auto on_err = +[](void* arg, ::err_t err_code) noexcept -> void
				{
					// lwIP 调用 err 回调时 PCB 已被释放，禁止再访问原 PCB。
					auto& ec = *static_cast<context_t*>(arg);
					::stdexec::set_error(::std::move(ec.receiver), err_code);
				};
				::tcp_arg(p_pcb, &context);
				::tcp_recv(p_pcb, on_recv);
				::tcp_err(p_pcb, on_err);
			},
			_pcb);
	}

	// 等待一次 tcp_sent 回调（要求已在 tcpip_thread）。
	// 强制约束：set_value 路径下游必须在切换上下文前同步给 *result 赋值。
	// 后置条件：set_error 路径触发时 PCB 已被 lwIP 释放，禁止再访问原 PCB。
	[[nodiscard]] auto sent() const noexcept
	{
		assert(_pcb != nullptr);
		return ::exec::create<::stdexec::set_value_t(::err_t*, ::tcp_pcb*, ::u16_t), ::stdexec::set_error_t(::err_t)>(
			[](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				auto const [p_pcb] = context.args;
				constexpr auto on_sent = +[](void* arg, ::tcp_pcb* tpcb, ::u16_t len) noexcept -> ::err_t
				{
					auto& sc = *static_cast<context_t*>(arg);
					::tcp_arg(tpcb, nullptr);
					::tcp_sent(tpcb, nullptr);
					::tcp_err(tpcb, nullptr);
					::err_t result;
					::stdexec::set_value(::std::move(sc.receiver), &result, tpcb, len);
					return result;
				};
				constexpr auto on_err = +[](void* arg, ::err_t err_code) noexcept -> void
				{
					// lwIP 调用 err 回调时 PCB 已被释放，禁止再访问原 PCB。
					auto& ec = *static_cast<context_t*>(arg);
					::stdexec::set_error(::std::move(ec.receiver), err_code);
				};
				::tcp_arg(p_pcb, &context);
				::tcp_sent(p_pcb, on_sent);
				::tcp_err(p_pcb, on_err);
			},
			_pcb);
	}

	// 等待一次 tcp_poll 回调（要求已在 tcpip_thread）。
	// 强制约束：set_value 路径下游必须在切换上下文前同步给 *result 赋值。
	// 后置条件：set_error 路径触发时 PCB 已被 lwIP 释放，禁止再访问原 PCB。
	[[nodiscard]] auto poll(::u8_t interval) const noexcept
	{
		assert(_pcb != nullptr);
		return ::exec::create<::stdexec::set_value_t(::err_t*, ::tcp_pcb*), ::stdexec::set_error_t(::err_t)>(
			[](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				auto const [p_pcb, iv] = context.args;
				constexpr auto on_poll = +[](void* arg, ::tcp_pcb* tpcb) noexcept -> ::err_t
				{
					auto& pc = *static_cast<context_t*>(arg);
					::tcp_arg(tpcb, nullptr);
					::tcp_poll(tpcb, nullptr, 0);
					::tcp_err(tpcb, nullptr);
					::err_t result;
					::stdexec::set_value(::std::move(pc.receiver), &result, tpcb);
					return result;
				};
				constexpr auto on_err = +[](void* arg, ::err_t err_code) noexcept -> void
				{
					// lwIP 调用 err 回调时 PCB 已被释放，禁止再访问原 PCB。
					auto& ec = *static_cast<context_t*>(arg);
					::stdexec::set_error(::std::move(ec.receiver), err_code);
				};
				::tcp_arg(p_pcb, &context);
				::tcp_poll(p_pcb, on_poll, iv);
				::tcp_err(p_pcb, on_err);
			},
			_pcb, interval);
	}
};
} // namespace tcp
