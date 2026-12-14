#pragma once

#include <atomic>
#include <cassert>
#include <tuple>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>

namespace asr
{
template<class... Values>
struct trigger
{
	struct waiter
	{
		void* context = nullptr;
		void (*complete)(void*, Values...) noexcept = nullptr;
	};

	::std::atomic<waiter*> _pending = nullptr;

	static_assert(::std::atomic<waiter*>::is_always_lock_free);

	// 前置条件：同一时刻最多一个未完成的等待；发布后到 fire 前 operation state 不得销毁，
	// 取消由调用端经 continues_on/iterate 观察 stopped
	template<class F>
		requires ::std::is_nothrow_move_constructible_v<F> && ::std::is_nothrow_invocable_v<F&>
	[[nodiscard]] auto incite(F f) noexcept
	{
		return ::exec::create<::stdexec::set_value_t(Values...)>(
			[this, f = ::std::move(f)](auto& context) mutable noexcept
			{
				using receiver = ::std::remove_reference_t<decltype(context.receiver)>;
				assert(_pending.load(::std::memory_order::relaxed) == nullptr);
				auto& slot = ::std::get<0>(context.args);
				slot = waiter{
					.context = &context.receiver,
					.complete = +[](void* that, Values... values) noexcept
					{
						::stdexec::set_value(::std::move(*static_cast<receiver*>(that)), static_cast<Values&&>(values)...);
					},
				};
				// 发布前先搬到栈上：另一核可能立即 fire 并销毁持有 f 的 operation state
				auto action = ::std::move(f);
				_pending.store(&slot, ::std::memory_order::release);
				action();
			},
			waiter{}
		);
	}

	// 无 waiter 丢弃、不缓存；重入只消费当次这一个
	void fire(Values... values) noexcept
	{
		if (auto pending = _pending.exchange(nullptr, ::std::memory_order::acquire))
		{
			pending->complete(pending->context, static_cast<Values&&>(values)...);
		}
	}
};
}
