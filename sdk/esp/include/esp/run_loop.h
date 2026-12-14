#pragma once

#include <concepts>
#include <cstdint>
#include <exception>
#include <type_traits>

#include <stdexec/execution.hpp>

#include "./environment.h"

#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

namespace run_loop_impl {

// 编译期同步策略：AllowIsr == false 时完全不产生 ISR 判断分支，也不占用 IRAM
template <UBaseType_t NotifyIndex, bool AllowIsr>
struct sync_policy;

template <UBaseType_t NotifyIndex>
struct sync_policy<NotifyIndex, false> {
	portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

	[[gnu::always_inline]] void lock() noexcept {
		portENTER_CRITICAL(&_mux);
	}

	[[gnu::always_inline]] void unlock() noexcept {
		portEXIT_CRITICAL(&_mux);
	}

	[[gnu::always_inline]] void wait() noexcept {
		// pdTRUE: 退出时将通知计数清零（等效二值信号量语义，无丢唤醒风险）
		ulTaskNotifyTakeIndexed(NotifyIndex, pdTRUE, portMAX_DELAY);
	}

	[[gnu::always_inline]] void notify(TaskHandle_t waiter) noexcept {
		xTaskNotifyGiveIndexed(waiter, NotifyIndex);
	}
};

template <UBaseType_t NotifyIndex>
struct sync_policy<NotifyIndex, true> {
	portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

	IRAM_ATTR [[gnu::always_inline]] void lock() noexcept {
		portENTER_CRITICAL_SAFE(&_mux);
	}

	IRAM_ATTR [[gnu::always_inline]] void unlock() noexcept {
		portEXIT_CRITICAL_SAFE(&_mux);
	}

	[[gnu::always_inline]] void wait() noexcept {
		ulTaskNotifyTakeIndexed(NotifyIndex, pdTRUE, portMAX_DELAY);
	}

	IRAM_ATTR [[gnu::always_inline]] void notify(TaskHandle_t waiter) noexcept {
		if (xPortInIsrContext()) [[unlikely]] {
			BaseType_t higher_prio_woken = pdFALSE;
			vTaskNotifyGiveIndexedFromISR(waiter, NotifyIndex, &higher_prio_woken);
			if (higher_prio_woken == pdTRUE) {
				portYIELD_FROM_ISR();
			}
		} else {
			xTaskNotifyGiveIndexed(waiter, NotifyIndex);
		}
	}
};

template <UBaseType_t NotifyIndex = 0, bool AllowIsr = false>
class basic_run_loop {
	static_assert(NotifyIndex < configTASK_NOTIFICATION_ARRAY_ENTRIES, "NotifyIndex exceeds CONFIG_FREERTOS_TASK_NOTIFICATION_ARRAY_ENTRIES in sdkconfig");

	// 1:1 复刻 ::stdexec::__task 侵入式节点（ESP32 上 sizeof(task_type) == 8 字节）
	// 哨兵节点 _head 复用 _tail；普通任务节点复用 _execute 函数指针，避免虚表开销
	struct task_type {
		task_type* _next = this;
		union {
			void (*_execute)(task_type*) noexcept;
			task_type* _tail;
		};

		constexpr task_type() noexcept : _next(this), _tail(this) {}

		constexpr explicit task_type(void (*fn)(task_type*) noexcept) noexcept : _next(this), _execute(fn) {}

		task_type(const task_type&) = delete;
		task_type& operator=(const task_type&) = delete;
		task_type(task_type&&) = delete;
		task_type& operator=(task_type&&) = delete;

		[[gnu::always_inline]] void execute() noexcept {
			(*_execute)(this);
		}
	};

	// 普通 schedule 的启动哨兵：Action == no_action 时 start 直接入队；
	// 事件路径用真实动作替代它，先发布节点再触发外设
	struct no_action {};

	struct empty_pending {};

	struct isr_pending {
		task_type* _node = nullptr;
	};

	template <class Receiver, class Action = no_action>
	struct operation_type : task_type {
		using operation_state_concept = ::stdexec::operation_state_t;

		basic_run_loop* _loop;
		[[no_unique_address]] Action _action;
		[[no_unique_address]] Receiver _rcvr;

		static void _execute_impl(task_type* p) noexcept {
			auto* self = static_cast<operation_type*>(p);
			auto& rcvr = self->_rcvr;
			using stop_token_t = ::stdexec::stop_token_of_t<::stdexec::env_of_t<Receiver>>;

			if constexpr (::stdexec::unstoppable_token<stop_token_t>) {
				// 编译期零开销：不可取消的 receiver 不生成任何 stop_token 检查代码
				::stdexec::set_value(static_cast<Receiver&&>(rcvr));
			} else {
				if (::stdexec::get_stop_token(::stdexec::get_env(rcvr)).stop_requested()) {
					::stdexec::set_stopped(static_cast<Receiver&&>(rcvr));
				} else {
					::stdexec::set_value(static_cast<Receiver&&>(rcvr));
				}
			}
		}

		template <class Rcvr>
		explicit operation_type(basic_run_loop* loop, Action const& action, Rcvr&& rcvr) noexcept(std::is_nothrow_copy_constructible_v<Action> && std::is_nothrow_constructible_v<Receiver, Rcvr>) : task_type{&_execute_impl}, _loop{loop}, _action{action}, _rcvr{static_cast<Rcvr&&>(rcvr)} {}

		operation_type(const operation_type&) = delete;
		operation_type& operator=(const operation_type&) = delete;
		operation_type(operation_type&&) = delete;
		operation_type& operator=(operation_type&&) = delete;

		void start() & noexcept {
			if constexpr (std::same_as<Action, no_action>) {
				_loop->_push_back(this);
			} else {
				// 动作先搬到栈上：发布后节点可能被 ISR 立即完成并销毁，之后不得再访问本对象
				auto action = static_cast<Action&&>(_action);
				_loop->_publish(this);
				action();
			}
		}
	};

	template <class Action>
	struct schedule_task_type;

	struct scheduler_type {
		using scheduler_concept = ::stdexec::scheduler_t;

		basic_run_loop* _loop;

		[[nodiscard]] auto schedule() const noexcept -> schedule_task_type<no_action>;

		[[nodiscard]] auto query(::stdexec::get_forward_progress_guarantee_t) const noexcept -> ::stdexec::forward_progress_guarantee {
			return ::stdexec::forward_progress_guarantee::parallel;
		}

		template <class Tag, class... Env> requires(std::same_as<Tag, ::stdexec::set_value_t> || std::same_as<Tag, ::stdexec::set_stopped_t>)
		[[nodiscard]] auto query(::stdexec::get_completion_scheduler_t<Tag>, const Env&...) const noexcept -> scheduler_type {
			return *this;
		}

		friend bool operator==(const scheduler_type&, const scheduler_type&) noexcept = default;
	};

	template <class Action>
	struct schedule_task_type {
		using sender_concept = ::stdexec::sender_t;

		basic_run_loop* _loop;
		[[no_unique_address]] Action _action;

		struct env_type {
			basic_run_loop* _loop;

			template <class Tag, class... Env> requires(std::same_as<Tag, ::stdexec::set_value_t> || std::same_as<Tag, ::stdexec::set_stopped_t>)
			[[nodiscard]] auto query(::stdexec::get_completion_scheduler_t<Tag>, const Env&...) const noexcept -> scheduler_type {
				return scheduler_type{_loop};
			}
		};

		[[nodiscard]] auto get_env() const noexcept -> env_type {
			return env_type{_loop};
		}

		// 适配 P3557 / 2025+ ::stdexec 静态 consteval 签名推导
		template <class Self, class... Env>
		static consteval auto get_completion_signatures() noexcept {
			if constexpr (sizeof...(Env) == 1 && (::stdexec::unstoppable_token<::stdexec::stop_token_of_t<std::remove_cvref_t<Env>>> && ...)) {
				return ::stdexec::completion_signatures<::stdexec::set_value_t()>{};
			} else {
				return ::stdexec::completion_signatures<::stdexec::set_value_t(), ::stdexec::set_stopped_t()>{};
			}
		}

		// 适配 P2300R10 / 2024 ::stdexec 成员函数签名推导
		template <class Env>
		constexpr auto get_completion_signatures(const Env&) const noexcept {
			return get_completion_signatures<schedule_task_type, Env>();
		}

		template <::stdexec::receiver Receiver>
		auto connect(Receiver&& rcvr) const noexcept(std::is_nothrow_copy_constructible_v<Action> && std::is_nothrow_constructible_v<std::decay_t<Receiver>, Receiver>) -> operation_type<std::decay_t<Receiver>, Action> {
			// C++17 强制拷贝消除：直接在调用方栈/父操作状态中原地构造不可移动的 operation_type
			return operation_type<std::decay_t<Receiver>, Action>{_loop, _action, static_cast<Receiver&&>(rcvr)};
		}
	};

	enum class state_type : uint8_t {
		starting,
		running,
		finishing,
		finished,
	};

	task_type _head{};
	sync_policy<NotifyIndex, AllowIsr> _sync{};
	TaskHandle_t _waiter = nullptr;
	state_type _state = state_type::starting;

	[[gnu::always_inline]] void _push_back(task_type* t) noexcept {
		t->_next = &_head;

		_sync.lock();
		_head._tail = _head._tail->_next = t;
		TaskHandle_t w = _waiter;
		_waiter = nullptr;
		_sync.unlock();

		// 仅在消费者真实处于休眠武装态时触发通知；必须在临界区外调用 FreeRTOS API
		if (w != nullptr) [[unlikely]] {
			_sync.notify(w);
		}
	}

	task_type* _pop_front(TaskHandle_t self) noexcept {
		for (;;) {
			_sync.lock();
			if (_head._next != &_head) [[likely]] {
				task_type* t = _head._next;
				_head._next = t->_next;
				if (_head._tail == t) {
					_head._tail = &_head;
				}
				_waiter = nullptr;
				_sync.unlock();
				return t;
			}
			if (_state == state_type::finishing) [[unlikely]] {
				_state = state_type::finished;
				_waiter = nullptr;
				_sync.unlock();
				return nullptr;
			}
			_waiter = self;
			_sync.unlock();

			_sync.wait();
		}
	}

public:
	using scheduler = scheduler_type;

	basic_run_loop() noexcept = default;
	basic_run_loop(const basic_run_loop&) = delete;
	basic_run_loop& operator=(const basic_run_loop&) = delete;
	basic_run_loop(basic_run_loop&&) = delete;
	basic_run_loop& operator=(basic_run_loop&&) = delete;

	// 1:1 遵循 P2300 [exec.run.loop.ctor] 析构契约：队列非空或仍在运行时终止
	~basic_run_loop() {
		if (_head._next != &_head || _state == state_type::running) {
			std::terminate();
		}
	}

	[[nodiscard]] auto get_scheduler() noexcept -> scheduler_type {
		return scheduler_type{this};
	}

	void run() noexcept {
		// 仅在进入 run() 时获取一次当前 TaskHandle，热路径零查询开销
		const TaskHandle_t self = xTaskGetCurrentTaskHandle();

		_sync.lock();
		if (_state == state_type::starting) {
			_state = state_type::running;
		}
		_sync.unlock();

		for (task_type* t = nullptr; (t = _pop_front(self)) != nullptr;) {
			t->execute();
		}
	}

	[[gnu::always_inline]] void finish() noexcept {
		_sync.lock();
		_state = state_type::finishing;
		TaskHandle_t w = _waiter;
		_waiter = nullptr;
		_sync.unlock();

		if (w != nullptr) [[unlikely]] {
			_sync.notify(w);
		}
	}
};

template <UBaseType_t NotifyIndex, bool AllowIsr>
inline auto basic_run_loop<NotifyIndex, AllowIsr>::scheduler_type::schedule() const noexcept -> schedule_task_type {
	return schedule_task_type{_loop};
}

}

// 默认别名：纯任务间通信（最小代码体积与最高性能）
template<UBaseType_t NotifyIndex>
using run_loop = run_loop_impl::basic_run_loop<NotifyIndex, false>;
// 中断安全别名：支持从 GPIO / Timer / DMA ISR 中直接提交任务或结束循环
template<UBaseType_t NotifyIndex>
using isr_run_loop = run_loop_impl::basic_run_loop<NotifyIndex, true>;

static_assert(::stdexec::scheduler<run_loop<0>::scheduler>);
static_assert(::stdexec::scheduler<isr_run_loop<0>::scheduler>);

NAGISA_BUILD_LIB_DETAIL_END

NAGISA_BUILD_LIB_BEGIN

using details::run_loop;
using details::isr_run_loop;

NAGISA_BUILD_LIB_END

#include <nagisa/build_lib/destruct.h>
