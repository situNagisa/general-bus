module;

#include <cstdint>
#include <vector>
#include <ranges>
#include <cstddef>
#include <span>
#include <cassert>
#include <utility>
#include <bit>
#include <array>
#include <algorithm>
#include <cstring>
#include <memory>
#include <iterator>
#include <type_traits>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/ignore_all_values.hpp>

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp/run_loop.h>

export module asr.inmp441;

bool IRAM_ATTR on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx);

export struct i2s
{
	::i2s_chan_handle_t _rx_chan = nullptr;
	::std::size_t _size = 0;
	::TaskHandle_t _task = nullptr;

	explicit i2s(::i2s_chan_handle_t handle)
		: _rx_chan{ handle }
	{
		::i2s_event_callbacks_t cbs{
			.on_recv = &::on_recv_cb,
		};
		auto result = ::i2s_channel_register_event_callback(_rx_chan, &cbs, this);
		ESP_ERROR_CHECK(result);
	}

	[[nodiscard]] auto start_receive(::TaskHandle_t task) noexcept
	{
		struct guard
		{
			::i2s_chan_handle_t rx_chan;

			constexpr explicit guard(::i2s_chan_handle_t rx_chan) noexcept : rx_chan{ rx_chan } {}
			constexpr guard(guard const&) = delete;
			constexpr guard& operator=(guard const&) = delete;
			constexpr guard(guard&& other) noexcept : rx_chan{ ::std::exchange(other.rx_chan, nullptr) } {}
			guard& operator=(guard&& other) noexcept
			{
				if (this != &other)
				{
					_release();
					rx_chan = ::std::exchange(other.rx_chan, nullptr);
				}
				return *this;
			}
			~guard() noexcept{ _release(); }

			void _release() noexcept
			{
				if (rx_chan)
				{
					ESP_ERROR_CHECK(::i2s_channel_disable(rx_chan));
					rx_chan = nullptr;
				}
			}
		};
		_task = task;
		auto result = ::i2s_channel_enable(_rx_chan);
		ESP_ERROR_CHECK(result);
		return guard{ _rx_chan };
	}

	constexpr auto receive_sequence() noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::then([this](::std::size_t index) noexcept{
				static_assert(sizeof(::std::uintptr_t) == sizeof(::std::uint32_t));
				assert(xTaskGetCurrentTaskHandle() == _task);
				::std::uint32_t buf_addr = 0;
				xTaskNotifyWait(0, 0xFFFFFFFF, &buf_addr, portMAX_DELAY);
				return ::std::span{ reinterpret_cast<::std::byte const*>(buf_addr), _size };
			}))
		;
	}
};

export namespace inmp441
{
	inline constexpr auto range_to_uint32 = [](auto&& window) constexpr noexcept
	{
		auto slot = ::std::uint32_t{};
		if constexpr (::std::ranges::contiguous_range<decltype(window)>)
		{
			if consteval
			{
				::std::array<::std::byte, sizeof(slot)> bytes{};
				::std::ranges::copy(::std::forward<decltype(window)>(window), bytes.begin());
				slot = ::std::bit_cast<::std::uint32_t>(bytes);
			}
			else
			{
				::std::memcpy(&slot, ::std::to_address(::std::ranges::begin(window)), sizeof(slot));
			}
		}
		else
		{
			::std::array<::std::byte, sizeof(slot)> bytes{};
			::std::ranges::copy(::std::forward<decltype(window)>(window), bytes.begin());
			slot = ::std::bit_cast<::std::uint32_t>(bytes);
		}
		// I2S 外设按小端把 32 位槽写进 DMA 缓冲（rx_big_endian 复位为 0），主机字节序不同才要交换
		if constexpr (::std::endian::native != ::std::endian::little)
		{
			slot = ::std::byteswap(slot);
		}
		return slot;
	};
	constexpr auto extract_sample(::std::uint32_t value) noexcept
	{
		return  static_cast<::std::int32_t>(value & 0xFFFFFF00u);
	}
	constexpr auto sample_to_pcm(::std::int32_t sample) noexcept
	{
		auto pcm16 = static_cast<::std::uint16_t>(sample >> 16);
		return ::std::array<::std::byte, 2>{
			static_cast<::std::byte>(pcm16 & 0xff),
			static_cast<::std::byte>(pcm16 >> 8)
		};
	}
}

module : private;

bool on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx)
{
	auto& self = *static_cast<i2s*>(user_ctx);
	self._size = event->size;

	BaseType_t high_task_awoken = pdFALSE;
	// ESP-IDF v5.3+ 为一级指针 event->dma_buf；v5.0~v5.2 改为 *(void**)event->data
	xTaskNotifyFromISR(
		self._task,
		reinterpret_cast<std::uint32_t>(event->dma_buf),
		eSetValueWithOverwrite,
		&high_task_awoken);
	return high_task_awoken == pdTRUE;
}
