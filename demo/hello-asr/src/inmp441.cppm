module;

#include <cstdint>
#include <ranges>
#include <cstddef>
#include <span>
#include <bit>
#include <array>
#include <algorithm>
#include <cstring>
#include <memory>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/iterate.hpp>

#include "driver/i2s_std.h"
#include "esp_attr.h"
#include "esp_check.h"

#include <esp/run_loop.h>

export module asr.inmp441;

namespace inmp441_detail
{
struct handoff
{
	::gbus::esp::isr_run_loop<0>::event _event;
	// ISR 中不能用 array/span，故提前存好裸指针与长度供 memcpy 使用
	::std::byte* const _target;
	::std::size_t const _bytes;
	::std::uint32_t _next_index = 0;
	::std::uint32_t _delivered_index = 0;

	explicit handoff(::gbus::esp::isr_run_loop<0>::scheduler scheduler, ::std::span<::std::byte> target) noexcept
		: _event{ scheduler }
		, _target{ target.data() }
		, _bytes{ target.size() }
	{
	}

	static bool _on_recv(::i2s_chan_handle_t handle, ::i2s_event_data_t* event, void* user_ctx) noexcept;
};
}

export template<::std::size_t Samples>
struct i2s
{
	struct block
	{
		::std::uint32_t index;
		::std::span<::std::byte const> data;
	};

	::i2s_chan_handle_t _rx_chan;
	::std::array<::std::byte, Samples * sizeof(::std::uint32_t)> _buffer{};
	::inmp441_detail::handoff _handoff;
	bool _enabled = false;

	i2s(::i2s_chan_handle_t handle, ::gbus::esp::isr_run_loop<0>::scheduler scheduler) noexcept
		: _rx_chan{ handle }
		, _handoff{ scheduler, _buffer }
	{
		::i2s_event_callbacks_t cbs{
			.on_recv = &::inmp441_detail::handoff::_on_recv,
		};
		ESP_ERROR_CHECK(::i2s_channel_register_event_callback(_rx_chan, &cbs, &_handoff));
	}

	i2s(i2s const&) = delete;
	i2s& operator=(i2s const&) = delete;
	i2s(i2s&&) = delete;
	i2s& operator=(i2s&&) = delete;

	~i2s() noexcept
	{
		if (_enabled)
		{
			ESP_ERROR_CHECK(::i2s_channel_disable(_rx_chan));
		}
		::i2s_event_callbacks_t cbs{};
		ESP_ERROR_CHECK(::i2s_channel_register_event_callback(_rx_chan, &cbs, nullptr));
	}

	[[nodiscard]] auto receive_sequence() noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::let_value([this](auto&&) noexcept
			{
				return _handoff._event.incite([this]() noexcept { _enable(); })
					| ::stdexec::then([this]() noexcept
					{
						return block{ .index = _handoff._delivered_index, .data = _buffer };
					});
			}))
		;
	}

	void _enable() noexcept
	{
		if (_enabled)
		{
			return;
		}
		_enabled = true;
		ESP_ERROR_CHECK(::i2s_channel_enable(_rx_chan));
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

FORCE_IRAM_ATTR bool inmp441_detail::handoff::_on_recv(::i2s_chan_handle_t /*handle*/, ::i2s_event_data_t* event, void* user_ctx) noexcept
{
	auto const self = static_cast<::inmp441_detail::handoff*>(user_ctx);
	auto const index = self->_next_index;
	self->_next_index += static_cast<::std::uint32_t>(event->size / sizeof(::std::uint32_t));
	// 仅完整块交付，长度不符时跳过，避免跨界或残留音频进入下游
	if (event->size != self->_bytes)
	{
		return false;
	}
	auto node = self->_event.claim_from_isr();
	if (!node)
	{
		return false;
	}
	// 唯一一次固定上界拷贝；提交后不再触碰节点与共享缓冲
	::std::memcpy(self->_target, event->dma_buf, self->_bytes);
	self->_delivered_index = index;
	return self->_event.submit_from_isr(node);
}
