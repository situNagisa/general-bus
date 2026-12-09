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

export module inmp441;

bool IRAM_ATTR on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx);

export struct i2s
{
	::i2s_chan_handle_t rx_chan = nullptr;
	::std::size_t size = 0;
	::TaskHandle_t task = nullptr;

	explicit i2s(::i2s_chan_handle_t handle)
		: rx_chan{ handle }
	{
		::i2s_event_callbacks_t cbs{
			.on_recv = &::on_recv_cb,
		};
		auto result = ::i2s_channel_register_event_callback(rx_chan, &cbs, this);
		ESP_ERROR_CHECK(result);
	}

	[[nodiscard]] auto start_receive() const noexcept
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
		auto result = ::i2s_channel_enable(rx_chan);
		ESP_ERROR_CHECK(result);
		return guard{ rx_chan };
	}

	constexpr auto receive_sequence() noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::then([this](::std::size_t index) noexcept{
				static_assert(sizeof(::std::uintptr_t) == sizeof(::std::uint32_t));
				assert(xTaskGetCurrentTaskHandle() == task);
				::std::uint32_t buf_addr = 0;
				xTaskNotifyWait(0, 0xFFFFFFFF, &buf_addr, portMAX_DELAY);
				return ::std::span{ reinterpret_cast<::std::byte const*>(buf_addr), size };
			}))
		;
	}
};

namespace inmp441
{
	constexpr auto extract_samples() noexcept
	{
		return ::std::views::chunk(sizeof(::std::uint32_t))
			| ::std::views::transform([](auto&& window) noexcept
			{
				auto slot = ::std::uint32_t{};
				if constexpr (::std::contiguous_iterator<::std::ranges::iterator_t<decltype(window)>>)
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
				// 高 24 位是样本，低 8 位是麦克风高阻期间外设读到的电平，不是数据
				return static_cast<::std::int32_t>(slot & 0xFFFFFF00u);
			});
	}
}

using AudioCallback = void (*)(std::uint32_t index, const std::uint8_t* pcm, std::uint16_t samples);

struct Config {
    std::uint32_t sample_rate = 16000;
    std::uint16_t samples_per_block = 120;
    bool right_channel = false;
    gpio_num_t bclk = GPIO_NUM_8;
    gpio_num_t ws = GPIO_NUM_18;
    gpio_num_t din = GPIO_NUM_6;
};

namespace detail {
std::uint16_t block_samples = 120;
AudioCallback on_audio = nullptr;

void capture_task(void* arg)
{
	i2s mic{ static_cast<::i2s_chan_handle_t>(arg) };
	// ISR 用 mic.task 通知接收任务，必须在 start_receive 使能之前设好
	mic.task = xTaskGetCurrentTaskHandle();
	auto receive = mic.start_receive();
	::std::vector<::std::uint8_t> pcm(block_samples * 2);
	::std::uint32_t index = 0;

	::stdexec::sync_wait(
		mic.receive_sequence()
		| ::exec::transform_each(::stdexec::then([&](::std::span<::std::byte const> block) noexcept
		{
			auto const samples = block | inmp441::extract_samples();
			assert(::std::ranges::size(samples) <= pcm.size() / 2);
			::std::uint16_t count = 0;
			for (auto const sample : samples)
			{
				auto const pcm16 = static_cast<::std::uint16_t>(sample >> 16);
				pcm[count * 2] = pcm16 & 0xff;
				pcm[count * 2 + 1] = pcm16 >> 8;
				++count;
			}
			if (on_audio)
			{
				on_audio(index, pcm.data(), count);
			}
			index += count;
		}))
		| ::exec::ignore_all_values());
}
} // namespace detail

void start(const Config& cfg, AudioCallback cb)
{
	detail::block_samples = cfg.samples_per_block;
	detail::on_audio = cb;

	i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
	chan_cfg.dma_frame_num = cfg.samples_per_block;
	i2s_chan_handle_t rx_chan = nullptr;
	ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &rx_chan));

	i2s_std_config_t std_cfg{};
	std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg.sample_rate);
	std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
	std_cfg.slot_cfg.slot_mask = cfg.right_channel ? I2S_STD_SLOT_RIGHT : I2S_STD_SLOT_LEFT;
	std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
	std_cfg.gpio_cfg.bclk = cfg.bclk;
	std_cfg.gpio_cfg.ws = cfg.ws;
	std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
	std_cfg.gpio_cfg.din = cfg.din;

	ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &std_cfg));
	ESP_ERROR_CHECK(xTaskCreate(detail::capture_task, "i2s_mic", 4096, rx_chan, 5, nullptr) == pdPASS
						? ESP_OK
						: ESP_ERR_NO_MEM);
}

module : private;

bool on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx)
{
    auto& self = *static_cast<i2s*>(user_ctx);
    self.size = event->size;

    BaseType_t high_task_awoken = pdFALSE;
    // ESP-IDF v5.3+ 为一级指针 event->dma_buf；v5.0~v5.2 改为 *(void**)event->data
    xTaskNotifyFromISR(
        self.task,
        reinterpret_cast<std::uint32_t>(event->dma_buf),
        eSetValueWithOverwrite,
        &high_task_awoken);
    return high_task_awoken == pdTRUE;
}
