module;

#include <cstdint>
#include <vector>
#include <ranges>
#include <cstddef>
#include <span>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/transform_each.hpp>
#include <exec/sequence/iterate.hpp>


#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

export module inmp441;

bool IRAM_ATTR on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx);

export struct inmp441
{
	::i2s_chan_handle_t rx_chan = nullptr;
	::std::size_t size = 0;

	inmp441(::i2s_chan_config_t handle)
	{
		::i2s_event_callbacks_t cbs{
			.on_recv = &::on_recv_cb,
		};
		auto result = ::i2s_channel_register_event_callback(rx_chan, &cbs, this);
		ESP_ERROR_CHECK(result);
		result = i2s_channel_enable(rx_chan);
		ESP_ERROR_CHECK(result);
	}
	~inmp441() noexcept
	{
		ESP_ERROR_CHECK(i2s_channel_disable(rx_chan));
		::i2s_event_callbacks_t empty{};
		ESP_ERROR_CHECK(i2s_channel_register_event_callback(rx_chan, &empty, nullptr));
	}

	constexpr auto receive_sequence(TaskHandle_t task) noexcept
	{
		return ::exec::iterate(::std::views::iota(0u))
			| ::exec::transform_each(::stdexec::then([this](::std::size_t index) noexcept{
				static_assert(sizeof(::std::uintptr_t) == sizeof(::std::uint32_t));
				::std::uint32_t buf_addr = 0;
				xTaskNotifyWait(0, 0xFFFFFFFF, &buf_addr, portMAX_DELAY);
				return ::std::span{ reinterpret_cast<::std::byte const*>(buf_addr), size };
			}))
		;
	}

	auto run() const noexcept
	{
		static_assert(sizeof(::std::uintptr_t) == sizeof(::std::uint32_t));
		::std::uint32_t buf_addr = 0;
		xTaskNotifyWait(0, 0xFFFFFFFF, &buf_addr, portMAX_DELAY);
		return ::std::span{ reinterpret_cast<::std::byte const*>(buf_addr), size };
	}
};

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
i2s_chan_handle_t rx_chan = nullptr;
std::uint16_t block_samples = 120;
AudioCallback on_audio = nullptr;

void capture_task(void*)
{
    // 按配置的 block_samples 一次性分配，避免原代码 raw[120] 越界风险
    std::vector<std::int32_t> raw(block_samples);
    std::vector<std::uint8_t> pcm(block_samples * 2);
    std::uint32_t index = 0;

    for (;;) {
        std::size_t received = 0;
        ESP_ERROR_CHECK(i2s_channel_read(
            rx_chan, raw.data(), raw.size() * sizeof(raw[0]), &received, 1000));
        if (received == 0 || (received % 4) != 0) {
            continue;
        }
        const auto samples = static_cast<std::uint16_t>(received / 4);
        for (std::uint16_t i = 0; i < samples; ++i) {
            const auto sample = static_cast<std::uint16_t>(raw[i] >> 16);
            pcm[i * 2] = sample & 0xff;
            pcm[i * 2 + 1] = sample >> 8;
        }
        if (on_audio) {
            on_audio(index, pcm.data(), samples);
        }
        index += samples;
    }
}
} // namespace detail

void start(const Config& cfg, AudioCallback cb)
{
    detail::block_samples = cfg.samples_per_block;
    detail::on_audio = cb;

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_frame_num = cfg.samples_per_block;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &detail::rx_chan));

    i2s_std_config_t std_cfg{};
    std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg.sample_rate);
    std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
    std_cfg.slot_cfg.slot_mask = cfg.right_channel ? I2S_STD_SLOT_RIGHT : I2S_STD_SLOT_LEFT;
    std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.bclk = cfg.bclk;
    std_cfg.gpio_cfg.ws = cfg.ws;
    std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.din = cfg.din;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(detail::rx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(detail::rx_chan));
    ESP_ERROR_CHECK(xTaskCreate(detail::capture_task, "i2s_mic", 4096, nullptr, 5, nullptr) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
}

module : private;

bool IRAM_ATTR on_recv_cb(i2s_chan_handle_t /*handle*/, i2s_event_data_t* event, void* user_ctx)
{
    auto* slot = static_cast<IsrSlot*>(user_ctx);
    slot->size = event->size;

    BaseType_t high_task_awoken = pdFALSE;
    // ESP-IDF v5.3+ 为一级指针 event->dma_buf；v5.0~v5.2 改为 *(void**)event->data
    xTaskNotifyFromISR(
        slot->task,
        reinterpret_cast<std::uint32_t>(event->dma_buf),
        eSetValueWithOverwrite,
        &high_task_awoken);
    return high_task_awoken == pdTRUE;
}
