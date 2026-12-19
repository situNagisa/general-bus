#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_log.h"
#include "esp_timer.h"

namespace asr
{
struct send_stats
{
	::std::int64_t start = 0;
	::std::uint32_t bytes = 0;
	unsigned attempts = 0;
	unsigned errors = 0;
	unsigned total_us = 0;
	unsigned max_us = 0;

	void record(char const* link, ::std::int64_t before, ::std::size_t accepted, int error) noexcept
	{
		auto const now = esp_timer_get_time();
		auto const duration = static_cast<unsigned>(now - before);
		if (start == 0)
			start = before;
		bytes += accepted;
		++attempts;
		errors += error != 0;
		total_us += duration;
		if (duration > max_us)
			max_us = duration;
		auto const elapsed = now - start;
		if (elapsed < 5000000)
			return;

		auto const kbps = static_cast<unsigned>(bytes * 8000ULL / elapsed);
		ESP_LOGI("hello-asr", "%s TX %u kbit/s, send avg/max %u/%u us, frames %u, errors %u",
			link, kbps, total_us / attempts, max_us, attempts, errors);
		*this = { .start = now };
	}
};
}
