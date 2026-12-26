module;

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>

#include <stdexec/execution.hpp>

#include "driver/i2c_master.h"
#include "esp_err.h"

export module imu.jy901b;
import imu.i2c;

export namespace jy901b
{
inline constexpr ::std::uint8_t i2c_address = 0x50;

enum class save_mode : ::std::uint16_t
{
	save = 0x0000,
	reboot = 0x00ff,
	reset = 0x0001,
};

enum class cal_mode : ::std::uint16_t
{
	normal = 0x0000,
	acceleration = 0x0001,
};

enum class key_mode : ::std::uint16_t
{
	lock = 0x0000,
	unlock = 0xb588,
};

enum class acc_range_mode : ::std::uint16_t
{
	_2g = 0x00,
	_4g = 0x01,
	_8g = 0x02,
	_16g = 0x03,
};

struct sensor
{
	i2c_master_dev_observer _dev;

	explicit constexpr sensor(i2c_master_dev_observer dev) noexcept
		: _dev{ dev }
	{}

	// Common async register read via low-level I2C execute (START -> WRITE -> repeated START -> WRITE -> READ -> STOP).
	// Does not check ready state; caller is responsible for probing/ready checks.
	[[nodiscard]] auto poll(::std::uint8_t reg, ::std::span<::std::byte> out) const noexcept
	{
		assert(out.size() >= 2);
		struct read_state
		{
			::std::uint8_t write_hdr[2]{};
			::std::uint8_t read_addr{};
			::std::array<::i2c_operation_job_t, 7> ops{};
		};

		return ::stdexec::just(read_state{
				.write_hdr = { static_cast<::std::uint8_t>(i2c_address << 1), reg },
				.read_addr = static_cast<::std::uint8_t>((i2c_address << 1) | 1),
			})
			| ::stdexec::let_value([dev = _dev, out](read_state& st) noexcept
			{
				auto* dst = reinterpret_cast<::std::uint8_t*>(out.data());
				st.ops = { {
					{ .command = I2C_MASTER_CMD_START },
					{ .command = I2C_MASTER_CMD_WRITE, .write = { .ack_check = true, .data = st.write_hdr, .total_bytes = sizeof(st.write_hdr) } },
					{ .command = I2C_MASTER_CMD_START },
					{ .command = I2C_MASTER_CMD_WRITE, .write = { .ack_check = true, .data = &st.read_addr, .total_bytes = 1 } },
					{ .command = I2C_MASTER_CMD_READ, .read = { .ack_value = I2C_ACK_VAL, .data = dst, .total_bytes = out.size() - 1 } },
					{ .command = I2C_MASTER_CMD_READ, .read = { .ack_value = I2C_NACK_VAL, .data = dst + out.size() - 1, .total_bytes = 1 } },
					{ .command = I2C_MASTER_CMD_STOP },
				} };
				return dev.execute(st.ops);
			});
	}

	[[nodiscard]] auto save() const noexcept
	{
		return ::stdexec::just(::std::array<::std::byte, 2>{})
			| ::stdexec::let_value([this](::std::array<::std::byte, 2>& buf) noexcept
			{
				return poll(0x00, buf) | ::stdexec::then([&buf]() noexcept
				{
					return static_cast<save_mode>(
						static_cast<::std::uint16_t>(buf[0]) | (static_cast<::std::uint16_t>(buf[1]) << 8));
				});
			});
	}

	[[nodiscard]] auto calsw() const noexcept
	{
		return ::stdexec::just(::std::array<::std::byte, 2>{})
			| ::stdexec::let_value([this](::std::array<::std::byte, 2>& buf) noexcept
			{
				return poll(0x01, buf) | ::stdexec::then([&buf]() noexcept
				{
					return static_cast<cal_mode>(
						static_cast<::std::uint16_t>(buf[0]) | (static_cast<::std::uint16_t>(buf[1]) << 8));
				});
			});
	}

	[[nodiscard]] auto key() const noexcept
	{
		return ::stdexec::just(::std::array<::std::byte, 2>{})
			| ::stdexec::let_value([this](::std::array<::std::byte, 2>& buf) noexcept
			{
				return poll(0x1e, buf) | ::stdexec::then([&buf]() noexcept
				{
					return static_cast<key_mode>(
						static_cast<::std::uint16_t>(buf[0]) | (static_cast<::std::uint16_t>(buf[1]) << 8));
				});
			});
	}

	[[nodiscard]] auto acc_range() const noexcept
	{
		return ::stdexec::just(::std::array<::std::byte, 2>{})
			| ::stdexec::let_value([this](::std::array<::std::byte, 2>& buf) noexcept
			{
				return poll(0x21, buf) | ::stdexec::then([&buf]() noexcept
				{
					return static_cast<acc_range_mode>(
						static_cast<::std::uint16_t>(buf[0]) | (static_cast<::std::uint16_t>(buf[1]) << 8));
				});
			});
	}

	[[nodiscard]] auto ax(::std::span<::std::byte> out) const noexcept
	{
		return poll(0x34, out);
	}
};
} // namespace jy901b

module : private;
