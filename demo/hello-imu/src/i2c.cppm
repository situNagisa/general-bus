module;

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <utility>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>

#include "driver/i2c_master.h"
#include "esp_err.h"

export module imu.i2c;

export struct i2c_master_bus
{
	::i2c_master_bus_handle_t _bus = nullptr;

	explicit constexpr i2c_master_bus(::i2c_master_bus_handle_t bus = nullptr) noexcept
		: _bus{ bus }
	{}

	i2c_master_bus(i2c_master_bus const&) = delete;
	i2c_master_bus& operator=(i2c_master_bus const&) = delete;

	constexpr i2c_master_bus(i2c_master_bus&& other) noexcept
		: _bus{ ::std::exchange(other._bus, nullptr) }
	{}

	i2c_master_bus& operator=(i2c_master_bus&& other) noexcept
	{
		if (this != &other)
		{
			close();
			_bus = ::std::exchange(other._bus, nullptr);
		}
		return *this;
	}

	~i2c_master_bus() noexcept { close(); }

	[[nodiscard]] constexpr ::i2c_master_bus_handle_t handle() const noexcept { return _bus; }

	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _bus != nullptr; }

	void close() noexcept
	{
		if (_bus != nullptr)
			ESP_ERROR_CHECK_WITHOUT_ABORT(::i2c_del_master_bus(::std::exchange(_bus, nullptr)));
	}

	[[nodiscard]] esp_err_t probe(::std::uint8_t address, int timeout_ms = 100) const noexcept;
};

export struct i2c_master_dev_observer
{
	::i2c_master_dev_handle_t _dev = nullptr;

	explicit constexpr i2c_master_dev_observer(::i2c_master_dev_handle_t dev = nullptr) noexcept
		: _dev{ dev }
	{}

	[[nodiscard]] constexpr ::i2c_master_dev_handle_t handle() const noexcept { return _dev; }

	[[nodiscard]] constexpr explicit operator bool() const noexcept { return _dev != nullptr; }

	[[nodiscard]] esp_err_t write_read(
		::std::span<::std::byte const> write_buffer,
		::std::span<::std::byte> read_buffer,
		int timeout_ms = 100) const noexcept;

	// Non-reentrant async wrapper around ESP-IDF's low-level I2C command stream.
	// Requires the parent bus to be created with trans_queue_depth != 0.
	[[nodiscard]] auto execute(::std::span<::i2c_operation_job_t> ops) const noexcept
	{
		assert(_dev != nullptr);
		return ::exec::create<::stdexec::set_value_t(), ::stdexec::set_error_t(esp_err_t)>(
			[dev = _dev, ops](auto& context) noexcept -> void
			{
				using context_t = ::std::remove_reference_t<decltype(context)>;
				::i2c_master_event_callbacks_t cbs{};
				cbs.on_trans_done = +[](
					::i2c_master_dev_handle_t d,
					::i2c_master_event_data_t const* evt_data,
					void* arg) noexcept -> bool
				{
					::i2c_master_event_callbacks_t empty{};
					::i2c_master_register_event_callbacks(d, &empty, nullptr);
					auto& ctx = *static_cast<context_t*>(arg);
					if (evt_data->event == I2C_EVENT_DONE)
						::stdexec::set_value(::std::move(ctx.receiver));
					else if (evt_data->event == I2C_EVENT_NACK)
						::stdexec::set_error(::std::move(ctx.receiver), ESP_ERR_NOT_FOUND);
					else
						::stdexec::set_error(::std::move(ctx.receiver), ESP_ERR_TIMEOUT);
					return false;
				};
				auto const reg = ::i2c_master_register_event_callbacks(dev, &cbs, &context);
				assert(reg != ESP_ERR_INVALID_STATE);
				if (reg != ESP_OK)
				{
					::stdexec::set_error(::std::move(context.receiver), reg);
					return;
				}
				if (auto const result = ::i2c_master_execute_defined_operations(dev, ops.data(), ops.size(), 0); result != ESP_OK)
				{
					::i2c_master_event_callbacks_t empty{};
					::i2c_master_register_event_callbacks(dev, &empty, nullptr);
					::stdexec::set_error(::std::move(context.receiver), result);
				}
			});
	}
};

export struct i2c_master_dev : i2c_master_dev_observer
{
	using base_type = i2c_master_dev_observer;

	explicit constexpr i2c_master_dev(::i2c_master_dev_handle_t dev = nullptr) noexcept
		: base_type{ dev }
	{}

	i2c_master_dev(i2c_master_dev const&) = delete;
	i2c_master_dev& operator=(i2c_master_dev const&) = delete;

	constexpr i2c_master_dev(i2c_master_dev&& other) noexcept
		: base_type{ ::std::exchange(other._dev, nullptr) }
	{}

	i2c_master_dev& operator=(i2c_master_dev&& other) noexcept
	{
		if (this != &other)
		{
			close();
			_dev = ::std::exchange(other._dev, nullptr);
		}
		return *this;
	}

	~i2c_master_dev() noexcept { close(); }

	void close() noexcept
	{
		if (_dev != nullptr)
			ESP_ERROR_CHECK_WITHOUT_ABORT(::i2c_master_bus_rm_device(::std::exchange(_dev, nullptr)));
	}
};

module : private;

esp_err_t i2c_master_bus::probe(::std::uint8_t address, int timeout_ms) const noexcept
{
	assert(_bus != nullptr);
	return ::i2c_master_probe(_bus, address, timeout_ms);
}

esp_err_t i2c_master_dev_observer::write_read(
	::std::span<::std::byte const> write_buffer,
	::std::span<::std::byte> read_buffer,
	int timeout_ms) const noexcept
{
	assert(_dev != nullptr);
	return ::i2c_master_transmit_receive(
		_dev,
		reinterpret_cast<::std::uint8_t const*>(write_buffer.data()), write_buffer.size(),
		reinterpret_cast<::std::uint8_t*>(read_buffer.data()), read_buffer.size(),
		timeout_ms);
}
