#pragma once

#include <span>
#include <ranges>

#include <stdexec/execution.hpp>
#include <exec/create.hpp>
#include <exec/sequence_senders.hpp>
#include <exec/sequence/iterate.hpp>
#include <exec/sequence/transform_each.hpp>

#include "driver/i2c_master.h"

#include <nagisa/txrx/port.h>

#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

struct i2c_master
{
    i2c_master_dev_handle_t handle;

    constexpr auto start() const noexcept
    {
        return ::i2c_operation_job_t{ .command = I2C_MASTER_CMD_START, };
    }
    constexpr auto stop() const noexcept
    {
        return ::i2c_operation_job_t{ .command = I2C_MASTER_CMD_STOP, };
    }

    constexpr ::exec::sequence_sender auto communicate(::nagisa::txrx::range_t, ::std::span<::i2c_operation_job_t> jobs) noexcept
    {
        return ::exec::iterate(::std::views::iota(0u, ::std::ranges::size(jobs)))
            | ::exec::transform_each(::stdexec::then([](::i2c_operation_job_t job)
                {

                }))
        return ::exec::create<
            ::stdexec::set_value_t(esp_err_t)
            , ::stdexec::set_error_t(esp_err_t)
        >([this, job](auto& context) noexcept {
            auto result = ::i2c_master_execute_defined_operations(handle, job.data(), job.size(), )
        });
    }
};

NAGISA_BUILD_LIB_DETAIL_END

NAGISA_BUILD_LIB_BEGIN


NAGISA_BUILD_LIB_END

#include <nagisa/build_lib/destruct.h>
