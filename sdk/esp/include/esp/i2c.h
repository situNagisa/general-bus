#pragma once

#include <stdexec/execution.hpp>

#include <driver/i2c_master.h>

#include "./environment.h"

NAGISA_BUILD_LIB_DETAIL_BEGIN

struct i2c_port
{
    i2c_master_dev_handle_t handle;


    constexpr auto send() noexcept
    {

    }
};

NAGISA_BUILD_LIB_DETAIL_END

NAGISA_BUILD_LIB_BEGIN


NAGISA_BUILD_LIB_END

#include <nagisa/build_lib/destruct.h>
