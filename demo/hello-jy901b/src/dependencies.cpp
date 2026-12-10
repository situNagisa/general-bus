#include <stdexec/execution.hpp>

#include <esp/run_loop.h>
#include <esp/i2c.h>

extern "C" void check_dependencies()
{
    auto sender = stdexec::just();
    static_assert(stdexec::sender<decltype(sender)>);
}
