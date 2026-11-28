#include <esp/i2c.h>
#include <stdexec/execution.hpp>

extern "C" void check_dependencies()
{
    auto sender = stdexec::just();
    static_assert(stdexec::sender<decltype(sender)>);
}
