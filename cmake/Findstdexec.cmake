set(stdexec_INCLUDE_DIR "$ENV{NAGISA_LIBRARY_ROOT}/stdexec/include")
if(NOT EXISTS "${stdexec_INCLUDE_DIR}/stdexec/execution.hpp")
    set(stdexec_INCLUDE_DIR "stdexec_INCLUDE_DIR-NOTFOUND")
endif()
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(stdexec REQUIRED_VARS stdexec_INCLUDE_DIR)

if(stdexec_FOUND AND NOT TARGET STDEXEC::stdexec)
    find_package(Threads REQUIRED)
    add_library(STDEXEC::stdexec INTERFACE IMPORTED)
    set_target_properties(STDEXEC::stdexec PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${stdexec_INCLUDE_DIR}"
        INTERFACE_COMPILE_FEATURES cxx_std_20
        INTERFACE_LINK_LIBRARIES Threads::Threads)
endif()
