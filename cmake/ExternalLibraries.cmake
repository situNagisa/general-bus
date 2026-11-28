include_guard(GLOBAL)

function(gbus_find_nagisa)
    if(TARGET nagisa::build_lib)
        return()
    endif()
    find_path(NAGISA_ROOT NAMES libs/build_lib/CMakeLists.txt HINTS ENV NAGISA_ROOT REQUIRED)
    add_subdirectory("${NAGISA_ROOT}/libs/build_lib"
        "${CMAKE_BINARY_DIR}/external/nagisa-build-lib" EXCLUDE_FROM_ALL)
endfunction()

function(gbus_find_stdexec)
    if(TARGET STDEXEC::stdexec)
        return()
    endif()
    find_path(STDEXEC_ROOT NAMES include/stdexec/execution.hpp
        HINTS "$ENV{NAGISA_LIBRARY_ROOT}/stdexec" REQUIRED)
    set(STDEXEC_BUILD_TESTS OFF)
    set(STDEXEC_BUILD_EXAMPLES OFF)
    set(STDEXEC_BUILD_DOCS OFF)
    set(STDEXEC_BUILD_MODULES OFF)
    set(STDEXEC_INSTALL OFF)
    add_subdirectory("${STDEXEC_ROOT}" "${CMAKE_BINARY_DIR}/external/stdexec" EXCLUDE_FROM_ALL)
endfunction()
