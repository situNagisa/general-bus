cmake_minimum_required(VERSION 4.0)

# esp-clang ships no clang-scan-deps, which CMake needs to scan C++ modules.
if(NOT CMAKE_CXX_COMPILER_CLANG_SCAN_DEPS)
    if(WIN32)
        set(_gbus_scan_deps "${CMAKE_CURRENT_LIST_DIR}/cmake/bin/esp-clang-scan-deps.cmd")
    else()
        set(_gbus_scan_deps "${CMAKE_CURRENT_LIST_DIR}/cmake/bin/esp-clang-scan-deps")
    endif()
    set(CMAKE_CXX_COMPILER_CLANG_SCAN_DEPS "${_gbus_scan_deps}" CACHE FILEPATH "clang-scan-deps used to scan C++ modules" FORCE)
endif()

project(gbus VERSION 0.1.0 LANGUAGES NONE)

enable_language(C CXX ASM)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

set(GBUS_DEMO "" CACHE STRING "Single demo name under demo/ to build")
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "Install directory" FORCE)
endif()

include(GBusEsp)

if(GBUS_DEMO)
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/demo/${GBUS_DEMO}/CMakeLists.txt")
        message(FATAL_ERROR "Unknown GBUS_DEMO: ${GBUS_DEMO}")
    endif()
    add_subdirectory("demo/${GBUS_DEMO}")
endif()


