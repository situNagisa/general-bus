cmake_minimum_required(VERSION 4.0)
project(gbus VERSION 0.1.0 LANGUAGES NONE)

enable_language(C CXX ASM)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

set(GBUS_DEMO "" CACHE STRING "Single demo name under demo/ to build")
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "Install directory" FORCE)
endif()

include(GbusEsp)
add_subdirectory(sdk/esp)

if(GBUS_DEMO)
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/demo/${GBUS_DEMO}/CMakeLists.txt")
        message(FATAL_ERROR "Unknown GBUS_DEMO: ${GBUS_DEMO}")
    endif()
    add_subdirectory("demo/${GBUS_DEMO}")
endif()


