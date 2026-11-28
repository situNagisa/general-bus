cmake_minimum_required(VERSION 4.4)

# Toolchain selection must happen before the first project() call.
set(PROJECT_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

set(GBUS_PROJECT "" CACHE STRING "Project to build (hello-esp)")
set_property(CACHE GBUS_PROJECT PROPERTY STRINGS "" hello-esp)

if(GBUS_PROJECT STREQUAL "hello-esp")
    find_package(ESP-IDF 6.3 REQUIRED MODULE)

    set(IDF_TARGET esp32s3 CACHE STRING "ESP-IDF target")
    if(NOT IDF_TARGET STREQUAL "esp32s3")
        message(FATAL_ERROR "This demo requires IDF_TARGET=esp32s3")
    endif()
    set(GBUS_ESP_COMPILER gcc CACHE STRING "ESP compiler: gcc or clang")
    set_property(CACHE GBUS_ESP_COMPILER PROPERTY STRINGS gcc clang)
    if(GBUS_ESP_COMPILER STREQUAL "gcc")
        set(_esp_toolchain toolchain-esp32s3.cmake)
    elseif(GBUS_ESP_COMPILER STREQUAL "clang")
        set(_esp_toolchain toolchain-clang-esp32s3.cmake)
    else()
        message(FATAL_ERROR "GBUS_ESP_COMPILER must be gcc or clang")
    endif()
    set(CMAKE_TOOLCHAIN_FILE "${ESP_IDF_ROOT}/tools/cmake/${_esp_toolchain}"
        CACHE FILEPATH "ESP32-S3 toolchain")
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
elseif(NOT GBUS_PROJECT STREQUAL "")
    message(FATAL_ERROR "Unknown GBUS_PROJECT '${GBUS_PROJECT}'. Available: hello-esp")
endif()

project(gbus VERSION 0.1.0 LANGUAGES NONE)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "Install directory" FORCE)
endif()

if(GBUS_PROJECT STREQUAL "hello-esp")
    enable_language(C CXX ASM)
    add_subdirectory(demo/hello-esp)
else()
    message(STATUS "No project selected. Use cmake --preset hello-esp to build the demo.")
endif()
