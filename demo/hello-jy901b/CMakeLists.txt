cmake_minimum_required(VERSION 4.4)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")
find_package(ESP-IDF 6.3 REQUIRED MODULE)
set(IDF_TARGET esp32s3 CACHE STRING "ESP-IDF target")
if(NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR "This demo requires ESP32-S3")
endif()
set(CMAKE_TOOLCHAIN_FILE "${ESP_IDF_ROOT}/tools/cmake/toolchain-esp32s3.cmake" CACHE FILEPATH "ESP32-S3 toolchain")
project(hello_jy901b VERSION 0.1.0 LANGUAGES C CXX ASM)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/../../install" CACHE PATH "Install directory" FORCE)
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
    message(FATAL_ERROR "hello-jy901b requires the master toolchain with GCC 16 or newer.")
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    get_filename_component(_esp_clang_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
    set(_scanner_suffix "")
    if(CMAKE_HOST_WIN32)
        set(_scanner_suffix ".exe")
    endif()
    if(NOT EXISTS "${_esp_clang_bin}/clang-scan-deps${_scanner_suffix}")
        message(FATAL_ERROR
            "C++ modules require Espressif's matching clang-scan-deps beside clang++. "
            "The desktop LLVM scanner does not support ESP32-S3. Use the esp32s3 GCC preset.")
    endif()
    set(CMAKE_CXX_COMPILER_CLANG_SCAN_DEPS
        "${_esp_clang_bin}/clang-scan-deps${_scanner_suffix}")
endif()

include("${ESP_IDF_ROOT}/tools/cmake/idf.cmake")
find_package(nagisa REQUIRED)
find_package(stdexec REQUIRED)
idf_build_component("${PROJECT_SOURCE_DIR}/../../sdk/esp")
idf_build_process(esp32s3
    PROJECT_DIR "${CMAKE_CURRENT_SOURCE_DIR}"
    PROJECT_NAME hello_jy901b
    COMPONENTS esp freertos esp_system log esptool_py
    SDKCONFIG "${CMAKE_CURRENT_BINARY_DIR}/sdkconfig"
    SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults"
    BUILD_DIR "${CMAKE_CURRENT_BINARY_DIR}"
)

add_executable(hello_jy901b.elf src/main.cpp src/dependencies.cpp)
# GCC 16.2 crashes on stdexec headers with module scanning enabled.
set_source_files_properties(src/dependencies.cpp PROPERTIES CXX_SCAN_FOR_MODULES OFF)
target_sources(hello_jy901b.elf PRIVATE
    FILE_SET CXX_MODULES FILES src/hello.cppm
)
target_compile_features(hello_jy901b.elf PRIVATE cxx_std_26)
set_target_properties(hello_jy901b.elf PROPERTIES
    CXX_STANDARD 26
    CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO
)
target_link_libraries(hello_jy901b.elf PRIVATE
    gbus::esp
    nagisa::nagisa
    STDEXEC::stdexec
    idf::freertos
    idf::esp_system
    idf::log
)
idf_build_get_property(esp_compile_definitions COMPILE_DEFINITIONS)
target_compile_definitions(hello_jy901b.elf PRIVATE ${esp_compile_definitions})
idf_build_executable(hello_jy901b.elf)

install(FILES
    "$<TARGET_FILE:hello_jy901b.elf>"
    "${CMAKE_CURRENT_BINARY_DIR}/hello_jy901b.bin"
    "${CMAKE_CURRENT_BINARY_DIR}/flash_args"
    "${CMAKE_CURRENT_BINARY_DIR}/flasher_args.json"
    DESTINATION hello-jy901b
    COMPONENT hello-jy901b
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/bootloader/bootloader.bin"
    DESTINATION hello-jy901b/bootloader COMPONENT hello-jy901b)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/partition_table/partition-table.bin"
    DESTINATION hello-jy901b/partition_table COMPONENT hello-jy901b)
