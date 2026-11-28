cmake_minimum_required(VERSION 4.4)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    include(cmake/esp32s3.cmake)
    project(hello_esp VERSION 0.1.0 LANGUAGES C CXX ASM)
    if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
        get_filename_component(_gbus_root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
        set(CMAKE_INSTALL_PREFIX "${_gbus_root}/install" CACHE PATH "Install directory" FORCE)
    endif()
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
    message(FATAL_ERROR "hello-esp requires the master toolchain with GCC 16 or newer.")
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
idf_build_process(esp32s3
    PROJECT_DIR "${CMAKE_CURRENT_SOURCE_DIR}"
    PROJECT_NAME hello_esp
    COMPONENTS freertos esp_system log esptool_py esp_driver_i2c
    SDKCONFIG "${CMAKE_CURRENT_BINARY_DIR}/sdkconfig"
    SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults"
    BUILD_DIR "${CMAKE_CURRENT_BINARY_DIR}"
)

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../sdk/esp" "${CMAKE_CURRENT_BINARY_DIR}/sdk/esp")

add_executable(hello_esp.elf src/main.cpp)
target_sources(hello_esp.elf PRIVATE
    FILE_SET CXX_MODULES FILES src/hello.cppm
)
target_compile_features(hello_esp.elf PRIVATE cxx_std_26)
set_target_properties(hello_esp.elf PROPERTIES
    CXX_STANDARD 26
    CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO
)
target_link_libraries(hello_esp.elf PRIVATE
    gbus::esp
    idf::freertos
    idf::esp_system
    idf::log
)
idf_build_get_property(esp_compile_definitions COMPILE_DEFINITIONS)
target_compile_definitions(hello_esp.elf PRIVATE ${esp_compile_definitions})
idf_build_executable(hello_esp.elf)

install(FILES
    "$<TARGET_FILE:hello_esp.elf>"
    "${CMAKE_CURRENT_BINARY_DIR}/hello_esp.bin"
    "${CMAKE_CURRENT_BINARY_DIR}/flash_args"
    "${CMAKE_CURRENT_BINARY_DIR}/flasher_args.json"
    DESTINATION hello-esp
    COMPONENT hello-esp
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/bootloader/bootloader.bin"
    DESTINATION hello-esp/bootloader COMPONENT hello-esp)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/partition_table/partition-table.bin"
    DESTINATION hello-esp/partition_table COMPONENT hello-esp)
