set(IDF_SUPPORTED_TARGETS esp32s3)

if(NOT IDF_TARGET IN_LIST IDF_SUPPORTED_TARGETS)
    message(FATAL_ERROR "Unsupported IDF_TARGET='${IDF_TARGET}', supported: ${IDF_SUPPORTED_TARGETS}")
endif()

include(GBusEsp)

add_subdirectory("${PROJECT_SOURCE_DIR}/sdk/esp" "${CMAKE_BINARY_DIR}/sdk_esp")

set(target hello_imu.elf)
add_executable(${target} src/main.cpp)
target_sources(${target} PRIVATE
    FILE_SET CXX_MODULES FILES src/hello.cppm src/bt.cppm src/i2c.cppm src/jy901b.cppm src/tcp.cppm src/udp.cppm src/wifi.cppm src/port.cppm
)
target_compile_features(${target} PRIVATE cxx_std_26)
set_target_properties(${target} PROPERTIES
    CXX_STANDARD 26
    CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO
)

target_link_libraries(${target} PRIVATE gbus::esp)

set(GBUS_JY901B_POLL_HZ "50" CACHE STRING "JY901B polling rate in Hz (1..200)")
target_compile_definitions(${target} PRIVATE GBUS_JY901B_POLL_HZ=${GBUS_JY901B_POLL_HZ})

find_package(ESP-IDF 6.3 REQUIRED MODULE)
include("${ESP_IDF_ROOT}/tools/cmake/idf.cmake")

gbus_target_idf_components(${target} PRIVATE
    freertos
    esp_system
    esp_timer
    log
    nvs_flash
    esp_wifi
    esp_event
    esp_netif
    lwip
    bt
    esp_driver_i2c
)

set(sdkconfig_defaults "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults")
if(CMAKE_BUILD_TYPE STREQUAL "Release")
    list(APPEND sdkconfig_defaults "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.release.defaults")
endif()

gbus_idf_finalize(${target}
    TARGET ${IDF_TARGET}
    SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig"
    SDKCONFIG_DEFAULTS "${sdkconfig_defaults}"
)
gbus_idf_install_demo(${target} NAME "${GBUS_DEMO}")
