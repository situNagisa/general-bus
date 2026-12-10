set(IDF_SUPPORTED_TARGETS esp32s3)

if(NOT IDF_TARGET IN_LIST IDF_SUPPORTED_TARGETS)
    message(FATAL_ERROR "Unsupported IDF_TARGET='${IDF_TARGET}', supported: ${IDF_SUPPORTED_TARGETS}")
endif()

include(GBusEsp)

add_subdirectory("${PROJECT_SOURCE_DIR}/sdk/esp" "${CMAKE_BINARY_DIR}/sdk_esp")

set(target hello_jy901b.elf)
add_executable(${target}
    src/main.cpp
    src/dependencies.cpp
)
target_sources(${target} PRIVATE
    FILE_SET CXX_MODULES FILES src/hello.cppm
)
set_source_files_properties(src/dependencies.cpp PROPERTIES CXX_SCAN_FOR_MODULES OFF)
target_compile_features(${target} PRIVATE cxx_std_26)
set_target_properties(${target} PROPERTIES
    CXX_STANDARD 26
    CXX_STANDARD_REQUIRED YES
    CXX_EXTENSIONS NO
)

target_link_libraries(${target} PRIVATE gbus::esp)

find_package(ESP-IDF 6.3 REQUIRED MODULE)
include("${ESP_IDF_ROOT}/tools/cmake/idf.cmake")

gbus_target_idf_components(${target} PRIVATE
    freertos
    esp_system
    log
)

gbus_idf_finalize(${target}
    TARGET ${IDF_TARGET}
    SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig"
    SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults"
)
gbus_idf_install_demo(${target} NAME "${GBUS_DEMO}")
