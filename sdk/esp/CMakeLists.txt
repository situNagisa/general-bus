cmake_minimum_required(VERSION 4.4)

if(NOT TARGET idf::esp_driver_i2c)
    message(FATAL_ERROR
        "gbus::esp requires an ESP-IDF build. Call idf_build_process() with esp_driver_i2c before adding sdk/esp.")
endif()

add_library(gbus_esp INTERFACE)
add_library(gbus::esp ALIAS gbus_esp)
target_include_directories(gbus_esp INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(gbus_esp INTERFACE cxx_std_26)
target_link_libraries(gbus_esp INTERFACE idf::esp_driver_i2c)
idf_build_get_property(_esp_definitions COMPILE_DEFINITIONS)
target_compile_definitions(gbus_esp INTERFACE ${_esp_definitions})
