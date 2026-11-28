cmake_minimum_required(VERSION 4.4)

if(NOT COMMAND idf_component_register)
    message(FATAL_ERROR "Register sdk/esp with idf_build_component() before idf_build_process().")
endif()

idf_component_register(INCLUDE_DIRS include REQUIRES esp_driver_i2c)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/ExternalLibraries.cmake")
gbus_find_nagisa()
gbus_find_stdexec()

add_library(gbus::esp ALIAS ${COMPONENT_LIB})
target_compile_features(${COMPONENT_LIB} INTERFACE cxx_std_26)
target_link_libraries(${COMPONENT_LIB} INTERFACE nagisa::build_lib STDEXEC::stdexec)
idf_build_get_property(_esp_definitions COMPILE_DEFINITIONS)
target_compile_definitions(${COMPONENT_LIB} INTERFACE ${_esp_definitions})
