cmake_minimum_required(VERSION 4.4)

set(GBUS_PROJECT "" CACHE STRING "Project to build (hello-esp)")
set_property(CACHE GBUS_PROJECT PROPERTY STRINGS "" hello-esp)

if(GBUS_PROJECT STREQUAL "hello-esp")
    include(demo/hello-esp/cmake/esp32s3.cmake)
elseif(NOT GBUS_PROJECT STREQUAL "")
    message(FATAL_ERROR "Unknown GBUS_PROJECT '${GBUS_PROJECT}'. Available: hello-esp")
endif()

project(gbus VERSION 0.1.0 LANGUAGES NONE)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_SOURCE_DIR}/install" CACHE PATH "Install directory" FORCE)
endif()

if(GBUS_PROJECT STREQUAL "hello-esp")
    enable_language(C CXX ASM)
    add_subdirectory(demo/hello-esp)
else()
    message(STATUS "No project selected. Use cmake --preset hello-esp to build the demo.")
endif()
