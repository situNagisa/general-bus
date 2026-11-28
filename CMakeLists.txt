cmake_minimum_required(VERSION 4.4)
project(gbus VERSION 0.1.0 LANGUAGES NONE)

set(GBUS_DEMOS "" CACHE STRING "Demos to build (semicolon-separated)")
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${PROJECT_SOURCE_DIR}/install" CACHE PATH "Install directory" FORCE)
endif()

include(ExternalProject)
foreach(demo IN LISTS GBUS_DEMOS)
    if(NOT demo MATCHES "^[a-zA-Z0-9_-]+$" OR
       NOT EXISTS "${PROJECT_SOURCE_DIR}/demo/${demo}/CMakeLists.txt")
        message(FATAL_ERROR "Unknown demo: ${demo}")
    endif()
    ExternalProject_Add(${demo}
        SOURCE_DIR "${PROJECT_SOURCE_DIR}/demo/${demo}"
        BINARY_DIR "${PROJECT_BINARY_DIR}/demo/${demo}"
        CMAKE_ARGS
            "-DCMAKE_MODULE_PATH:PATH=${PROJECT_SOURCE_DIR}/cmake"
            "-DCMAKE_INSTALL_PREFIX:PATH=${CMAKE_INSTALL_PREFIX}"
        BUILD_ALWAYS TRUE
        INSTALL_COMMAND ""
    )
    install(CODE "execute_process(COMMAND \"${CMAKE_COMMAND}\" --install \"${PROJECT_BINARY_DIR}/demo/${demo}\" --prefix \"\${CMAKE_INSTALL_PREFIX}\" COMMAND_ERROR_IS_FATAL ANY)")
endforeach()
