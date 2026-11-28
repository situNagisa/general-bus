# ESP-IDF ships a library-mode API, but no ESP-IDFConfig.cmake package.
find_path(ESP_IDF_ROOT
    NAMES tools/cmake/idf.cmake
    HINTS ENV IDF_PATH
    DOC "ESP-IDF SDK root directory"
)

if(ESP_IDF_ROOT AND EXISTS "${ESP_IDF_ROOT}/tools/cmake/version.cmake")
    include("${ESP_IDF_ROOT}/tools/cmake/version.cmake")
    set(ESP_IDF_VERSION "${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}.${IDF_VERSION_PATCH}")
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(ESP-IDF
    REQUIRED_VARS ESP_IDF_ROOT
    VERSION_VAR ESP_IDF_VERSION
    REASON_FAILURE_MESSAGE
        "Activate the ESP-IDF master environment (6.3+) with EIM, or set ESP_IDF_ROOT."
)

if(ESP-IDF_FOUND)
    # IDF's toolchain and subprocesses also locate the SDK through IDF_PATH.
    set(ENV{IDF_PATH} "${ESP_IDF_ROOT}")
endif()
