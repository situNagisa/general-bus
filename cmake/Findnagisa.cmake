set(NAGISA_INCLUDE_DIR "$ENV{NAGISA_ROOT}/include")
if(NOT IS_DIRECTORY "${NAGISA_INCLUDE_DIR}/nagisa")
    set(NAGISA_INCLUDE_DIR "nagisa_INCLUDE_DIR-NOTFOUND")
endif()
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(nagisa REQUIRED_VARS NAGISA_INCLUDE_DIR)

if(NAGISA_FOUND AND NOT TARGET nagisa::nagisa)
    add_library(nagisa::nagisa INTERFACE IMPORTED)
    set_target_properties(nagisa::nagisa PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${NAGISA_INCLUDE_DIR}")
endif()
