# 声明目标所需的 ESP-IDF 组件（全仓库唯一声明入口）
function(gbus_target_idf_components target scope)
    foreach(_comp IN LISTS ARGN)
        set_property(TARGET ${target} APPEND PROPERTY GBUS_IDF_REQS "${scope}:${_comp}")
    endforeach()
endfunction()

# 从根目标递归遍历依赖树，只收集实际被链接的目标及其 IDF 组件需求
function(_gbus_collect_idf_deps target visited_var targets_var comps_var)
    if(NOT TARGET "${target}")
        return()
    endif()

    get_target_property(_aliased "${target}" ALIASED_TARGET)
    if(_aliased)
        set(target "${_aliased}")
    endif()

    if(target IN_LIST ${visited_var})
        return()
    endif()
    list(APPEND ${visited_var} "${target}")

    get_target_property(_reqs "${target}" GBUS_IDF_REQS)
    if(_reqs)
        list(APPEND ${targets_var} "${target}")
        foreach(_req IN LISTS _reqs)
            string(REPLACE ":" ";" _pair "${_req}")
            list(GET _pair 1 _comp)
            list(APPEND ${comps_var} "${_comp}")
        endforeach()
    endif()

    get_target_property(_type "${target}" TYPE)
    set(_deps "")
    if(NOT _type STREQUAL "INTERFACE_LIBRARY")
        get_target_property(_priv "${target}" LINK_LIBRARIES)
        if(_priv)
            list(APPEND _deps ${_priv})
        endif()
    endif()
    get_target_property(_iface "${target}" INTERFACE_LINK_LIBRARIES)
    if(_iface)
        list(APPEND _deps ${_iface})
    endif()

    foreach(_dep IN LISTS _deps)
        _gbus_collect_idf_deps("${_dep}" ${visited_var} ${targets_var} ${comps_var})
    endforeach()

    set(${visited_var} "${${visited_var}}" PARENT_SCOPE)
    set(${targets_var} "${${targets_var}}" PARENT_SCOPE)
    set(${comps_var}   "${${comps_var}}"   PARENT_SCOPE)
endfunction()

function(_gbus_setup_idf_flags)
    if(TARGET gbus::idf_flags)
        return()
    endif()

    add_library(gbus_idf_flags INTERFACE)
    add_library(gbus::idf_flags ALIAS gbus_idf_flags)

    idf_build_get_property(_defs COMPILE_DEFINITIONS)
    idf_build_get_property(_inc  INCLUDE_DIRECTORIES)
    idf_build_get_property(_opts COMPILE_OPTIONS)
    idf_build_get_property(_c    C_COMPILE_OPTIONS)
    idf_build_get_property(_cxx  CXX_COMPILE_OPTIONS)
    list(FILTER _cxx EXCLUDE REGEX "^-std=")

    target_compile_definitions(gbus_idf_flags INTERFACE ${_defs})
    target_include_directories(gbus_idf_flags INTERFACE ${_inc})
    target_compile_options(gbus_idf_flags INTERFACE
        ${_opts}
        $<$<COMPILE_LANGUAGE:C>:${_c}>
        $<$<COMPILE_LANGUAGE:CXX>:${_cxx}>
    )
endfunction()

# 汇总依赖 -> 初始化 ESP-IDF -> 自动链接 idf::* 与编译标志 -> 生成固件目标
function(gbus_idf_finalize app_target)
    cmake_parse_arguments(ARG "" "TARGET;SDKCONFIG;SDKCONFIG_DEFAULTS" "BUILD_ONLY_COMPONENTS" ${ARGN})

    set(__gbus_visited "")
    set(__gbus_idf_targets "")
    set(__gbus_idf_comps esptool_py ${ARG_BUILD_ONLY_COMPONENTS})
    _gbus_collect_idf_deps("${app_target}" __gbus_visited __gbus_idf_targets __gbus_idf_comps)
    list(REMOVE_DUPLICATES __gbus_idf_comps)

    find_package(ESP-IDF 6.3 REQUIRED MODULE)
    include("${ESP_IDF_ROOT}/tools/cmake/idf.cmake")
    idf_build_process(${ARG_TARGET}
        COMPONENTS ${__gbus_idf_comps}
        SDKCONFIG "${ARG_SDKCONFIG}"
        SDKCONFIG_DEFAULTS "${ARG_SDKCONFIG_DEFAULTS}"
        BUILD_DIR "${CMAKE_BINARY_DIR}"
    )

    _gbus_setup_idf_flags()
    foreach(_t IN LISTS __gbus_idf_targets)
        get_target_property(_reqs "${_t}" GBUS_IDF_REQS)
        set(_scopes "")
        foreach(_req IN LISTS _reqs)
            string(REPLACE ":" ";" _pair "${_req}")
            list(GET _pair 0 _scope)
            list(GET _pair 1 _comp)
            target_link_libraries(${_t} ${_scope} "idf::${_comp}")
            list(APPEND _scopes "${_scope}")
        endforeach()
        list(REMOVE_DUPLICATES _scopes)
        foreach(_scope IN LISTS _scopes)
            target_link_libraries(${_t} ${_scope} gbus::idf_flags)
        endforeach()
    endforeach()

    target_link_libraries(${app_target} PRIVATE gbus::idf_flags)
    set_target_properties(${app_target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    )
    idf_build_executable(${app_target})
endfunction()

function(gbus_idf_install_demo app_target)
    cmake_parse_arguments(ARG "" "NAME;DESTINATION" "" ${ARGN})

    idf_build_get_property(_build_dir BUILD_DIR)
    idf_build_get_property(_app_name  EXECUTABLE_NAME)
    idf_build_get_property(_sdkconfig SDKCONFIG)

    if(NOT ARG_NAME)
        set(ARG_NAME "${_app_name}")
    endif()
    if(NOT ARG_DESTINATION)
        set(ARG_DESTINATION "demo/${ARG_NAME}")
    endif()

    install(FILES
        "$<TARGET_FILE:${app_target}>"
        "${_build_dir}/${_app_name}.bin"
        "${_build_dir}/flash_args"
        "${_build_dir}/flasher_args.json"
        "${_sdkconfig}"
        DESTINATION "${ARG_DESTINATION}"
    )
    install(FILES "${_build_dir}/${_app_name}.map"
        DESTINATION "${ARG_DESTINATION}"
        OPTIONAL
    )
    install(FILES "${_build_dir}/bootloader/bootloader.bin"
        DESTINATION "${ARG_DESTINATION}/bootloader"
        OPTIONAL
    )
    install(FILES "${_build_dir}/partition_table/partition-table.bin"
        DESTINATION "${ARG_DESTINATION}/partition_table"
        OPTIONAL
    )
endfunction()
