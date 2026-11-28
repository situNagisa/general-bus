# gbus::esp

依赖 ESP-IDF、nagisa 和 stdexec 的 C++26 纯头库。

外部库由根目录 `cmake/ExternalLibraries.cmake` 按需加载：

- `NAGISA_ROOT`：nagisa 仓库目录，目前使用 `nagisa::build_lib`。
- `NAGISA_LIBRARY_ROOT`：外部库父目录，stdexec 位于其中的 `stdexec/`。

在 ESP-IDF 库模式工程中注册组件：

```cmake
idf_build_component("${GBUS_ROOT}/sdk/esp")
idf_build_process(esp32s3 COMPONENTS esp esptool_py)
target_link_libraries(app PRIVATE gbus::esp)
```

I2C 驱动通过组件的 `REQUIRES esp_driver_i2c` 自动发现，头文件及链接依赖通过 `gbus::esp` 传递。应用无需重复声明 I2C 驱动。
