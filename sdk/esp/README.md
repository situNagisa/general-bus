# gbus::esp

依赖 ESP-IDF、nagisa 和 stdexec 的 C++26 纯头库。

通过 `find_package()` 加载依赖，查找模块位于 `${PROJECT_SOURCE_DIR}/cmake`，直接读取环境变量中的路径。

- `NAGISA_ROOT`：nagisa 仓库目录，使用其公开 `include/`，提供 `nagisa::nagisa`。
- `NAGISA_LIBRARY_ROOT`：外部库父目录，stdexec 位于其中的 `stdexec/`。

在 ESP-IDF 库模式工程中注册组件：

```cmake
idf_build_component("${PROJECT_SOURCE_DIR}/sdk/esp")
idf_build_process(esp32s3 COMPONENTS esp esptool_py)
target_link_libraries(app PRIVATE gbus::esp)
```

I2C 驱动通过组件的 `REQUIRES esp_driver_i2c` 自动发现，头文件及链接依赖通过 `gbus::esp` 传递。应用无需重复声明 I2C 驱动。
