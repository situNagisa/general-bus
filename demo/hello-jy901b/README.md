# hello-jy901b

ESP32-S3 / C++26 modules 的 JY901B 示例入口，依赖 `gbus::esp`、nagisa、stdexec 和 ESP-IDF master（6.3+、GCC 16+）。设置 `NAGISA_ROOT`、`NAGISA_LIBRARY_ROOT` 并激活 ESP-IDF 环境。

当前验证依赖并输出启动日志，尚未配置传感器通信，不读取 JY901B 数据。

在仓库根目录构建，工具链由用户或 preset 指定：

```powershell
cmake -S . -B build/jy901b -G Ninja -DGBUS_DEMOS=hello-jy901b -DCMAKE_TOOLCHAIN_FILE="$env:IDF_PATH/tools/cmake/toolchain-esp32s3.cmake"
cmake --build build/jy901b
cmake --install build/jy901b
```

固件位于 `install/hello-jy901b/`。ESP-IDF 固件 demo 使用不同构建目录，避免 SDK 全局目标重名。

为避开 GCC 16.2 对 stdexec 的 modules 编译崩溃，仅依赖适配源文件关闭模块扫描；业务入口仍使用具名模块。
