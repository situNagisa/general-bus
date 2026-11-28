# hello-esp

ESP32-S3 的 C++26 modules 示例，每秒输出计数和剩余堆内存。
需要已激活的 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 和 Ninja。

在仓库根目录构建，工具链由用户或 preset 显式指定：

```powershell
cmake --preset default -DGBUS_DEMOS=hello-esp -DCMAKE_TOOLCHAIN_FILE="$env:IDF_PATH/tools/cmake/toolchain-esp32s3.cmake"
cmake --build --preset default
cmake --install build/default
```

固件导出到 `install/hello-esp/`。在该目录执行：

```sh
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_esp.elf
```

将 `COM4` 替换为实际串口。ESP-IDF 固件 demo 请分别使用独立构建目录，避免 SDK 全局目标重名。
