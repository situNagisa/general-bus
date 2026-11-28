# hello-esp

ESP32-S3 的 C++26 modules 示例，每秒输出计数和剩余堆内存。
需要已激活的 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 和 Ninja。

独立构建（仓库根目录执行）：

```sh
cmake -S demo/hello-esp -B build/hello-esp -G Ninja
cmake --build build/hello-esp
cmake --install build/hello-esp
```

通过根项目构建：

```sh
cmake --preset default -DGBUS_DEMOS=hello-esp
cmake --build --preset default
cmake --install build/default
```

固件导出到 `install/hello-esp/`。在该目录执行：

```sh
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_esp.elf
```

将 `COM4` 替换为实际串口。
