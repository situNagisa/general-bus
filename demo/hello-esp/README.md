# hello-esp

ESP32-S3 的 C++26 modules 示例，每秒输出计数和剩余堆内存。

需要已激活的 ESP-IDF master 环境（6.3+）、GCC 16+、CMake 4.4+ 和 Ninja。

在仓库根目录构建并导出固件：

```sh
cmake --preset hello-esp
cmake --build --preset hello-esp
cmake --install build/hello-esp-master --component hello-esp
```

固件位于 `install/hello-esp/`，包含应用、bootloader、分区表及烧录参数。

```sh
cd install/hello-esp
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_esp.elf
```

将 `COM4` 替换为实际串口。使用 `cmake --build --preset hello-esp-menuconfig` 修改板级配置。
