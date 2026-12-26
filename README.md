# hello-esp

ESP32-S3 的 C++26 modules 示例，每秒输出计数和剩余堆内存。
需要已激活的 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 和 Ninja。

在仓库根目录构建，工具链由用户或 preset 显式指定：

```powershell
cmake --preset hello-esp
cmake --build --preset hello-esp
cmake --install build/hello-esp
```

固件导出到 `install/hello-esp/`。在该目录执行：

```sh
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_esp.elf
```

将 `COM4` 替换为实际串口。ESP-IDF 固件 demo 请分别使用独立构建目录，避免 SDK 全局目标重名。

电脑通信示例：

- [hello-wifi](demo/hello-wifi/README.md)：开发板热点和 TCP 回显，附 Python 客户端。
- [hello-bt](demo/hello-bt/README.md)：BLE GATT 读写回显，附 Python 客户端。
- [hello-stream](demo/hello-stream/README.md)：同一固件提供 Wi-Fi / BLE 二进制流回传，附文件传输与校验客户端。

屏幕示例：[hello-st7735s](demo/hello-st7735s/README.md)，SPI 屏幕色条、文字与动态数据刷新。

麦克风示例：[hello-inmp441](demo/hello-inmp441/README.md)，I2S 收音、BLE 音频传输和电脑实时波形。

语音识别：[hello-asr](demo/hello-asr/README.md)，Wi-Fi 实时音频传输和电脑本地 Whisper 分段转写。

姿态传感器：[hello-imu](demo/hello-imu/README.md)，JY901B I2C 实时采集、BLE 配网 / Wi-Fi 或 BLE 传输和电脑实时波形可视化。
