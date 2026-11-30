# hello-inmp441

ESP32-S3 通过 I2S 接收 INMP441 音频，通过 BLE 通知发送给电脑，Python 实时显示波形。

| INMP441 | ESP32-S3 |
| --- | --- |
| SD | GPIO6（输入） |
| WS | GPIO18（输出） |
| SCK | GPIO8（输出） |
| VDD | 3.3 V |
| GND | GND |
| L/R | 默认接 GND，选择左声道；不要悬空 |

INMP441 不需要 MCLK。屏幕 RESET 已改为 GPIO16，与此处 SD=GPIO6 不冲突；本 demo 不驱动屏幕。

从已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的终端，在仓库根目录执行：

```powershell
cmake --preset hello-inmp441
cmake --build --preset hello-inmp441
cmake --install build/hello-inmp441
```

如果模块 L/R 接 3.3 V，配置时加 `-DGBUS_INMP441_RIGHT=ON`。默认 `OFF` 读取左声道。

进入 `install/demo/hello-inmp441/`，将 COM4 换成实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_inmp441.elf
```

电脑需要 BLE 适配器和有图形桌面的 Python。从仓库根目录运行：

```powershell
python -m pip install -r demo/hello-inmp441/requirements.txt
python demo/hello-inmp441/plot.py
```

程序扫描 `gbus-hello-inmp441`，订阅通知后显示最近 2 秒波形。对麦克风说话或拍手应能看到变化；`--scale 0.02` 放大较弱信号，`--seconds 1` 调整时间窗口，`--address` 选择特定设备。关闭窗口会断开连接；断线后重启程序连接。无需预先配对，本 demo 未要求配对加密。

采样率为 16000 Hz，Philips I2S、32 位时隙；INMP441 的有效 24 位数据高位对齐，取高 16 位转换为有符号 PCM16，不额外放大。纵轴是 PCM 满量程归一化幅度，不是校准后的声压或分贝。全零时先检查供电、共地及 L/R 选择。

BLE 服务 UUID：`67750002-48c1-4c88-9a73-754200000001`；通知特征：`67750002-48c1-4c88-9a73-754200000002`。每包前 4 字节是小端 uint32 起始采样序号（回绕），后续是小端 int16 PCM。包长度适配 ATT MTU，上限 244 字节；建议电脑协商 MTU 247（串口会输出协商值）。原始音频负载约 32 KB/s，实际是否无丢包取决于适配器和连接参数。

缓冲区有界，拥塞时丢弃旧音频而不无限积压。电脑按序号统计 `missing` 并用空白断开波形，错误包计入 `invalid`。这些统计覆盖 BLE/软件发送路径的可见序号缺口，不测量 I2S 硬件 DMA 溢出；本例用于实时观察，不承诺无损录音，也不提供声音播放。
