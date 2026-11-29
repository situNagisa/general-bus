# hello-stream

一个 ESP32-S3 固件同时开启 Wi-Fi 热点和 BLE GATT，电脑任选一路发送二进制数据，开发板通过同一路回传。两路独立，允许各连接一台电脑；不做 Wi-Fi/BLE 转发或自动切换。业务使用 C++26 modules。

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的终端，从仓库根目录构建：

```powershell
cmake --preset hello-stream
cmake --build --preset hello-stream
cmake --install build/hello-stream
```

在 `install/demo/hello-stream/` 中烧录，将 COM4 换成实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_stream.elf
```

## Wi-Fi

电脑连接热点 `gbus-hello-stream`，密码 `gbus-demo-123`，保留这个无互联网连接的网络。TCP 默认地址 `192.168.4.1:3333`。从仓库根目录运行：

```powershell
python demo/hello-stream/client.py wifi --text "你好，ESP32-S3"
python demo/hello-stream/client.py wifi --file input.bin --output wifi-received.bin
```

客户端仅使用 Python 标准库，可通过 `--host`、`--port` 指定地址。服务处理一个 TCP 连接，空闲 30 秒断开。

## BLE

电脑开启支持 BLE 的蓝牙适配器，无需预先配对：

```powershell
python -m pip install bleak
python demo/hello-stream/client.py bt --text "你好，ESP32-S3"
python demo/hello-stream/client.py bt --file input.bin --output bt-received.bin
```

设备名 `gbus-hello-stream`，客户端按服务 UUID 扫描，多块板时用 `--address` 选择设备。

| 项目 | UUID |
| --- | --- |
| 服务 | `67750001-48c1-4c88-9a73-754200000001` |
| 数据特征（Write / Notify） | `67750001-48c1-4c88-9a73-754200000002` |

先订阅通知，再写入数据；每次写入最多 20 字节，开发板发送相同内容的通知。客户端自动分块，每块收到回传后才发送下一块，避免无界积压。未订阅、数据过长或发送资源不足时返回 GATT 错误。ESP32-S3 不支持经典蓝牙 SPP，此示例不提供蓝牙串口，也未启用配对加密。

## 数据约定

传输不解释字节内容，支持零字节和任意二进制文件，文件按块读取，不会整文件加载到内存。开发板立即回传，不保存文件。客户端逐块核对回传字节，完成后输出总字节数、回传速率和 SHA-256；`--output` 可将回传数据保存为新文件，不覆盖已有文件。失败时抛出错误，输出文件可能只包含已验证的前缀，不会报告传输成功，也不自动续传。

当前双协议栈固件约 995 KiB，默认 1 MiB 应用分区仅剩约 3%；继续增加业务代码时应在 sdkconfig 中选择更大的应用分区。

这是双向数据通路的回显示例，尚不包含传感器采集或设备主动周期推送。Wi-Fi 和 BLE 共用 2.4 GHz 射频，已开启软件共存；同时传输会影响吞吐，BLE 的 20 字节停等方式优先保证兼容性。
