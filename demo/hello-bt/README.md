# hello-bt

ESP32-S3 的 NimBLE GATT 回显示例，设备名为 `gbus-hello-bt`。电脑写入特征后读取相同内容，每次最多 20 个 UTF-8 字节，一次连接一台电脑，断开后重新广播。ESP32-S3 不支持经典蓝牙 SPP，本示例不会创建蓝牙串口。

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的环境中，从仓库根目录执行：

```powershell
cmake --preset hello-bt
cmake --build --preset hello-bt
cmake --install build/hello-bt
```

如果使用本机的 `master` 环境 preset，配置命令可替换为 `cmake --preset master -B build/hello-bt -DGBUS_DEMO=hello-bt`。然后用 `cmake --build build/hello-bt` 构建。与 Wi-Fi demo 使用不同构建目录，使 sdkconfig 独立。

在 `install/demo/hello-bt/` 中烧录，将 COM4 替换为实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_bt.elf
```

电脑需要支持 BLE 的蓝牙适配器。启用蓝牙后，从仓库根目录执行：

```powershell
python -m pip install bleak
python demo/hello-bt/client.py "Hello from PC!"
```

脚本按服务 UUID 扫描并连接，成功时显示 `Echo: Hello from PC!`；多块板时使用 `--address` 指定设备。无需先在系统蓝牙设置中配对，此演示未要求配对或链路加密。

| 项目 | UUID |
| --- | --- |
| 服务 | `67750000-48c1-4c88-9a73-754200000001` |
| 回显特征（Write / Read） | `67750000-48c1-4c88-9a73-754200000002` |

也可用 BLE GATT 调试工具写入特征，再读取回显。特征保存本次连接最后一次写入的数据，不提供通知或消息队列。
