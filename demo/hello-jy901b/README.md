# hello-jy901b

ESP32-S3 通过 WIT 标准 I2C 协议读取 JY901B，串口输出三轴加速度、角速度和欧拉角。接线与 graduation-project 的 WIT 配置一致：

| 信号 | ESP32-S3 |
| --- | --- |
| SDA | GPIO9 |
| SCL | GPIO10 |
| GND | 共地 |

7 位设备地址 `0x50`，I2C 400 kHz；供电沿用现有模块接线。总线信号使用 3.3V 电平，并确保有合适的外部上拉，内部上拉仅作辅助。

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的终端，从仓库根目录执行：

```powershell
cmake --preset hello-jy901b
cmake --build --preset hello-jy901b
cmake --install build/hello-jy901b
```

在 `install/demo/hello-jy901b/` 中烧录和查看数据，将 COM4 替换为实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_jy901b.elf
```

约每 100 ms 输出一组 `acc[g] X Y Z | gyro[deg/s] X Y Z | RPY[deg] Roll Pitch Yaw`。静止时加速度合量通常接近 1 g，角速度接近零；转动模块可观察角速度和姿态变化。这是轮询频率，不表示传感器产生了同等数量的新样本。

先发送一个起始寄存器字节 `0x34`，再用重复起始条件读取 24 字节；每个寄存器是小端有符号 16 位。`0x34..0x36` 为加速度，`0x37..0x39` 为角速度，跳过磁场 `0x3a..0x3c`，`0x3d..0x3f` 为欧拉角。换算沿用 [WIT 官方标准 SDK](https://github.com/WITMOTION/WitStandardProtocol_JY901/tree/main/ESP32/ESP32_sdk/main)：原始值除以 32768，分别乘 16 g、2000°/s 和 180°。连续寄存器读取不保证跨传感器更新边界的原子快照。

启动只探测设备并读取，不恢复出厂、不校准、不修改或保存传感器配置。设备无响应或读取失败会记录错误并按秒重试，恢复后继续输出。没有加入蓝牙或屏幕输出。

demo 保留 `gbus::esp` 依赖关系，通信直接使用 ESP-IDF `i2c_master` API；不依赖正在开发的 `esp/i2c.h` 包装实现。
