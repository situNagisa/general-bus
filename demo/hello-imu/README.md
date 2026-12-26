# hello-imu

ESP32-S3 通过 WIT 标准 I2C 协议实时读取 JY901B 数据，使用现代 C++26 modules + `stdexec`/`exec` + `nagisa::concurrency` 双链路架构（**BLE 配网 / Wi-Fi TCP 与 BLE GATT 传输**），在电脑端接收并实时绘制曲线。

- `imu.bt`：最简过程式 BLE GATT 封装，直接使用 NimBLE 原生类型（`bt::init` / `bt::add_services` / `bt::start` / `bt::subscribed` / `bt::allocate` / `bt::notify`），不引入中间类型或业务状态。
- `imu.jy901b`：JY901B 最小传感器采集封装，使用 `nagisa::concurrency::basic_trigger` + `incite_on`。
- `imu.wifi`：两个极简 RAII 类 `wifi::listener`（持有 `listen_fd`，`accept(header)`）与 `wifi::client`（持有 `client_fd`，`send(iovec)`），无全局变量、不创建线程。
- `imu.port`：轻量非持有观察者端口层（`wifi_port`、`bt_port`、`route_port`），仅提供 `send` 与 `bt_port::allocate`，不管理连接状态机或所有权。
- `hello`：汇总业务常量、Wi-Fi 配网协议、IMU 帧封装及链路调度。

**不做额外算法，也不做带宽/RTT 统计**：不进行滤波、姿态融合、零偏校准、积分或重力补偿，也不向传感器写入任何配置/校准命令；仅按 WIT 标准协议比例换算原始寄存器并直接可视化。

## 硬件接线与默认参数

| 信号 | ESP32-S3 |
| --- | --- |
| SDA | GPIO9 |
| SCL | GPIO10 |
| GND | 共地 |

- 7 位设备地址：`0x50`，总线速率：400 kHz（3.3 V 电平，建议外部上拉，内部上拉仅作辅助）。
- 默认轮询频率：`50 Hz`（`esp_timer` 周期触发，可在 CMake 配置时通过 `-DGBUS_JY901B_POLL_HZ=<1..200>` 修改）。
- 仅读取寄存器 `0x34..0x3f`（24 字节，12 个小端有符号 16 位值：加速度、角速度、磁场、欧拉角）。

## 构建与烧录

激活 ESP-IDF master（6.3+）环境，使用 ESP-Clang、CMake 4.4+ 和 Ninja。建议使用 Release（避免默认构建超出应用分区）。将 `COM4` 替换为实际串口。

```powershell
cmake --preset hello-imu -DCMAKE_BUILD_TYPE=Release
cmake --build --preset hello-imu
cmake --install build/hello-imu
Push-Location install/demo/hello-imu
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
Pop-Location
```

## 准备电脑端依赖（首次）

```powershell
python -m pip install -r demo/hello-imu/requirements.txt
```

## 启动接收与可视化

### 推荐：BLE 配网 + Wi-Fi 传输

打开 Windows「设置 → 网络和 Internet → 移动热点」（2.4 GHz），首次配对时通过 USB 连接开发板并关闭占用串口的监视器：

```powershell
python demo/hello-imu/visualize.py --provision --transport wifi
```

- 指定配对串口：`--pair-port COM4`
- 手动输入热点：`--provision manual`
- 已知开发板 IP 直接重连：`--host <开发板 IP> --transport wifi`

### 使用开发板 SoftAP

开发板上电默认开启热点 `gbus-hello-imu`（密码 `gbus-demo-123`），TCP 地址 `192.168.4.1:3333`：

```powershell
python demo/hello-imu/visualize.py --transport wifi
```

### 仅使用 BLE 传输

```powershell
python demo/hello-imu/visualize.py --transport bt
```

省略 `--transport` 时为 `auto` 模式：优先连接 Wi-Fi，不可用时使用 BLE（MTU 建议 247）。

### 常用参数

- `--seconds 10`：可见时间窗口秒数（1–60，默认 10）。
- `--mag`：额外显示原始磁场（`0x3a..0x3c`，LSB）子图。
- `--no-gui`：不弹窗，直接在终端打印解码后的实时数据。
- `--address <BLE 地址>`：多块开发板同时在线时指定目标设备。

## 协议与换算说明

样本载荷固定 **32 字节小端**（`<Q12h`）：`timestamp_us`（8 字节，`esp_timer_get_time()`）+ `regs[12]`（24 字节，原样 `0x34..0x3f`）。

- **Wi-Fi TCP**：连接头 12 字节 `<4sIHH` = `("IMU1", poll_hz, 12, 16)`；数据帧 `<IH` = `(seq, 32)` + 32 字节载荷。
- **BLE GATT**：服务 `67750004-48c1-4c88-9a73-754200000001`，通知特征 `67750004-48c1-4c88-9a73-754200000002`，配网特征 `67750004-48c1-4c88-9a73-754200000003`（加密+认证）。每条通知原子携带 36 字节（`<I` 序号 + 32 字节载荷），要求 `ATT MTU >= 39`。
- **WIT 比例换算**（仅在电脑端执行）：
  - 加速度 `[g]`：`raw * 16.0 / 32768.0`
  - 角速度 `[deg/s]`：`raw * 2000.0 / 32768.0`
  - 欧拉角 RPY `[deg]`：`raw * 180.0 / 32768.0`（JY901B 片内寄存器 `0x3d..0x3f`）
  - 磁场 `[LSB]`：原始 `int16`（`0x3a..0x3c`）
- 发生序号断层时，可视化曲线插入 `NaN` 断开显示，不会插值伪造数据。
