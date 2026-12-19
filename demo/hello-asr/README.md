# hello-asr

ESP32-S3 通过 I2S 采集 INMP441 的音频（16 kHz、单声道、16 位 PCM），电脑使用 faster-whisper 本地转写。推荐用 **BLE 配网、Wi-Fi 传音频**：开发板连接 Windows 移动热点，电脑不必断开原来的网络。

以下命令使用 PowerShell，从仓库根目录执行。已烧录、安装依赖并配对的设备可直接跳到[启动转写](#启动转写)。

## 接线与烧录

| INMP441 | ESP32-S3 |
| --- | --- |
| VDD / GND | 3.3 V / GND |
| SCK / WS / SD | GPIO8 / GPIO18 / GPIO6 |
| L/R | GND（左声道） |

若 L/R 接 3.3 V，配置 CMake 时追加 `-DGBUS_INMP441_RIGHT=ON`。

激活 ESP-IDF master（6.3+）环境，使用 ESP-Clang、CMake 4.4+ 和 Ninja。选择 Release，避免默认构建的固件超出应用分区。将 `COM4` 替换为实际串口。

```powershell
cmake --preset hello-asr -DCMAKE_BUILD_TYPE=Release
cmake --build --preset hello-asr
Push-Location build/hello-asr
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
Pop-Location
```

## 准备电脑端（首次）

在普通 PowerShell 中创建虚拟环境并下载模型。已有本地 CTranslate2 Whisper 模型时可跳过下载，将 `--model` 指向包含 `model.bin` 的目录。

```powershell
python -m venv .venv-asr
.venv-asr/Scripts/python -m pip install -r demo/hello-asr/requirements.txt
.venv-asr/Scripts/python -c "from huggingface_hub import snapshot_download; snapshot_download('Systran/faster-whisper-small', local_dir='models/faster-whisper-small')"
```

## 启动转写

首次使用时通过 USB 连接开发板，关闭占用串口的监视器并打开电脑蓝牙。`--provision` 会自动检测 ESP32-S3 原生 USB 串口，读取本次六位 PIN 并交给 Windows 完成配对，无需手动输入。已认证配对的设备会跳过串口步骤，之后可单独供电。开发板重启后需重新配网，通常不必重新配对。

在 Windows「设置 → 网络和 Internet → 移动热点」中选择 **2.4 GHz** 并打开热点，然后运行：

```powershell
.venv-asr/Scripts/python demo/hello-asr/transcribe.py --model models/faster-whisper-small --provision --transport wifi
```

脚本通过 Windows API 获取当前热点名称和密码，经认证加密的 BLE 连接下发给开发板，再读回分配的 IP 并连接 TCP 端口 `3333`。看到 `Audio transport: Wi-Fi` 后对着麦克风说话。默认使用 CPU int8，每 3 秒分段识别中文，按 `Ctrl+C` 停止。

- **指定设备**：自动检测不到串口时追加 `--pair-port COM4`。多块板同时在线时再用 `--address <蓝牙地址>` 指定同一块板。也可先在 Windows 蓝牙设置中手动配对 `gbus-hello-asr`，输入串口（115200）本次显示的 `Bluetooth pairing PIN`。
- **手动配网**：将 `--provision` 换为 `--provision manual`，按提示输入热点名称和密码。适用于其他 2.4 GHz 热点或路由器，电脑需能访问开发板。
- **直接重连**：开发板未重启且仍在线时，将 `--provision` 换为 `--host <开发板 IP>`，地址取自上次的 `STA connected:` 输出。
- **NVIDIA GPU**：先运行 `.venv-asr/Scripts/python -m pip install -r demo/hello-asr/requirements-cuda.txt`，再在转写命令末尾追加 `--device cuda --compute-type float16`。
- **语言和分段**：`--language auto` 自动检测语言，`--seconds 5` 改为每 5 秒一段（范围 1–10 秒）。

## 不使用电脑热点

开发板上电后默认开启 AP。电脑连接 `gbus-hello-asr`（密码 `gbus-demo-123`）后运行以下命令，默认地址为 `192.168.4.1:3333`：

```powershell
.venv-asr/Scripts/python demo/hello-asr/transcribe.py --model models/faster-whisper-small --transport wifi
```

也可以只用 BLE 传音频，无需连接 Wi-Fi：

```powershell
.venv-asr/Scripts/python demo/hello-asr/transcribe.py --model models/faster-whisper-small --transport bt
```

省略 `--transport` 时优先使用 Wi-Fi，不可用时尝试 BLE。若频繁出现 `Audio discontinuity`，不完整的语音片段会被丢弃，建议改用 Wi-Fi。

## 链路诊断

传输期间约每 5 秒输出一次当前链路的统计。分别使用 `--transport wifi` 和 `--transport bt` 比较，自动模式只统计当前使用的链路。

- 开发板串口（115200）：`TX` 为本地提交的 PCM 速率，`send avg/max` 为每帧发送调用的平均和最大耗时（微秒），含 Wi-Fi 写入阻塞或 BLE 分片提交，不代表对端已收到。`frames` 为尝试发送的帧数，`errors` 为失败帧数。
- 电脑端标准错误：`RX` 为实际收到的 PCM 速率，`gaps` 为采样序号不连续次数。16 kHz 单声道 16 位音频的目标速率为 256 kbit/s，不是无线链路的最大带宽。
- `RTT avg/max` 为应用层往返时延的平均值和最大值（毫秒），`n` 为有效探测次数。约每秒探测一次：Wi-Fi 在下一帧前回送探针，包含等待下一帧的时间；BLE 读取音频订阅描述符（CCCD），禁用本地缓存。它不是单向延迟或语音识别耗时。没有有效回复时显示 `n/a`，需使用支持探测的新版固件。
