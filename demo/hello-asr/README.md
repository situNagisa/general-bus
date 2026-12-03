# hello-asr

INMP441 → ESP32-S3 → Wi-Fi TCP（优先）/ BLE → 电脑本地 faster-whisper → 终端文字。16 kHz、单声道 PCM16；默认每 3 秒识别一段，延迟为分段时长加推理耗时。固定分段可能截断词句，不提供逐字流式解码或跨段文本拼接。

接线：SD=GPIO6、WS=GPIO18、SCK=GPIO8、VDD=3.3V、GND 共地；L/R 默认接地。若 L/R 接高电平，配置时加 `-DGBUS_INMP441_RIGHT=ON`。同一固件开启 Wi-Fi 和 BLE，不驱动屏幕。

## 构建和烧录

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的终端，从仓库根目录执行：

```powershell
cmake --preset hello-asr
cmake --build --preset hello-asr
cmake --install build/hello-asr
```

进入 `install/demo/hello-asr/`，替换实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
```

## 准备本地模型

先在电脑有互联网连接时安装依赖并下载模型。建议使用独立 Python 虚拟环境：

```powershell
python -m venv .venv-asr
.venv-asr/Scripts/python -m pip install -r demo/hello-asr/requirements.txt
.venv-asr/Scripts/python -c "from huggingface_hub import snapshot_download; snapshot_download('Systran/faster-whisper-small', local_dir='models/faster-whisper-small')"
```

也可使用已有的 CTranslate2 Whisper 模型目录（包含 `model.bin`、配置和 tokenizer 文件），不支持直接传入 OpenAI `.pt` 文件。模型下载可能较大；模型目录和虚拟环境不要提交到仓库。多语言 `small` 可识别中文，CPU 性能不足时可改用多语言 `base` 或 `tiny`，识别准确率也会变化。

## 实时转写

电脑连接热点 `gbus-hello-asr`，密码 `gbus-demo-123`，保留这个无互联网连接的网络，然后从仓库根目录运行：

```powershell
.venv-asr/Scripts/python demo/hello-asr/transcribe.py --model models/faster-whisper-small
```

默认使用 CPU / int8 / 中文。`--language auto` 自动检测语言，`--seconds 2` 缩短分段；支持 CUDA 的机器可指定 `--device cuda --compute-type float16`，需匹配 CTranslate2 的 CUDA/cuDNN 运行库。按 Ctrl+C 停止。

默认 `--transport auto`优先连接 Wi-Fi，失败时扫描 BLE；BLE 期间约每 5 秒探测 Wi-Fi，恢复可达后切回。电脑需要自行连接热点，程序不修改系统网络。可指定 --transport wifi 或 --transport bt 固定通道；--address 指定 BLE 地址。切换时清空排队音频，正在推理的一段仍可能输出；时间戳不包含断线等待的墙钟时间。

Windows CUDA 依赖安装：

```powershell
.venv-asr/Scripts/python -m pip install -r demo/hello-asr/requirements.txt -r demo/hello-asr/requirements-cuda.txt
.venv-asr/Scripts/python demo/hello-asr/transcribe.py --model models/faster-whisper-small --device cuda --compute-type float16
```

程序自动将虚拟环境内 NVIDIA DLL 目录加入当前进程搜索路径，不修改系统 PATH；启动先预热模型，再连接音频。CPU 处理不过来时丢弃最旧的排队片段并提示，保留实时性，代价是部分语音不转写。建议这台 RTX 3050 使用 CUDA；显存不足可尝试 int8_float16 或更小模型。

程序只从指定本地目录加载模型，设置 `local_files_only=True`，音频不会上传云端。VAD 过滤静音，但噪声仍可能被误识别。输出包含流内相对时间戳。断线后会重试和自动选择通道。

## 数据协议和拥塞

TCP 地址默认 `192.168.4.1:3333`，可用 `--host` / `--port` 修改电脑端目标。连接先发送 12 字节 `<4sIHH`：`ASR1`、16000、1、16。每帧由 `<IH`（uint32 起始采样序号、uint16 样本数）和对应 PCM16 小端数据组成，最多 320 样本。

固件持续读取 I2S，使用最多 25 帧队列；网络阻塞时丢弃旧帧，电脑通过序号检测缺口并丢弃不完整识别片段，不将缺口当成连续录音。电脑接收线程独立于推理，最多排队 3 段；推理跟不上时丢弃最旧排队片段并警告，不退出。序号检查不测量硬件 DMA 溢出，本例不承诺无损录音。

没有模型权重或开发板连接时，只能验证编译、数据协议和客户端控制流程，不能据此确认实机识别效果。

BLE 服务 UUID `67750003-48c1-4c88-9a73-754200000001`，通知 UUID `67750003-48c1-4c88-9a73-754200000002`；每通知为 uint32 小端采样序号加 PCM16。建议 ATT MTU 247。16 kHz 音频需要约 32 KB/s，BLE 吞吐不足会出现缺口，持续丢包时无法积累完整语音片段，优先使用 Wi-Fi。

升级旧构建目录时，已有 sdkconfig 不会自动应用新增默认选项。请使用新目录：`cmake --preset hello-asr -B build/hello-asr-dual`，然后 `cmake --build build/hello-asr-dual`、`cmake --install build/hello-asr-dual`。新固件使用 1.5 MiB 应用分区，烧录完整安装包（含分区表）。
