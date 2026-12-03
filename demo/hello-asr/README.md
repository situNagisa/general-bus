# hello-asr

INMP441 → ESP32-S3 → Wi-Fi TCP → 电脑本地 faster-whisper → 终端文字。16 kHz、单声道 PCM16；默认每 3 秒识别一段，延迟为分段时长加推理耗时。固定分段可能截断词句，不提供逐字流式解码或跨段文本拼接。

接线：SD=GPIO6、WS=GPIO18、SCK=GPIO8、VDD=3.3V、GND 共地；L/R 默认接地。若 L/R 接高电平，配置时加 `-DGBUS_INMP441_RIGHT=ON`。本例不使用蓝牙或屏幕。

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

程序只从指定本地目录加载模型，设置 `local_files_only=True`，音频不会上传云端。VAD 过滤静音，但噪声仍可能被误识别。输出包含流内相对时间戳。断线后重新运行客户端；重启连接重新开始计时。

## 数据协议和拥塞

TCP 地址默认 `192.168.4.1:3333`，可用 `--host` / `--port` 修改电脑端目标。连接先发送 12 字节 `<4sIHH`：`ASR1`、16000、1、16。每帧由 `<IH`（uint32 起始采样序号、uint16 样本数）和对应 PCM16 小端数据组成，最多 320 样本。

固件持续读取 I2S，使用最多 25 帧队列；网络阻塞时丢弃旧帧，电脑通过序号检测缺口并停止，不将缺口当成连续录音。电脑接收线程独立于推理，最多排队 3 段；推理持续跟不上时明确报错，需换更快的模型或硬件。序号检查不测量硬件 DMA 溢出，本例不承诺无损录音。

没有模型权重或开发板连接时，只能验证编译、数据协议和客户端控制流程，不能据此确认实机识别效果。
