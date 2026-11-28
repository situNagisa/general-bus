# hello-wifi

ESP32-S3 创建 WPA2 热点，提供 TCP 回显服务。电脑发送的字节原样返回；一次处理一个连接，空闲 30 秒断开。

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的环境中，从仓库根目录执行：

```powershell
cmake --preset hello-wifi
cmake --build --preset hello-wifi
cmake --install build/hello-wifi
```

如果使用本机的 `master` 环境 preset，配置命令可替换为 `cmake --preset master -B build/hello-wifi -DGBUS_DEMO=hello-wifi`。然后用 `cmake --build build/hello-wifi` 构建。

在 `install/demo/hello-wifi/` 中烧录，将 COM4 替换为实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_wifi.elf
```

电脑连接热点 `gbus-hello-wifi`，密码 `gbus-demo-123`，保留这个无互联网连接的网络。从仓库根目录运行（仅使用 Python 标准库）：

```powershell
python demo/hello-wifi/client.py "你好，ESP32-S3"
```

默认地址为 `192.168.4.1:3333`，脚本支持 `--host` 和 `--port`。串口会打印实际 IP 和接收字节数，电脑显示 `Echo: 你好，ESP32-S3`。热点名称、示例密码和端口定义在 `src/hello.cppm` 中。本示例不提供路由或互联网转发。
