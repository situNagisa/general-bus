# hello-st7735s

ESP32-S3 SPI 屏幕写入示例，C++26 modules。启动后显示标题、红绿蓝色条，每秒更新计数、剩余堆内存和底部进度条。

接线及初始化表沿用 graduation-project 的 `main/main/main.cpp`，5×7 ASCII 字库来自同目录的 `font5x7.h`；已复制到本 demo，构建不依赖原项目。

| 屏幕信号 | ESP32-S3 |
| --- | --- |
| MOSI / SDA / DIN | GPIO5 |
| SCLK / SCL / CLK | GPIO4 |
| CS | GPIO15 |
| DC / A0 | GPIO7 |
| RST / RES | GPIO6 |
| MISO | 不使用 |

电源、地线和背光保持原接线，原配置没有声明背光控制 GPIO。SPI2、模式 0、26 MHz，RGB565 高字节先发送，横屏 160×128，坐标偏移为零。

原项目将初始化表标为 ST7735S / ST7789 风格，本例保留该表（包括 MADCTL=0x60、COLMOD=0x55、复位和休眠退出延时），用于匹配现有屏幕；未通过读取芯片 ID 确认控制器型号。其他面板可能需要不同的初始化表或偏移。

在已激活 ESP-IDF master（6.3+）、GCC 16+、CMake 4.4+ 的终端，从仓库根目录执行：

```powershell
cmake --preset hello-st7735s
cmake --build --preset hello-st7735s
cmake --install build/hello-st7735s
```

在 `install/demo/hello-st7735s/` 内烧录，将 COM4 替换为实际串口：

```powershell
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_st7735s.elf
```

`src/hello.cppm` 中 `text_line()` 写入一行 ASCII 文本并清除旧内容，`fill_rect()` 写入 RGB565 色块，`run_hello()` 定义显示内容。文本每行最多 26 字符，不含中文字库。SPI 使用同步轮询发送和 16 行 DMA 像素缓冲区，所有绘制由同一个任务执行。
