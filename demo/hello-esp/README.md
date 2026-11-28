# hello-esp

ESP32-S3 / C++26 modules / ESP-IDF 库模式。业务位于 `src/hello.cppm`，通过 `export module hello` 导出；`src/main.cpp` 使用 `import hello` 并提供 SDK 要求的 C ABI `app_main` 入口。SDK 的 C 头文件放在模块的 global module fragment 中，不使用 header units 或 `import std`。

## 本机环境与根目录构建

当前使用本机 `C:/Users/nagisa/program/espressif/.espressif/master/esp-idf`，本地 master 跟踪 origin/master。工程要求 ESP-IDF 6.3+ 和 GCC 16+，默认安装产物覆盖 `install/hello-esp/`。

在 PowerShell 中执行：

```powershell
cd D:\project\gbus
. 'C:\Espressif\tools\Microsoft.master.PowerShell_profile.ps1'
$env:PATH = "C:\Program Files\CMake\bin;$env:PATH"
cmake --preset hello-esp
cmake --build --preset hello-esp
```

第一行的点和空格不可省略，这是加载当前终端环境。EIM 脚本同时配置 SDK、工具链及 Python 虚拟环境；只设置 IDF_PATH 不够。PATH 设置使本机 CMake 4.4.4 优先于 EIM 附带的 4.0.3，工程要求 CMake 4.4+。环境只对该终端及其子进程有效；IDE 应从已激活的终端启动或配置相同的构建环境。

根目录默认不选项目、不加载 SDK。`hello-esp` preset 显式设置 `GBUS_PROJECT=hello-esp`，之后才通过 `add_subdirectory(demo/hello-esp)` 添加示例。也可用 `cmake -S . -B build/hello-esp-master -G Ninja -DGBUS_PROJECT=hello-esp` 显式配置。不同工具链的项目应使用独立构建目录。编译数据库为 `build/hello-esp-master/compile_commands.json`；固件和 sdkconfig 位于 `build/hello-esp-master/demo/hello-esp/`。子目录也保留独立配置入口，进入 `demo/hello-esp` 使用原有的 `esp32s3` presets，产物位于该目录的 `build/esp32s3/`。

## 导出固件

在根目录构建后执行：

```powershell
cmake --install build/hello-esp-master --component hello-esp
```

默认导出到根目录 `install/hello-esp/`，包括应用 BIN、调试 ELF、bootloader、分区表、`flash_args` 和 `flasher_args.json`。保留烧录清单引用的相对目录结构。`cmake --install` 不会自动编译，需先执行构建；可用 `--prefix <目录>` 覆盖安装根目录。

在已激活的 ESP 环境中，也可从导出目录烧录：

```powershell
cd install/hello-esp
python -m esptool --chip esp32s3 --port COM4 write-flash '@flash_args'
python -m esp_idf_monitor -p COM4 hello_esp.elf
```

## 配置与烧录（在根目录执行）

```powershell
cmake --build --preset hello-esp-menuconfig
$env:ESPPORT = 'COM5'
cmake --build --preset hello-esp-flash
python -m esp_idf_monitor -p COM5 build/hello-esp-master/demo/hello-esp/hello_esp.elf
```

COM5 替换为实际端口，Ctrl+] 退出监视器。默认 UART 控制台，不启用 PSRAM，不假定 LED 引脚。原生 USB 串口可在 menuconfig 中选择 USB Serial/JTAG 控制台；Flash 大小及 PSRAM 应按模块型号配置。

## Clang

ESP32-S3 可用 Espressif 专用 Clang，SDK 6.1 将此功能标记为实验性。普通桌面 LLVM 不能直接替代该工具链。

根目录保留 `hello-esp-clang` configure/build presets，使用独立的 `build/hello-esp-master-clang` 目录。当前安装的 Espressif Clang 21.1.3 缺少配套 `clang-scan-deps`；实测 CMake 回退找到桌面 LLVM 23 的扫描器后，模块扫描报 `unknown target CPU 'esp32s3'`。工程现在会提前检查配套扫描器并给出明确错误。因此当前请使用 `hello-esp` GCC preset；Clang 路径尚未通过完整固件构建。

要继续 Clang modules，需要在 Espressif Clang 的 bin 目录提供同一工具链构建的 `clang-scan-deps`，并重新验证 SDK 与模块构建。不要混用桌面 LLVM 扫描器，也不要共用 GCC 构建缓存。

## CMake 与包引入

`cmake/FindESP-IDF.cmake` 是本工程自带的包查找适配层，使用 `find_package(ESP-IDF 6.3 REQUIRED MODULE)`；不负责下载 SDK。`cmake/esp32s3.cmake` 在 `project()` 前选择交叉工具链。普通 executable 通过 `target_link_libraries` 链接 `idf::` targets，`idf_build_executable` 生成固件和烧录目标。

自有业务使用 `FILE_SET CXX_MODULES` 管理模块依赖，强制 C++26 且不降级。ESP-IDF 底层保持官方 C/C++ 实现。以后新增模块可在相应 target 的 CXX_MODULES file set 中显式列出 `.cppm` 文件。

验证：GCC 的模块扫描、编译、ELF 链接、BIN 生成及分区大小检查已通过；未烧录硬件。SDK 链接脚本产生一个 RWX LOAD segment 警告，未阻止链接。

## ESP 纯头库

`sdk/esp` 提供 `gbus::esp` INTERFACE target。父工程先在 `idf_build_process()` 中包含 `esp_driver_i2c`，再 `add_subdirectory()` 添加该目录，消费者通过 `target_link_libraries(app PRIVATE gbus::esp)` 使用。该 target 传递 include 路径、C++26、SDK 编译定义和 `idf::esp_driver_i2c` 依赖，不产生独立二进制库。

当前 ESP 头文件还使用外部 `nagisa/build_lib`，消费者需额外提供该依赖的头文件路径；仓库尚未提供此依赖。hello-esp 已链接纯头库并通过 GCC 16.2 构建，但示例未包含 `esp/i2c.h`，因此不代表该外部依赖已经验证。

本机可直接使用忽略版本控制的 `CMakeUserPresets.json`：`cmake --preset hello-esp-master` 和 `cmake --build --preset hello-esp-master`，其中已配置 master SDK、Python 及 GCC 16.2 环境。
