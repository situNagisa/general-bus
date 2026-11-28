# hello-jy901b

ESP32-S3 / C++26 modules 的 JY901B 示例入口，依赖 `gbus::esp`、nagisa、stdexec 和 ESP-IDF master（6.3+、GCC 16+）。设置 `NAGISA_ROOT`、`NAGISA_LIBRARY_ROOT` 并激活 ESP-IDF 环境。

当前验证依赖并输出启动日志，尚未配置传感器通信，不读取 JY901B 数据。

独立构建：

```sh
cmake -S demo/hello-jy901b -B build/hello-jy901b -G Ninja
cmake --build build/hello-jy901b
cmake --install build/hello-jy901b
```

同时构建两个 demo：

```sh
cmake --preset default -DGBUS_DEMOS="hello-esp;hello-jy901b"
cmake --build --preset default
cmake --install build/default
```

固件位于 `install/hello-jy901b/`。为避开 GCC 16.2 对 stdexec 的 modules 编译崩溃，仅依赖适配源文件关闭模块扫描；业务入口仍使用具名模块。
