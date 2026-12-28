# `port/txrx` 能力边界决策记录（面向 Agent / 维护者）

本文档记录在 `demo/hello-imu` 探索通用、零开销 `port/txrx` 抽象过程中遇到的具体问题、尝试/否决的方案，以及由此确立的**框架能力边界**与可执行准则。

## 1. 背景与碰到的具体问题

我们在 `demo/hello-imu` 中探索一套通用、零开销（不绑定特定场景或缓冲区策略）的 `port/txrx` 机制。为了避免提前引入具体容器，各传输层保留自己的原生载体：

- **Wi-Fi 侧**（[wifi.cppm](../demo/hello-imu/src/wifi.cppm)）：`std::span<::iovec>` / `std::span<::std::byte const>`
- **BLE NimBLE 侧**（[bt.cppm](../demo/hello-imu/src/bt.cppm)）：`::os_mbuf*`

当尝试在两种传输上叠加协议属性（`ordered` 附加 4 字节序号 `index`、`framed` 附加 2 字节长度 `length`）时，Wi-Fi 侧暴露了结构性矛盾：

1. `tcp_port::send(std::span<::iovec>)` 无法在不分配、不拷贝的前提下给运行时长度的 `iovec` 视图前插 2 字节 `len_le`，被迫拆成**两次** `client.send()`（即两次 `sendmsg`、两次 LwIP IPC，并在 `TCP_NODELAY = 1` 下产生 2 字节 TCP 小包）。
2. `ordered_udp_port::send` 退化为接收 `std::span<::std::byte const>`，内部写死 `std::array<::iovec, 2>`——一旦输入退化成裸 `span<byte const>`，上层就无法继续无损叠加第二层属性（例如 CRC / 封帧）。

## 2. 尝试与推演过的方案，以及为何被否决

### 否决方案 A：统一具体的 `packet_buf` / headroom 容器

- **做法**：引入类 `sk_buff` 的统一对象池缓冲句柄，提前在头部预留 `max(headroom)`，要求所有 `port` 统一消费该容器。
- **否决原因**：`packet_buf` 是面向特定场景（嵌入式网络栈）的**具体策略**，将其强塞进通用的 `port/txrx` 核心抽象必然引入不适用于所有场景的开销与耦合，违背零开销原则。

### 否决方案 B：在 Wi-Fi 侧改用编译期定长 `std::array<::iovec, N>` → `N + 1`

- **做法**：让 `tcp_port` / `udp_port` / `ordered_*_port` 统一按编译期段数 `N` 接收 `std::array<::iovec, N>`，每叠一层协议属性就输出 `std::array<::iovec, N + 1>`（挂载栈/op-state 上的 `index_le` 或 `len_le`）。
- **尝试后发现的问题**：形式上虽然实现了 `iovec` 组合封闭，但本质上仍是**提前坍缩**：
  - 掌握完整帧布局的用户，完全可以在连续缓冲区的头部**提前预留 `index` / `length` 槽位**，用**单个连续 `iovec`** 一次性发出；用户总能写出比适配器更高效的内存布局。
  - 在 `span<iovec>` 上强行构造 `array<iovec, N + 1>` 会替用户提前锁定多段 scatter-gather 形态。
  - 在部分协议栈（如 LwIP UDP 启用 `LWIP_NETIF_TX_SINGLE_PBUF` 展平发送的路径）上，多一个 `iovec` 就意味着多一次拷贝循环与额外分支，并非零成本。

## 3. 由此明确的框架能力边界

结论：**对于当前 `span<iovec>` / `span<byte const>` 接口，`ordered_udp` 本身就不应该存在——因为在这个接口层上写不出真正零开销的版本。这不是实现技巧缺失，而是框架明确规定的能力边界。**

同理，[wifi.cppm](../demo/hello-imu/src/wifi.cppm) 中 `tcp_port::send` 内部硬编码 2 字节 `len_le` 并拆成两次 `sendmsg`，是完全同源的越界（提前坍缩）。

与 `os_mbuf*`（`ordered_bt_port`）的本质区别：

| 对比维度 | `std::span<::iovec>` / `std::span<::std::byte const>` | `::os_mbuf*`（NimBLE） |
| --- | --- | --- |
| 载体语义 | 无所有权的只读/不可扩缩引用视图 | 带所有权、可原地扩展的原生缓冲区 |
| 附加元数据 | 无法原地写入，只能多段 `iovec[N+1]` 或拆包发送 | 可在原生载体上原地 `os_mbuf_append` / `os_mbuf_prepend` |
| 组合封闭性 | 强行封装必提前坍缩或退化为裸 `span` | `os_mbuf* -> os_mbuf*` 天然对组合封闭 |
| 边界判定 | **不提供**零开销 `ordered` / `framed` 装饰器 | **可以**提供零开销 `ordered_bt_port` |

> 注：在 ESP-IDF NimBLE 中，`ble_hs_mbuf_from_flat` 通过 `ble_hs_mbuf_att_pkt()` 分配了含 ATT/L2CAP/HCI 前导空间的 `os_mbuf`，但未为应用层多留 headroom，因此在尾部 `os_mbuf_append` 属于同一块 `MSYS` 内存内的零分配原地写入。

## 4. 这个边界可以用来做什么（Agent 可执行准则）

1. **架构评审与拒绝伪抽象**
   - 不要为了“凑齐 Wi-Fi 与 BT 的对称性”而在 `span<iovec>` / `span<byte const>` 接口上强行实现 `ordered_udp`、`ordered_tcp`、`framed_tcp` 等装饰器。
   - 不要在缺乏跨平台多样本前强推统一 `packet_buf` 或 `array<iovec, N + 1>` 策略。

2. **明确职责切分**
   - **内存布局决策**（预留 `index`/`length` 槽位、单段连续发包、批处理布局）归掌握完整上下文的上游/协议帧定义。
   - **底层传输 `port`** 只负责原生载体的零开销发送与原生能力声明，不私自发明帧格式、不硬插长度头、不隐式拆包。

3. **指导 `txrx` 编译期约束**
   - 当上游通过 `txrx::require_*` 提出需求而所选 `port` 的原生接口无法零开销满足时，应通过 `txrx` 的 `require_*` / 1 参或 2 参 `get_*` query 在编译期直接报错拦截，而不是靠隐性拷贝、多段 `iovec` 或多次系统调用蒙混过关。

4. **控制抽象时机**
   - 在传输样本数量不足时，不做数据容器层面的过早抽象；只抽离与具体载体正交的机制（例如 [txrx.cppm](../demo/hello-imu/src/txrx.cppm) 中的 `write_attr`、分离的 `require_*` / `get_*`、`lazy_provide`）。
   - 如果未来某类原生载体（如所有权缓冲池、支持原地扩展的 mbuf/ringbuf）确实能零开销附加元数据，再按需在对应载体域内提供封闭的适配器。
