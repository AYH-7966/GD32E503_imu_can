# GD32F503 IMU 串口转 CAN FD

基于 **GD32F503REO7**，通过 USART1 接收 YESENSE YIS130 串口数据，转换为 YESENSE CAN 协议格式，通过 CAN0 发送 ISO CAN FD 报文。

> 仓库名为 `GD32E503_imu_can`，实际 MCU 和工程配置均为 **GD32F503**，不是 GD32E503。型号 `REO7` 中的 `O` 为字母。

当前为正式使用版本，电机查询、扫描、广播发现、电流控制及反馈处理均已关闭。**上电默认不转发 IMU 数据，收到启动命令后才开始发送。**

## 硬件连接与参数

| 项目 | 配置 |
| --- | --- |
| MCU | GD32F503REO7；Keil Device：GD32F503RE |
| 内存 | Flash 512 KB，起始 `0x08000000`；SRAM 64 KB，起始 `0x20000000` |
| 外部晶振 | 12 MHz |
| 系统时钟 | 170 MHz；APB1、APB2 均为 85 MHz |
| USART1 TX | PA2，AF0；当前不向 IMU 下发设置指令 |
| USART1 RX | PA3，AF0，连接 IMU TX |
| 串口参数 | 460800 bps，8 位数据、1 位停止位、无校验、无流控 |
| CAN0 TX / RX | PB9 / PB8，AF1，连接收发器 TXD / RXD |
| CAN 格式 | ISO CAN FD，29 位扩展数据帧，BRS 开启 |
| CAN 波特率 | 仲裁段 1 Mbps，数据段 5 Mbps |
| CAN 采样点 | 两阶段均约 88.235%（约 88.2%） |

IMU 与本板共地。CANH、CANL 通过收发器接入总线，核对共地和两端终端电阻。接收节点需支持 ISO CAN FD 1M/5M，并以正常模式提供 ACK。

时钟路径为 `12 MHz → PLL1 (/6 ×17) 34 MHz → PLL0 (/2 ×10) 170 MHz`。CAN 外设时钟为 85 MHz，仲裁段每位 85 TQ、数据段每位 17 TQ，分频均为 1。修改晶振或系统时钟时，需要同时重新核对串口和 CAN 位时序。

## 编译与烧录

已验证工具环境：

- Keil MDK，Arm Compiler **6.24**。
- Device Pack：**GigaDevice.GD32F50x_DFP.1.0.1**。
- 官方固件库：**GD32F50x_Firmware_Library_V1.0.3**。工程所需文件已包含在 `CMSIS/` 和 `FWLIB/`，无需另行复制完整库。

操作步骤：

1. 克隆仓库：

   ```powershell
   git clone https://github.com/AYH-7966/GD32E503_imu_can.git
   ```

2. 使用 Keil 打开 [Project/gd32f503_template.uvprojx](Project/gd32f503_template.uvprojx)，选择 Target `GD32F503REO7`。
3. 执行 **Rebuild**，生成 `Project/Objects/gd32f503_template.axf`（调试镜像）和 `Project/Objects/gd32f503_template.hex`（烧录文件）。
4. 在 Debug 和 Utilities 中选择实际探针（如 ST-Link 或 CMSIS-DAP）、SWD 接口及 GD32F50x 下载算法，再执行 Download。
5. 复位后运行，通过下述 CAN 命令开启转发。

工程使用相对路径。个人调试配置、探针序列号、编译产物、完整 SDK 原始包和临时文件不纳入版本管理，首次打开时按实际硬件配置调试器。

## CAN 基本用法

### 启停命令：主机 → 本板

| 扩展 ID | 数据长度 | 数据 | 作用 |
| --- | --- | --- | --- |
| `0x0CF02D5A` | 1 字节 | `01` | 开启全部 IMU 数据转发 |
| `0x0CF02D5A` | 1 字节 | `00` | 停止全部 IMU 数据转发 |

`01`、`00` 均为十六进制字节。命令可用 CAN FD，也可用 1 Mbps 的经典 CAN **扩展数据帧**。其他 ID、长度或数据值不改变状态，无应用层应答帧。

上电或复位后默认关闭。关闭期间继续解析串口并更新快照；停止时清除待发批次并请求取消待发 IMU 帧，已上总线的帧可能正常结束。再次开启不补发已丢弃的批次。

### IMU 数据：本板 → 主机

以下报文均为 CAN FD 扩展数据帧，开启 BRS，字段采用小端字节序。

| 内容 | 扩展 ID | 数据长度 | 字段与换算 |
| --- | --- | --- | --- |
| 加速度 | `0x0CF02D59` | 6 字节 | X、Y、Z 各 `uint16`；`raw × 0.01 - 320`，单位 m/s² |
| 角速度 | `0x0CF02A59` | 8 字节 | X、Y、Z 各占 20 位；`raw × 0.0078125 - 4000`，单位 °/s；高 4 位保留 |
| 欧拉角 | `0x0CF02959` | 6 字节 | Pitch、Roll、Yaw 各 `uint16`；`raw × 0.0078125 - 250`，单位 ° |
| 四元数 | `0x0CF03059` | 8 字节 | Qw、Qx、Qy、Qz 各 `uint16`；`raw × 0.000030519 - 1` |

例如，加速度报文 `9C 7C 00 7D 64 7D` 表示 X=-1、Y=0、Z=+1 m/s²。

只发送当前有效串口帧实际包含的数据项，发送频率跟随 IMU 输出。四项均以 200 Hz 输出时，每个 ID 约 200 帧/秒，总计约 800 帧/秒。

逐字节说明、角速度位分布和更多示例见 [CAN协议说明.txt](CAN协议说明.txt)。角速度保留位填 0；四元数采用手册给出的近似分辨率，相关说明见 [User/README.md](User/README.md)。

## 工程结构

| 目录或文件 | 用途 |
| --- | --- |
| `BSP/` | USART 环形缓存、CAN FD 初始化及非阻塞发送；[板级说明](BSP/README.md) |
| `User/main.c` | 串口取字节、协议解析和 CAN 提交主循环 |
| `User/yesense_protocol.c` | YESENSE 串口校验、数据项解析和 CAN 格式换算 |
| `User/gd32f50x_it.c` | USART、CAN FIFO0 和 SysTick 中断入口 |
| `CMSIS/` | 内核头文件、启动文件和系统时钟配置 |
| `FWLIB/` | GD32 标准外设库 |
| `Project/` | Keil 工程 |
| `Tests/` | 实际 ARM 镜像的寄存器模型测试；[验证说明](Tests/README.md) |
| `APP/`、`ENCOS*测试.txt` | 历史电机测试源码及记录，不参与正式构建 |

USART 中断只收字节，校验和转换在主循环完成。CAN FIFO0 中断解析 IMU 启停命令；电机标准帧过滤器和 FIFO1 中断已关闭，正式镜像没有 `g_encos_*` 变量。

## 调试与验证

| 变量 | 用途 |
| --- | --- |
| `g_usart_rx_bytes` | 串口正常接收字节计数 |
| `g_usart_rx_errors` / `g_usart_rx_overflows` | 串口硬件错误 / 缓存溢出计数 |
| `g_yesense_valid_frames` | 完整有效串口帧计数 |
| `g_yesense_last_frame` / `g_yesense_last_frame_length` | 最近完整有效串口帧及长度 |
| `g_yesense_last_can_messages` / `g_yesense_last_can_count` | 最近一帧转换后的 CAN 报文及数量 |
| `g_canfd_forward_enabled` | IMU 转发状态，0 关闭、1 开启 |
| `g_canfd_rx0_count` | CAN 命令接收计数 |
| `g_canfd_submitted` | IMU 提交邮箱次数，不代表已收到 ACK |
| `g_canfd_init_failed` | CAN 初始化失败标志 |

邮箱忙时保留当前批次重试；长期无 ACK 会占满邮箱并使串口缓存溢出。应检查总线模式、终端、收发器及错误计数。完整操作见 [User/README.md](User/README.md)。

先 Rebuild，再运行测试（Python 3）：

```powershell
python -m pip install --target tmp/test_deps unicorn==2.1.4 pyelftools==0.33
python Tests/test_firmware.py
```

正式版构建为 **0 错误、3 个官方库原有警告**，22 项模型测试覆盖串口解析、CAN 位时序、启停、邮箱忙及电机功能关闭。模型不模拟物理波形、ACK 或收发器延迟，实板验证需结合实际设备。

## 参考资料与第三方代码

协议依据为 YESENSE YIS130 产品手册 V2.2、ENCOS 调试技术手册 V1.14；硬件配置参考板级原理图、GD32F503xx 数据手册及 GD32F50x 用户手册。

官方库和 CMSIS 文件保留各自的版权声明及许可证，包括 [CMSIS/LICENSE.TXT](CMSIS/LICENSE.TXT)。第三方文件按各自声明使用；本仓库未额外授予自编代码的开源许可。
