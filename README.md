# ESP32-S3 WCH-LinkE Emulator

**中文** | [English](README_EN.md)

> 将 **ESP32-S3** 通过原生 USB-OTG 模拟为 **WCH-LinkE（RISC-V 模式，`VID:PID = 1A86:8010`）**，通过 2 线 **RVSWD** 协议烧录与在线调试 **CH32V203F8U6**（兼容 CH32V20x / CH32V30x 系列），同时内置 USB CDC 虚拟串口（支持 UART 透传与 WCH SDI Print）。

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/dezige131/esp32s3-wch-linke)](https://github.com/dezige131/esp32s3-wch-linke/releases)
[![ESP-IDF](https://img.shields.io/badge/ESP--IDF-%3E%3D5.3-brightgreen.svg)](https://github.com/espressif/esp-idf)
[![Target](https://img.shields.io/badge/Target-ESP32--S3-orange.svg)](#已验证硬件环境)

---

## 核心特性

- **WCH-LinkE 原生 USB 复合设备模拟（`1A86:8010`）**
  - `MI_00`：Vendor Bulk 调试与烧录通道（4 个 64B Bulk 端点 `0x01 / 0x81 / 0x02 / 0x82`）
  - `MI_01`：USB CDC-ACM 虚拟串口，自动与 ESP32-S3 UART1 桥接，并在上位机启用 **WCH SDI Print** 时自动无缝切换
- **主流上位机全兼容**
  - **MounRiver Studio / WCH OpenOCD (`wlinke`)**：已实机验证完整连接、擦除、烧录、校验流程，支持 GDB 在线调试与读写保护管理
  - **[`wlink`](https://github.com/ch32-rs/wlink)**、**[`minichlink`](https://github.com/cnlohr/minichlink)**、**`probe-rs`**、**WCH-LinkUtility**
- **精确 52-bit RVSWD 驱动与高速烧录**
  - 采用精确 52-bit 短帧时序（零尾部总线争用 + bit-51 干净 STOP + 目标状态位 OK/FAIL/BUSY 解码与 BUSY 自动重试）
  - 利用 RISC-V `PROGBUF` + `DMABSTRACTAUTO` 流水线实现单 DMI 事务高速内存读写与 256B 页快速编程/校验
- **面向无 NRST 芯片优化（如 CH32V203F8U6 QFN20）**
  - 仅需 `SWDIO + SWCLK + GND` 即可稳定 Attach、软复位与烧录，可选接 `NRST` 实现硬复位救砖
  - 修复 CH32V203 全片擦除（MER）后电荷泵恢复窗口导致的 Option Byte 读取误判
- **Windows 即插即用**
  - 内置 BOS + **MS OS 2.0** 描述符：未装官方驱动时自动绑定 **WinUSB**；若已安装 MounRiver Studio / WCH 官方驱动（`wchlinkwdm.inf`）则无缝匹配
- **高度可配置**：所有 GPIO 引脚、UART 桥接与内部诊断选项均可在 `idf.py menuconfig` 中灵活配置

---

## 参考项目与致谢

本项目在 RVSWD 底层驱动和协议实现上参考了多个优秀的开源项目，特此致谢：

1. **[Nicolai-Electronics/esp32-component-rvswd](https://github.com/Nicolai-Electronics/esp32-component-rvswd)**（MIT License）— **核心参考项目**
   - 本项目的 `components/rvswd` 源自 `esp32-component-rvswd`（原项目为 ESP-IDF 提供面向 CH32V20x 的 2 线 RVSWD 基础组件），在其基础上移植到 **ESP32-S3** 并进行了以下重写与扩展：
     - **52-bit 物理层重构（`rvswd.c`）**：修复原实现 53-clock 尾部推挽驱动与目标状态位的总线争用问题，改为精确的 52-bit 帧时序（READ 14/38、WRITE 48/4）、bit-51 STOP、目标状态位解码、BUSY 自动重试及三档速率控制。
     - **高速烧录与调试模块增强（`rvswd_ch32v20x.c`）**：改用 `PROGBUF` + `DMABSTRACTAUTO` 加速 256B 页编程与块读取；新增非对齐部分页烧录、Option Bytes 读写保护管理、无 NRST 软复位策略，并修正 halt 超时及 CH32V203 全片擦除后恢复期读取异常。
     - **WCH-LinkE USB 协议栈（`main/`）**：新增 TinyUSB 自定义 Vendor Bulk 类驱动、CDC 虚拟串口桥接与 WCH-LinkE 上位机命令状态机，使 ESP32-S3 可直接作为通用 WCH-LinkE 烧录调试器使用。
2. **[pierrejay/ch32-tapioca-probe](https://github.com/pierrejay/ch32-tapioca-probe)** — 参考其详尽的 52-bit RVSWD 物理层帧几何、Turnaround 与状态位规范。
3. **[ch32-riscv-ug/wch-protocols](https://github.com/ch32-riscv-ug/wch-protocols)** — 参考 WCH-LinkE USB 命令帧格式与子命令定义。
4. **[ch32-rs/wlink](https://github.com/ch32-rs/wlink)** 与 **[cnlohr/minichlink](https://github.com/cnlohr/minichlink)** — 参考 WCH-LinkE 上位机交互细节、快速读字节序及 CH32 QingKe 调试模块行为。

---

## 已验证硬件环境

| 项目 | 实机验证配置 |
| :--- | :--- |
| **烧录器主控** | ESP32-S3（240 MHz，原生 USB-OTG `GPIO19 / GPIO20`） |
| **目标芯片** | **CH32V203F8U6**（QFN20 封装，64 KB Flash，`ChipID = 0x203D0500`，无外部 NRST 引脚） |
| **兼容性** | 协议与驱动兼容 CH32V20x / CH32V30x 等 2 线 RVSWD 沁恒 RISC-V 芯片 |
| **构建环境** | ESP-IDF v5.5.2（需 `>= 5.3.0`） |
| **上位机验证** | Windows 10/11 + MounRiver Studio（完整连接、擦除、烧录、校验、运行通过） |

---

## 硬件接线

> [!IMPORTANT]
> - 模拟 WCH-LinkE 时，必须将电脑连接到 ESP32-S3 的 **原生 USB-OTG 口（GPIO19 D- / GPIO20 D+）**；双 Type-C 开发板请插标有 `USB` / `OTG` 的接口。
> - 烧录 ESP32-S3 自身固件及查看 UART0 日志，请使用开发板上的 `UART` 口（`GPIO43 / GPIO44`）。
> - **请务必确认 3.3V 与 GND 极性正确且共地**；若目标板独立供电，不要接 `3V3`，仅连接 `GND`、`SWDIO`、`SWCLK` 即可。

| ESP32-S3 默认 GPIO | 信号 | CH32V203F8U6 引脚 | 说明 |
| :--- | :--- | :--- | :--- |
| **GPIO4** | `SWDIO` | **PA13** (`SWDIO`) | 双向数据线（主机推挽 + 读阶段高阻，内置上拉；长线建议外接 4.7 kΩ 上拉至 3.3V） |
| **GPIO5** | `SWCLK` | **PA14** (`SWCLK`) | 同步时钟线（推挽驱动） |
| **GPIO6** | `NRST`（可选） | **NRST** | 用于硬复位与芯片清擦；**CH32V203F8U6 (QFN20) 无 NRST 引脚，悬空即可** |
| **GPIO17** | `UART1 TX`（可选） | **PA10** (`USART1_RX`) | 映射到 WCH-Link 虚拟串口（`MI_01`） |
| **GPIO18** | `UART1 RX`（可选） | **PA9** (`USART1_TX`) | 映射到 WCH-Link 虚拟串口（`MI_01`） |
| **3V3 / GND** | 电源与共地 | **VDD / GND** | 必须共地；仅在目标板未独立供电时使用 ESP32-S3 3.3V 供电 |

所有引脚均可在 `idf.py menuconfig` -> `ESP32-S3 WCH-LinkE Configuration` 中修改。

---

## 目录结构

```text
esp32s3-wch-linke/
├── .github/workflows/release.yml    # GitHub Actions 手动触发编译与 Release 发布工作流
├── CMakeLists.txt
├── LICENSE                          # MIT License（含 esp32-component-rvswd 版权归属）
├── README.md                        # 中文说明
├── README_EN.md                     # 英文说明
├── sdkconfig.defaults               # ESP32-S3 推荐默认配置（Slave USB / 1000Hz Tick / 仅 UART0 日志）
├── docs/
│   └── ARCHITECTURE.md              # 架构设计、USB 端点分配、52-bit RVSWD 时序与踩坑记录
├── components/
│   └── rvswd/                       # 源自 Nicolai-Electronics/esp32-component-rvswd 并重构
│       ├── CMakeLists.txt
│       ├── include/
│       │   ├── ch32v20x_registers.h # CH32V20x/V30x FLASH 与 Debug Module 寄存器定义
│       │   ├── rvswd.h              # 2 线 RVSWD 物理层接口
│       │   └── rvswd_ch32v20x.h     # CH32V20x 调试、内存与 Flash 编程接口
│       └── src/
│           ├── rvswd.c              # 52-bit RVSWD 精确时序驱动
│           └── rvswd_ch32v20x.c     # PROGBUF + DMABSTRACTAUTO 高速读写与烧录实现
└── main/
    ├── CMakeLists.txt
    ├── Kconfig.projbuild            # menuconfig 引脚与功能配置
    ├── idf_component.yml            # 依赖 espressif/esp_tinyusb ^1.7.0
    ├── main.c                       # 系统初始化、UART1 <-> CDC 桥接、双核任务调度
    ├── usb_descriptors.h / .c       # WCH-LinkE (1A86:8010) 复合设备 + MS OS 2.0 描述符
    ├── wch_linke_usb.h / .c         # TinyUSB 自定义 Vendor Bulk 类驱动 + CDC-ACM 封装
    └── wch_linke_proto.h / .c       # WCH-LinkE USB 命令与编程协议状态机
```

---

## 直接烧录预编译固件（免编译）

如果直接使用默认引脚分配（`SWDIO=GPIO4`、`SWCLK=GPIO5`、`NRST=GPIO6`、`UART TX=GPIO17`、`UART RX=GPIO18`），无需搭建 ESP-IDF 环境，直接从 **[GitHub Releases](https://github.com/dezige131/esp32s3-wch-linke/releases)** 下载合并固件 `esp32s3-wch-linke-v1.0.0-merged.bin`，刷写到 `0x0` 地址即可：

```bash
esptool.py --chip esp32s3 -p <PORT> -b 460800 write_flash 0x0 esp32s3-wch-linke-v1.0.0-merged.bin
```

也可使用乐鑫官方 **Flash Download Tool** 或网页版 **ESP Web Flasher** 将合并固件烧录至 `0x0`。

---

## 从源码编译与烧录到 ESP32-S3

### 环境要求

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/zh_CN/latest/esp32s3/) `>= 5.3.0`（已在 `v5.5.2` 验证）
- 组件依赖 `espressif/esp_tinyusb`（`idf.py build` 时会自动通过 IDF Component Manager 拉取）

### 编译步骤

```bash
# 1. 加载 ESP-IDF 环境
source ~/esp/esp-idf/export.sh

# 2. 克隆仓库并设置目标芯片
git clone https://github.com/dezige131/esp32s3-wch-linke.git
cd esp32s3-wch-linke
idf.py set-target esp32s3

# 3. （可选）自定义引脚或开启内部诊断选项
idf.py menuconfig
# -> ESP32-S3 WCH-LinkE Configuration

# 4. 编译并烧录到 ESP32-S3（使用 UART0 串口）
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### `menuconfig` 可配置选项

位于 `ESP32-S3 WCH-LinkE Configuration` 菜单：

| 选项 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `WCHLINK_GPIO_SWDIO` | `4` | 目标 `SWDIO` (`PA13`) 引脚 |
| `WCHLINK_GPIO_SWCLK` | `5` | 目标 `SWCLK` (`PA14`) 引脚 |
| `WCHLINK_GPIO_NRST` | `6` | 可选目标 `NRST` 引脚（设为 `-1` 禁用） |
| `WCHLINK_UART_BRIDGE_ENABLE` | `y` | 启用 `MI_01` CDC 虚拟串口与 UART1 透传 |
| `WCHLINK_GPIO_UART_TX` | `17` | ESP32-S3 UART1 TX -> 目标 RX |
| `WCHLINK_GPIO_UART_RX` | `18` | ESP32-S3 UART1 RX <- 目标 TX |
| `WCHLINK_GPIO_LED` | `-1` | 可选状态指示灯 GPIO（设为 `-1` 禁用） |
| `WCHLINK_DIAG_ENABLE` | `n` | 内部排障开关：启用 4 KB RAM 日志环（串口输入 `?` 或命令 `0xFD/0xFE` 读取），正式发布建议保持关闭 |

---

## 上位机使用指南

烧录完成后，将 **ESP32-S3 原生 USB-OTG 口** 接入电脑，系统将识别为复合设备 **`1A86:8010 WCH-Link`**（包含 `WCH-LinkRV` 调试接口与 `WCH-Link Serial` 虚拟串口）。

### Windows

- **MounRiver Studio / WCH-LinkUtility**：若已安装官方 WCH-Link 驱动（`wchlinkwdm.inf`），设备会自动识别为 `WCH-LinkRV` 与 `WCH-Link SERIAL (COMx)`，在 MounRiver Studio 中直接点击下载或调试即可。
- **`wlink` / `minichlink` / `probe-rs` / OpenOCD (libusb)**：未安装官方驱动时，固件内置的 **MS OS 2.0** 描述符会自动为 `MI_00` 绑定 Windows 自带的 **WinUSB** 驱动，无需手动使用 Zadig。

### Linux

添加 udev 规则以允许普通用户访问 USB 设备：

```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="8010", MODE="0666"' | sudo tee /etc/udev/rules.d/99-wch-link.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 常用命令行工具示例

```bash
# 使用 wlink 查看目标芯片信息、烧录、读取和 SDI Print 监视
wlink status
wlink flash firmware.bin
wlink dump 0x08000000 256
wlink erase
wlink unprotect
wlink flash firmware.elf --enable-sdi-print --watch-serial

# 使用 minichlink
minichlink -a
minichlink -w firmware.bin flash -b
```

---

## 常见问题排查

1. **插上电脑后没有出现 `WCH-Link` 设备？**
   - 检查是否插在了 ESP32-S3 的 **原生 USB-OTG 口（GPIO19/20）**，而不是板载 USB 转串口芯片的 `UART` 口。
   - 检查数据线是否支持 USB 数据传输（排除纯充电线）。
2. **提示 `设置芯片型号失败` 或 `No RVSWD target detected`？**
   - 检查 `GND` 是否共地、目标 CH32 芯片供电是否为正常的 3.3V，以及 `3V3` / `GND` 是否接反。
   - 检查 `GPIO4 -> PA13 (SWDIO)`、`GPIO5 -> PA14 (SWCLK)` 是否接反或接触不良。
   - 若杜邦线较长，可在 `SWDIO` 上增加 4.7 kΩ 上拉电阻至 3.3V。
3. **无 NRST 引脚的芯片（如 CH32V203F8U6）程序里误关闭了 SWD 或进入低功耗？**
   - 由于 QFN20 封装无 `NRST` / `BOOT0` 引脚，可在目标芯片重新上电瞬间执行擦除（`wlink erase` 或 MounRiver Studio 的 Clear All Code Flash），固件在 Attach 失败时会自动尝试低速重试与 `ndmreset` 连接。
4. **如何查看烧录器内部日志？**
   - 方式一：连接 ESP32-S3 的 `UART0` 口（115200 bps）直接查看 `ESP_LOG` 输出。
   - 方式二：在 `idf.py menuconfig` 中临时开启 `CONFIG_WCHLINK_DIAG_ENABLE`，重新编译烧录后，在虚拟串口发送字符 `?` 即可回显最近 4 KB 内部日志。

---

## 技术文档

更多关于双核任务划分、ESP32-S3 5 个 IN 端点硬限制适配、TinyUSB Slave 模式、52-bit RVSWD 时序细节以及 CH32V203 全片擦除 `0xE339E339` 恢复窗口的技术说明，请参见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。

---

## 开源协议

本项目基于 **[MIT License](LICENSE)** 开源。  
其中 `components/rvswd` 目录部分代码衍生自 [Nicolai-Electronics/esp32-component-rvswd](https://github.com/Nicolai-Electronics/esp32-component-rvswd)（Copyright (c) 2025 Nicolai Electronics，MIT License）。
