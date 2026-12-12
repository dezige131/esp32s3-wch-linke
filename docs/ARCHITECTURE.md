# 技术架构与实现说明

本文档说明 `esp32s3_wch_link` 的软件分层、USB 复合设备设计、52-bit RVSWD 物理层时序以及在 ESP32-S3 与 CH32V203F8U6 实机调试过程中解决的关键问题。

---

## 1. 整体架构与双核任务划分

```mermaid
flowchart LR
    Host["上位机<br/>MounRiver Studio / OpenOCD / wlink / minichlink"]
    subgraph ESP32S3["ESP32-S3 (240 MHz, FreeRTOS 1000 Hz)"]
        direction LR
        subgraph Core1["Core 1"]
            TUSB["TinyUSB Device Task (Prio 5)<br/>Slave/IRQ 模式, 非阻塞回调"]
        end
        subgraph Sync["Queue / Semaphore"]
            Q1["s_cmd_rx_queue (8 x 64B)<br/>s_data_rx_queue (72 x 64B)"]
            Q2["s_cdc_tx_uart_q (16 x 64B)"]
        end
        subgraph Core0["Core 0"]
            Proto["wch_linke_proto_task (Prio 4)<br/>WCH-LinkE 命令 + Flash 编程 + SDI Print"]
            Uart["uart_to_cdc_task (Prio 3)<br/>UART1 <-> CDC 桥接 + Line Coding"]
            RV["rvswd + rvswd_ch32v20x<br/>52-bit RVSWD + PROGBUF/DMABSTRACTAUTO"]
        end
    end
    Target["CH32V203F8U6<br/>PA13(SWDIO) / PA14(SWCLK) / USART1"]

    Host <-->|"USB Full-Speed<br/>1A86:8010"| TUSB
    TUSB <--> Q1
    TUSB <--> Q2
    Q1 <--> Proto
    Q2 <--> Uart
    Proto --> RV
    RV <-->|"2-wire RVSWD"| Target
    Uart <-->|"UART1 (可选)"| Target
```

### 关键实时性设计

- **`CONFIG_FREERTOS_HZ=1000`**：确保 `pdMS_TO_TICKS(5)` 为精确的 5 ticks（若保持默认 100 Hz，则 `pdMS_TO_TICKS(5) == 0`，会导致协议任务忙等饿死 Core 0 及 RVSWD 复位延时失效）。
- **`tud_task` 严格非阻塞**：`wch_drv_open`、`wch_drv_xfer_cb`、`cdc_rx_callback` 和 `cdc_line_coding_callback` 中禁止调用 `ESP_LOG*`、`vprintf` 或阻塞式 `uart_*` API；所有串口参数切换与转发均交由 Core 0 上的 `uart_to_cdc_task` 执行。
- **独立的 `UART0` 日志通道**：`sdkconfig.defaults` 设置 `CONFIG_ESP_CONSOLE_SECONDARY_NONE=y`，关闭副控制台（USB_SERIAL_JTAG），防止日志输出干扰原生 USB-OTG 外设。

---

## 2. USB 复合设备与端点预算

ESP32-S3 的 DWC2 Full-Speed USB OTG 控制器硬件上仅支持 **5 个 IN 端点**（`OTG_NUM_IN_EPS = 5`，含 `EP0`）。本固件精确分配全部 5 个 IN 端点，无需裁剪虚拟串口功能：

| 接口 | 类型 | 端点 | 方向 / 类型 | 大小 | 用途 |
| :--- | :--- | :---: | :--- | :---: | :--- |
| **Control** | EP0 | `0x00 / 0x80` | Control | 64 B | 标准请求、MS OS 2.0 描述符、`CLEAR_FEATURE` |
| **MI_00** (`ITF 0`) | Vendor (`FF/80/55`) | `0x01` | Bulk OUT | 64 B | WCH-LinkE 命令输入（8 槽队列自动重装） |
| **MI_00** (`ITF 0`) | Vendor (`FF/80/55`) | `0x81` | Bulk IN | 64 B | WCH-LinkE 命令应答 |
| **MI_00** (`ITF 0`) | Vendor (`FF/80/55`) | `0x02` | Bulk OUT | 64 B | 固件二进制流输入（72 槽 = 4608 B 队列） |
| **MI_00** (`ITF 0`) | Vendor (`FF/80/55`) | `0x82` | Bulk IN | 64 B | 4 KB pack ACK 及快速读取数据流 |
| **MI_01** (`ITF 1+2`) | CDC-ACM (IAD) | `0x83` | Interrupt IN | 8 B | CDC 串口状态通知 |
| **MI_01** (`ITF 1+2`) | CDC-ACM (IAD) | `0x04 / 0x84` | Bulk OUT / IN | 64 B | UART1 透传与 WCH SDI Print 输出 |

### ESP32-S3 TinyUSB 稳定性要点

1. **Slave / IRQ 模式（`CONFIG_TINYUSB_MODE_SLAVE=y`）**：相比 DMA 模式，可规避 ESP32-S3 DWC2 FS 控制器的 DMA 边界异常，并多释放 14 个 DFIFO 字用于多端点缓冲。
2. **自定义 Class Driver**：通过链接器参数 `-u usbd_app_driver_get_cb` 强制覆盖 TinyUSB 弱符号，绕过内置 Vendor FIFO，严格保留 `EP 0x01` 上每个命令包的 USB 包边界，并在 `wch_drv_control_xfer_cb` 中响应 Windows `WCHLinkW64.SYS` 发出的 `CLEAR_FEATURE(ENDPOINT_HALT)` 管道复位。
3. **`usbd_edpt_busy()` 保护**：在所有延迟发送回调（`defer_send_cmd_tx` / `defer_send_data_tx`）中先检查端点忙状态，防止上位机中途取消读请求后再次提交触发 TinyUSB 断言。

---

## 3. 52-bit RVSWD 物理层时序

`components/rvswd/src/rvswd.c` 源自 [Nicolai-Electronics/esp32-component-rvswd](https://github.com/Nicolai-Electronics/esp32-component-rvswd)，并对照 [ch32-tapioca-probe](https://github.com/pierrejay/ch32-tapioca-probe) 的实测波形规范重构为精确的 **52-bit 短帧**结构：

### 帧起始与结束

- **START**：`SWCLK = 1` 时 `SWDIO` 由 `1 -> 0`。
- **STOP（bit 51）**：先将 `SWCLK` 拉低让目标安全释放总线，再将 `SWDIO` 置 `0` 并使能输出；`SWCLK` 上升沿作为第 52 个时钟（`bit 51 = 0`），随后在 `SWCLK = 1` 期间 `SWDIO` 由 `0 -> 1` 完成 STOP，最后保持 **8 µs** 帧间保护间隔（`RVSWD_GUARD_US`）。

### 帧位分布

| 帧类型 | 主机驱动阶段 | Turnaround | 目标驱动阶段 | STOP |
| :--- | :--- | :---: | :--- | :---: |
| **WRITE (48 / 4)** | `[0..6]` Addr7 (MSB)<br/>`[7]` Op=`1`<br/>`[8]` Even Parity<br/>`[9]` Park=`1`, `[10..13]` Pad=`0101`<br/>`[14..45]` Data32 (MSB)<br/>`[46]` Even Parity, `[47]` Park=`1` | bit 48 释放 `SWDIO` 为高阻输入 | `[48..49]` Target Status (`s1:s0`)<br/>`[50]` Pad | `[51]` `0` + STOP |
| **READ (14 / 38)** | `[0..6]` Addr7 (MSB)<br/>`[7]` Op=`0`<br/>`[8]` Even Parity<br/>`[9]` Park=`1`, `[10..13]` Pad=`0101` | bit 14 释放 `SWDIO` 为高阻输入 | `[14..45]` Data32 (MSB)<br/>`[46]` Even Parity<br/>`[47]` Park<br/>`[48..49]` Target Status (`s1:s0`)<br/>`[50]` Pad | `[51]` `0` + STOP |

- **Target Status 解码**：`0` / `1` = `OK`；`2` = `FAIL`；`3` = `BUSY`（自动延时 50 µs 并最多重试 12 次）。
- **三档速率**（针对杜邦线连接调优）：
  - `RVSWD_SPEED_HIGH`：650 ns 半周期（~770 kHz）
  - `RVSWD_SPEED_MEDIUM`：950 ns 半周期（~525 kHz，默认）
  - `RVSWD_SPEED_LOW`：1500 ns 半周期（~333 kHz，Attach 失败时自动降速重试）

---

## 4. `PROGBUF` + `DMABSTRACTAUTO` 高速访问与烧录

为降低 2 线 RVSWD 上的 DMI 事务开销，`components/rvswd/src/rvswd_ch32v20x.c` 将常用的内存和 Flash 操作编码为极短的 RV32IC 指令片段装入 `PROGBUF0..2`，并配合 `DMABSTRACTAUTO` 实现每次读写 `DATA0` 自动触发下一次操作：

| 名称 | RV32IC 汇编 | 用途 |
| :--- | :--- | :--- |
| `PB_READ32_INC` | `c.lw a0,0(a1); c.addi a1,4; c.ebreak` | 批量内存/Flash 读（末尾 2 字关闭 auto-exec 避免越界读） |
| `PB_WRITE32_INC` | `c.sw a0,0(a1); c.addi a1,4; c.ebreak` | 批量内存写 |
| `PB_WRITE16` | `sh a0,0(a1); c.ebreak` | Option Bytes 16-bit 半字编程 |
| `PB_FLASH_WORD_WAIT` | `c.sw a0,0(a1); c.addi a1,4; 1: c.lw a3,0(a2); c.andi a3,2; c.bnez a3,1b; c.ebreak` | 256B 快速页编程：在目标 CPU 内就地轮询 `FLASH_STATR.WRBUSY`，主机仅需连续写入 64 个 `DATA0` |

---

## 5. WCH-LinkE 协议支持矩阵

| 命令字 | 名称 | 实现说明 |
| :---: | :--- | :--- |
| `0x01` | `SetWriteMemoryRegion` | 记录烧录起始地址与长度，自动将 `0x00000000` 别名映射到 `0x08000000` |
| `0x02` | `Program` | `0x01` 全片擦除、`0x05/0x07/0x0B` 丢弃上位机 RAM stub 并解锁 Flash、`0x02/0x04` 接收 EP2 4 KB pack 并页编程 + 校验 + 返回 `41 01 01 04` ACK、`0x08` 锁定结束、`0x0C` 高速读（每个 32-bit 字按大端序发往 `EP 0x82`） |
| `0x03` | `SetReadMemoryRegion` | 记录高速读起始地址与长度 |
| `0x06` | `ConfigChip` | `0x01/0x04` 查询读写保护（直读 `FLASH_OBR`/`FLASH_WPR`）、`0x02/0x03` 修改 Option Bytes 解锁/开启保护 |
| `0x08` | `DmiOp` | 透传 RISC-V DMI 读写与 `NOP`（缓存上次事务结果），供 OpenOCD / GDB 直接调试 |
| `0x0A` | `WriteNonFullPage` | 支持 OpenOCD `< 256 B` 非整页写入（自动读-改-擦-写） |
| `0x0B` | `Reset` | `0x01` 软复位（`PFIC_CFGR` + `haltreq`）、`0x02` `ndmreset`、`0x03` 硬件 `NRST`（有接时） |
| `0x0C` | `SetSpeed` | 动态切换 HIGH / MEDIUM / LOW 三档 RVSWD 时钟 |
| `0x0D` | `ProbeControl` | `0x01` 返回 LinkE fw 2.22、`0x02` Attach 并返回 Family + ChipID、`0x03` 解锁 Flash Keys、`0x04/0x05` RAM/ROM 分区、`0x08/0x0F` 强擦、`0x0E/0x13..15` NRST 控制、`0xEE` SDI Print 开关、`0xFF` Detach |
| `0x11` | `ChipInfo` | 返回无帧头的 20 字节原始响应（Flash 容量 + 96-bit UID + ChipID） |

---

## 6. CH32V203 实机硬件特性记录

在 CH32V203F8U6 实机联调 MounRiver Studio 时发现并解决了一个文档未明写芯片行为：

- **现象**：执行全片擦除（`FLASH_CTLR.MER`）后，`FLASH_STATR.BSY` 清零之后的 **约 15–25 ms** 内，直接通过总线读取信息块/选项字节地址（`0x1FFFF704`、`0x1FFFF800`）会暂时返回 `0xE339E339`（而非真实数据）。若上位机紧接着发送 `0x06 0x01` 检查读保护，直接读取 `0x1FFFF800` 会误判为“芯片处于读保护状态”而中止烧录。
- **解决方案**：
  1. `ch32v20x_is_read_protected()` 改为直接读取 APB 锁存寄存器 **`FLASH_OBR (0x4002201C)`** 的 `RDPRT`（bit 1），`ch32v20x_is_write_protected()` 直接读取 **`FLASH_WPR (0x40022020)`**，完全不受 Flash 阵列恢复窗口影响。
  2. `ch32v20x_mass_erase()` 在 `BSY` 清零并重新锁存后，额外轮询 `0x1FFFF704` 直至不再返回 `0xE339E339`（最长 100 ms）再返回成功，确保后续任何信息块读取都立即可用。
