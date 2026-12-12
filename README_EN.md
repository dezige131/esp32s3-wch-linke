# ESP32-S3 WCH-LinkE Emulator

[中文](README.md) | **English**

> Turn an **ESP32-S3** into a native USB-OTG **WCH-LinkE (RISC-V mode, `VID:PID = 1A86:8010`)** debugger and flasher for **CH32V203F8U6** (and compatible CH32V20x / CH32V30x MCUs) over 2-wire **RVSWD**, complete with a USB CDC virtual serial port supporting UART passthrough and WCH SDI Print.

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/dezige131/esp32s3-wch-linke)](https://github.com/dezige131/esp32s3-wch-linke/releases)
[![ESP-IDF](https://img.shields.io/badge/ESP--IDF-%3E%3D5.3-brightgreen.svg)](https://github.com/espressif/esp-idf)
[![Target](https://img.shields.io/badge/Target-ESP32--S3-orange.svg)](#verified-hardware)

---

## Features

- **Native USB Composite WCH-LinkE Emulation (`1A86:8010`)**
  - `MI_00`: Vendor Bulk debug & flash channel (4 × 64-byte Bulk endpoints: `0x01 / 0x81 / 0x02 / 0x82`)
  - `MI_01`: USB CDC-ACM virtual COM port bridged to ESP32-S3 UART1, automatically switching to **WCH SDI Print** when enabled by the host
- **Broad Host Tool Compatibility**
  - **MounRiver Studio / WCH OpenOCD (`wlinke`)**: hardware-verified end-to-end connect, erase, program, verify, and run workflow, plus GDB debugging and read/write protection management
  - **[`wlink`](https://github.com/ch32-rs/wlink)**, **[`minichlink`](https://github.com/cnlohr/minichlink)**, **`probe-rs`**, and **WCH-LinkUtility**
- **Exact 52-bit RVSWD Driver & Fast Flashing**
  - Exact 52-bit short-frame RVSWD wire timing (zero tail bus contention, clean bit-51 STOP, target status OK/FAIL/BUSY decoding, and automatic BUSY retries)
  - RISC-V `PROGBUF` + `DMABSTRACTAUTO` pipeline for single-DMI-transaction fast memory block reads and 256-byte page programming/verification
- **Optimized for NRST-less Packages (e.g. CH32V203F8U6 QFN20)**
  - Works reliably over just `SWDIO + SWCLK + GND` with optional `NRST` support for hardware reset recovery
  - Handles the CH32V203 post-Mass-Erase Flash charge-pump recovery window (`0xE339E339`) cleanly via latched `FLASH_OBR`/`FLASH_WPR` registers
- **Plug-and-Play on Windows**
  - Built-in BOS + **MS OS 2.0** descriptors automatically bind **WinUSB** on clean Windows installations while remaining seamlessly compatible with WCH's official `wchlinkwdm.inf` driver
- **Fully Configurable**: All GPIOs, UART bridge settings, and optional diagnostics are configurable via `idf.py menuconfig`

---

## References & Acknowledgements

This project builds on and learns from several excellent open-source projects:

1. **[Nicolai-Electronics/esp32-component-rvswd](https://github.com/Nicolai-Electronics/esp32-component-rvswd)** (MIT License) — **Primary Reference Project**
   - `components/rvswd` is derived from `esp32-component-rvswd`, which provides an ESP-IDF 2-wire RVSWD component for CH32V20x MCUs. Building on top of it, this project ports the driver to **ESP32-S3** with major rewrites and extensions:
     - **52-bit Physical Layer Rewrite (`rvswd.c`)**: eliminated 53-clock tail bus contention with the target's status bits, implemented exact 52-bit frame geometry (14/38 READ, 48/4 WRITE), clean bit-51 STOP, target status decoding, automatic BUSY retries, and 3-speed clock control.
     - **High-Speed Flash & Debug Engine (`rvswd_ch32v20x.c`)**: added `PROGBUF` + `DMABSTRACTAUTO` pipelining for 256-byte fast page programming and block reads, partial/unaligned page writes (`WriteNonFullPage`), Option Bytes read/write protection management, NRST-less soft reset, and fixes for halt polling and the CH32V203 post-MER `0xE339E339` recovery quirk.
     - **WCH-LinkE USB Stack (`main/`)**: added a custom TinyUSB Vendor Bulk class driver, CDC-ACM UART/SDI bridge, and full WCH-LinkE protocol state machine so an ESP32-S3 works directly as a drop-in WCH-LinkE probe.
2. **[pierrejay/ch32-tapioca-probe](https://github.com/pierrejay/ch32-tapioca-probe)** — Reference for exact 52-bit RVSWD wire frame geometry, turnaround timing, and target status bits.
3. **[ch32-riscv-ug/wch-protocols](https://github.com/ch32-riscv-ug/wch-protocols)** — Reference for WCH-LinkE USB command framing and subcommands.
4. **[ch32-rs/wlink](https://github.com/ch32-rs/wlink)** & **[cnlohr/minichlink](https://github.com/cnlohr/minichlink)** — Reference for host-side WCH-LinkE interactions, fast-read byte ordering, and QingKe Debug Module behavior.

---

## Verified Hardware

| Item | Verified Setup |
| :--- | :--- |
| **Probe MCU** | ESP32-S3 (240 MHz, native USB-OTG on `GPIO19 / GPIO20`) |
| **Target MCU** | **CH32V203F8U6** (QFN20, 64 KB Flash, `ChipID = 0x203D0500`, no external NRST pin) |
| **Compatibility** | Compatible with CH32V20x / CH32V30x and other 2-wire RVSWD WCH RISC-V MCUs |
| **SDK** | ESP-IDF v5.5.2 (requires `>= 5.3.0`) |
| **Host IDE** | Windows 10/11 + MounRiver Studio (full erase, program, verify, and run verified) |

---

## Wiring

> [!IMPORTANT]
> - Connect your PC to the ESP32-S3's **native USB-OTG port (`GPIO19` D- / `GPIO20` D+)** to use it as a WCH-LinkE probe. On dual-USB dev boards, plug into the port labeled `USB` / `OTG`.
> - Use the `UART` port (`GPIO43 / GPIO44`) to flash the ESP32-S3 itself or view debug logs.
> - **Double-check `3V3` and `GND` polarity and ensure a common ground.** If your target board has its own power supply, omit `3V3` and connect only `GND`, `SWDIO`, and `SWCLK`.

| ESP32-S3 Default GPIO | Signal | CH32V203F8U6 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **GPIO4** | `SWDIO` | **PA13** (`SWDIO`) | Bidirectional data (host push-pull + High-Z read with internal pull-up; add an external 4.7 kΩ pull-up to 3.3V for long wires) |
| **GPIO5** | `SWCLK` | **PA14** (`SWCLK`) | Clock (push-pull) |
| **GPIO6** | `NRST` (optional) | **NRST** | Hardware reset & brick recovery (**leave unconnected for CH32V203F8U6 QFN20**, which has no NRST pin) |
| **GPIO17** | `UART1 TX` (optional) | **PA10** (`USART1_RX`) | Mapped to WCH-Link virtual COM port (`MI_01`) |
| **GPIO18** | `UART1 RX` (optional) | **PA9** (`USART1_TX`) | Mapped to WCH-Link virtual COM port (`MI_01`) |
| **3V3 / GND** | Power & Ground | **VDD / GND** | Common GND required; only power from ESP32-S3 3.3V if target is unpowered |

All pin assignments can be customized in `idf.py menuconfig` -> `ESP32-S3 WCH-LinkE Configuration`.

---

## Quick Flash (Prebuilt Firmware)

If you want to use the default pinout (`SWDIO=GPIO4`, `SWCLK=GPIO5`, `NRST=GPIO6`, `UART TX=GPIO17`, `UART RX=GPIO18`) without installing ESP-IDF, download the merged binary from **[GitHub Releases](https://github.com/dezige131/esp32s3-wch-linke/releases)** and flash it at offset `0x0`:

```bash
esptool.py --chip esp32s3 -p <PORT> -b 460800 write_flash 0x0 esp32s3-wch-linke-v1.0.0-merged.bin
```

You can also flash `esp32s3-wch-linke-v1.0.0-merged.bin` to `0x0` using the **Espressif Flash Download Tool** or any browser-based **ESP Web Flasher**.

---

## Build from Source

### Prerequisites

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/) `>= 5.3.0` (verified on `v5.5.2`)
- `espressif/esp_tinyusb` (fetched automatically by the IDF Component Manager during `idf.py build`)

### Steps

```bash
# 1. Source ESP-IDF environment
source ~/esp/esp-idf/export.sh

# 2. Clone and set target
git clone https://github.com/dezige131/esp32s3-wch-linke.git
cd esp32s3-wch-linke
idf.py set-target esp32s3

# 3. (Optional) Customize GPIOs or enable diagnostics
idf.py menuconfig
# -> ESP32-S3 WCH-LinkE Configuration

# 4. Build and flash to ESP32-S3 (via UART0)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### `menuconfig` Options

Under `ESP32-S3 WCH-LinkE Configuration`:

| Option | Default | Description |
| :--- | :---: | :--- |
| `WCHLINK_GPIO_SWDIO` | `4` | Target `SWDIO` (`PA13`) GPIO |
| `WCHLINK_GPIO_SWCLK` | `5` | Target `SWCLK` (`PA14`) GPIO |
| `WCHLINK_GPIO_NRST` | `6` | Optional target `NRST` GPIO (`-1` to disable) |
| `WCHLINK_UART_BRIDGE_ENABLE` | `y` | Enable `MI_01` USB CDC virtual serial port bridged to UART1 |
| `WCHLINK_GPIO_UART_TX` | `17` | ESP32-S3 UART1 TX -> Target RX |
| `WCHLINK_GPIO_UART_RX` | `18` | ESP32-S3 UART1 RX <- Target TX |
| `WCHLINK_GPIO_LED` | `-1` | Optional status LED GPIO (`-1` to disable) |
| `WCHLINK_DIAG_ENABLE` | `n` | Enable internal 4 KB RAM log ring buffer (`?` on COM port or vendor cmds `0xFD/0xFE`); keep off for production |

---

## Host Usage

Plug the **ESP32-S3 native USB-OTG port** into your PC. It enumerates as composite device **`1A86:8010 WCH-Link`** (`WCH-LinkRV` + `WCH-Link Serial`).

### Windows

- **MounRiver Studio / WCH-LinkUtility**: If the official WCH-Link driver (`wchlinkwdm.inf`) is already installed, it binds automatically as `WCH-LinkRV` and `WCH-Link SERIAL (COMx)`.
- **`wlink` / `minichlink` / `probe-rs` / OpenOCD (libusb)**: On machines without the WCH driver, the embedded **MS OS 2.0** descriptor automatically binds Windows' built-in **WinUSB** driver to `MI_00` — no Zadig required.

### Linux

Add a udev rule for non-root USB access:

```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="8010", MODE="0666"' | sudo tee /etc/udev/rules.d/99-wch-link.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Example Commands

```bash
# wlink
wlink status
wlink flash firmware.bin
wlink dump 0x08000000 256
wlink erase
wlink unprotect
wlink flash firmware.elf --enable-sdi-print --watch-serial

# minichlink
minichlink -a
minichlink -w firmware.bin flash -b
```

---

## Project Structure

```text
esp32s3-wch-linke/
├── .github/workflows/release.yml    # Manual-trigger ESP-IDF v5.5.2 build & GitHub Release workflow
├── CMakeLists.txt
├── LICENSE                          # MIT License (including Nicolai Electronics attribution)
├── README.md                        # Chinese README
├── README_EN.md                     # English README
├── sdkconfig.defaults               # Tuned ESP32-S3 defaults (Slave USB / 1000 Hz tick / UART0-only log)
├── docs/
│   └── ARCHITECTURE.md              # Architecture, USB EP budget, 52-bit RVSWD timing & hardware quirks (ZH)
├── components/
│   └── rvswd/                       # Derived from Nicolai-Electronics/esp32-component-rvswd & rewritten
│       ├── CMakeLists.txt
│       ├── include/
│       │   ├── ch32v20x_registers.h # CH32V20x/V30x FLASH & Debug Module registers
│       │   ├── rvswd.h              # 2-wire RVSWD physical layer API
│       │   └── rvswd_ch32v20x.h     # CH32V20x debug, memory & Flash programming API
│       └── src/
│           ├── rvswd.c              # Exact 52-bit RVSWD bit-bang driver
│           └── rvswd_ch32v20x.c     # PROGBUF + DMABSTRACTAUTO fast memory & Flash engine
└── main/
    ├── CMakeLists.txt
    ├── Kconfig.projbuild            # menuconfig pin & feature options
    ├── idf_component.yml            # Depends on espressif/esp_tinyusb ^1.7.0
    ├── main.c                       # Initialization, UART1 <-> CDC bridge, dual-core task layout
    ├── usb_descriptors.h / .c       # WCH-LinkE (1A86:8010) composite + MS OS 2.0 descriptors
    ├── wch_linke_usb.h / .c         # Custom TinyUSB Vendor Bulk class driver + CDC-ACM wrapper
    └── wch_linke_proto.h / .c       # WCH-LinkE USB command & Flash programming state machine
```

---

## Troubleshooting

1. **No `WCH-Link` device appears when plugged in**
   - Verify you are connected to the ESP32-S3 **native USB-OTG port (`GPIO19/20`)**, not the onboard USB-to-UART bridge port.
   - Ensure the USB cable carries data lines (not charge-only).
2. **`Failed to set chip type` / `No RVSWD target detected`**
   - Verify common `GND`, clean 3.3V supply to the CH32 MCU, and that `3V3`/`GND` are not swapped.
   - Verify `GPIO4 -> PA13 (SWDIO)` and `GPIO5 -> PA14 (SWCLK)` are not swapped or loose.
   - For longer jumper wires, add a 4.7 kΩ pull-up resistor from `SWDIO` to `3.3V`.
3. **Target firmware disabled SWD or entered sleep on an NRST-less chip (e.g. CH32V203F8U6)**
   - Trigger `wlink erase` or MounRiver Studio's *Clear All Code Flash* right as the CH32 powers on; the firmware also automatically retries at low speed and via `ndmreset`.
4. **Inspecting probe logs**
   - Connect to ESP32-S3 `UART0` (115200 bps) for live `ESP_LOG` output, or temporarily enable `CONFIG_WCHLINK_DIAG_ENABLE` in `menuconfig` and send `?` over the CDC COM port to dump the last 4 KB of logs.

---

## License

Released under the **[MIT License](LICENSE)**.  
Portions of `components/rvswd` are derived from [Nicolai-Electronics/esp32-component-rvswd](https://github.com/Nicolai-Electronics/esp32-component-rvswd) (Copyright (c) 2025 Nicolai Electronics, MIT License).
