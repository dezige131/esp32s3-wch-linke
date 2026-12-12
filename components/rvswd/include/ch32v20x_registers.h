/*
 * SPDX-License-Identifier: MIT
 *
 * Register and memory map definitions from the WCH CH32FV2x_V3x Reference Manual.
 * Partly derived from Nicolai Electronics esp32-component-rvswd:
 *   https://github.com/Nicolai-Electronics/esp32-component-rvswd
 */

#pragma once

#define CH32V20X_CODE_FLASH_BASE    0x08000000UL
#define CH32V20X_ADDR_OPTION_BYTES  0x1FFFF800UL
#define CH32V20X_ADDR_ESIG_FLASHSZ  0x1FFFF7E0UL
#define CH32V20X_ADDR_ESIG_UID0     0x1FFFF7E8UL
#define CH32V20X_ADDR_ESIG_UID1     0x1FFFF7ECUL
#define CH32V20X_ADDR_ESIG_UID2     0x1FFFF7F0UL
#define CH32V20X_ADDR_DBGMCU_CHIPID 0x1FFFF704UL

// PFIC system reset register
#define CH32V20X_PFIC_CFGR          0xE000E048UL
#define CH32V20X_PFIC_CFGR_SYSRST   0xBEEF0080UL

// FLASH controller registers
#define CH32V20X_FLASH_KEYR         0x40022004UL
#define CH32V20X_FLASH_OBKEYR       0x40022008UL
#define CH32V20X_FLASH_STATR        0x4002200CUL
#define CH32V20X_FLASH_CTLR         0x40022010UL
#define CH32V20X_FLASH_ADDR         0x40022014UL
#define CH32V20X_FLASH_OBR          0x4002201CUL
#define CH32V20X_FLASH_WPR          0x40022020UL
#define CH32V20X_FLASH_MODEKEYR     0x40022024UL

#define CH32V20X_FLASH_KEY1         0x45670123UL
#define CH32V20X_FLASH_KEY2         0xCDEF89ABUL

// FLASH_STATR bits
#define CH32V20X_FLASH_STATR_BSY      (1UL << 0)
#define CH32V20X_FLASH_STATR_WRBUSY   (1UL << 1)
#define CH32V20X_FLASH_STATR_WRPRTERR (1UL << 4)
#define CH32V20X_FLASH_STATR_EOP      (1UL << 5)
#define CH32V20X_FLASH_STATR_EHMODS   (1UL << 7)

// FLASH_CTLR bits
#define CH32V20X_FLASH_CTLR_PG        (1UL << 0)
#define CH32V20X_FLASH_CTLR_PER       (1UL << 1)
#define CH32V20X_FLASH_CTLR_MER       (1UL << 2)
#define CH32V20X_FLASH_CTLR_OBPG      (1UL << 4)
#define CH32V20X_FLASH_CTLR_OBER      (1UL << 5)
#define CH32V20X_FLASH_CTLR_STRT      (1UL << 6)
#define CH32V20X_FLASH_CTLR_LOCK      (1UL << 7)
#define CH32V20X_FLASH_CTLR_OBWRE     (1UL << 9)
#define CH32V20X_FLASH_CTLR_FLOCK     (1UL << 15)
#define CH32V20X_FLASH_CTLR_FTPG      (1UL << 16)
#define CH32V20X_FLASH_CTLR_FTER      (1UL << 17)
#define CH32V20X_FLASH_CTLR_PGSTRT    (1UL << 21)

// WCH Debug Module (DMI) registers
#define CH32_DM_DATA0        0x04
#define CH32_DM_DATA1        0x05
#define CH32_DM_DMCONTROL    0x10
#define CH32_DM_DMSTATUS     0x11
#define CH32_DM_HARTINFO     0x12
#define CH32_DM_ABSTRACTCS   0x16
#define CH32_DM_COMMAND      0x17
#define CH32_DM_ABSTRACTAUTO 0x18
#define CH32_DM_PROGBUF0     0x20
#define CH32_DM_PROGBUF1     0x21
#define CH32_DM_PROGBUF2     0x22
#define CH32_DM_PROGBUF3     0x23
#define CH32_DM_PROGBUF4     0x24
#define CH32_DM_PROGBUF5     0x25
#define CH32_DM_PROGBUF6     0x26
#define CH32_DM_PROGBUF7     0x27
#define CH32_DM_HALTSUM0     0x40
#define CH32_DM_CPBR         0x7C
#define CH32_DM_CFGR         0x7D
#define CH32_DM_SHDWCFGR     0x7E
#define CH32_DM_CHIPID       0x7F

#define CH32_REGS_CSR        0x0000
#define CH32_REGS_GPR        0x1000

#define CH32_CFGR_KEY        0x5AA50000UL
#define CH32_CFGR_OUTEN      (1UL << 10)
