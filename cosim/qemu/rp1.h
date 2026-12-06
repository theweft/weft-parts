/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * RP1, the Raspberry Pi 5's and Compute Module 5's I/O controller, as a PCIe endpoint behind the
 * BCM2712's PCIe2 (see rp1.c).
 */

#ifndef WEFT_RP1_H
#define WEFT_RP1_H

#include "hw/pci/pci_device.h"
#include "hw/i2c/designware_i2c.h"
#include "qom/object.h"
#include "dw_apb_ssi.h"

#define TYPE_RP1 "rp1"
OBJECT_DECLARE_SIMPLE_TYPE(RP1State, RP1)

#define RP1_NUM_GPIOS 54
#define RP1_NUM_BANKS 3
#define RP1_NUM_IRQS 61
#define RP1_NUM_I2C 7
#define RP1_NUM_SPI 9

/*
 * Each pin's level towards the board, a qdev GPIO output per pin: 0 driven low, 1 driven high,
 * RP1_PIN_RELEASED not driven.
 */
#define RP1_PIN_DRIVE "pin-drive"
#define RP1_PIN_RELEASED 2
/*
 * The board's level on each pin, a qdev GPIO input per pin: 0 low, 1 high, RP1_PIN_FLOATING
 * nobody drives it (the pad's pull decides).
 */
#define RP1_PIN_IN "pin-in"
#define RP1_PIN_FLOATING (-1)

typedef struct RP1GPIO {
    /* IO_BANK: per bank 0x400 words (status and control per pin, interrupt registers) */
    uint32_t io[RP1_NUM_BANKS][0x400];
    /* SYS_RIO: OUT, OE per bank */
    uint32_t rio_out[RP1_NUM_BANKS];
    uint32_t rio_oe[RP1_NUM_BANKS];
    /* PADS: voltage select and one word per pin */
    uint32_t pads[RP1_NUM_BANKS][0x400];
    /* Latched edge events (STATUS bits 20, 21 and 24, 25) per pin */
    uint32_t edges[RP1_NUM_GPIOS];
    /* The board's level (0, 1, RP1_PIN_FLOATING): kept across resets, it is not RP1's state */
    int board[RP1_NUM_GPIOS];
    /* The level the pad sees, last computed */
    bool level[RP1_NUM_GPIOS];
    /* The last level sent out per pin, -1 before the first */
    int drive[RP1_NUM_GPIOS];
    qemu_irq drive_out[RP1_NUM_GPIOS];
    qemu_irq bank_irq[RP1_NUM_BANKS];
    MemoryRegion io_mr, rio_mr, pads_mr;
} RP1GPIO;

struct RP1State {
    PCIDevice parent_obj;

    MemoryRegion msix_bar;
    MemoryRegion periph;
    MemoryRegion sram;
    MemoryRegion sysinfo;
    MemoryRegion clocks;
    MemoryRegion apbs;

    uint32_t clock_regs[0x10038 / 4];
    /* PCIE_APBS: MSIX_CFG per interrupt line, the lines' levels, which vectors are in flight */
    uint32_t msix_cfg[64];
    uint64_t lines;
    uint64_t in_flight;

    RP1GPIO gpio;
    DesignWareI2CState i2c[RP1_NUM_I2C];
    DWApbSSIState spi[RP1_NUM_SPI];
};

#endif
