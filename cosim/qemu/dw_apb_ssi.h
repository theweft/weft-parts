/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * Synopsys DesignWare APB SSI (dw-apb-ssi), the SPI controller in RP1, as a controller only.
 */

#ifndef WEFT_DW_APB_SSI_H
#define WEFT_DW_APB_SSI_H

#include "hw/core/sysbus.h"
#include "hw/ssi/ssi.h"
#include "qemu/fifo32.h"
#include "qom/object.h"

#define TYPE_DW_APB_SSI "dw-apb-ssi"
OBJECT_DECLARE_SIMPLE_TYPE(DWApbSSIState, DW_APB_SSI)

#define DW_APB_SSI_FIFO_DEPTH 32
#define DW_APB_SSI_NUM_CS 4

struct DWApbSSIState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    SSIBus *bus;
    qemu_irq irq;
    qemu_irq cs[DW_APB_SSI_NUM_CS];

    uint32_t ctrlr0, ctrlr1, ssienr, mwcr, ser, baudr;
    uint32_t txftlr, rxftlr, imr, risr_latched;
    uint32_t dmacr, dmatdlr, dmardlr, rx_sample_dly;
    /* Frames a receive-only transfer has still to clock in */
    uint32_t rx_pending;
    Fifo32 tx, rx;

    /* The SSI bus's name, so that -device can find it (bus=...) */
    char *bus_name;
};

#endif
