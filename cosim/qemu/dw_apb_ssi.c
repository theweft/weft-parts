/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * Synopsys DesignWare APB SSI (dw-apb-ssi), controller mode, as RP1's SPI0 to SPI8 have it. The
 * register map and behaviour follow the DW_apb_ssi databook's register list as Linux's
 * spi-dw-core.c and spi-dw-mmio.c use them (the databook itself is not public):
 *
 *   CTRLR0 0x00 (DFS_32 in bits 20:16, TMOD 9:8: 0 transmit and receive, 1 transmit only,
 *   2 receive only, 3 EEPROM read), CTRLR1 0x04 (NDF), SSIENR 0x08, MWCR 0x0c, SER 0x10,
 *   BAUDR 0x14, TXFTLR 0x18, RXFTLR 0x1c, TXFLR 0x20, RXFLR 0x24, SR 0x28, IMR 0x2c, ISR 0x30,
 *   RISR 0x34, TXOICR 0x38, RXOICR 0x3c, RXUICR 0x40, MSTICR 0x44, ICR 0x48, DMACR 0x4c,
 *   DMATDLR 0x50, DMARDLR 0x54, IDR 0x58, SSI_VERSION_ID 0x5c, DR 0x60 to 0xec,
 *   RX_SAMPLE_DLY 0xf0.
 *
 * Frames go out while the controller is enabled and a target is selected in SER, at once: a
 * frame written to DR is exchanged on the SSI bus before the write returns (8, 16, 24 or 32-bit
 * frames as bytes, most significant first), so the bus is never busy and the transmit FIFO is
 * always empty; received frames wait in the receive FIFO. A receive-only transfer clocks in frames
 * while the receive FIFO has room and goes on as the driver reads them. The native chip-select outputs follow
 * SER while frames go out. Not modelled: the bit rate (BAUDR is kept, not used), frame formats
 * other than Motorola SPI, DMA requests, microwire.
 *
 * Unverified for RP1 (no databook, no register dump yet): the FIFO depth (32), the version
 * (4.01a, which has DFS_32), the number of native chip selects (4).
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "dw_apb_ssi.h"

#define R_CTRLR0 0x00
#define R_CTRLR1 0x04
#define R_SSIENR 0x08
#define R_MWCR 0x0c
#define R_SER 0x10
#define R_BAUDR 0x14
#define R_TXFTLR 0x18
#define R_RXFTLR 0x1c
#define R_TXFLR 0x20
#define R_RXFLR 0x24
#define R_SR 0x28
#define R_IMR 0x2c
#define R_ISR 0x30
#define R_RISR 0x34
#define R_TXOICR 0x38
#define R_RXOICR 0x3c
#define R_RXUICR 0x40
#define R_MSTICR 0x44
#define R_ICR 0x48
#define R_DMACR 0x4c
#define R_DMATDLR 0x50
#define R_DMARDLR 0x54
#define R_IDR 0x58
#define R_VERSION 0x5c
#define R_DR 0x60
#define R_DR_END 0xec
#define R_RX_SAMPLE_DLY 0xf0

#define SR_TFNF (1 << 1)
#define SR_TFE (1 << 2)
#define SR_RFNE (1 << 3)
#define SR_RFF (1 << 4)

#define INT_TXEI (1 << 0)
#define INT_TXOI (1 << 1)
#define INT_RXUI (1 << 2)
#define INT_RXOI (1 << 3)
#define INT_RXFI (1 << 4)
#define INT_MSTI (1 << 5)
#define INT_MASK 0x3f

/* CTRLR0: DFS_32, FRF, SCPH, SCPOL, TMOD, SLV_OE, SRL, CFS; DFS (3:0) reads as zero with DFS_32 */
#define CTRLR0_WRITABLE 0x001ffff0
#define CTRLR0_TMOD(v) (((v) >> 8) & 3)
#define CTRLR0_DFS32(v) (((v) >> 16) & 0x1f)
#define TMOD_TR 0
#define TMOD_TO 1
#define TMOD_RO 2
#define TMOD_EEPROM 3

/* "4.01*": DW_apb_ssi 4.01a */
#define DW_APB_SSI_VERSION 0x3430312a

static uint32_t dw_ssi_risr(DWApbSSIState *s)
{
    uint32_t risr = s->risr_latched;

    if (s->ssienr) {
        /* The transmit FIFO is always empty: at or below any threshold */
        risr |= INT_TXEI;
        if (fifo32_num_used(&s->rx) > s->rxftlr) {
            risr |= INT_RXFI;
        }
    }
    return risr;
}

static void dw_ssi_update_irq(DWApbSSIState *s)
{
    qemu_set_irq(s->irq, (dw_ssi_risr(s) & s->imr) != 0);
}

/* One frame of the current size, as bytes on the bus, most significant first */
static uint32_t dw_ssi_frame(DWApbSSIState *s, uint32_t out)
{
    unsigned bits = CTRLR0_DFS32(s->ctrlr0) + 1;
    unsigned bytes = DIV_ROUND_UP(bits, 8);
    uint32_t in = 0;

    for (unsigned i = bytes; i > 0; i--) {
        in = (in << 8) | (ssi_transfer(s->bus, (out >> ((i - 1) * 8)) & 0xff) & 0xff);
    }
    return bits < 32 ? in & ((1u << bits) - 1) : in;
}

static void dw_ssi_receive(DWApbSSIState *s, uint32_t frame)
{
    if (fifo32_is_full(&s->rx)) {
        s->risr_latched |= INT_RXOI;
        return;
    }
    fifo32_push(&s->rx, frame);
}

static void dw_ssi_select(DWApbSSIState *s, bool on)
{
    for (int i = 0; i < DW_APB_SSI_NUM_CS; i++) {
        /* Active low */
        qemu_set_irq(s->cs[i], !(on && (s->ser & (1u << i))));
    }
}

/*
 * Receives the frames a receive-only or EEPROM read transfer still has to clock in, as long as
 * the receive FIFO has room: the model waits for the driver instead of overflowing, as if the
 * bus were slow.
 */
static void dw_ssi_receive_pending(DWApbSSIState *s)
{
    if (!s->rx_pending) {
        return;
    }
    dw_ssi_select(s, true);
    while (s->rx_pending && !fifo32_is_full(&s->rx)) {
        fifo32_push(&s->rx, dw_ssi_frame(s, 0));
        s->rx_pending--;
    }
    dw_ssi_select(s, false);
}

/* Sends what waits in the transmit FIFO, if enabled and a target is selected */
static void dw_ssi_run(DWApbSSIState *s)
{
    unsigned tmod = CTRLR0_TMOD(s->ctrlr0);

    if (!s->ssienr || !s->ser || fifo32_is_empty(&s->tx)) {
        return;
    }
    dw_ssi_select(s, true);
    while (!fifo32_is_empty(&s->tx)) {
        uint32_t out = fifo32_pop(&s->tx);

        switch (tmod) {
        case TMOD_TR:
            dw_ssi_receive(s, dw_ssi_frame(s, out));
            break;
        case TMOD_TO:
            dw_ssi_frame(s, out);
            break;
        case TMOD_RO:
            /* The written frame only starts the reception of NDF + 1 frames */
            s->rx_pending = (s->ctrlr1 & 0xffff) + 1;
            break;
        case TMOD_EEPROM:
            dw_ssi_frame(s, out);
            if (fifo32_is_empty(&s->tx)) {
                s->rx_pending = (s->ctrlr1 & 0xffff) + 1;
            }
            break;
        }
    }
    dw_ssi_select(s, false);
    dw_ssi_receive_pending(s);
}

static void dw_ssi_flush(DWApbSSIState *s)
{
    fifo32_reset(&s->tx);
    fifo32_reset(&s->rx);
    s->rx_pending = 0;
}

static uint64_t dw_ssi_read(void *opaque, hwaddr addr, unsigned size)
{
    DWApbSSIState *s = opaque;
    uint32_t v = 0;

    switch (addr) {
    case R_CTRLR0:
        v = s->ctrlr0;
        break;
    case R_CTRLR1:
        v = s->ctrlr1;
        break;
    case R_SSIENR:
        v = s->ssienr;
        break;
    case R_MWCR:
        v = s->mwcr;
        break;
    case R_SER:
        v = s->ser;
        break;
    case R_BAUDR:
        v = s->baudr;
        break;
    case R_TXFTLR:
        v = s->txftlr;
        break;
    case R_RXFTLR:
        v = s->rxftlr;
        break;
    case R_TXFLR:
        v = fifo32_num_used(&s->tx);
        break;
    case R_RXFLR:
        v = fifo32_num_used(&s->rx);
        break;
    case R_SR:
        v = SR_TFNF | SR_TFE;
        if (!fifo32_is_empty(&s->rx)) {
            v |= SR_RFNE;
        }
        if (fifo32_is_full(&s->rx)) {
            v |= SR_RFF;
        }
        break;
    case R_IMR:
        v = s->imr;
        break;
    case R_ISR:
        v = dw_ssi_risr(s) & s->imr;
        break;
    case R_RISR:
        v = dw_ssi_risr(s);
        break;
    case R_TXOICR:
        s->risr_latched &= ~INT_TXOI;
        break;
    case R_RXOICR:
        s->risr_latched &= ~INT_RXOI;
        break;
    case R_RXUICR:
        s->risr_latched &= ~INT_RXUI;
        break;
    case R_MSTICR:
        s->risr_latched &= ~INT_MSTI;
        break;
    case R_ICR:
        s->risr_latched &= ~(INT_TXOI | INT_RXOI | INT_RXUI | INT_MSTI);
        break;
    case R_DMACR:
        v = s->dmacr;
        break;
    case R_DMATDLR:
        v = s->dmatdlr;
        break;
    case R_DMARDLR:
        v = s->dmardlr;
        break;
    case R_IDR:
        v = 0xffffffff;
        break;
    case R_VERSION:
        v = DW_APB_SSI_VERSION;
        break;
    case R_DR ... R_DR_END:
        if (fifo32_is_empty(&s->rx)) {
            s->risr_latched |= INT_RXUI;
        } else {
            v = fifo32_pop(&s->rx);
            dw_ssi_receive_pending(s);
        }
        break;
    case R_RX_SAMPLE_DLY:
        v = s->rx_sample_dly;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: read at 0x%" HWADDR_PRIx "\n", __func__, addr);
        break;
    }
    dw_ssi_update_irq(s);
    return v;
}

static void dw_ssi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    DWApbSSIState *s = opaque;
    uint32_t v = value;

    switch (addr) {
    case R_CTRLR0:
        if (!s->ssienr) {
            s->ctrlr0 = v & CTRLR0_WRITABLE;
        }
        break;
    case R_CTRLR1:
        if (!s->ssienr) {
            s->ctrlr1 = v & 0xffff;
        }
        break;
    case R_SSIENR:
        s->ssienr = v & 1;
        if (!s->ssienr) {
            dw_ssi_flush(s);
        }
        break;
    case R_MWCR:
        s->mwcr = v & 7;
        break;
    case R_SER:
        s->ser = v & ((1u << DW_APB_SSI_NUM_CS) - 1);
        dw_ssi_run(s);
        break;
    case R_BAUDR:
        if (!s->ssienr) {
            s->baudr = v & 0xfffe;
        }
        break;
    case R_TXFTLR:
        /* A threshold beyond the FIFO is not taken: that is how drivers find its depth */
        if (v < DW_APB_SSI_FIFO_DEPTH) {
            s->txftlr = v;
        }
        break;
    case R_RXFTLR:
        if (v < DW_APB_SSI_FIFO_DEPTH) {
            s->rxftlr = v;
        }
        break;
    case R_IMR:
        s->imr = v & INT_MASK;
        break;
    case R_DMACR:
        s->dmacr = v & 3;
        break;
    case R_DMATDLR:
        s->dmatdlr = v;
        break;
    case R_DMARDLR:
        s->dmardlr = v;
        break;
    case R_DR ... R_DR_END:
        if (!s->ssienr) {
            break;
        }
        if (fifo32_is_full(&s->tx)) {
            s->risr_latched |= INT_TXOI;
        } else {
            fifo32_push(&s->tx, v);
        }
        dw_ssi_run(s);
        break;
    case R_RX_SAMPLE_DLY:
        s->rx_sample_dly = v & 0xff;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: write 0x%x at 0x%" HWADDR_PRIx "\n", __func__, v, addr);
        break;
    }
    dw_ssi_update_irq(s);
}

static const MemoryRegionOps dw_ssi_ops = {
    .read = dw_ssi_read,
    .write = dw_ssi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void dw_ssi_reset(DeviceState *dev)
{
    DWApbSSIState *s = DW_APB_SSI(dev);

    s->ctrlr0 = 7 << 16; /* 8-bit frames */
    s->ctrlr1 = 0;
    s->ssienr = 0;
    s->mwcr = 0;
    s->ser = 0;
    s->baudr = 0;
    s->txftlr = 0;
    s->rxftlr = 0;
    s->imr = INT_MASK;
    s->risr_latched = 0;
    s->dmacr = 0;
    s->dmatdlr = 0;
    s->dmardlr = 0;
    s->rx_sample_dly = 0;
    dw_ssi_flush(s);
    dw_ssi_select(s, false);
    dw_ssi_update_irq(s);
}

static void dw_ssi_realize(DeviceState *dev, Error **errp)
{
    DWApbSSIState *s = DW_APB_SSI(dev);

    s->bus = ssi_create_bus(dev, s->bus_name ? s->bus_name : "ssi");
    fifo32_create(&s->tx, DW_APB_SSI_FIFO_DEPTH);
    fifo32_create(&s->rx, DW_APB_SSI_FIFO_DEPTH);
}

static void dw_ssi_init(Object *obj)
{
    DWApbSSIState *s = DW_APB_SSI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &dw_ssi_ops, s, TYPE_DW_APB_SSI, 0x100);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(obj), s->cs, "cs", DW_APB_SSI_NUM_CS);
}

static const VMStateDescription vmstate_dw_ssi = {
    .name = TYPE_DW_APB_SSI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrlr0, DWApbSSIState),
        VMSTATE_UINT32(ctrlr1, DWApbSSIState),
        VMSTATE_UINT32(ssienr, DWApbSSIState),
        VMSTATE_UINT32(mwcr, DWApbSSIState),
        VMSTATE_UINT32(ser, DWApbSSIState),
        VMSTATE_UINT32(baudr, DWApbSSIState),
        VMSTATE_UINT32(txftlr, DWApbSSIState),
        VMSTATE_UINT32(rxftlr, DWApbSSIState),
        VMSTATE_UINT32(imr, DWApbSSIState),
        VMSTATE_UINT32(risr_latched, DWApbSSIState),
        VMSTATE_UINT32(dmacr, DWApbSSIState),
        VMSTATE_UINT32(dmatdlr, DWApbSSIState),
        VMSTATE_UINT32(dmardlr, DWApbSSIState),
        VMSTATE_UINT32(rx_sample_dly, DWApbSSIState),
        VMSTATE_UINT32(rx_pending, DWApbSSIState),
        VMSTATE_FIFO32(tx, DWApbSSIState),
        VMSTATE_FIFO32(rx, DWApbSSIState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property dw_ssi_props[] = {
    DEFINE_PROP_STRING("bus-name", DWApbSSIState, bus_name),
};

static void dw_ssi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = dw_ssi_realize;
    device_class_set_legacy_reset(dc, dw_ssi_reset);
    dc->vmsd = &vmstate_dw_ssi;
    dc->desc = "Synopsys DesignWare APB SSI";
    device_class_set_props(dc, dw_ssi_props);
}

static const TypeInfo dw_ssi_type = {
    .name = TYPE_DW_APB_SSI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(DWApbSSIState),
    .instance_init = dw_ssi_init,
    .class_init = dw_ssi_class_init,
};

static void dw_ssi_register(void)
{
    type_register_static(&dw_ssi_type);
}

type_init(dw_ssi_register)
