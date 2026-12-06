/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * RP1, the I/O controller of the Raspberry Pi 5 and Compute Module 5, as a PCIe endpoint for the
 * raspi5b machine (BCM2712, github.com/hatter6822/rpi5_machine), which puts it behind PCIe2:
 *
 *   -device rp1,bus=pcie2.0
 *
 * Written from the Raspberry Pi kernel (rpi-6.18.y: drivers/mfd/rp1.c, include/dt-bindings/
 * mfd/rp1.h, arch/arm64/boot/dts/broadcom/rp1.dtsi, drivers/clk/clk-rp1.c, drivers/pinctrl/
 * pinctrl-rp1.c) and the RP1 peripherals datasheet; not checked against silicon yet. PCI
 * function 1de4:0001, revision 2 (C0), class 0x0200. BAR0 (16 KiB) holds the MSI-X table (61
 * vectors, one per interrupt line, RP1_INT_*); BAR1 (4 MiB) is the peripheral window, which the
 * device tree maps at RP1 address 0xc0_4000_0000; BAR2 (64 KiB) is the shared SRAM right after it.
 *
 * In the peripheral window:
 *   0x000000 SYSINFO: CHIP_ID 0x20001927 (C0), PLATFORM bit 1 (ASIC)
 *   0x018000 clocks and PLLs (to 0x28038): a register file whose PLLs report lock and start with
 *            dividers that are not zero
 *   0x04c000 SPI8, 0x050000 + 0x4000 n SPI0 to SPI7: dw_apb_ssi.c, buses rp1.spi<n>
 *   0x070000 + 0x4000 n I2C0 to I2C6: QEMU's designware-i2c, buses rp1.i2c<n>
 *   0x0d0000, 0x0e0000, 0x0f0000 GPIO (IO_BANK, SYS_RIO, PADS): rp1_gpio.c
 *   0x108000 PCIE_APBS: MSIX_CFG(n) at 0x8 + 4n (ENABLE 0, TEST 1, IACK 2, IACK_EN 3), with SET
 *            (+0x800) and CLR (+0xc00) aliases; INTSTATL/H (0x108, 0x10c) show the lines
 * Everything else reads as zero and logs with -d unimp: Ethernet, USB, DMA, UARTs, PWM, audio,
 * video, PIO and the rest are not modelled.
 *
 * Interrupts: each peripheral's line n raises MSI-X vector n while MSIX_CFG(n).ENABLE is set:
 * each rising edge without IACK_EN; with IACK_EN (level) once, and again after an IACK if the
 * line is still high, which is how the kernel's rp1 driver acknowledges level interrupts.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "rp1.h"
#include "rp1_internal.h"

#define RP1_VENDOR_ID 0x1de4
#define RP1_DEVICE_ID 0x0001
#define RP1_REVISION 2
#define RP1_CHIP_ID 0x20001927
#define RP1_PLATFORM_ASIC (1 << 1)

#define RP1_SYSINFO 0x000000
#define RP1_CLOCKS 0x018000
#define RP1_CLOCKS_SIZE 0x10038
#define RP1_SPI8 0x04c000
#define RP1_SPI0 0x050000
#define RP1_I2C0 0x070000
#define RP1_IO_BANK 0x0d0000
#define RP1_SYS_RIO 0x0e0000
#define RP1_PADS 0x0f0000
#define RP1_PCIE_APBS 0x108000

#define RP1_INT_IO_BANK0 0
#define RP1_INT_I2C0 7
#define RP1_INT_SPI0 19
#define RP1_INT_SPI6 54

/*
 * The PLLs in the clocks block (PLL_SYS, PLL_AUDIO, PLL_VIDEO): control and status (CS, bit 31
 * LOCK), feedback divider (FBDIV_INT) and primary output dividers (PRIM, DIV1 18:16 and DIV2
 * 14:12)
 */
static const hwaddr rp1_pll[] = { 0x8000, 0xc000, 0x10000 };
#define PLL_CS 0x00
#define PLL_FBDIV_INT 0x08
#define PLL_PRIM 0x10
#define PLL_CS_LOCK (1u << 31)
#define PLL_CS_REFDIV_1 1
/*
 * As the firmware leaves them, roughly: 50 MHz reference times 20, divided by 5: 200 MHz.
 * Unverified; the kernel sets its own rates (rp1.dtsi's assigned-clock-rates) anyway, but must
 * not find a divider of zero first.
 */
#define PLL_FBDIV_RESET 20
#define PLL_PRIM_RESET ((5 << 16) | (1 << 12))

#define MSIX_CFG(n) (0x8 + 4 * (n))
#define MSIX_CFG_ENABLE (1 << 0)
#define MSIX_CFG_TEST (1 << 1)
#define MSIX_CFG_IACK (1 << 2)
#define MSIX_CFG_IACK_EN (1 << 3)
#define INTSTATL 0x108
#define INTSTATH 0x10c
#define APBS_SET 0x800
#define APBS_CLR 0xc00

#define RP1_MSIX_CAP 0xb0
#define RP1_PCIE_CAP 0x70

static const int rp1_spi_irq[RP1_NUM_SPI] = { 19, 20, 21, 22, 23, 24, 54, 55, 56 };

static hwaddr rp1_spi_base(int n)
{
    return n == 8 ? RP1_SPI8 : RP1_SPI0 + n * 0x4000;
}

/* --- Interrupts: lines to MSI-X vectors --- */

static bool rp1_active(RP1State *s, int n)
{
    return ((s->lines >> n) & 1) || (s->msix_cfg[n] & MSIX_CFG_TEST);
}

/* Raises vector n if it should fire now; was_active is the line before the change */
static void rp1_msix_eval(RP1State *s, int n, bool was_active)
{
    uint32_t cfg = s->msix_cfg[n];
    bool active = rp1_active(s, n);

    if (!(cfg & MSIX_CFG_ENABLE)) {
        return;
    }
    if (cfg & MSIX_CFG_IACK_EN) {
        if (active && !((s->in_flight >> n) & 1)) {
            s->in_flight |= 1ull << n;
            msix_notify(PCI_DEVICE(s), n);
        }
    } else if (active && !was_active) {
        msix_notify(PCI_DEVICE(s), n);
    }
}

static void rp1_line(void *opaque, int n, int level)
{
    RP1State *s = opaque;
    bool was = rp1_active(s, n);

    if (level) {
        s->lines |= 1ull << n;
    } else {
        s->lines &= ~(1ull << n);
    }
    rp1_msix_eval(s, n, was);
}

static uint64_t rp1_apbs_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = opaque;
    hwaddr reg = addr & 0x7ff;

    if (addr >= APBS_SET) {
        reg = addr & 0x3ff;
    }
    if (reg >= MSIX_CFG(0) && reg < MSIX_CFG(RP1_NUM_IRQS)) {
        return s->msix_cfg[(reg - MSIX_CFG(0)) / 4];
    }
    switch (reg) {
    case INTSTATL:
        return (uint32_t)s->lines;
    case INTSTATH:
        return (uint32_t)(s->lines >> 32);
    default:
        return 0;
    }
}

static void rp1_apbs_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    RP1State *s = opaque;
    hwaddr reg;
    uint32_t v = value;
    int n;
    bool was;

    reg = addr >= APBS_CLR ? addr - APBS_CLR : addr >= APBS_SET ? addr - APBS_SET : addr;
    if (reg < MSIX_CFG(0) || reg >= MSIX_CFG(RP1_NUM_IRQS)) {
        return;
    }
    n = (reg - MSIX_CFG(0)) / 4;
    was = rp1_active(s, n);
    if (addr >= APBS_CLR) {
        s->msix_cfg[n] &= ~v;
    } else if (addr >= APBS_SET) {
        s->msix_cfg[n] |= v;
    } else {
        s->msix_cfg[n] = v;
    }
    if (s->msix_cfg[n] & MSIX_CFG_IACK) {
        /* Acknowledge: a level still high fires again */
        s->msix_cfg[n] &= ~MSIX_CFG_IACK;
        s->in_flight &= ~(1ull << n);
    }
    s->msix_cfg[n] &= MSIX_CFG_ENABLE | MSIX_CFG_TEST | MSIX_CFG_IACK_EN;
    rp1_msix_eval(s, n, was);
}

static const MemoryRegionOps rp1_apbs_ops = {
    .read = rp1_apbs_read,
    .write = rp1_apbs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* --- SYSINFO and clocks --- */

static uint64_t rp1_sysinfo_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr) {
    case 0x0:
        return RP1_CHIP_ID;
    case 0x4:
        return RP1_PLATFORM_ASIC;
    default:
        return 0;
    }
}

static void rp1_sysinfo_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
}

static const MemoryRegionOps rp1_sysinfo_ops = {
    .read = rp1_sysinfo_read,
    .write = rp1_sysinfo_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t rp1_clocks_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1State *s = opaque;
    uint32_t v = s->clock_regs[addr / 4];

    for (int i = 0; i < ARRAY_SIZE(rp1_pll); i++) {
        if (addr == rp1_pll[i] + PLL_CS) {
            v |= PLL_CS_LOCK;
        }
    }
    return v;
}

static void rp1_clocks_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    RP1State *s = opaque;
    s->clock_regs[addr / 4] = value;
}

static const MemoryRegionOps rp1_clocks_ops = {
    .read = rp1_clocks_read,
    .write = rp1_clocks_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* --- The rest of the peripheral window --- */

static uint64_t rp1_unimp_read(void *opaque, hwaddr addr, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "rp1: read of unmodelled register 0x%06" HWADDR_PRIx "\n", addr);
    return 0;
}

static void rp1_unimp_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    qemu_log_mask(LOG_UNIMP, "rp1: write of 0x%" PRIx64 " to unmodelled register 0x%06"
                  HWADDR_PRIx "\n", value, addr);
}

static const MemoryRegionOps rp1_unimp_ops = {
    .read = rp1_unimp_read,
    .write = rp1_unimp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* --- The device --- */

static void rp1_realize(PCIDevice *pdev, Error **errp)
{
    RP1State *s = RP1(pdev);
    Object *obj = OBJECT(s);
    MemoryRegion *unimp = g_new(MemoryRegion, 1);
    qemu_irq *lines;

    pci_config_set_revision(pdev->config, RP1_REVISION);
    pci_set_byte(&pdev->config[PCI_INTERRUPT_PIN], 1);

    if (pci_is_express(pdev) && pcie_endpoint_cap_init(pdev, RP1_PCIE_CAP) < 0) {
        error_setg(errp, "rp1: cannot add the PCIe capability");
        return;
    }

    memory_region_init(&s->msix_bar, obj, "rp1.msix", 16 * KiB);
    if (msix_init(pdev, RP1_NUM_IRQS, &s->msix_bar, 0, 0, &s->msix_bar, 0, 0x2000,
                  RP1_MSIX_CAP, errp) < 0) {
        return;
    }
    for (int i = 0; i < RP1_NUM_IRQS; i++) {
        msix_vector_use(pdev, i);
    }
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix_bar);

    memory_region_init(&s->periph, obj, "rp1.peripherals", 4 * MiB);
    memory_region_init_io(unimp, obj, &rp1_unimp_ops, s, "rp1.unmodelled", 4 * MiB);
    memory_region_add_subregion_overlap(&s->periph, 0, unimp, -1000);
    pci_register_bar(pdev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->periph);

    if (!memory_region_init_ram(&s->sram, obj, "rp1.sram", 64 * KiB, errp)) {
        return;
    }
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->sram);

    memory_region_init_io(&s->sysinfo, obj, &rp1_sysinfo_ops, s, "rp1.sysinfo", 0x4000);
    memory_region_add_subregion(&s->periph, RP1_SYSINFO, &s->sysinfo);
    memory_region_init_io(&s->clocks, obj, &rp1_clocks_ops, s, "rp1.clocks", RP1_CLOCKS_SIZE);
    memory_region_add_subregion(&s->periph, RP1_CLOCKS, &s->clocks);
    memory_region_init_io(&s->apbs, obj, &rp1_apbs_ops, s, "rp1.pcie_apbs", 0x1000);
    memory_region_add_subregion(&s->periph, RP1_PCIE_APBS, &s->apbs);

    qdev_init_gpio_in_named(DEVICE(s), rp1_line, "line", RP1_NUM_IRQS);
    lines = g_new(qemu_irq, RP1_NUM_IRQS);
    for (int i = 0; i < RP1_NUM_IRQS; i++) {
        lines[i] = qdev_get_gpio_in_named(DEVICE(s), "line", i);
    }

    rp1_gpio_init(s);
    memory_region_add_subregion(&s->periph, RP1_IO_BANK, &s->gpio.io_mr);
    memory_region_add_subregion(&s->periph, RP1_SYS_RIO, &s->gpio.rio_mr);
    memory_region_add_subregion(&s->periph, RP1_PADS, &s->gpio.pads_mr);
    for (int b = 0; b < RP1_NUM_BANKS; b++) {
        s->gpio.bank_irq[b] = lines[RP1_INT_IO_BANK0 + b];
    }

    for (int i = 0; i < RP1_NUM_I2C; i++) {
        g_autofree char *name = g_strdup_printf("i2c%d", i);
        SysBusDevice *sbd;
        BusState *bus;

        object_initialize_child(obj, name, &s->i2c[i], TYPE_DESIGNWARE_I2C);
        sbd = SYS_BUS_DEVICE(&s->i2c[i]);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        memory_region_add_subregion(&s->periph, RP1_I2C0 + i * 0x4000,
                                    sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, lines[RP1_INT_I2C0 + i]);
        /*
         * designware-i2c names its bus "i2c-bus", like most controllers: give it a name that
         * -device bus=... finds
         */
        bus = BUS(s->i2c[i].bus);
        g_free(bus->name);
        bus->name = g_strdup_printf("rp1.i2c%d", i);
    }

    for (int i = 0; i < RP1_NUM_SPI; i++) {
        g_autofree char *name = g_strdup_printf("spi%d", i);
        g_autofree char *bus = g_strdup_printf("rp1.spi%d", i);
        SysBusDevice *sbd;

        object_initialize_child(obj, name, &s->spi[i], TYPE_DW_APB_SSI);
        qdev_prop_set_string(DEVICE(&s->spi[i]), "bus-name", bus);
        sbd = SYS_BUS_DEVICE(&s->spi[i]);
        if (!sysbus_realize(sbd, errp)) {
            return;
        }
        memory_region_add_subregion(&s->periph, rp1_spi_base(i), sysbus_mmio_get_region(sbd, 0));
        sysbus_connect_irq(sbd, 0, lines[rp1_spi_irq[i]]);
    }
    g_free(lines);
}

static void rp1_exit(PCIDevice *pdev)
{
    msix_uninit(pdev, &RP1(pdev)->msix_bar, &RP1(pdev)->msix_bar);
}

/* PERST# or a machine reset: RP1's own registers (the board's levels on its pins stay) */
static void rp1_reset(DeviceState *dev)
{
    RP1State *s = RP1(dev);

    msix_reset(PCI_DEVICE(s));
    memset(s->clock_regs, 0, sizeof(s->clock_regs));
    for (int i = 0; i < ARRAY_SIZE(rp1_pll); i++) {
        s->clock_regs[(rp1_pll[i] + PLL_CS) / 4] = PLL_CS_REFDIV_1;
        s->clock_regs[(rp1_pll[i] + PLL_FBDIV_INT) / 4] = PLL_FBDIV_RESET;
        s->clock_regs[(rp1_pll[i] + PLL_PRIM) / 4] = PLL_PRIM_RESET;
    }
    memset(s->msix_cfg, 0, sizeof(s->msix_cfg));
    s->in_flight = 0;
    rp1_gpio_reset(&s->gpio);
}

static void rp1_init(Object *obj)
{
    RP1State *s = RP1(obj);
    for (int i = 0; i < RP1_NUM_GPIOS; i++) {
        s->gpio.drive[i] = -1;
    }
}

static void rp1_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = rp1_realize;
    k->exit = rp1_exit;
    k->vendor_id = RP1_VENDOR_ID;
    k->device_id = RP1_DEVICE_ID;
    k->revision = RP1_REVISION;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    device_class_set_legacy_reset(dc, rp1_reset);
    dc->desc = "Raspberry Pi RP1 I/O controller";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo rp1_type = {
    .name = TYPE_RP1,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RP1State),
    .instance_init = rp1_init,
    .class_init = rp1_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void rp1_register(void)
{
    type_register_static(&rp1_type);
}

type_init(rp1_register)
