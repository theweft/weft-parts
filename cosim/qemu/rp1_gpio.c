/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * RP1's GPIO: IO_BANK (0xd0000), SYS_RIO (0xe0000) and PADS (0xf0000) of the peripheral window,
 * after the RP1 peripherals datasheet's register lists as the Raspberry Pi kernel's
 * pinctrl-rp1.c uses them. Three banks: GPIO 0 to 27 (the 40-pin header), 28 to 33, 34 to 53,
 * at 0x4000 apart in each block, each with its atomic aliases: +0x1000 XOR, +0x2000 SET,
 * +0x3000 CLR.
 *
 * Per pin, IO_BANK holds STATUS (+8n) and CTRL (+8n+4): FUNCSEL (4:0, 5 is SYS_RIO, 0x1f none),
 * OUTOVER (13:12), OEOVER (15:14), INOVER (17:16), the event enables IRQEN (27:20: falling,
 * rising, low, high, then the same filtered), IRQRESET (28, clears latched edges, reads 0) and
 * IRQOVER (31:30). PCIE_INTE (0x11c) selects the pins whose events raise the bank's interrupt;
 * PCIE_INTS (0x124) shows them. SYS_RIO has OUT (0x0), OE (0x4) and IN (0x8). PADS has one word
 * per pin at +4 (slew, Schmitt, pull 3:2, drive 5:4, input enable 6, output disable 7).
 *
 * The pins connect to the board as qdev GPIOs (rp1.h): each pin's drive goes out, the board's
 * level comes in. Only the GPIO function (SYS_RIO) drives pins: the I2C and SPI controllers reach
 * their targets on QEMU buses instead of through the pins, so their functions leave the pins
 * undriven. The input filter is not modelled (filtered events equal raw ones).
 *
 * Unverified: the reset values of CTRL (FUNCSEL none) and PADS (0x56: Schmitt, pull-down, 4 mA,
 * input enabled), and STATUS bits other than the events (OUTTOPAD 9, OETOPAD 13, INFROMPAD 17,
 * as on RP2040).
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "rp1.h"
#include "rp1_internal.h"

#define BANK_STRIDE 0x4000
#define ALIAS_XOR 1
#define ALIAS_SET 2
#define ALIAS_CLR 3

#define CTRL_FUNCSEL(v) ((v) & 0x1f)
#define CTRL_OUTOVER(v) (((v) >> 12) & 3)
#define CTRL_OEOVER(v) (((v) >> 14) & 3)
#define CTRL_INOVER(v) (((v) >> 16) & 3)
#define CTRL_IRQEN_MASK 0x0ff00000
#define CTRL_IRQRESET (1u << 28)
#define CTRL_IRQOVER(v) (((v) >> 30) & 3)
#define FUNCSEL_RIO 5
#define FUNCSEL_NONE 0x1f

#define STATUS_OUTTOPAD (1u << 9)
#define STATUS_OETOPAD (1u << 13)
#define STATUS_INFROMPAD (1u << 17)
#define EV_FALLING 0
#define EV_RISING 1
#define EV_LOW 2
#define EV_HIGH 3
#define EVENTS_RAW 20
#define EVENTS_FILTERED 24

#define REG_INTE 0x11c
#define REG_INTS 0x124

#define RIO_OUT 0x0
#define RIO_OE 0x4
#define RIO_IN 0x8
#define RIO_SYNC_IN 0xc

#define PAD_PULL(v) (((v) >> 2) & 3)
#define PAD_PULL_DOWN 1
#define PAD_PULL_UP 2
#define PAD_IN_ENABLE (1u << 6)
#define PAD_OUT_DISABLE (1u << 7)
#define PAD_RESET 0x56

static const struct {
    int first, count;
} banks[RP1_NUM_BANKS] = {
    { 0, 28 },
    { 28, 6 },
    { 34, 20 },
};

static int pin_bank(int pin)
{
    return pin < 28 ? 0 : pin < 34 ? 1 : 2;
}

static uint32_t alias_apply(int alias, uint32_t old, uint32_t v)
{
    switch (alias) {
    case ALIAS_XOR:
        return old ^ v;
    case ALIAS_SET:
        return old | v;
    case ALIAS_CLR:
        return old & ~v;
    default:
        return v;
    }
}

static uint32_t *pin_ctrl(RP1GPIO *g, int pin)
{
    int b = pin_bank(pin);
    return &g->io[b][((pin - banks[b].first) * 8 + 4) / 4];
}

static uint32_t *pin_pad(RP1GPIO *g, int pin)
{
    int b = pin_bank(pin);
    return &g->pads[b][1 + pin - banks[b].first];
}

/* The pin's output and output enable after the overrides */
static void pin_output(RP1GPIO *g, int pin, bool *out, bool *oe)
{
    uint32_t ctrl = *pin_ctrl(g, pin);
    int b = pin_bank(pin);
    uint32_t bit = 1u << (pin - banks[b].first);
    bool rio = CTRL_FUNCSEL(ctrl) == FUNCSEL_RIO;
    bool peri_out = rio && (g->rio_out[b] & bit);
    bool peri_oe = rio && (g->rio_oe[b] & bit);

    switch (CTRL_OUTOVER(ctrl)) {
    case 0:
        *out = peri_out;
        break;
    case 1:
        *out = !peri_out;
        break;
    case 2:
        *out = false;
        break;
    default:
        *out = true;
        break;
    }
    switch (CTRL_OEOVER(ctrl)) {
    case 0:
        *oe = peri_oe;
        break;
    case 1:
        *oe = !peri_oe;
        break;
    case 2:
        *oe = false;
        break;
    default:
        *oe = true;
        break;
    }
    if (*pin_pad(g, pin) & PAD_OUT_DISABLE) {
        *oe = false;
    }
}

/* The level the pin's input sees, after the pad and INOVER */
static bool pin_input(RP1GPIO *g, int pin)
{
    uint32_t pad = *pin_pad(g, pin);
    bool level;

    switch (g->board[pin]) {
    case 0:
        level = false;
        break;
    case 1:
        level = true;
        break;
    default:
        /* Nobody drives the net: the pad's pull, else what it was */
        level = PAD_PULL(pad) == PAD_PULL_UP ? true :
                PAD_PULL(pad) == PAD_PULL_DOWN ? false : g->level[pin];
        break;
    }
    if (!(pad & PAD_IN_ENABLE)) {
        level = false;
    }
    switch (CTRL_INOVER(*pin_ctrl(g, pin))) {
    case 1:
        return !level;
    case 2:
        return false;
    case 3:
        return true;
    default:
        return level;
    }
}

static uint32_t pin_events(RP1GPIO *g, int pin)
{
    uint32_t ev = g->edges[pin] | (1u << (g->level[pin] ? EV_HIGH : EV_LOW));
    return (ev << EVENTS_RAW) | (ev << EVENTS_FILTERED);
}

static bool pin_irq(RP1GPIO *g, int pin)
{
    uint32_t ctrl = *pin_ctrl(g, pin);
    bool irq = (pin_events(g, pin) & ctrl & CTRL_IRQEN_MASK) != 0;

    switch (CTRL_IRQOVER(ctrl)) {
    case 1:
        return !irq;
    case 2:
        return false;
    case 3:
        return true;
    default:
        return irq;
    }
}

static uint32_t bank_ints(RP1GPIO *g, int b)
{
    uint32_t ints = 0;

    for (int i = 0; i < banks[b].count; i++) {
        if (pin_irq(g, banks[b].first + i)) {
            ints |= 1u << i;
        }
    }
    return ints & g->io[b][REG_INTE / 4];
}

static void bank_update(RP1GPIO *g, int b)
{
    qemu_set_irq(g->bank_irq[b], bank_ints(g, b) != 0);
}

/* Recomputes a pin after any change: its input (latching edges) and its drive towards the board */
static void pin_update(RP1GPIO *g, int pin)
{
    bool in = pin_input(g, pin);
    bool out, oe;
    int drive;

    if (in != g->level[pin]) {
        g->edges[pin] |= 1u << (in ? EV_RISING : EV_FALLING);
        g->level[pin] = in;
    }
    pin_output(g, pin, &out, &oe);
    drive = oe ? out : RP1_PIN_RELEASED;
    if (drive != g->drive[pin]) {
        g->drive[pin] = drive;
        qemu_set_irq(g->drive_out[pin], drive);
    }
    bank_update(g, pin_bank(pin));
}

static void bank_pins_update(RP1GPIO *g, int b)
{
    for (int i = 0; i < banks[b].count; i++) {
        pin_update(g, banks[b].first + i);
    }
}

void rp1_gpio_board_level(RP1GPIO *g, int pin, int level)
{
    g->board[pin] = level;
    pin_update(g, pin);
}

static uint64_t io_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIO *g = opaque;
    int b = addr / BANK_STRIDE;
    hwaddr reg = addr & 0xfff;
    int count = banks[b].count;

    if (reg < count * 8u) {
        int pin = banks[b].first + reg / 8;
        if (reg % 8 == 4) {
            return *pin_ctrl(g, pin);
        } else {
            bool out, oe;
            uint32_t status = pin_events(g, pin);
            pin_output(g, pin, &out, &oe);
            status |= out ? STATUS_OUTTOPAD : 0;
            status |= oe ? STATUS_OETOPAD : 0;
            status |= g->level[pin] ? STATUS_INFROMPAD : 0;
            return status;
        }
    }
    if (reg == REG_INTS) {
        return bank_ints(g, b);
    }
    return g->io[b][reg / 4];
}

static void io_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    RP1GPIO *g = opaque;
    int b = addr / BANK_STRIDE;
    int alias = (addr >> 12) & 3;
    hwaddr reg = addr & 0xfff;
    uint32_t *r = &g->io[b][reg / 4];
    uint32_t v = alias_apply(alias, *r, value);

    if (reg < banks[b].count * 8u) {
        int pin = banks[b].first + reg / 8;
        if (reg % 8 != 4) {
            return; /* STATUS is read-only */
        }
        if (alias != ALIAS_CLR && (value & CTRL_IRQRESET)) {
            g->edges[pin] = 0;
        }
        *r = v & ~CTRL_IRQRESET;
        pin_update(g, pin);
        return;
    }
    if (reg == REG_INTS) {
        return;
    }
    *r = v;
    bank_update(g, b);
}

static const MemoryRegionOps io_ops = {
    .read = io_read,
    .write = io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t rio_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIO *g = opaque;
    int b = addr / BANK_STRIDE;
    uint32_t in = 0;

    switch (addr & 0xfff) {
    case RIO_OUT:
        return g->rio_out[b];
    case RIO_OE:
        return g->rio_oe[b];
    case RIO_IN:
    case RIO_SYNC_IN:
        for (int i = 0; i < banks[b].count; i++) {
            in |= g->level[banks[b].first + i] ? 1u << i : 0;
        }
        return in;
    default:
        return 0;
    }
}

static void rio_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    RP1GPIO *g = opaque;
    int b = addr / BANK_STRIDE;
    int alias = (addr >> 12) & 3;
    uint32_t mask = (1u << banks[b].count) - 1;

    switch (addr & 0xfff) {
    case RIO_OUT:
        g->rio_out[b] = alias_apply(alias, g->rio_out[b], value) & mask;
        break;
    case RIO_OE:
        g->rio_oe[b] = alias_apply(alias, g->rio_oe[b], value) & mask;
        break;
    default:
        return;
    }
    bank_pins_update(g, b);
}

static const MemoryRegionOps rio_ops = {
    .read = rio_read,
    .write = rio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t pads_read(void *opaque, hwaddr addr, unsigned size)
{
    RP1GPIO *g = opaque;
    return g->pads[addr / BANK_STRIDE][(addr & 0xfff) / 4];
}

static void pads_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    RP1GPIO *g = opaque;
    int b = addr / BANK_STRIDE;
    uint32_t *r = &g->pads[b][(addr & 0xfff) / 4];

    *r = alias_apply((addr >> 12) & 3, *r, value);
    bank_pins_update(g, b);
}

static const MemoryRegionOps pads_ops = {
    .read = pads_read,
    .write = pads_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void board_in(void *opaque, int pin, int level)
{
    rp1_gpio_board_level(opaque, pin, level);
}

void rp1_gpio_init(RP1State *s)
{
    RP1GPIO *g = &s->gpio;
    Object *obj = OBJECT(s);

    memory_region_init_io(&g->io_mr, obj, &io_ops, g, "rp1.io_bank", 0xc000);
    memory_region_init_io(&g->rio_mr, obj, &rio_ops, g, "rp1.sys_rio", 0xc000);
    memory_region_init_io(&g->pads_mr, obj, &pads_ops, g, "rp1.pads", 0xc000);
    qdev_init_gpio_out_named(DEVICE(s), g->drive_out, RP1_PIN_DRIVE, RP1_NUM_GPIOS);
    qdev_init_gpio_in_named_with_opaque(DEVICE(s), board_in, g, RP1_PIN_IN, RP1_NUM_GPIOS);
    for (int i = 0; i < RP1_NUM_GPIOS; i++) {
        g->board[i] = RP1_PIN_FLOATING;
    }
}

void rp1_gpio_reset(RP1GPIO *g)
{
    memset(g->io, 0, sizeof(g->io));
    memset(g->pads, 0, sizeof(g->pads));
    memset(g->edges, 0, sizeof(g->edges));
    memset(g->rio_out, 0, sizeof(g->rio_out));
    memset(g->rio_oe, 0, sizeof(g->rio_oe));
    for (int pin = 0; pin < RP1_NUM_GPIOS; pin++) {
        *pin_ctrl(g, pin) = FUNCSEL_NONE;
        *pin_pad(g, pin) = PAD_RESET;
    }
    for (int pin = 0; pin < RP1_NUM_GPIOS; pin++) {
        /* The level as it is now, without an edge from the reset itself */
        g->level[pin] = pin_input(g, pin);
        pin_update(g, pin);
    }
}
