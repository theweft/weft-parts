/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * weft-hub-spi: an SPI target that forwards its frames to the weft hub (weft-design docs/23 §9),
 * where the board's chip models live. One instance per chip select:
 *
 *   -device weft-hub-spi,bus=rp1.spi0,sck=/SCK,cs-net=/CS0,cs-pin=8
 *
 * Its chip select is an RP1 pin (cs-pin, the Raspberry Pi kernel drives SPI0's chip selects as
 * GPIOs) or, without cs-pin, whatever the board connects to its SSI_GPIO_CS input; active low.
 * Each byte is one request on a held transaction (`x<byte> +`), and chip select rising releases
 * it, so the hub sees the transaction the guest's driver made. The bus time stays on the hub's
 * clock: the controller finishes at once. The connection is weft_hub.c's.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/ssi/ssi.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"
#include "weft_hub.h"
#include "rp1.h"

#define TYPE_WEFT_HUB_SPI "weft-hub-spi"
OBJECT_DECLARE_SIMPLE_TYPE(WeftHubSPI, WEFT_HUB_SPI)

struct WeftHubSPI {
    SSIPeripheral parent_obj;
    char *host;
    uint32_t port;
    char *name;
    char *sck;
    char *cs;
    int32_t cs_pin;
    /* A transaction is held on the hub */
    bool open;
};

static void hub_spi(WeftHubSPI *s, const char *ops, uint8_t *byte)
{
    char request[160];
    char reply[256];
    char *end;
    uint64_t at;

    snprintf(request, sizeof(request), "spi %" PRIu64 " %s %s%s%s\n", weft_hub_time(), s->sck,
             s->cs, ops[0] ? " " : "", ops);
    if (!weft_hub_request(request, reply, sizeof(reply)) || strncmp(reply, "ok ", 3) != 0) {
        return;
    }
    at = strtoull(reply + 3, &end, 10);
    weft_hub_ended(at);
    if (byte && *end == ' ') {
        *byte = strtoul(end + 1, NULL, 16);
    }
}

static uint32_t weft_hub_spi_transfer(SSIPeripheral *dev, uint32_t val)
{
    WeftHubSPI *s = WEFT_HUB_SPI(dev);
    char ops[16];
    uint8_t miso = 0xff;

    snprintf(ops, sizeof(ops), "x%02x +", val & 0xff);
    hub_spi(s, ops, &miso);
    s->open = true;
    return miso;
}

/* The chip select's level (QEMU's SSI core passes the line, not "selected"): high releases */
static int weft_hub_spi_set_cs(SSIPeripheral *dev, bool high)
{
    WeftHubSPI *s = WEFT_HUB_SPI(dev);

    if (high && s->open) {
        hub_spi(s, "", NULL);
        s->open = false;
    }
    return 0;
}

static void weft_hub_spi_realize(SSIPeripheral *dev, Error **errp)
{
    WeftHubSPI *s = WEFT_HUB_SPI(dev);
    Object *rp1;

    if (!s->sck || !s->cs) {
        error_setg(errp, "weft-hub-spi needs sck and cs-net (the nets)");
        return;
    }
    if (!weft_hub_connect(s->host, s->port, s->name, errp)) {
        return;
    }
    if (s->cs_pin >= 0) {
        rp1 = object_resolve_path_type("", TYPE_RP1, NULL);
        if (!rp1 || s->cs_pin >= RP1_NUM_GPIOS) {
            error_setg(errp, "weft-hub-spi: cs-pin needs one rp1 and a pin below %d",
                       RP1_NUM_GPIOS);
            return;
        }
        qdev_connect_gpio_out_named(DEVICE(rp1), RP1_PIN_DRIVE, s->cs_pin,
                                    qdev_get_gpio_in_named(DEVICE(dev), SSI_GPIO_CS, 0));
    }
}

static const Property weft_hub_spi_props[] = {
    DEFINE_PROP_STRING("host", WeftHubSPI, host),
    DEFINE_PROP_UINT32("port", WeftHubSPI, port, 7600),
    DEFINE_PROP_STRING("name", WeftHubSPI, name),
    DEFINE_PROP_STRING("sck", WeftHubSPI, sck),
    DEFINE_PROP_STRING("cs-net", WeftHubSPI, cs),
    DEFINE_PROP_INT32("cs-pin", WeftHubSPI, cs_pin, -1),
};

static void weft_hub_spi_init(Object *obj)
{
    WeftHubSPI *s = WEFT_HUB_SPI(obj);
    s->host = g_strdup("127.0.0.1");
    s->name = g_strdup("qemu");
}

static void weft_hub_spi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SSIPeripheralClass *k = SSI_PERIPHERAL_CLASS(klass);

    k->realize = weft_hub_spi_realize;
    k->transfer = weft_hub_spi_transfer;
    k->set_cs = weft_hub_spi_set_cs;
    k->cs_polarity = SSI_CS_LOW;
    dc->desc = "SPI target forwarding to the weft hub";
    device_class_set_props(dc, weft_hub_spi_props);
}

static const TypeInfo weft_hub_spi_type = {
    .name = TYPE_WEFT_HUB_SPI,
    .parent = TYPE_SSI_PERIPHERAL,
    .instance_size = sizeof(WeftHubSPI),
    .instance_init = weft_hub_spi_init,
    .class_init = weft_hub_spi_class_init,
};

static void weft_hub_spi_register(void)
{
    type_register_static(&weft_hub_spi_type);
}

type_init(weft_hub_spi_register)
