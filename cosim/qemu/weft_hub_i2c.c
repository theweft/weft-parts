/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * weft-hub-i2c: an I2C target that forwards every bus event to weft-parts' event scheduler (the
 * hub, weft-design docs/23 §9), where the board's chip models live. One instance per address the
 * board's chips answer on; all of them share one connection to the hub:
 *
 *   -device weft-hub-i2c,bus=rp1.i2c1,address=0x48,sda=/SDA,port=7600
 *
 * The connection is weft_hub.c's. QEMU's I2C slave
 * interface hands over one byte at a time, so each event is one request on an open transfer:
 * `w +` or `r0 +` at a start, `W<byte> +` per byte written, `R1 +` per byte read, and the stop at
 * the end. A NACK from the hub (an absent chip, an EEPROM in its write cycle) reaches the
 * controller. The bus time stays on the hub's clock: QEMU's controllers finish at once.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"
#include "weft_hub.h"

#define TYPE_WEFT_HUB_I2C "weft-hub-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(WeftHubI2C, WEFT_HUB_I2C)

struct WeftHubI2C {
    I2CSlave parent_obj;
    char *host;
    uint32_t port;
    char *bus;
    char *name;
};

/*
 * One I2C request on the open transfer: returns true for "ok", false for "nack" or a failure.
 * The read byte, if any, goes to *byte.
 */
static bool hub_i2c(WeftHubI2C *s, const char *ops, uint8_t *byte)
{
    char request[128];
    char reply[256];
    char *end;
    uint64_t at;

    snprintf(request, sizeof(request), "i2c %" PRIu64 " %s 0x%x%s%s\n", weft_hub_time(), s->bus,
             I2C_SLAVE(s)->address, ops[0] ? " " : "", ops);
    if (!weft_hub_request(request, reply, sizeof(reply))) {
        return false;
    }
    if (strncmp(reply, "ok ", 3) != 0 && strncmp(reply, "nack ", 5) != 0) {
        return false;
    }
    at = strtoull(strchr(reply, ' ') + 1, &end, 10);
    weft_hub_ended(at);
    if (reply[0] == 'n') {
        return false;
    }
    if (byte && *end == ' ') {
        *byte = strtoul(end + 1, NULL, 16);
    }
    return true;
}

static int weft_hub_i2c_event(I2CSlave *i2c, enum i2c_event event)
{
    WeftHubI2C *s = WEFT_HUB_I2C(i2c);

    switch (event) {
    case I2C_START_SEND:
        return hub_i2c(s, "w +", NULL) ? 0 : 1;
    case I2C_START_RECV:
        return hub_i2c(s, "r0 +", NULL) ? 0 : 1;
    case I2C_FINISH:
        hub_i2c(s, "", NULL);
        return 0;
    case I2C_NACK:
        return 0;
    default:
        return -1;
    }
}

static int weft_hub_i2c_send(I2CSlave *i2c, uint8_t data)
{
    char ops[16];
    snprintf(ops, sizeof(ops), "W%02x +", data);
    return hub_i2c(WEFT_HUB_I2C(i2c), ops, NULL) ? 0 : 1;
}

static uint8_t weft_hub_i2c_recv(I2CSlave *i2c)
{
    uint8_t byte = 0xff;
    hub_i2c(WEFT_HUB_I2C(i2c), "R1 +", &byte);
    return byte;
}

static void weft_hub_i2c_realize(DeviceState *dev, Error **errp)
{
    WeftHubI2C *s = WEFT_HUB_I2C(dev);
    weft_hub_connect(s->host, s->port, s->name, errp);
}

static const Property weft_hub_i2c_props[] = {
    DEFINE_PROP_STRING("host", WeftHubI2C, host),
    DEFINE_PROP_UINT32("port", WeftHubI2C, port, 7600),
    DEFINE_PROP_STRING("sda", WeftHubI2C, bus),
    DEFINE_PROP_STRING("name", WeftHubI2C, name),
};

static void weft_hub_i2c_init(Object *obj)
{
    WeftHubI2C *s = WEFT_HUB_I2C(obj);
    s->host = g_strdup("127.0.0.1");
    s->bus = g_strdup("SDA");
    s->name = g_strdup("qemu");
}

static void weft_hub_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    dc->realize = weft_hub_i2c_realize;
    dc->desc = "I2C target forwarding to the weft hub";
    k->event = weft_hub_i2c_event;
    k->send = weft_hub_i2c_send;
    k->recv = weft_hub_i2c_recv;
    device_class_set_props(dc, weft_hub_i2c_props);
}

static const TypeInfo weft_hub_i2c_type = {
    .name = TYPE_WEFT_HUB_I2C,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(WeftHubI2C),
    .instance_init = weft_hub_i2c_init,
    .class_init = weft_hub_i2c_class_init,
};

static void weft_hub_i2c_register(void)
{
    type_register_static(&weft_hub_i2c_type);
}

type_init(weft_hub_i2c_register)
