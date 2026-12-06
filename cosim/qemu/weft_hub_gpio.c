/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * weft-hub-gpio: connects RP1 pins to nets of the board on the weft hub (weft-design docs/23 §9):
 *
 *   -device weft-hub-gpio,pins=4=/ALERT;17=/EEPROM_WP,port=7600
 *
 * A pin's drive (high, low, released) is driven on its net; the net's state comes back as the
 * pin's input, at the time it changes: the net is watched, and while anything is watched the
 * connection (weft_hub.c) syncs at every time the hub names as the next change. A floating net
 * leaves the pad's pull to decide; contention reads low. Needs one rp1 device, created before it.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"
#include "weft_hub.h"
#include "rp1.h"

#define TYPE_WEFT_HUB_GPIO "weft-hub-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(WeftHubGPIO, WEFT_HUB_GPIO)

typedef struct WeftHubPin {
    struct WeftHubGPIO *dev;
    int pin;
    char *net;
    qemu_irq to_rp1;
} WeftHubPin;

struct WeftHubGPIO {
    DeviceState parent_obj;
    char *host;
    uint32_t port;
    char *name;
    char *pins;
    WeftHubPin *map;
    int count;
};

static void weft_hub_gpio_drive(void *opaque, int n, int level)
{
    WeftHubGPIO *s = opaque;
    WeftHubPin *p = &s->map[n];

    weft_hub_drive(p->net, level == RP1_PIN_RELEASED ? "released" : level ? "high" : "low");
}

static void weft_hub_gpio_changed(void *opaque, const char *state, uint64_t at)
{
    WeftHubPin *p = opaque;
    int level;

    if (strcmp(state, "high") == 0) {
        level = 1;
    } else if (strcmp(state, "floating") == 0) {
        level = RP1_PIN_FLOATING;
    } else {
        level = 0;
    }
    qemu_set_irq(p->to_rp1, level);
}

static void weft_hub_gpio_realize(DeviceState *dev, Error **errp)
{
    WeftHubGPIO *s = WEFT_HUB_GPIO(dev);
    g_auto(GStrv) entries = NULL;
    Object *rp1;

    if (!s->pins) {
        error_setg(errp, "weft-hub-gpio needs pins (pin=net;...)");
        return;
    }
    rp1 = object_resolve_path_type("", TYPE_RP1, NULL);
    if (!rp1) {
        error_setg(errp, "weft-hub-gpio needs one rp1 device, created before it");
        return;
    }
    if (!weft_hub_connect(s->host, s->port, s->name, errp)) {
        return;
    }
    entries = g_strsplit(s->pins, ";", -1);
    s->count = g_strv_length(entries);
    s->map = g_new0(WeftHubPin, s->count);
    qdev_init_gpio_in(dev, weft_hub_gpio_drive, s->count);
    for (int i = 0; i < s->count; i++) {
        WeftHubPin *p = &s->map[i];
        char *eq = strchr(entries[i], '=');

        p->dev = s;
        p->pin = eq ? atoi(entries[i]) : -1;
        if (!eq || p->pin < 0 || p->pin >= RP1_NUM_GPIOS || !eq[1]) {
            error_setg(errp, "weft-hub-gpio: bad pin entry '%s' (want pin=net)", entries[i]);
            return;
        }
        p->net = g_strdup(eq + 1);
        p->to_rp1 = qdev_get_gpio_in_named(DEVICE(rp1), RP1_PIN_IN, p->pin);
        qdev_connect_gpio_out_named(DEVICE(rp1), RP1_PIN_DRIVE, p->pin,
                                    qdev_get_gpio_in(dev, i));
        if (!weft_hub_watch(p->net, weft_hub_gpio_changed, p, errp)) {
            return;
        }
    }
}

static const Property weft_hub_gpio_props[] = {
    DEFINE_PROP_STRING("host", WeftHubGPIO, host),
    DEFINE_PROP_UINT32("port", WeftHubGPIO, port, 7600),
    DEFINE_PROP_STRING("name", WeftHubGPIO, name),
    DEFINE_PROP_STRING("pins", WeftHubGPIO, pins),
};

static void weft_hub_gpio_init(Object *obj)
{
    WeftHubGPIO *s = WEFT_HUB_GPIO(obj);
    s->host = g_strdup("127.0.0.1");
    s->name = g_strdup("qemu");
}

static void weft_hub_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = weft_hub_gpio_realize;
    dc->desc = "RP1 pins on nets of the weft hub";
    device_class_set_props(dc, weft_hub_gpio_props);
}

static const TypeInfo weft_hub_gpio_type = {
    .name = TYPE_WEFT_HUB_GPIO,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(WeftHubGPIO),
    .instance_init = weft_hub_gpio_init,
    .class_init = weft_hub_gpio_class_init,
};

static void weft_hub_gpio_register(void)
{
    type_register_static(&weft_hub_gpio_type);
}

type_init(weft_hub_gpio_register)
