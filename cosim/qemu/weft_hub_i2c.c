/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * weft-hub-i2c: an I2C target that forwards every bus event to weft-parts' event scheduler (the
 * hub, weft-design docs/23 §9), where the board's chip models live. One instance per address the
 * board's chips answer on; all of them share one connection to the hub:
 *
 *   -device weft-hub-i2c,bus=i2c-bus.1,address=0x48,port=7600
 *
 * Every request carries the virtual clock (QEMU_CLOCK_VIRTUAL, deterministic with -icount), and
 * the vCPU waits for the reply, so the guest never runs while the hub answers. QEMU's I2C slave
 * interface hands over one byte at a time, so each event is one request on an open transfer:
 * `w +` or `r0 +` at a start, `W<byte> +` per byte written, `R1 +` per byte read, and the stop at
 * the end. A NACK from the hub (an absent chip, an EEPROM in its write cycle) reaches the
 * controller. The bus time stays on the hub's clock: QEMU's controllers finish at once.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qemu/notify.h"
#include "qemu/timer.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "system/system.h"
#include "qom/object.h"

#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

#define TYPE_WEFT_HUB_I2C "weft-hub-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(WeftHubI2C, WEFT_HUB_I2C)

struct WeftHubI2C {
    I2CSlave parent_obj;
    char *host;
    uint32_t port;
    char *bus;
    char *name;
};

/* The one connection to the hub. */
static struct {
    int fd;
    bool closed;
    /* Never send a time before the end of the last transfer. */
    uint64_t last;
    Notifier exit;
} hub = { .fd = -1 };

static void hub_write(const char *line)
{
    size_t len = strlen(line);
    while (len > 0) {
        ssize_t n = write(hub.fd, line, len);
        if (n <= 0) {
            error_report("weft hub: write failed");
            hub.closed = true;
            return;
        }
        line += n;
        len -= n;
    }
}

/* Reads one line into buf (without the newline); false when the hub closed. */
static bool hub_read_line(char *buf, size_t size)
{
    size_t len = 0;
    for (;;) {
        char c;
        ssize_t n = read(hub.fd, &c, 1);
        if (n <= 0) {
            return false;
        }
        if (c == '\n') {
            buf[len] = '\0';
            return true;
        }
        if (len + 1 < size) {
            buf[len++] = c;
        }
    }
}

/* Sends a request and returns its reply in buf; event lines before it are skipped. */
static bool hub_request(const char *request, char *buf, size_t size)
{
    if (hub.closed) {
        return false;
    }
    hub_write(request);
    for (;;) {
        if (!hub_read_line(buf, size)) {
            error_report("weft hub closed the connection");
            hub.closed = true;
            return false;
        }
        if (strncmp(buf, "event ", 6) == 0) {
            continue;
        }
        if (strncmp(buf, "err ", 4) == 0) {
            error_report("weft hub: %s (request: %s)", buf, request);
        }
        return true;
    }
}

static uint64_t hub_time(void)
{
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (now > hub.last) {
        hub.last = now;
    }
    return hub.last;
}

static void hub_bye(Notifier *n, void *data)
{
    char reply[256];
    char request[64];
    if (hub.fd < 0 || hub.closed) {
        return;
    }
    snprintf(request, sizeof(request), "bye %" PRIu64 "\n", hub_time());
    hub_request(request, reply, sizeof(reply));
    close(hub.fd);
    hub.closed = true;
}

static bool hub_connect(const char *host, uint32_t port, const char *name, Error **errp)
{
    struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res;
    char service[16];
    char request[128];
    char reply[256];
    int one = 1;

    if (hub.fd >= 0) {
        return true;
    }
    snprintf(service, sizeof(service), "%" PRIu32, port);
    if (getaddrinfo(host, service, &hints, &res) != 0) {
        error_setg(errp, "weft hub: cannot resolve %s", host);
        return false;
    }
    hub.fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (hub.fd < 0 || connect(hub.fd, res->ai_addr, res->ai_addrlen) != 0) {
        freeaddrinfo(res);
        error_setg_errno(errp, errno, "weft hub: cannot connect to %s:%" PRIu32, host, port);
        return false;
    }
    freeaddrinfo(res);
    setsockopt(hub.fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    snprintf(request, sizeof(request), "hello 1 %s\n", name);
    if (!hub_request(request, reply, sizeof(reply)) || strncmp(reply, "hello 1 ", 8) != 0) {
        error_setg(errp, "weft hub refused the connection: %s", reply);
        return false;
    }
    hub.last = strtoull(reply + 8, NULL, 10);
    hub.exit.notify = hub_bye;
    qemu_add_exit_notifier(&hub.exit);
    return true;
}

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

    snprintf(request, sizeof(request), "i2c %" PRIu64 " %s 0x%x%s%s\n", hub_time(), s->bus,
             I2C_SLAVE(s)->address, ops[0] ? " " : "", ops);
    if (!hub_request(request, reply, sizeof(reply))) {
        return false;
    }
    if (strncmp(reply, "ok ", 3) != 0 && strncmp(reply, "nack ", 5) != 0) {
        return false;
    }
    at = strtoull(strchr(reply, ' ') + 1, &end, 10);
    if (at > hub.last) {
        hub.last = at;
    }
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
    hub_connect(s->host, s->port, s->name, errp);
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
