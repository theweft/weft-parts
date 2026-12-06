/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * The one connection from QEMU to the weft hub (see weft_hub.h), speaking the hub's external
 * initiator protocol, version 1 (weft-parts src/sim/external.rs). With WEFT_HUB_DEBUG set in
 * the environment, every request goes to stderr with the virtual clock and the hub's time.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/notify.h"
#include "qemu/timer.h"
#include "system/system.h"
#include "weft_hub.h"

#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

typedef struct WeftHubWatch {
    char *net;
    WeftHubWatchFn fn;
    void *opaque;
} WeftHubWatch;

static struct {
    int fd;
    bool closed;
    /* Never send a time before the end of the last transfer. */
    uint64_t last;
    Notifier exit;
    GPtrArray *watches;
    /* Syncs at the next change the hub names, while anything is watched. */
    QEMUTimer *timer;
    bool syncing;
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

/* "event <at> <net> <state>": to the net's watcher. */
static void hub_event(const char *line)
{
    char net[128];
    char state[32];
    uint64_t at;

    if (sscanf(line, "event %" SCNu64 " %127s %31s", &at, net, state) != 3 || !hub.watches) {
        return;
    }
    for (guint i = 0; i < hub.watches->len; i++) {
        WeftHubWatch *w = g_ptr_array_index(hub.watches, i);
        if (strcmp(w->net, net) == 0) {
            w->fn(w->opaque, state, at);
        }
    }
}

static bool hub_exchange(const char *request, char *buf, size_t size)
{
    if (hub.closed) {
        return false;
    }
    if (getenv("WEFT_HUB_DEBUG")) {
        fprintf(stderr, "virtual %" PRIu64 " last %" PRIu64 ": %s",
                (uint64_t)qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), hub.last, request);
    }
    hub_write(request);
    for (;;) {
        if (!hub_read_line(buf, size)) {
            error_report("weft hub closed the connection");
            hub.closed = true;
            return false;
        }
        if (strncmp(buf, "event ", 6) == 0) {
            hub_event(buf);
            continue;
        }
        if (strncmp(buf, "err ", 4) == 0) {
            error_report("weft hub: %s (request: %s)", buf, request);
            return false;
        }
        return true;
    }
}

uint64_t weft_hub_time(void)
{
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (now > hub.last) {
        hub.last = now;
    }
    return hub.last;
}

void weft_hub_ended(uint64_t at)
{
    if (at > hub.last) {
        hub.last = at;
    }
}

/* `sync`: lets the hub reach now, takes the changes up to now, and arms the timer at the next. */
static void hub_sync(void)
{
    char request[64];
    char reply[256];
    uint64_t t, next;
    char rest[32];

    if (hub.syncing || hub.closed) {
        return;
    }
    hub.syncing = true;
    snprintf(request, sizeof(request), "sync %" PRIu64 "\n", weft_hub_time());
    if (hub_exchange(request, reply, sizeof(reply)) &&
        sscanf(reply, "ok %" SCNu64 " %31s", &t, rest) == 2) {
        if (strcmp(rest, "-") == 0) {
            timer_del(hub.timer);
        } else {
            next = strtoull(rest, NULL, 10);
            /* With a quantum the next change can lie in the past: hear of it at once */
            timer_mod(hub.timer, MAX(next, t + 1));
        }
    }
    hub.syncing = false;
}

static void hub_timer(void *opaque)
{
    hub_sync();
}

bool weft_hub_request(const char *request, char *buf, size_t size)
{
    bool ok = hub_exchange(request, buf, size);
    const char *t = strchr(buf, ' ');

    /* Every reply's first value is its time ("ok <t>", "nack <t>"): the end of a transfer */
    if (ok && t) {
        weft_hub_ended(strtoull(t + 1, NULL, 10));
    }
    /* The request can have started something (a conversion): the next change may be sooner */
    if (hub.watches && hub.watches->len > 0) {
        hub_sync();
    }
    return ok;
}

static void hub_bye(Notifier *n, void *data)
{
    char reply[256];
    char request[64];
    if (hub.fd < 0 || hub.closed) {
        return;
    }
    if (hub.timer) {
        timer_del(hub.timer);
    }
    snprintf(request, sizeof(request), "bye %" PRIu64 "\n", weft_hub_time());
    hub_exchange(request, reply, sizeof(reply));
    close(hub.fd);
    hub.closed = true;
}

bool weft_hub_connect(const char *host, uint32_t port, const char *name, Error **errp)
{
    struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res;
    char service[16];
    char request[128];
    char reply[256];
    int one = 1;

    if (hub.fd >= 0) {
        return !hub.closed;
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
    if (!hub_exchange(request, reply, sizeof(reply)) || strncmp(reply, "hello 1 ", 8) != 0) {
        error_setg(errp, "weft hub refused the connection: %s", reply);
        return false;
    }
    hub.last = strtoull(reply + 8, NULL, 10);
    hub.exit.notify = hub_bye;
    qemu_add_exit_notifier(&hub.exit);
    hub.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, hub_timer, NULL);
    return true;
}

bool weft_hub_watch(const char *net, WeftHubWatchFn fn, void *opaque, Error **errp)
{
    char request[192];
    char reply[256];
    char full[128];
    char state[32];
    uint64_t t;
    WeftHubWatch *w;

    snprintf(request, sizeof(request), "watch %" PRIu64 " %s\n", weft_hub_time(), net);
    if (!hub_exchange(request, reply, sizeof(reply)) ||
        sscanf(reply, "ok %" SCNu64 " %127s %31s", &t, full, state) != 3) {
        error_setg(errp, "weft hub: cannot watch %s: %s", net, reply);
        return false;
    }
    w = g_new0(WeftHubWatch, 1);
    w->net = g_strdup(full);
    w->fn = fn;
    w->opaque = opaque;
    if (!hub.watches) {
        hub.watches = g_ptr_array_new();
    }
    g_ptr_array_add(hub.watches, w);
    fn(opaque, state, t);
    hub_sync();
    return true;
}

void weft_hub_drive(const char *net, const char *state)
{
    char request[192];
    char reply[256];

    snprintf(request, sizeof(request), "drive %" PRIu64 " %s %s\n", weft_hub_time(), net, state);
    weft_hub_request(request, reply, sizeof(reply));
}
