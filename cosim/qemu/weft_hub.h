/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 *
 * The one connection from QEMU to weft-parts' event scheduler (the hub, weft-design docs/23 §9),
 * shared by weft-hub-i2c, weft-hub-spi and weft-hub-gpio. Requests carry the virtual clock
 * (QEMU_CLOCK_VIRTUAL, deterministic with -icount) and block the vCPU until the reply, so the
 * guest never runs while the hub answers.
 */

#ifndef WEFT_HUB_H
#define WEFT_HUB_H

#include "qapi/error.h"

/* A watched net changed: its full name, its state (high, low, floating, contention), when. */
typedef void (*WeftHubWatchFn)(void *opaque, const char *state, uint64_t at);

/* Connects once (later calls with the connection open just return true). */
bool weft_hub_connect(const char *host, uint32_t port, const char *name, Error **errp);

/*
 * Sends a request (one line, with its newline) and returns the reply in buf. Event lines before it
 * go to the watchers. False when the hub is gone or the reply is an error.
 */
bool weft_hub_request(const char *request, char *buf, size_t size);

/* The time for the next request: the virtual clock, never before the end of the last transfer. */
uint64_t weft_hub_time(void);

/* A reply's end time: requests after it never carry an earlier one. */
void weft_hub_ended(uint64_t at);

/*
 * Watches net, calling fn on every change; its state now goes to fn at once. While anything is
 * watched, the hub is synced at every time it names as the next change, so the changes arrive at
 * their own times.
 */
bool weft_hub_watch(const char *net, WeftHubWatchFn fn, void *opaque, Error **errp);

/* Drives net: "high", "low" or "released". */
void weft_hub_drive(const char *net, const char *state);

#endif
