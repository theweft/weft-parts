/*
 * SPDX-FileCopyrightText: 2026 The weft authors
 * SPDX-License-Identifier: MIT
 */

#ifndef WEFT_RP1_INTERNAL_H
#define WEFT_RP1_INTERNAL_H

#include "rp1.h"

void rp1_gpio_init(RP1State *s);
void rp1_gpio_reset(RP1GPIO *g);
void rp1_gpio_board_level(RP1GPIO *g, int pin, int level);

#endif
