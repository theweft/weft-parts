#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 The weft authors
# SPDX-License-Identifier: MIT
#
# Turns a QEMU source tree into the twin's emulator (weft-design docs/23 §9.7):
#
#   cosim/qemu/patch-qemu.sh QEMU_SRC RPI5_MACHINE
#
# 1. The raspi5b machine (BCM2712) from RPI5_MACHINE, a checkout of
#    github.com/hatter6822/rpi5_machine: its patch series and its overlay of new files. Three
#    patches stay out: 0021, a backport QEMU 11.1.2 already has; 0038, the fork's qtests, and
#    0039, its documentation, which do not apply to 11.1.2's test list and MAINTAINERS (the twin
#    builds neither).
# 2. weft's devices as hw/weft: RP1 (rp1.c, rp1_gpio.c), the DesignWare SPI controller
#    (dw_apb_ssi.c) and the bridges to the hub (weft_hub*.c).
set -euo pipefail

src=$1
fork=$2
here=$(cd "$(dirname "$0")" && pwd)

for patch in "$fork"/patches/*.patch; do
    case $(basename "$patch") in
        0021-* | 0038-* | 0039-*) continue ;;
    esac
    (cd "$src" && patch -p1 --quiet --no-backup-if-mismatch) < "$patch"
done
(cd "$fork/overlay" && find . -type f) | while read -r f; do
    mkdir -p "$src/$(dirname "$f")"
    cp "$fork/overlay/$f" "$src/$f"
done

mkdir -p "$src/hw/weft"
cp "$here"/*.c "$here"/*.h "$src/hw/weft/"
cat > "$src/hw/weft/meson.build" <<'EOF'
system_ss.add(when: 'CONFIG_WEFT', if_true: files(
  'dw_apb_ssi.c',
  'rp1.c',
  'rp1_gpio.c',
  'weft_hub.c',
  'weft_hub_gpio.c',
  'weft_hub_i2c.c',
  'weft_hub_spi.c',
))
EOF
cat > "$src/hw/weft/Kconfig" <<'EOF'
config WEFT
    bool
    default y if RASPI5
    select DESIGNWARE_I2C
    select I2C
    select SSI
    select PCI_EXPRESS
EOF
grep -q "subdir('weft')" "$src/hw/meson.build" || echo "subdir('weft')" >> "$src/hw/meson.build"
grep -q "source weft/Kconfig" "$src/hw/Kconfig" || echo "source weft/Kconfig" >> "$src/hw/Kconfig"
