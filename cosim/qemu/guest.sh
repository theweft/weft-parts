#!/bin/sh
# SPDX-FileCopyrightText: 2026 The weft authors
# SPDX-License-Identifier: MIT
#
# Builds the CM5 twin's test guest into $1: an initramfs with the init (cosim/qemu/init) and the
# Raspberry Pi OS kernel's modules for the drivers it tests (decompressed, in load order), and the
# firmware's CM5 device tree with the test HAT (twin.dtso) and with RP1's unmodelled blocks
# disabled. Needs WEFT_RPI, the kernel, device tree and modules (nix develop .#twin).
set -eu
out=$1
here=$(dirname "$0")
init=$here/init/target/aarch64-unknown-linux-musl/release/weft-twin-init
rm -rf "$out"
mkdir -p "$out/root/lib/modules" "$out/root/dev" "$out/root/proc" "$out/root/sys"
cp "$init" "$out/root/init"
list="$out/root/lib/modules/load.list"
: > "$list"
# Dependencies first (modules.dep of 6.18.50-v8-16k+)
for name in i2c-designware-core i2c-designware-platform spi-dw spi-dw-mmio regmap-i2c at24 at25 \
  industrialio kfifo_buf industrialio-triggered-buffer ti-ads1015; do
  xz -dc "$WEFT_RPI/modules/$name.ko.xz" > "$out/root/lib/modules/$name.ko"
  echo "/lib/modules/$name.ko" >> "$list"
done
(cd "$out/root" && find . | LC_ALL=C sort | cpio -o -H newc --quiet --reproducible) > "$out/initrd.cpio"

dtc -q -@ -I dts -O dtb -o "$out/twin.dtbo" "$here/twin.dtso"
fdtoverlay -i "$WEFT_RPI/bcm2712-rpi-cm5-cm5io.dtb" -o "$out/twin.dtb" "$out/twin.dtbo"
# RP1's blocks that are not modelled (rp1.c): their drivers would wait on registers that read 0
rp1=/axi/pcie@1000120000/rp1
for node in mailbox@8000 adc@c8000 ethernet@100000 pio@178000 dma@188000 usb@200000 usb@300000; do
  fdtput -t s "$out/twin.dtb" "$rp1/$node" status disabled
done
# Without RP1's DMA controller, SPI0 would wait for it forever: it moves its data by itself
fdtput -d "$out/twin.dtb" "$rp1/spi@50000" dmas
fdtput -d "$out/twin.dtb" "$rp1/spi@50000" dma-names
