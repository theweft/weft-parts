#!/bin/sh
# SPDX-FileCopyrightText: 2026 The weft authors
# SPDX-License-Identifier: MIT
#
# Builds the CM5 twin's test guest into $1: an initramfs with the init (cosim/qemu/init) and the
# stock kernel's i2c-bcm2835, at24 and ti-ads1015 modules (decompressed, with their dependencies
# in load order), and the CM4 IO board device tree with I2C1 (the 40-pin header's bus) enabled.
# Needs WEFT_KERNEL and WEFT_MODULES (nix develop .#twin).
set -eu
out=$1
init=cosim/qemu/init/target/aarch64-unknown-linux-musl/release/weft-twin-init
rm -rf "$out"
mkdir -p "$out/root/lib/modules" "$out/root/dev" "$out/root/proc" "$out/root/sys"
cp "$init" "$out/root/init"
version=$(ls "$WEFT_MODULES/lib/modules")
list="$out/root/lib/modules/load.list"
: > "$list"
for module in i2c-bcm2835 at24 ti-ads1015; do
  modprobe -d "$WEFT_MODULES" -S "$version" --show-depends "$module" |
    while read -r command path _; do
      [ "$command" = insmod ] || continue
      name=$(basename "$path" .ko.xz)
      grep -qx "/lib/modules/$name.ko" "$list" && continue
      xz -dc "$path" > "$out/root/lib/modules/$name.ko"
      echo "/lib/modules/$name.ko" >> "$list"
    done
done
(cd "$out/root" && find . | LC_ALL=C sort | cpio -o -H newc --quiet --reproducible) > "$out/initrd.cpio"
cp "$WEFT_KERNEL/dtbs/broadcom/bcm2711-rpi-cm4-io.dtb" "$out/twin.dtb"
chmod u+w "$out/twin.dtb"
fdtput -t s "$out/twin.dtb" /soc/i2c@7e804000 status okay
# Blocks QEMU's raspi4b does not emulate (display pipeline, HDMI with its DDC buses and the
# always-on interrupt controller, V3D, XHCI): probing their registers aborts the kernel.
for node in /soc/txp@7e004000 /soc/dsi@7e209000 /soc/hvs@7e400000 /soc/dsi@7e700000 \
  /soc/pixelvalve@7e206000 /soc/pixelvalve@7e207000 /soc/pixelvalve@7e20a000 \
  /soc/pixelvalve@7e216000 /soc/pixelvalve@7ec12000 /soc/vec@7ec13000 /soc/clock@7ef00000 \
  /soc/interrupt-controller@7ef00100 /soc/hdmi@7ef00700 /soc/i2c@7ef04500 /soc/hdmi@7ef05700 \
  /soc/i2c@7ef09500 /scb/usb@7e9c0000 /scb/gpu@7ec00000; do
  fdtput -t s "$out/twin.dtb" "$node" status disabled
done
