{
  description = "weft-parts: development environment";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      rust-overlay,
      ...
    }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
        "x86_64-darwin"
        "aarch64-darwin"
      ];
      forAllSystems =
        f:
        nixpkgs.lib.genAttrs systems (
          system:
          f (
            import nixpkgs {
              inherit system;
              overlays = [ rust-overlay.overlays.default ];
            }
          )
        );
      # The twin's guest kernel: the stock aarch64 NixOS kernel (from the binary cache), which has
      # the BCM2711 device trees and the i2c-bcm2835, at24 and ti-ads1015 modules.
      guestKernel = (import nixpkgs { system = "aarch64-linux"; }).linuxPackages.kernel;
    in
    {
      packages = forAllSystems (pkgs: {
        # QEMU with weft-hub-i2c (cosim/qemu), aarch64 system emulation only: the CM5 twin's
        # emulator (weft-design docs/23 §9.6).
        weft-qemu =
          (pkgs.qemu.override {
            minimal = true;
            hostCpuTargets = [ "aarch64-softmmu" ];
          }).overrideAttrs
            (old: {
              pname = "weft-qemu";
              postPatch = (old.postPatch or "") + ''
                cp ${./cosim/qemu/weft_hub_i2c.c} hw/i2c/weft_hub_i2c.c
                sed -i "/^system_ss.add_all(when: 'CONFIG_I2C'/i i2c_ss.add(when: 'CONFIG_I2C', if_true: files('weft_hub_i2c.c'))" hw/i2c/meson.build
                grep -q weft_hub_i2c hw/i2c/meson.build
              '';
            });
      });

      devShells = forAllSystems (pkgs: {
        default = pkgs.mkShell {
          packages = [
            # Same toolchain as rustup users get: read from rust-toolchain.toml.
            (pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml)
            pkgs.just
            pkgs.cargo-deny
            pkgs.taplo
            pkgs.typos
            pkgs.reuse
            pkgs.strictdoc
          ];
        };
        # The CM5 twin (cosim/qemu): patched QEMU, the guest init's toolchain (aarch64 musl), the
        # aarch64 kernel and tools to build the initramfs and device tree. Linux only.
        twin = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.fromRustupToolchainFile ./cosim/qemu/init/rust-toolchain.toml)
            pkgs.just
            pkgs.kmod
            pkgs.xz
            pkgs.cpio
            pkgs.dtc
          ];
          WEFT_QEMU = "${
            self.packages.${pkgs.stdenv.hostPlatform.system}.weft-qemu
          }/bin/qemu-system-aarch64";
          WEFT_KERNEL = "${guestKernel}";
          WEFT_MODULES = "${guestKernel.modules}";
        };
        # Co-simulation with Renode (cosim/renode): the firmware's toolchain (thumbv7em) and Renode.
        cosim = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.fromRustupToolchainFile ./cosim/renode/firmware/rust-toolchain.toml)
            pkgs.just
            pkgs.renode
          ];
        };
      });
    };
}
