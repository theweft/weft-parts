{
  description = "weft-parts: development environment";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    # The raspi5b machine (BCM2712) for QEMU, out of tree: the CM5 twin's SoC (GPL-2.0).
    rpi5-machine = {
      url = "github:hatter6822/rpi5_machine/7128b0247c898aaf70dd620419165af45b63d78a";
      flake = false;
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      rust-overlay,
      rpi5-machine,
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
      # The twin's guest: Raspberry Pi OS's kernel for the BCM2712 (6.18.50-v8-16k+), the CM5 IO
      # board's device tree and the modules of the drivers it tests, from a release of the Raspberry
      # Pi firmware repository (the kernel and its hash are the ones rpi5_machine tests with).
      rpiTag = "1.20260915";
      rpiFiles = {
        "kernel_2712.img" = "0xcrivv8av0m6wa3xkvl799pcv0x2nx49fm8vlj78s56gczcpyvf";
        "bcm2712-rpi-cm5-cm5io.dtb" = "1b5kzcvxznl3an3qfvcby9q5jw5kzijc7x125nr4xss5cd8zk5xj";
      };
      rpiModules = {
        "i2c/busses/i2c-designware-core" = "0ddzw6ymjar909nf7rk8wyim9g0snri1a7x35iy1rga7nwaxhdh7";
        "i2c/busses/i2c-designware-platform" = "1vwv2cxfaqbwsppggsrkhvx7a1lbijmz3zvkwmvb2gyibbbpq8zc";
        "spi/spi-dw" = "13azs4d344n23y0swz5aq1kc6adrpqagbs1kjl77plr0z0hxrb4i";
        "spi/spi-dw-mmio" = "08gnf2gz4if2kdb172iacy8fm8qz3jfr60566jh1l4y5zzal9yi8";
        "base/regmap/regmap-i2c" = "1pizvfklkzr6wr9kl63nq2967isk6msvi3i23hjsbwkkhifw1hr1";
        "misc/eeprom/at24" = "183rrg2r6n4zpv2gj69mjmd6gixn1i9qja0kv7a1sh27vkjryd24";
        "misc/eeprom/at25" = "0dnxy41gwd2szd6jf6vn9h8ff23f73ismwjd0v0pqbgw9kxdgh3z";
        "iio/industrialio" = "1pxk4rn9y1xjq44swcg7g5a955y0h7g3r2hsqp0ig1bbhbw14a9f";
        "iio/buffer/kfifo_buf" = "0808v1lsvvzj9zl5pq1vzhh88nlkmyjazws0vljsj5qrc7qz66qb";
        "iio/buffer/industrialio-triggered-buffer" =
          "0869hp54flfvhklxd7fq27m9n1mgf7igffv4lmplj1qk6rqsk5ss";
        "iio/adc/ti-ads1015" = "0qlrqcvwsx6bjd0b5zw9w67c0y8raan7xy1vvp1mbbwsh2bp7c9m";
      };
      rpiGuest =
        pkgs:
        let
          base = "https://raw.githubusercontent.com/raspberrypi/firmware/${rpiTag}";
          link =
            dir: name: url: sha256:
            "ln -s ${pkgs.fetchurl { inherit url sha256; }} $out/${dir}${name}";
        in
        pkgs.runCommand "rpi-guest-${rpiTag}" { } (
          ''
            mkdir -p $out/modules
          ''
          + pkgs.lib.concatStrings (
            pkgs.lib.mapAttrsToList (name: sha256: ''
              ${link "" name "${base}/boot/${name}" sha256}
            '') rpiFiles
          )
          + pkgs.lib.concatStrings (
            pkgs.lib.mapAttrsToList (path: sha256: ''
              ${link "modules/" "${baseNameOf path}.ko.xz"
                "${base}/modules/6.18.50-v8-16k%2B/kernel/drivers/${path}.ko.xz"
                sha256
              }
            '') rpiModules
          )
        );
      # weft's QEMU sources (cosim/qemu), without the guest init
      qemuSources = nixpkgs.lib.fileset.toSource {
        root = ./cosim/qemu;
        fileset = nixpkgs.lib.fileset.fileFilter (
          f: f.hasExt "c" || f.hasExt "h" || f.name == "patch-qemu.sh"
        ) ./cosim/qemu;
      };
    in
    {
      packages = forAllSystems (pkgs: {
        # QEMU with the raspi5b machine (rpi5_machine), RP1 and the bridges to the hub
        # (cosim/qemu), aarch64 system emulation only: the CM5 twin's emulator (weft-design
        # docs/23 §9.7).
        weft-qemu =
          (pkgs.qemu.override {
            minimal = true;
            hostCpuTargets = [ "aarch64-softmmu" ];
          }).overrideAttrs
            (old: {
              pname = "weft-qemu";
              postPatch = (old.postPatch or "") + ''
                bash ${qemuSources}/patch-qemu.sh . ${rpi5-machine}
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
        # guest's kernel, device tree and modules, and tools to build the initramfs and device
        # tree. Linux only.
        twin = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.fromRustupToolchainFile ./cosim/qemu/init/rust-toolchain.toml)
            pkgs.just
            pkgs.xz
            pkgs.cpio
            pkgs.dtc
          ];
          WEFT_QEMU = "${
            self.packages.${pkgs.stdenv.hostPlatform.system}.weft-qemu
          }/bin/qemu-system-aarch64";
          WEFT_RPI = "${rpiGuest pkgs}";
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
