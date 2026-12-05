// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! `/init` of the CM5 twin's test guest (weft-design docs/23 §9.6): the stock Linux drivers
//! (`i2c-bcm2835`, `at24`, `ti-ads1015`) talk to weft-parts' chip models through QEMU's
//! `weft-hub-i2c`. Writes and reads back an EEPROM page through the at24 sysfs file, which polls
//! the write cycle's NACKs, and reads the ADC through IIO; prints one result line and `done`.

use std::ffi::CString;
use std::fs::{self, File, OpenOptions};
use std::io::Write as _;
use std::os::fd::AsRawFd;
use std::os::unix::fs::FileExt;
use std::path::PathBuf;
use std::thread::sleep;
use std::time::{Duration, Instant};

fn mount(fstype: &str, target: &str) {
    let _ = fs::create_dir_all(target);
    let (source, fstype, target) = (
        CString::new(fstype).unwrap_or_default(),
        CString::new(fstype).unwrap_or_default(),
        CString::new(target).unwrap_or_default(),
    );
    // SAFETY: valid C strings; no data argument.
    unsafe {
        libc::mount(
            source.as_ptr(),
            target.as_ptr(),
            fstype.as_ptr(),
            0,
            std::ptr::null(),
        );
    }
}

/// Points stdout and stderr at the console (the initramfs has no /dev/console of its own).
fn console() {
    if let Ok(console) = OpenOptions::new().write(true).open("/dev/console") {
        // SAFETY: duplicating a valid file descriptor onto 1 and 2.
        unsafe {
            libc::dup2(console.as_raw_fd(), 1);
            libc::dup2(console.as_raw_fd(), 2);
        }
    }
}

/// Loads the modules listed in /lib/modules/load.list, in order.
fn load_modules() -> Result<(), String> {
    let list = fs::read_to_string("/lib/modules/load.list").map_err(|e| e.to_string())?;
    for path in list.lines().filter(|l| !l.trim().is_empty()) {
        let file = File::open(path).map_err(|e| format!("{path}: {e}"))?;
        let params = CString::default();
        // SAFETY: a valid descriptor and an empty parameter string.
        let r =
            unsafe { libc::syscall(libc::SYS_finit_module, file.as_raw_fd(), params.as_ptr(), 0) };
        if r != 0 && std::io::Error::last_os_error().raw_os_error() != Some(libc::EEXIST) {
            return Err(format!("{path}: {}", std::io::Error::last_os_error()));
        }
    }
    Ok(())
}

/// Waits (in the guest's time) for `f` to give a value.
fn wait_for<T>(what: &str, mut f: impl FnMut() -> Option<T>) -> Result<T, String> {
    let start = Instant::now();
    loop {
        if let Some(v) = f() {
            return Ok(v);
        }
        if start.elapsed() > Duration::from_secs(10) {
            return Err(format!("no {what}"));
        }
        sleep(Duration::from_millis(10));
    }
}

/// The I2C adapter of BSC1 (0x7e804000, the 40-pin header's bus).
fn adapter() -> Option<PathBuf> {
    fs::read_dir("/sys/bus/i2c/devices")
        .ok()?
        .flatten()
        .find_map(|e| {
            let name = fs::read_to_string(e.path().join("name")).ok()?;
            name.contains("804000").then(|| e.path())
        })
}

/// The IIO device of I2C device `device` (the driver names it after its family, not the chip).
fn iio_device(device: &str) -> Option<PathBuf> {
    fs::read_dir(format!("/sys/bus/i2c/devices/{device}"))
        .ok()?
        .flatten()
        .find_map(|e| {
            let name = e.file_name();
            name.to_str()?.starts_with("iio:device").then(|| e.path())
        })
}

fn run() -> Result<String, String> {
    load_modules()?;
    let adapter = wait_for("I2C adapter for BSC1", adapter)?;
    let bus = adapter
        .file_name()
        .and_then(|n| n.to_str())
        .and_then(|n| n.strip_prefix("i2c-"))
        .ok_or("adapter name")?
        .to_owned();
    for device in ["24c32 0x50", "ads1115 0x48"] {
        fs::write(adapter.join("new_device"), device).map_err(|e| format!("{device}: {e}"))?;
    }

    let eeprom_path = PathBuf::from(format!("/sys/bus/i2c/devices/{bus}-0050/eeprom"));
    let eeprom = wait_for("at24 eeprom file", || {
        OpenOptions::new()
            .read(true)
            .write(true)
            .open(&eeprom_path)
            .ok()
    })?;
    let written = [0xaa, 0xbb, 0xcc, 0xdd];
    eeprom
        .write_all_at(&written, 0x40)
        .map_err(|e| format!("eeprom write: {e}"))?;
    let mut back = [0u8; 4];
    eeprom
        .read_exact_at(&mut back, 0x40)
        .map_err(|e| format!("eeprom read: {e}"))?;

    let iio = wait_for("ads1115 IIO device", || iio_device(&format!("{bus}-0048")))?;
    let adc = fs::read_to_string(iio.join("in_voltage0_raw")).map_err(|e| format!("adc: {e}"))?;

    let hex: String = back.iter().map(|b| format!("{b:02x}")).collect();
    Ok(format!("weft-twin eeprom={hex} adc={}", adc.trim()))
}

fn main() {
    mount("devtmpfs", "/dev");
    console();
    mount("proc", "/proc");
    mount("sysfs", "/sys");
    let line = run().unwrap_or_else(|e| format!("weft-twin error {e}"));
    println!("{line}");
    println!("weft-twin done");
    let _ = std::io::stdout().flush();
    loop {
        sleep(Duration::from_secs(3600));
    }
}
