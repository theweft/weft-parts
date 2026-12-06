// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! `/init` of the CM5 twin's test guest (weft-design docs/23 §9.7): the Raspberry Pi OS kernel's
//! stock drivers talk, through RP1 (QEMU's `rp1`) and the bridges to the hub, to weft-parts' chip
//! models on the test HAT (`cosim/qemu/twin.dtso`):
//!
//! - `at24` writes and reads back an EEPROM page; it drives the EEPROM's WP pin (GPIO 17) low
//!   for the write and polls the write cycle's NACKs;
//! - `ti-ads1015` reads the ADC, then reports threshold events: the ADS1115's ALERT/RDY pin
//!   (GPIO 4) interrupts through RP1's GPIO block and MSI-X;
//! - `at25` reads the 25AA02E48's EUI-48 and writes and reads back four bytes over SPI0. Its write
//!   reports a timeout: since "eeprom: at25: convert to spi-mem API" (Linux 6.17, still so in
//!   mainline), `at25_wait_ready` passes `read_poll_timeout` its sleep, timeout and
//!   sleep-before-read arguments shifted by one (`false, USEC_PER_MSEC, USEC_PER_MSEC *
//!   EE_TIMEOUT`), so it polls without sleeping and gives up after 1 ms, before the EEPROM's write
//!   cycle (up to 5 ms) ends. The data arrives anyway; the read after the cycle shows it. Fixed
//!   by "eeprom: at25: fix read_poll_timeout argument order" (2026-08, not applied yet);
//! - the GPIO character device toggles the DAC's LDAC (GPIO 27).
//!
//! Prints one result line and `done`, then powers off.

use std::ffi::CString;
use std::fs::{self, File, OpenOptions};
use std::io::{Read as _, Write as _};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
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

/// The device directory under `bus` (`/sys/bus/<bus>/devices`) whose `name` (or driver's
/// `modalias`) is `name`.
fn device(bus: &str, name: &str) -> Option<PathBuf> {
    fs::read_dir(format!("/sys/bus/{bus}/devices"))
        .ok()?
        .flatten()
        .map(|e| e.path())
        .find(|p| {
            let n = fs::read_to_string(p.join("name"))
                .or_else(|_| fs::read_to_string(p.join("modalias")))
                .unwrap_or_default();
            n.trim() == name || n.trim().ends_with(&format!(":{name}"))
        })
}

/// The IIO device of a device (the driver names it after its family, not the chip).
fn iio_device(dev: &Path) -> Option<PathBuf> {
    fs::read_dir(dev).ok()?.flatten().find_map(|e| {
        let name = e.file_name();
        name.to_str()?.starts_with("iio:device").then(|| e.path())
    })
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn eeprom_file(dev: &Path) -> Result<File, String> {
    let path = dev.join("eeprom");
    wait_for("eeprom file", || {
        OpenOptions::new().read(true).write(true).open(&path).ok()
    })
}

/// Writes `data` at `at` and reads it back.
fn write_read(file: &File, at: u64, data: &[u8]) -> Result<Vec<u8>, String> {
    file.write_all_at(data, at)
        .map_err(|e| format!("write: {e}"))?;
    let mut back = vec![0; data.len()];
    file.read_exact_at(&mut back, at)
        .map_err(|e| format!("read: {e}"))?;
    Ok(back)
}

// The GPIO character device, uAPI v2 (linux/gpio.h).
const GPIO_V2_LINES_MAX: usize = 64;
const GPIO_V2_LINE_FLAG_OUTPUT: u64 = 1 << 3;

#[repr(C)]
struct GpioChipInfo {
    name: [u8; 32],
    label: [u8; 32],
    lines: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct GpioV2LineConfigAttribute {
    id: u32,
    padding: u32,
    value: u64,
    mask: u64,
}

#[repr(C)]
struct GpioV2LineConfig {
    flags: u64,
    num_attrs: u32,
    padding: [u32; 5],
    attrs: [GpioV2LineConfigAttribute; 10],
}

#[repr(C)]
struct GpioV2LineRequest {
    offsets: [u32; GPIO_V2_LINES_MAX],
    consumer: [u8; 32],
    config: GpioV2LineConfig,
    num_lines: u32,
    event_buffer_size: u32,
    padding: [u32; 5],
    fd: i32,
}

#[repr(C)]
struct GpioV2LineValues {
    bits: u64,
    mask: u64,
}

/// `_IOC(dir, type, nr, size)` as linux/ioctl.h computes it (read = 2, write = 1).
const fn ioc(dir: u64, kind: u64, nr: u64, size: usize) -> u64 {
    (dir << 30) | ((size as u64) << 16) | (kind << 8) | nr
}

const GPIO_GET_CHIPINFO_IOCTL: u64 = ioc(2, 0xb4, 0x01, size_of::<GpioChipInfo>());
const GPIO_V2_GET_LINE_IOCTL: u64 = ioc(3, 0xb4, 0x07, size_of::<GpioV2LineRequest>());
const GPIO_V2_LINE_SET_VALUES_IOCTL: u64 = ioc(3, 0xb4, 0x0f, size_of::<GpioV2LineValues>());
const IIO_GET_EVENT_FD_IOCTL: u64 = ioc(2, b'i' as u64, 0x90, size_of::<i32>());

/// The GPIO chip labelled `label`.
fn gpio_chip(label: &str) -> Option<File> {
    for entry in fs::read_dir("/dev").ok()?.flatten() {
        if !entry.file_name().to_str()?.starts_with("gpiochip") {
            continue;
        }
        let Ok(file) = File::open(entry.path()) else {
            continue;
        };
        // SAFETY: an all-zero GpioChipInfo is valid; the ioctl fills it.
        let mut info: GpioChipInfo = unsafe { std::mem::zeroed() };
        // SAFETY: a valid descriptor and a buffer of the size the request names.
        let r = unsafe { libc::ioctl(file.as_raw_fd(), GPIO_GET_CHIPINFO_IOCTL as _, &mut info) };
        let end = info.label.iter().position(|&b| b == 0).unwrap_or(32);
        if r == 0 && &info.label[..end] == label.as_bytes() {
            return Some(file);
        }
    }
    None
}

/// Requests `line` as an output starting at `first`, then sets the following levels.
fn toggle(chip: &File, line: u32, first: bool, then: &[bool]) -> Result<(), String> {
    // SAFETY: an all-zero request is valid (no lines, no attributes).
    let mut request: GpioV2LineRequest = unsafe { std::mem::zeroed() };
    request.offsets[0] = line;
    request.num_lines = 1;
    request.consumer[..9].copy_from_slice(b"weft-twin");
    request.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    // GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES = 2
    request.config.num_attrs = 1;
    request.config.attrs[0] = GpioV2LineConfigAttribute {
        id: 2,
        padding: 0,
        value: u64::from(first),
        mask: 1,
    };
    // SAFETY: a valid descriptor and a request of the size the ioctl names.
    if unsafe { libc::ioctl(chip.as_raw_fd(), GPIO_V2_GET_LINE_IOCTL as _, &mut request) } != 0 {
        return Err(format!("line {line}: {}", std::io::Error::last_os_error()));
    }
    // SAFETY: the kernel handed over this descriptor.
    let handle = unsafe { File::from_raw_fd(request.fd) };
    for &level in then {
        sleep(Duration::from_millis(1));
        let mut values = GpioV2LineValues {
            bits: u64::from(level),
            mask: 1,
        };
        // SAFETY: a valid descriptor and values of the size the ioctl names.
        if unsafe {
            libc::ioctl(
                handle.as_raw_fd(),
                GPIO_V2_LINE_SET_VALUES_IOCTL as _,
                &mut values,
            )
        } != 0
        {
            return Err(format!(
                "set line {line}: {}",
                std::io::Error::last_os_error()
            ));
        }
    }
    Ok(())
}

/// Enables the rising threshold event of channel 0 at `threshold`, counts the events `want`
/// arrive (each one an ALERT interrupt), and disables it again.
fn threshold_events(iio: &Path, threshold: u32, want: usize) -> Result<usize, String> {
    let events = iio.join("events");
    fs::write(
        events.join("in_voltage0_thresh_rising_value"),
        threshold.to_string(),
    )
    .map_err(|e| format!("threshold: {e}"))?;
    let name = iio.file_name().and_then(|n| n.to_str()).ok_or("iio name")?;
    let dev = File::open(format!("/dev/{name}")).map_err(|e| format!("/dev/{name}: {e}"))?;
    let mut fd: i32 = -1;
    // SAFETY: a valid descriptor and an int for the event descriptor.
    if unsafe { libc::ioctl(dev.as_raw_fd(), IIO_GET_EVENT_FD_IOCTL as _, &mut fd) } != 0 {
        return Err(format!("event fd: {}", std::io::Error::last_os_error()));
    }
    // SAFETY: the kernel handed over this descriptor.
    let mut event_fd = unsafe { File::from_raw_fd(fd) };
    fs::write(events.join("in_voltage0_thresh_rising_en"), "1")
        .map_err(|e| format!("enable event: {e}"))?;
    let mut count = 0;
    let mut event = [0u8; 16];
    while count < want {
        let mut poll = libc::pollfd {
            fd: event_fd.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        // SAFETY: one valid pollfd.
        if unsafe { libc::poll(&mut poll, 1, 2000) } <= 0 {
            break;
        }
        event_fd
            .read_exact(&mut event)
            .map_err(|e| format!("event: {e}"))?;
        count += 1;
    }
    fs::write(events.join("in_voltage0_thresh_rising_en"), "0")
        .map_err(|e| format!("disable event: {e}"))?;
    Ok(count)
}

fn run() -> Result<String, String> {
    load_modules()?;

    let at24 = wait_for("24c32", || device("i2c", "24c32"))?;
    let eeprom = write_read(&eeprom_file(&at24)?, 0x40, &[0xaa, 0xbb, 0xcc, 0xdd])?;

    let ads = wait_for("ads1115", || device("i2c", "ads1115"))?;
    let iio = wait_for("ads1115 IIO device", || iio_device(&ads))?;
    let adc = fs::read_to_string(iio.join("in_voltage0_raw")).map_err(|e| format!("adc: {e}"))?;

    let at25 = wait_for("at25", || device("spi", "at25"))?;
    let spi = eeprom_file(&at25)?;
    let mut eui = [0u8; 6];
    spi.read_exact_at(&mut eui, 0xfa)
        .map_err(|e| format!("eui: {e}"))?;
    // at25 gives up on the write cycle after 1 ms (its read_poll_timeout arguments are swapped,
    // see the module docs), so the write reports a timeout although the EEPROM takes it: read
    // back after the cycle (5 ms at most).
    let spi_write = match spi.write_all_at(&[0x01, 0x02, 0x03, 0x04], 0x10) {
        Ok(()) => "ok".to_owned(),
        Err(e) if e.raw_os_error() == Some(libc::ETIMEDOUT) => "timeout".to_owned(),
        Err(e) => format!("{e}"),
    };
    sleep(Duration::from_millis(10));
    let mut spi_back = [0u8; 4];
    spi.read_exact_at(&mut spi_back, 0x10)
        .map_err(|e| format!("spi read: {e}"))?;

    let chip = wait_for("RP1 GPIO chip", || gpio_chip("pinctrl-rp1"))?;
    toggle(&chip, 27, true, &[false, true])?;

    let alerts = threshold_events(&iio, 4000, 3)?;

    Ok(format!(
        "weft-twin eeprom={} adc={} spi_eui={} spi_write={spi_write} spi={} alerts={alerts}",
        hex(&eeprom),
        adc.trim(),
        hex(&eui),
        hex(&spi_back)
    ))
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
    // Power off (PSCI SYSTEM_OFF): QEMU exits at a time the guest decides, so the session ends
    // the same way every run.
    // SAFETY: no arguments to get wrong; init has the capability.
    unsafe {
        libc::sync();
        libc::reboot(libc::RB_POWER_OFF);
    }
    loop {
        sleep(Duration::from_secs(3600));
    }
}
