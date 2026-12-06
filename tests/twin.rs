// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! The CM5 twin (weft-design docs/23 §9.7): Raspberry Pi OS's kernel in QEMU's `raspi5b` (the
//! CM5's BCM2712, `rpi5_machine`) with RP1 (`cosim/qemu/rp1.c`) behind `PCIe2`, on TCG with `-icount`,
//! its stock drivers (`i2c-designware`, `spi-dw`, `pinctrl-rp1`, `at24`, `at25`, `ti-ads1015`)
//! against the test HAT's chip models through the bridges to the hub (`cosim/qemu/weft_hub*.c`).
//!
//! Needs the patched QEMU, the guest's kernel and the guest image: `just twin` (in
//! `nix develop .#twin`).
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::indexing_slicing,
    clippy::panic,
    missing_docs
)]

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

use weft_parts::Library;
use weft_parts::board::{Rails, kicad};
use weft_parts::sim::{Ads1115, Scheduler, SimTime};

fn env(name: &str) -> String {
    std::env::var(name).unwrap_or_else(|_| panic!("{name} is not set: nix develop .#twin"))
}

/// The socket, with both directions copied to a session log.
struct Logged {
    stream: TcpStream,
    log: std::fs::File,
}

impl Read for Logged {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        let n = self.stream.read(buf)?;
        self.log.write_all(&buf[..n])?;
        Ok(n)
    }
}

impl Write for Logged {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = self.stream.write(buf)?;
        for line in String::from_utf8_lossy(&buf[..n]).lines() {
            writeln!(self.log, "  <- {line}")?;
        }
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.stream.flush()
    }
}

/// How the twin wires the HAT to the CM5 (`cosim/qemu/twin.dtso`): RP1 pins and their nets.
const PINS: &str = "4=/ALERT;17=/EEPROM_WP;27=/LDAC";

/// Starts QEMU: the guest's console (the PL011 UART10, the CM5's debug UART) goes to
/// `console.txt` in `work`. The guest powers off when it is done, which ends QEMU and the session.
fn start_qemu(work: &Path, guest: &Path, hub: u16) -> Child {
    let log = std::fs::File::create(work.join("qemu.log")).unwrap();
    let rpi = PathBuf::from(env("WEFT_RPI"));
    let mut qemu = Command::new(env("WEFT_QEMU"));
    qemu.args(["-M", "raspi5b", "-m", "1G", "-smp", "1"])
        .args(["-display", "none", "-no-reboot"])
        .arg("-kernel")
        .arg(rpi.join("kernel_2712.img"))
        .arg("-dtb")
        .arg(guest.join("twin.dtb"))
        .arg("-initrd")
        .arg(guest.join("initrd.cpio"))
        .args([
            "-append",
            "earlycon console=ttyAMA10 rdinit=/init loglevel=4",
        ])
        // Deterministic: instructions count time, and an idle guest jumps to its next timer;
        // the guest's randomness (the KASLR and RNG seeds raspi5b puts in the device tree, the
        // RNG200) comes from a fixed seed, and the firmware's real-time clock starts at a fixed
        // date and runs on the virtual clock.
        .args(["-icount", "shift=0,sleep=off"])
        .args(["-seed", "1"])
        .args(["-rtc", "base=2026-01-01T00:00:00,clock=vm"])
        .arg("-serial")
        .arg(format!("file:{}", work.join("console.txt").display()))
        .args(["-monitor", "none"])
        .args(["-device", "rp1,bus=pcie2.0"]);
    for address in ["0x50", "0x48"] {
        qemu.arg("-device").arg(format!(
            "weft-hub-i2c,bus=rp1.i2c1,address={address},sda=/SDA,port={hub}"
        ));
    }
    qemu.arg("-device").arg(format!(
        "weft-hub-spi,bus=rp1.spi0,sck=/SCK,cs-net=/CS0,cs-pin=8,port={hub}"
    ));
    qemu.arg("-device")
        .arg(format!("weft-hub-gpio,pins={PINS},port={hub}"));
    qemu.stdin(Stdio::null())
        .stdout(log.try_clone().unwrap())
        .stderr(log)
        .spawn()
        .expect("QEMU (nix develop .#twin)")
}

fn accept(listener: &TcpListener, qemu: &mut Child, work: &Path) -> TcpStream {
    listener.set_nonblocking(true).unwrap();
    let started = Instant::now();
    let stream = loop {
        match listener.accept() {
            Ok((stream, _)) => break stream,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                assert!(
                    started.elapsed() < Duration::from_mins(1),
                    "QEMU did not connect; see {}",
                    work.join("qemu.log").display()
                );
                assert!(qemu.try_wait().unwrap().is_none(), "QEMU exited early");
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => panic!("{e}"),
        }
    };
    stream.set_nonblocking(false).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_mins(10)))
        .unwrap();
    stream
}

fn run_to_end(sched: &mut Scheduler) -> Result<(), String> {
    let mut end = SimTime::ZERO;
    while !sched.all_done() {
        end += Duration::from_secs(1);
        sched.run_until(end).map_err(|e| e.to_string())?;
        if end >= SimTime::from_nanos(600_000_000_000) {
            return Err("no end after 600 s simulated".into());
        }
    }
    Ok(())
}

/// One run of the twin in `work`: the guest's result line and the session with the hub.
fn run_twin(guest: &Path, work: &Path) -> (Option<String>, String) {
    let _ = std::fs::remove_dir_all(work);
    std::fs::create_dir_all(work).unwrap();

    let board = kicad::parse(include_str!("fixtures/hat_spi.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    let mut sched = Scheduler::new(&board, &library, &rails).unwrap();
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut qemu = start_qemu(work, guest, listener.local_addr().unwrap().port());
    let stream = accept(&listener, &mut qemu, work);
    let log = std::fs::File::create(work.join("session.log")).unwrap();
    sched
        .spawn_external("qemu", Logged { stream, log })
        .unwrap();

    let started = Instant::now();
    let result = run_to_end(&mut sched);
    if result.is_err() {
        let _ = qemu.kill();
    }
    let _ = qemu.wait();
    let output = std::fs::read_to_string(work.join("console.txt")).unwrap_or_default();
    let line = output
        .lines()
        .find(|l| l.starts_with("weft-twin "))
        .map(str::to_owned);
    println!("guest: {line:?}; wall {:?}", started.elapsed());
    result.unwrap_or_else(|e| panic!("{e}; see {}", work.display()));
    (
        line,
        std::fs::read_to_string(work.join("session.log")).unwrap(),
    )
}

/// @relation(PRT-017, scope=function)
/// @relation(PRT-018, scope=function)
#[test]
#[ignore = "needs the patched QEMU and the guest: just twin"]
fn linux_drivers_on_the_cm5_twin_drive_the_hat_models() {
    let guest = Path::new(env!("CARGO_MANIFEST_DIR")).join("target/twin");
    assert!(
        guest.join("initrd.cpio").exists(),
        "build the guest first: cosim/qemu/guest.sh target/twin"
    );
    let work = Path::new(env!("CARGO_TARGET_TMPDIR")).join("weft-twin");
    let (line, session) = run_twin(&guest, &work);
    assert_eq!(
        line.as_deref(),
        Some(
            "weft-twin eeprom=aabbccdd adc=8000 spi_eui=0004a3123456 spi_write=timeout spi=01020304 alerts=3"
        ),
        "see {}",
        work.display()
    );
    check_write_cycle(&session);
    check_write_protect(&session);
    check_ldac(&session);
    check_alerts(&session);

    // Deterministic: a second run has the same session with the hub, to the nanosecond.
    let again = Path::new(env!("CARGO_TARGET_TMPDIR")).join("weft-twin-again");
    let (_, second) = run_twin(&guest, &again);
    assert!(
        session == second,
        "the second run differs: diff {} {}",
        work.join("session.log").display(),
        again.join("session.log").display()
    );
}

/// The at24 driver polled the EEPROM through its write cycle: the hub did not acknowledge the
/// address until `t_WR` (5 ms) after the write's stop, then the next attempt went through.
fn check_write_cycle(session: &str) {
    let lines: Vec<&str> = session.lines().collect();
    let write = lines
        .iter()
        .position(|l| l.starts_with("i2c ") && l.contains(" 0x50 Wdd +"))
        .expect("the last data byte of the EEPROM write");
    let stop_at: u64 = lines[write + 1..]
        .iter()
        .find_map(|l| l.strip_prefix("  <- ok "))
        .and_then(|rest| rest.split(' ').next()?.parse().ok())
        .expect("its reply");
    let nacks: Vec<u64> = lines[write..]
        .iter()
        .filter_map(|l| l.strip_prefix("  <- nack "))
        .filter_map(|t| t.parse().ok())
        .collect();
    assert!(
        !nacks.is_empty(),
        "the driver did not poll through the write cycle"
    );
    let last = *nacks.last().unwrap();
    println!(
        "write ended at {stop_at} ns; {} NACKs until {last} ns",
        nacks.len()
    );
    assert!(last < stop_at + 5_100_000, "{last} vs {stop_at}");
}

/// The time of a request line (`<request> <t> ...`).
fn time_of(line: &str) -> u64 {
    line.split(' ').nth(1).and_then(|t| t.parse().ok()).unwrap()
}

/// at24 drove WP (GPIO 17) low before the EEPROM write and high again after it.
fn check_write_protect(session: &str) {
    let lines: Vec<&str> = session.lines().collect();
    let write = lines
        .iter()
        .position(|l| l.starts_with("i2c ") && l.contains(" 0x50 Wdd +"))
        .unwrap();
    let low = lines[..write]
        .iter()
        .rposition(|l| l.starts_with("drive ") && l.ends_with(" /EEPROM_WP low"))
        .expect("WP low before the write");
    assert!(
        lines[low..write]
            .iter()
            .all(|l| !l.contains(" /EEPROM_WP high")),
        "WP high again before the write"
    );
    assert!(
        lines[write..]
            .iter()
            .any(|l| l.starts_with("drive ") && l.ends_with(" /EEPROM_WP high")),
        "WP high after the write"
    );
}

/// The GPIO character device set LDAC (GPIO 27) high, low, high.
fn check_ldac(session: &str) {
    let levels: Vec<&str> = session
        .lines()
        .filter(|l| l.starts_with("drive ") && l.contains(" /LDAC "))
        .filter_map(|l| l.rsplit(' ').next())
        .filter(|s| *s != "released")
        .collect();
    assert_eq!(levels, ["high", "low", "high"]);
}

/// Each ALERT edge reached the driver as an interrupt: the ADS1115 asserts ALERT (low) after a
/// conversion beyond the threshold, and the driver's handler reads the conversion register,
/// which releases the latched pin. The edge arrives in QEMU at its own time (the hub's next-change
/// hint); the handler's read follows within the interrupt latency.
fn check_alerts(session: &str) {
    let lines: Vec<&str> = session.lines().collect();
    let mut latencies = Vec::new();
    for (i, line) in lines.iter().enumerate() {
        let Some(at) = line
            .strip_prefix("  <- event ")
            .and_then(|r| r.strip_suffix(" /ALERT low"))
        else {
            continue;
        };
        let at: u64 = at.parse().unwrap();
        let read = lines[i..]
            .iter()
            .find(|l| l.starts_with("i2c ") && l.contains(" 0x48 "))
            .map(|l| time_of(l))
            .expect("a read of the ADC after the alert");
        latencies.push(read - at);
    }
    println!("ALERT to the handler's first I2C request (ns): {latencies:?}");
    assert!(latencies.len() >= 3, "{latencies:?}");
    assert!(latencies.iter().all(|&l| l < 1_000_000), "{latencies:?}");
}
