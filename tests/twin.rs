// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! The CM5 twin's first step (weft-design docs/23 §9.6): Linux in QEMU (`raspi4b`, the CM4's
//! BCM2711, on TCG with `-icount`) with its stock drivers (`i2c-bcm2835`, `at24`, `ti-ads1015`)
//! against the HAT's EEPROM and ADC models, through `cosim/qemu/weft_hub_i2c.c`.
//!
//! Needs the patched QEMU, the guest kernel and the guest image: `just twin` (in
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
use std::thread::JoinHandle;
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

/// Starts QEMU: the guest's console (the PL011, UART0) goes to `console.txt` in `work`, its
/// monitor to `monitor`.
fn start_qemu(work: &Path, guest: &Path, hub: u16, monitor: u16) -> Child {
    let log = std::fs::File::create(work.join("qemu.log")).unwrap();
    let mut qemu = Command::new(env("WEFT_QEMU"));
    qemu.args(["-M", "raspi4b", "-display", "none", "-no-reboot"])
        .arg("-kernel")
        .arg(Path::new(&env("WEFT_KERNEL")).join("Image"))
        .arg("-dtb")
        .arg(guest.join("twin.dtb"))
        .arg("-initrd")
        .arg(guest.join("initrd.cpio"))
        .args([
            "-append",
            "earlycon=pl011,0xfe201000 console=ttyAMA0 rdinit=/init loglevel=4",
        ])
        // Deterministic: instructions count time, and an idle guest jumps to its next timer.
        .args(["-icount", "shift=0,sleep=off"])
        .arg("-serial")
        .arg(format!("file:{}", work.join("console.txt").display()))
        .arg("-monitor")
        .arg(format!("tcp:127.0.0.1:{monitor},server,nowait"));
    for address in ["0x50", "0x48"] {
        qemu.arg("-device").arg(format!(
            "weft-hub-i2c,bus=i2c-bus.1,address={address},port={hub}"
        ));
    }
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

/// When the guest prints "done", quits QEMU through its monitor; QEMU's exit ends the session.
fn quit_when_done(console: PathBuf, monitor: u16) -> JoinHandle<()> {
    std::thread::spawn(move || {
        let started = Instant::now();
        while started.elapsed() < Duration::from_mins(15) {
            let text = std::fs::read_to_string(&console).unwrap_or_default();
            if text.contains("weft-twin done") {
                if let Ok(mut m) = TcpStream::connect(("127.0.0.1", monitor)) {
                    let _ = m.write_all(b"quit\n");
                    let mut rest = Vec::new();
                    let _ = m.read_to_end(&mut rest);
                }
                return;
            }
            std::thread::sleep(Duration::from_millis(200));
        }
    })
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

/// @relation(PRT-017, scope=function)
#[test]
#[ignore = "needs the patched QEMU and the guest: just twin"]
fn linux_drivers_in_qemu_read_the_eeprom_and_adc_models() {
    let guest = Path::new(env!("CARGO_MANIFEST_DIR")).join("target/twin");
    assert!(
        guest.join("initrd.cpio").exists(),
        "build the guest first: cosim/qemu/guest.sh target/twin"
    );
    let work = Path::new(env!("CARGO_TARGET_TMPDIR")).join("weft-twin");
    let _ = std::fs::remove_dir_all(&work);
    std::fs::create_dir_all(&work).unwrap();

    let board = kicad::parse(include_str!("fixtures/hat.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    let mut sched = Scheduler::new(&board, &library, &rails).unwrap();
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let monitor = TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let mut qemu = start_qemu(
        &work,
        &guest,
        listener.local_addr().unwrap().port(),
        monitor,
    );
    let stream = accept(&listener, &mut qemu, &work);
    let log = std::fs::File::create(work.join("session.log")).unwrap();
    sched
        .spawn_external("qemu", Logged { stream, log })
        .unwrap();
    let console = work.join("console.txt");
    let quitter = quit_when_done(console.clone(), monitor);

    let started = Instant::now();
    let result = run_to_end(&mut sched);
    if result.is_err() {
        let _ = qemu.kill();
    }
    let _ = qemu.wait();
    quitter.join().unwrap();
    let output = std::fs::read_to_string(&console).unwrap_or_default();
    let line = output
        .lines()
        .find(|l| l.starts_with("weft-twin "))
        .map(str::to_owned);
    println!("guest: {line:?}; wall {:?}", started.elapsed());
    result.unwrap_or_else(|e| panic!("{e}; see {}", work.display()));
    assert_eq!(
        line.as_deref(),
        Some("weft-twin eeprom=aabbccdd adc=8000"),
        "see {}",
        work.display()
    );
    check_session(&std::fs::read_to_string(work.join("session.log")).unwrap());
}

/// The at24 driver polled the EEPROM through its write cycle: the hub did not acknowledge the
/// address until `t_WR` (5 ms) after the write's stop, then the next attempt went through.
fn check_session(session: &str) {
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
