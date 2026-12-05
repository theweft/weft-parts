// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Co-simulation with Renode (weft-design docs/23 §9): an emulated STM32F746 runs firmware with
//! off-the-shelf drivers (cosim/renode/firmware) against the HAT's EEPROM and ADC models, joined
//! as an external initiator through cosim/renode/WeftHub.cs: I2C, the EEPROM's WP driven from PB0,
//! and the ADC's ALERT/RDY on PA0 as an interrupt.
//!
//! Needs Renode and the firmware: `just cosim` (in `nix develop .#cosim`).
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
use weft_parts::sim::{Ads1115, Drive, Eeprom25, NetState, Scheduler, SimTime, TraceEntry};

fn firmware() -> PathBuf {
    std::env::var_os("WEFT_COSIM_FIRMWARE").map_or_else(
        || {
            Path::new(env!("CARGO_MANIFEST_DIR")).join(
                "cosim/renode/firmware/target/thumbv7em-none-eabihf/release/weft-cosim-firmware",
            )
        },
        PathBuf::from,
    )
}

/// The times (ns) at which the trace shows `who` using the bus.
fn bus_uses(trace: &[TraceEntry], who: &str) -> Vec<u64> {
    let what = format!("{who} uses SDA");
    trace
        .iter()
        .filter(|e| e.what == what)
        .map(|e| e.at.as_nanos())
        .collect()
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

/// Writes the platform (the STM32F746, a hub peripheral per chip address and per joined net) and
/// the Renode script; returns the script and the UART output file.
///
/// A later connection of a pin replaces the earlier one: Renode's stm32f746.repl maps timer inputs
/// at its end and so cuts PA0 (and most timer pins) off SYSCFG and EXTI. The platform restores
/// PA0's route next to its timers, and keeps PB0's when it adds the WP net.
fn write_scripts(work: &Path, elf: &Path, port: u16) -> (PathBuf, PathBuf) {
    let peripheral = Path::new(env!("CARGO_MANIFEST_DIR")).join("cosim/renode/WeftHub.cs");
    let repl = work.join("hub.repl");
    std::fs::write(
        &repl,
        format!(
            "using \"platforms/cpus/stm32f746.repl\"\n\n\
             adc: Weft.WeftHubI2C @ i2c1 0x48\n    port: {port}\n    address: 0x48\n\n\
             eeprom: Weft.WeftHubI2C @ i2c1 0x50\n    port: {port}\n    address: 0x50\n\n\
             alert: Weft.WeftHubNet @ none\n    port: {port}\n    net: \"ALERT\"\n    -> gpioPortA@0\n\n\
             wp: Weft.WeftHubNet @ none\n    port: {port}\n    net: \"EEPROM_WP\"\n    mode: \"pushpull\"\n\n\
             gpioPortB:\n    0 -> wp@0 | syscfg#1@0 | timer1@01 | timer3@02 | timer8@01\n\n\
             eeprom25: Weft.WeftHubSPI @ spi1\n    port: {port}\n    cs: \"CS0\"\n\n\
             gpioPortA:\n    0 -> syscfg#0@0 | timer2@00 | timer5@00\n    4 -> eeprom25@0 | syscfg#0@4\n"
        ),
    )
    .unwrap();
    let uart = work.join("uart.txt");
    let script = work.join("cosim.resc");
    std::fs::write(
        &script,
        format!(
            "include @{peripheral}\n\
             mach create \"stm32f746\"\n\
             machine LoadPlatformDescription @{repl}\n\
             usart1 CreateFileBackend @{uart} true\n\
             sysbus LoadELF @{elf}\n\
             start\n",
            peripheral = peripheral.display(),
            repl = repl.display(),
            uart = uart.display(),
            elf = elf.display(),
        ),
    )
    .unwrap();
    (script, uart)
}

/// Starts Renode headless, with its monitor on port `monitor`.
fn start_renode(work: &Path, script: &Path, monitor: u16) -> Child {
    let log = std::fs::File::create(work.join("renode.log")).unwrap();
    Command::new("renode")
        .args(["--disable-gui", "--plain", "--port", &monitor.to_string()])
        .arg(script)
        .stdin(Stdio::null())
        .stdout(log.try_clone().unwrap())
        .stderr(log)
        .spawn()
        .expect("renode on PATH (nix develop .#cosim)")
}

/// Waits for the peripherals' connection to the hub.
fn accept(listener: &TcpListener, renode: &mut Child, work: &Path) -> TcpStream {
    listener.set_nonblocking(true).unwrap();
    let started = Instant::now();
    let stream = loop {
        match listener.accept() {
            Ok((stream, _)) => break stream,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                assert!(
                    started.elapsed() < Duration::from_secs(120),
                    "Renode did not connect; see {}",
                    work.join("renode.log").display()
                );
                assert!(renode.try_wait().unwrap().is_none(), "Renode exited early");
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => panic!("{e}"),
        }
    };
    stream.set_nonblocking(false).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(120)))
        .unwrap();
    stream
}

/// When the firmware prints "done", quits Renode through its monitor: Renode disposes the
/// machine, and the peripheral ends the session with `bye`.
fn quit_when_done(uart: PathBuf, monitor: u16) -> JoinHandle<()> {
    std::thread::spawn(move || {
        let started = Instant::now();
        while started.elapsed() < Duration::from_secs(300) {
            let text = std::fs::read_to_string(&uart).unwrap_or_default();
            if text.contains("weft-cosim done") || text.contains("weft-cosim panic") {
                if let Ok(mut m) = TcpStream::connect(("127.0.0.1", monitor)) {
                    let _ = m.write_all(b"quit\n");
                    let mut rest = Vec::new();
                    let _ = m.read_to_end(&mut rest);
                }
                return;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    })
}

/// Runs the scheduler until every initiator is done (Renode said `bye`), at most 10 s simulated.
fn run_to_end(sched: &mut Scheduler) -> Result<(), String> {
    let mut end = SimTime::ZERO;
    while !sched.all_done() {
        end += Duration::from_millis(100);
        sched.run_until(end).map_err(|e| e.to_string())?;
        if end >= SimTime::from_nanos(10_000_000_000) {
            return Err("no end after 10 s simulated".into());
        }
    }
    Ok(())
}

/// @relation(PRT-017, scope=function)
#[test]
#[ignore = "needs Renode and the firmware: just cosim"]
fn renode_firmware_reads_the_eeprom_and_adc_models() {
    let elf = firmware();
    assert!(elf.exists(), "build the firmware first: {}", elf.display());
    let work = Path::new(env!("CARGO_TARGET_TMPDIR")).join("weft-cosim");
    let _ = std::fs::remove_dir_all(&work);
    std::fs::create_dir_all(&work).unwrap();

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let (script, uart) = write_scripts(&work, &elf, listener.local_addr().unwrap().port());
    let monitor = TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let mut renode = start_renode(&work, &script, monitor);

    let mut sched = scheduler();
    let stream = accept(&listener, &mut renode, &work);
    let log = std::fs::File::create(work.join("session.log")).unwrap();
    sched
        .spawn_external("renode", Logged { stream, log })
        .unwrap();
    let quitter = quit_when_done(uart.clone(), monitor);

    let result = run_to_end(&mut sched);
    if result.is_err() {
        let _ = renode.kill();
    }
    let status = renode.wait().unwrap();
    quitter.join().unwrap();
    let output = std::fs::read_to_string(&uart).unwrap_or_default();
    println!("UART: {output}");
    result.unwrap_or_else(|e| panic!("{e}; see {}", work.display()));
    assert!(status.success(), "Renode: {status}");

    let line = output
        .lines()
        .find(|l| l.starts_with("weft-cosim eeprom"))
        .expect("result line");
    assert!(
        line.contains("eeprom_write=true eeprom_read=true eeprom=aabbccdd wp_kept=aabbccdd"),
        "{line}"
    );
    assert!(line.contains(" adc=8000 "), "{line}");
    assert!(line.contains(" adc_irq=16000 "), "{line}");

    check_spi(&mut sched, &output);

    let uses = bus_uses(&sched.trace(), "renode");
    assert!(uses.len() >= 8, "{uses:?}");
    // The firmware's 6 ms delay between the EEPROM write and the read-back happened in Renode's
    // virtual time and shows on the hub clock.
    // Address 2 bytes and data 4 bytes at 100 kHz: 10 + 6 * 9 + 1 = 65 bit periods.
    let write_end = uses[0] + 650_000;
    assert!(uses[1] >= write_end + 6_000_000, "{uses:?}");
    assert!(uses[1] < write_end + 6_100_000, "{uses:?}");

    check_pins(&mut sched, &uses, line, &work);
}

/// The HAT with the ADC's inputs at 0.5 V (A0) and 1.0 V (A1), and another initiator next to
/// Renode: a pulse on ALERT before the firmware arms its interrupt, which Renode hears of at the
/// pulse's own times through the hub's next change.
fn scheduler() -> Scheduler {
    let board = kicad::parse(include_str!("fixtures/hat_spi.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    let mut sched = Scheduler::new(&board, &library, &rails).unwrap();
    sched.with_board(|b| {
        let adc = b.chip_mut::<Ads1115>("U1").unwrap();
        adc.set_input(0, 0.5);
        adc.set_input(1, 1.0);
    });
    sched
        .spawn("probe", |cx| {
            cx.delay(Duration::from_micros(8400));
            cx.drive("ALERT", Drive::Low);
            cx.delay(Duration::from_micros(100));
            cx.drive("ALERT", Drive::Released);
        })
        .unwrap();
    sched
}

/// The pins: WP driven from PB0, the probe's pulse heard in time, and the interrupt-driven read.
fn check_pins(sched: &mut Scheduler, uses: &[u64], line: &str, work: &Path) {
    // PB0 drove WP high around the protected write (uses[2]) and low again by the read-back.
    let wp = sched.with_board(|b| {
        b.edges_of("EEPROM_WP")
            .iter()
            .map(|e| (e.at.as_nanos(), e.state))
            .collect::<Vec<_>>()
    });
    let high = wp
        .iter()
        .position(|e| e.1 == NetState::High)
        .expect("WP high");
    assert!(wp[high].0 < uses[2], "{wp:?} {uses:?}");
    assert!(
        wp[high + 1..]
            .first()
            .is_some_and(|&(at, s)| s == NetState::Low && at > uses[2] && at <= uses[3]),
        "{wp:?} {uses:?}"
    );

    // The probe's pulse reached Renode at its own times: Renode synced exactly then.
    let session = std::fs::read_to_string(work.join("session.log")).unwrap();
    for (at, state) in [(8_400_000, "low"), (8_500_000, "high")] {
        let event = format!("sync {at}\n  <- event {at} /ALERT {state}\n");
        assert!(session.contains(&event), "no {event:?} in the session");
    }

    // The polled conversion (128 SPS, up to 10 % slow: at most 8.6 ms): the driver's first read
    // checks and starts it (uses[4], uses[5]), each further one checks once, the last finds it done.
    let polls: usize = field(line, "polls").parse().unwrap();
    let span = uses[polls + 5] - uses[5];
    assert!(
        (7_000_000..=9_500_000).contains(&span),
        "{span} ns, {polls} polls"
    );

    // Interrupt-driven: the firmware sleeps until ALERT/RDY falls. Renode synced at each
    // conversion's end, which the hub named, so the pin fell then and the firmware's next bus use
    // follows within the interrupt latency.
    let alerts: usize = field(line, "alerts").parse().unwrap();
    let fell = sched.with_board(|b| {
        b.edges_of("ALERT")
            .iter()
            .filter(|e| e.state == NetState::Low)
            .map(|e| e.at.as_nanos())
            .collect::<Vec<_>>()
    });
    assert!(
        fell.len() >= alerts && alerts >= 1,
        "{fell:?}, {alerts} interrupts"
    );
    for &at in &fell[fell.len() - alerts..] {
        let next = uses
            .iter()
            .find(|&&u| u >= at)
            .expect("a bus use after ALERT");
        println!("ALERT fell at {at} ns; the firmware used the bus at {next} ns");
        assert!(next - at < 20_000, "{} ns from ALERT to the bus", next - at);
    }
}

/// The SPI EEPROM (U4 on SPI1, chip select PA4): the driver read the EUI-48 and wrote a page; each
/// byte took 8 SCK periods at 1 MHz on the hub clock.
fn check_spi(sched: &mut Scheduler, output: &str) {
    let line = output
        .lines()
        .find(|l| l.starts_with("weft-cosim spi"))
        .expect("SPI line");
    assert_eq!(line, "weft-cosim spi_eui=0004a3123456 spi=01020304");
    let (page, cycles) = sched.with_board(|b| {
        let eeprom = b.chip::<Eeprom25>("U4").unwrap();
        (eeprom.memory()[0x20..0x24].to_vec(), eeprom.write_cycles())
    });
    assert_eq!((page.as_slice(), cycles), (&[1, 2, 3, 4][..], 1));
    let bytes: Vec<u64> = sched
        .trace()
        .iter()
        .filter(|e| e.what == "renode uses SCK")
        .map(|e| e.at.as_nanos())
        .collect();
    // One request per byte: READ, address, six EUI-48 bytes; WREN; WRITE, address, four bytes;
    // READ, address, four bytes; and a release at the end of each of the four transactions.
    assert_eq!(bytes.len(), 8 + 1 + 6 + 6 + 4, "{bytes:?}");
    assert!(bytes[1] - bytes[0] >= 8_000, "{bytes:?}");
}

/// The value of `name=` in the firmware's result line.
fn field<'a>(line: &'a str, name: &str) -> &'a str {
    line.split(' ')
        .find_map(|w| w.strip_prefix(name)?.strip_prefix('='))
        .unwrap_or_else(|| panic!("no {name} in {line}"))
}
