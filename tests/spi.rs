// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! SPI: the 25-series EEPROM model on an SPI bus, placed from a netlist, driven by an
//! off-the-shelf driver (`eeprom25aa02e48`) as an initiator, and by an external simulator one
//! byte at a time.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::indexing_slicing,
    clippy::panic,
    missing_docs
)]

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use eeprom25aa02e48::Eeprom25aa02e48;
use embedded_hal::delay::DelayNs;
use weft_parts::Library;
use weft_parts::board::{Rails, kicad};
use weft_parts::sim::{
    Clock, Eeprom25, RunError, Scheduler, SimTime, SpiBus, SpiOp, SpiTarget, VirtualClock,
};

const READ: u8 = 0x03;
const WRITE: u8 = 0x02;
const WREN: u8 = 0x06;
const WRDI: u8 = 0x04;
const RDSR: u8 = 0x05;
const WRSR: u8 = 0x01;

/// A bus at 1 MHz with a 25AA02E48 (as its chip file builds it) on chip select CS0.
fn bus() -> (SpiBus, VirtualClock) {
    let clock = VirtualClock::new();
    let mut bus = SpiBus::with_clock(clock.clone());
    let library = Library::builtin().unwrap();
    let chip = library.lookup("25AA02E48T-I/SN").unwrap().chip;
    let weft_parts::sim::Model::Spi(model) =
        weft_parts::sim::build(chip.sim.as_ref().unwrap()).unwrap()
    else {
        panic!("not an SPI model");
    };
    bus.attach("CS0", model).unwrap();
    (bus, clock)
}

fn command(bus: &mut SpiBus, bytes: &[u8]) {
    bus.transfer("CS0", &mut [SpiOp::Write(bytes)]).unwrap();
}

fn read(bus: &mut SpiBus, address: u8, n: usize) -> Vec<u8> {
    let mut data = vec![0; n];
    bus.transfer(
        "CS0",
        &mut [SpiOp::Write(&[READ, address]), SpiOp::Read(&mut data)],
    )
    .unwrap();
    data
}

fn status(bus: &mut SpiBus) -> u8 {
    let mut s = [0; 1];
    bus.transfer("CS0", &mut [SpiOp::Write(&[RDSR]), SpiOp::Read(&mut s)])
        .unwrap();
    s[0]
}

fn eeprom(bus: &SpiBus) -> &Eeprom25 {
    bus.target::<Eeprom25>("CS0").unwrap()
}

/// @relation(PRT-018, scope=function)
#[test]
fn a_write_needs_the_latch_and_takes_the_write_cycle() {
    let (mut bus, clock) = bus();
    command(&mut bus, &[WRITE, 0x10, 0xaa]);
    assert_eq!(read(&mut bus, 0x10, 1), [0xff], "no WREN: ignored");
    assert_eq!(status(&mut bus), 0);

    command(&mut bus, &[WREN]);
    assert_eq!(status(&mut bus), 0b10, "WEL");
    command(&mut bus, &[WRDI]);
    assert_eq!(status(&mut bus), 0, "WRDI clears WEL");

    command(&mut bus, &[WREN]);
    let start = clock.now();
    command(&mut bus, &[WRITE, 0x10, 0xaa, 0xbb]);
    // Four bytes at 1 MHz.
    assert_eq!(clock.now(), start + Duration::from_micros(32));
    assert_eq!(status(&mut bus), 0b01, "WIP, WEL cleared");
    assert_eq!(
        read(&mut bus, 0x10, 2),
        [0xff, 0xff],
        "only RDSR while busy"
    );
    let end = bus.next_event().unwrap();
    assert_eq!(
        end,
        start + Duration::from_micros(32) + Duration::from_millis(5)
    );
    clock.advance_to(end);
    assert_eq!(status(&mut bus), 0);
    assert_eq!(read(&mut bus, 0x10, 2), [0xaa, 0xbb]);
    assert_eq!(eeprom(&bus).write_cycles(), 1);
}

/// @relation(PRT-018, scope=function)
#[test]
fn pages_wrap_and_reads_continue() {
    let (mut bus, clock) = bus();
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRITE, 0x1e, 1, 2, 3, 4]);
    clock.advance(Duration::from_millis(5));
    // 0x1e, 0x1f, then back to the page start 0x10.
    assert_eq!(read(&mut bus, 0x1e, 2), [1, 2]);
    assert_eq!(read(&mut bus, 0x10, 2), [3, 4]);
    // Reads wrap at the end of memory: 0xff, then 0x00.
    let wrapped = read(&mut bus, 0xff, 2);
    assert_eq!(wrapped, [0x56, 0xff], "last EUI-48 byte, then address 0");
}

/// @relation(PRT-018, scope=function)
#[test]
fn the_upper_quarter_and_block_protection_keep_their_data() {
    let (mut bus, clock) = bus();
    assert_eq!(
        read(&mut bus, 0xfa, 6),
        [0x00, 0x04, 0xa3, 0x12, 0x34, 0x56]
    );
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRITE, 0xf0, 0]);
    assert_eq!(status(&mut bus), 0, "no cycle, WEL cleared");
    assert_eq!(read(&mut bus, 0xfa, 1), [0x00]);
    assert_eq!(eeprom(&bus).write_cycles(), 0);

    // BP = 10: the upper half.
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRSR, 0b1000]);
    clock.advance(Duration::from_millis(5));
    assert_eq!(status(&mut bus), 0b1000);
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRITE, 0x80, 7]);
    assert_eq!(read(&mut bus, 0x80, 1), [0xff], "protected by BP");
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRITE, 0x70, 7]);
    clock.advance(Duration::from_millis(5));
    assert_eq!(read(&mut bus, 0x70, 1), [7], "below the protected half");
}

/// One byte per call with the chip kept selected is the same transaction.
/// @relation(PRT-018, scope=function)
#[test]
fn a_transaction_can_come_byte_by_byte() {
    let (mut bus, clock) = bus();
    let mut whole = [0; 6];
    bus.transfer(
        "CS0",
        &mut [SpiOp::Write(&[READ, 0xfa]), SpiOp::Read(&mut whole)],
    )
    .unwrap();
    let mut parts = Vec::new();
    for (i, b) in [READ, 0xfa, 0, 0, 0, 0, 0, 0].into_iter().enumerate() {
        let mut byte = [b];
        bus.transfer_part("CS0", &mut [SpiOp::TransferInPlace(&mut byte)], i < 7)
            .unwrap();
        parts.push(byte[0]);
    }
    assert_eq!(parts[2..], whole);
    assert_eq!(bus.selected(), None);
    assert_eq!(clock.now(), SimTime::ZERO + Duration::from_micros(128));
}

fn board_scheduler() -> Scheduler {
    let board = kicad::parse(include_str!("fixtures/spi.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    Scheduler::new(&board, &library, &rails).unwrap()
}

/// @relation(PRT-018, scope=function)
#[test]
fn spi_chips_are_placed_from_the_netlist() {
    let board = kicad::parse(include_str!("fixtures/spi.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    let sim =
        weft_parts::sim::BoardSim::new(&board, &library, &rails, VirtualClock::new()).unwrap();
    assert_eq!(sim.spi_placement("U1"), Some(("/SCK", "/CS0")));
    assert_eq!(sim.spi_placement("U2"), Some(("/SCK", "/CS1")));
    assert_eq!(sim.placement("U1"), None, "not on I2C");
    assert!(sim.skipped().is_empty(), "{:?}", sim.skipped());
    assert!(sim.chip::<Eeprom25>("U2").is_some());
}

/// The off-the-shelf driver as an initiator: EUI-48, a page write, the write cycle as a delay,
/// and the second chip untouched.
/// @relation(PRT-018, scope=function)
#[test]
fn an_embedded_hal_driver_runs_against_the_model() {
    let mut sched = board_scheduler();
    let out = Arc::new(Mutex::new(None));
    let seen = Arc::clone(&out);
    sched
        .spawn("driver", move |mut cx| {
            let mut eeprom = Eeprom25aa02e48::new(cx.spi("SCK", "CS0"));
            let eui = eeprom.read_eui48().unwrap();
            let start = cx.now();
            eeprom.write_page(0x20, &[1, 2, 3, 4]).unwrap();
            let written = cx.now();
            cx.delay_ms(5);
            let mut back = [0; 4];
            eeprom.read(0x20, &mut back).unwrap();
            let mut other = Eeprom25aa02e48::new(cx.spi("SCK", "CS1"));
            let mut untouched = [0; 4];
            other.read(0x20, &mut untouched).unwrap();
            *seen.lock().unwrap() = Some((
                eui,
                written.saturating_duration_since(start),
                back,
                untouched,
            ));
        })
        .unwrap();
    sched
        .run_until(SimTime::ZERO + Duration::from_millis(20))
        .unwrap();
    let (eui, took, back, untouched) = out.lock().unwrap().take().unwrap();
    assert_eq!(eui, [0x00, 0x04, 0xa3, 0x12, 0x34, 0x56]);
    // WREN (1 byte), then WRITE, address and 4 data bytes: 7 bytes at 1 MHz.
    assert_eq!(took, Duration::from_micros(56));
    assert_eq!(back, [1, 2, 3, 4]);
    assert_eq!(untouched, [0xff; 4]);
}

/// An external simulator sending one byte per request with `+` sees what one request sees.
/// @relation(PRT-017, scope=function)
/// @relation(PRT-018, scope=function)
#[test]
fn an_external_simulator_can_send_spi_byte_by_byte() {
    let mut sched = board_scheduler();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let client = std::thread::spawn(move || {
        let stream = TcpStream::connect(addr).unwrap();
        let mut reader = BufReader::new(stream.try_clone().unwrap());
        let mut writer = stream;
        let mut ask = |request: &str| {
            writeln!(writer, "{request}").unwrap();
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            line.trim_end().to_owned()
        };
        ask("hello 1 mcu");
        let whole = ask("spi 0 SCK CS0 w03fa r6");
        let mut t: u64 = whole.split(' ').nth(1).unwrap().parse().unwrap();
        let mut bytes = Vec::new();
        for (i, b) in ["03", "fa", "00", "00", "00", "00", "00", "00"]
            .iter()
            .enumerate()
        {
            let more = if i < 7 { " +" } else { "" };
            let reply = ask(&format!("spi {t} SCK CS0 x{b}{more}"));
            let words: Vec<&str> = reply.split(' ').collect();
            t = words[1].parse().unwrap();
            bytes.push(words[2].to_owned());
        }
        let unknown = ask(&format!("spi {t} SCK CS7 r1"));
        (whole, bytes.concat(), unknown)
    });
    let (stream, _) = listener.accept().unwrap();
    sched.spawn_external("mcu", stream).unwrap();
    let error = sched
        .run_until(SimTime::ZERO + Duration::from_millis(5))
        .unwrap_err();
    let (whole, bytes, unknown) = client.join().unwrap();
    // 8 bytes at 1 MHz.
    assert_eq!(whole, "ok 64000 0004a3123456");
    assert_eq!(bytes, "ffff0004a3123456");
    assert!(
        unknown.starts_with("err no SPI target selected by CS7"),
        "{unknown}"
    );
    assert!(matches!(error, RunError::External { .. }), "{error:?}");
}

/// The model's write cycle shows as a model event a scheduler can wait for.
#[test]
fn the_write_cycle_is_a_model_event() {
    let (mut bus, _) = bus();
    command(&mut bus, &[WREN]);
    command(&mut bus, &[WRITE, 0, 1]);
    let target: &dyn SpiTarget = bus.target_dyn("CS0").unwrap();
    assert_eq!(target.next_event(), bus.next_event());
}
