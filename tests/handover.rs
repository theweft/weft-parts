// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Handover benchmark (weft-design docs/23 §7 step 2): what a baton handover between initiators
//! costs, how many a firmware-like workload needs per simulated second with and without a
//! quantum, and what an external initiator's round trip over TCP costs.
//!
//! Timing depends on the machine, so these are ignored tests that print a table (the fastest of
//! five runs each) and check only the counts: `just bench` (release build).
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::indexing_slicing,
    clippy::panic,
    clippy::cast_precision_loss,
    missing_docs
)]

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::time::{Duration, Instant};

use ads1x1x::{Ads1x1x, TargetAddr, channel};
use weft_parts::Library;
use weft_parts::board::{Rails, kicad};
use weft_parts::sim::{Ads1115, Drive, Scheduler, SimTime};

fn scheduler() -> Scheduler {
    let board = kicad::parse(include_str!("fixtures/hat.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    Scheduler::new(&board, &library, &rails).unwrap()
}

/// Baton handovers in a run: every time the scheduler resumes an initiator.
fn handovers(sched: &Scheduler) -> usize {
    sched
        .trace()
        .iter()
        .filter(|e| e.what.starts_with("run "))
        .count()
}

struct Row {
    what: String,
    handovers: usize,
    simulated: Duration,
    wall: Duration,
}

/// Runs `f` `n` times; returns the fastest run (the least disturbed by the machine).
fn best_of(n: usize, f: impl Fn() -> Row) -> Row {
    (0..n).map(|_| f()).min_by_key(|r| r.wall).unwrap()
}

impl Row {
    fn print(&self) {
        let per_sim_s = self.handovers as f64 / self.simulated.as_secs_f64();
        let ns = self.wall.as_nanos() as f64 / self.handovers.max(1) as f64;
        let speed = self.simulated.as_secs_f64() / self.wall.as_secs_f64();
        println!(
            "| {} | {} | {:.0} | {:.0} | {:.2} | {:.2} |",
            self.what,
            self.handovers,
            per_sim_s,
            ns,
            self.wall.as_secs_f64() * 1000.0,
            speed
        );
    }
}

fn header() {
    println!(
        "| Workload | Handovers | per simulated s | wall ns per handover | wall ms | simulated s per wall s |"
    );
    println!("|---|---|---|---|---|---|");
}

/// Two initiators that only delay, 1 µs apart: every delay is a handover (quantum zero). The
/// cost of the baton alone.
fn ping_pong(rounds: u32) -> Row {
    let mut sched = scheduler();
    for name in ["ping", "pong"] {
        sched
            .spawn(name, move |cx| {
                for _ in 0..rounds {
                    cx.delay(Duration::from_micros(1));
                }
            })
            .unwrap();
    }
    let simulated = Duration::from_micros(u64::from(rounds) + 1);
    let start = Instant::now();
    sched.run_until(SimTime::ZERO + simulated).unwrap();
    let wall = start.elapsed();
    assert!(sched.all_done());
    Row {
        what: "two initiators, 1 µs delays".into(),
        handovers: handovers(&sched),
        simulated,
        wall,
    }
}

/// Firmware-like: the `ads1x1x` driver polls single-shot conversions back to back over the
/// simulated I2C bus, while a test bench toggles LDAC every millisecond.
fn firmware_like(quantum: Duration, simulated: Duration) -> Row {
    let mut sched = scheduler();
    sched.set_quantum(quantum);
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));
    sched
        .spawn("driver", move |cx| {
            let mut adc = Ads1x1x::new_ads1115(cx.i2c("SDA"), TargetAddr::default());
            while cx.now() < SimTime::ZERO + simulated {
                assert_eq!(nb::block!(adc.read(channel::SingleA0)).unwrap(), 8000);
            }
        })
        .unwrap();
    sched
        .spawn("bench", move |cx| {
            let mut high = false;
            while cx.now() < SimTime::ZERO + simulated {
                cx.delay(Duration::from_millis(1));
                high = !high;
                cx.drive("LDAC", if high { Drive::High } else { Drive::Low });
            }
        })
        .unwrap();
    let start = Instant::now();
    sched
        .run_until(SimTime::ZERO + simulated + Duration::from_millis(20))
        .unwrap();
    let wall = start.elapsed();
    assert!(sched.all_done(), "{:?}", sched.waiting());
    Row {
        what: format!("ads1x1x polling + bench, quantum {quantum:?}"),
        handovers: handovers(&sched),
        simulated,
        wall,
    }
}

/// An external initiator over TCP on localhost: `requests` syncs 1 µs apart, one round trip each.
fn external(requests: u64) -> Row {
    let mut sched = scheduler();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let client = std::thread::spawn(move || {
        let stream = TcpStream::connect(addr).unwrap();
        stream.set_nodelay(true).unwrap();
        let mut reader = BufReader::new(stream.try_clone().unwrap());
        let mut writer = stream;
        let mut line = String::new();
        let mut ask = |request: &str| {
            writeln!(writer, "{request}").unwrap();
            line.clear();
            reader.read_line(&mut line).unwrap();
            assert!(
                line.starts_with("ok ") || line.starts_with("hello "),
                "{line}"
            );
        };
        ask("hello 1 bench");
        for t in 1..=requests {
            ask(&format!("sync {}", t * 1000));
        }
        ask(&format!("bye {}", requests * 1000));
    });
    let (stream, _) = listener.accept().unwrap();
    stream.set_nodelay(true).unwrap();
    sched.spawn_external("bench", stream).unwrap();
    let simulated = Duration::from_micros(requests);
    let start = Instant::now();
    while !sched.all_done() {
        sched
            .run_until(SimTime::ZERO + simulated + Duration::from_millis(1))
            .unwrap();
    }
    let wall = start.elapsed();
    client.join().unwrap();
    Row {
        what: "external initiator over TCP, sync every 1 µs".into(),
        handovers: handovers(&sched),
        simulated,
        wall,
    }
}

/// @relation(PRT-013, scope=function)
/// @relation(PRT-015, scope=function)
/// @relation(PRT-017, scope=function)
#[test]
#[ignore = "benchmark: just bench"]
fn handover_benchmark() {
    header();
    let row = best_of(5, || ping_pong(100_000));
    // Each delay hands over, plus each initiator's start.
    assert_eq!(row.handovers, 200_002);
    row.print();

    let simulated = Duration::from_secs(1);
    let mut previous = usize::MAX;
    for quantum in [
        Duration::ZERO,
        Duration::from_micros(10),
        Duration::from_micros(100),
        Duration::from_millis(1),
        Duration::from_millis(10),
    ] {
        let row = best_of(5, || firmware_like(quantum, simulated));
        assert!(
            row.handovers <= previous,
            "a larger quantum never hands over more"
        );
        previous = row.handovers;
        row.print();
    }

    let row = best_of(5, || external(20_000));
    // Each sync resumes the bridge once, plus its start: nothing else is due at its times.
    assert_eq!(row.handovers, 20_001);
    row.print();
}
