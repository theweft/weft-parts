// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! External initiators (weft-design docs/23 §9): a scripted fake simulator talks the line
//! protocol over a real TCP socket, next to in-process initiators and the HAT's chip models.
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
use std::thread::JoinHandle;
use std::time::Duration;

use weft_parts::Library;
use weft_parts::board::{Rails, kicad};
use weft_parts::sim::{Ads1115, Drive, EdgeDir, Message, RunError, Scheduler, SimTime, TraceEntry};

fn scheduler() -> Scheduler {
    let board = kicad::parse(include_str!("fixtures/hat.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    Scheduler::new(&board, &library, &rails).unwrap()
}

const MS: u64 = 1_000_000;

fn ms(n: u64) -> SimTime {
    SimTime::from_nanos(n * MS)
}

/// The external simulator's end of the socket.
struct Fake {
    reader: BufReader<TcpStream>,
    writer: TcpStream,
}

impl Fake {
    /// Sends `line`; returns the `event` lines and the reply.
    fn ask(&mut self, line: &str) -> (Vec<String>, String) {
        writeln!(self.writer, "{line}").unwrap();
        let mut events = Vec::new();
        loop {
            let mut reply = String::new();
            assert!(self.reader.read_line(&mut reply).unwrap() > 0, "hub closed");
            let reply = reply.trim_end().to_owned();
            if reply.starts_with("event ") {
                events.push(reply);
            } else {
                return (events, reply);
            }
        }
    }

    /// Sends `line` and expects a reply without events.
    fn reply(&mut self, line: &str) -> String {
        let (events, reply) = self.ask(line);
        assert!(events.is_empty(), "unexpected {events:?}");
        reply
    }
}

/// Connects a fake simulator running `script` as external initiator `name`.
fn external<T: Send + 'static>(
    sched: &mut Scheduler,
    name: &str,
    script: impl FnOnce(Fake) -> T + Send + 'static,
) -> JoinHandle<T> {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let fake = std::thread::spawn(move || {
        let stream = TcpStream::connect(addr).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(30)))
            .unwrap();
        script(Fake {
            reader: BufReader::new(stream.try_clone().unwrap()),
            writer: stream,
        })
    });
    let (stream, _) = listener.accept().unwrap();
    sched.spawn_external(name, stream).unwrap();
    fake
}

/// ADS1115 configuration of the comparator scenario (tests/sched.rs): ALERT falls when the
/// first conversion of AIN0 at 0.5 V ends.
const ADS_CONFIG: [[u8; 3]; 3] = [[0x02, 0x0f, 0xa0], [0x03, 0x1b, 0x58], [0x01, 0x44, 0x80]];

fn hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    bytes.iter().fold(String::new(), |mut text, b| {
        write!(text, "{b:02x}").unwrap();
        text
    })
}

fn number(word: &str) -> u64 {
    word.parse().unwrap()
}

/// The EEPROM write, its read-back and the ALERT wait, as an in-process initiator: the times
/// the external simulator must see too.
fn native_times() -> (u64, u64, u64) {
    let mut sched = scheduler();
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));
    let out = Arc::new(Mutex::new(None));
    let seen = Arc::clone(&out);
    sched
        .spawn("native", move |cx| {
            cx.transfer("SDA", 0x50, &mut [Message::Write(&[0, 0, 0xaa, 0xbb])])
                .unwrap();
            let written = cx.now().as_nanos();
            cx.delay(Duration::from_millis(6));
            let mut data = [0; 2];
            cx.transfer(
                "SDA",
                0x50,
                &mut [Message::Write(&[0, 0]), Message::Read(&mut data)],
            )
            .unwrap();
            assert_eq!(data, [0xaa, 0xbb]);
            let read = cx.now().as_nanos();
            for bytes in ADS_CONFIG {
                cx.transfer("SDA", 0x48, &mut [Message::Write(&bytes)])
                    .unwrap();
            }
            let edge = cx
                .wait_edge("ALERT", EdgeDir::Falling, Some(Duration::from_millis(20)))
                .unwrap()
                .unwrap();
            *seen.lock().unwrap() = Some((written, read, edge.as_nanos()));
        })
        .unwrap();
    sched.run_until(ms(50)).unwrap();
    out.lock().unwrap().unwrap()
}

/// @relation(PRT-017, scope=function)
#[test]
fn an_external_simulator_sees_the_same_times_as_an_in_process_initiator() {
    let (written, read, edge) = native_times();
    let mut sched = scheduler();
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));
    let fake = external(&mut sched, "mcu", move |mut sim| {
        assert_eq!(sim.reply("hello 1 mcu"), "hello 1 0 0");
        let reply = sim.reply("i2c 0 SDA 0x50 w0000aabb");
        assert_eq!(reply, format!("ok {written}"));
        // After the EEPROM's write cycle: a combined write and read.
        let reply = sim.reply(&format!("i2c {} SDA 80 w0000 r2", written + 6 * MS));
        assert_eq!(reply, format!("ok {read} aabb"));
        let mut t = read;
        for bytes in ADS_CONFIG {
            let reply = sim.reply(&format!("i2c {t} SDA 0x48 w{}", hex(&bytes)));
            t = number(reply.strip_prefix("ok ").unwrap());
        }
        assert_eq!(
            sim.reply(&format!("wait {t} ALERT falling {}", 20 * MS)),
            format!("edge {edge}")
        );
        assert_eq!(
            sim.reply(&format!("net {edge} ALERT")),
            format!("ok {edge} low")
        );
        // An absent chip does not acknowledge; time still passes for the address byte.
        let reply = sim.reply(&format!("i2c {edge} SDA 0x23 r1"));
        assert!(reply.starts_with("nack "), "{reply}");
        sim.reply(&format!("bye {}", 40 * MS))
    });
    sched.run_until(ms(50)).unwrap();
    assert_eq!(fake.join().unwrap(), format!("ok {}", 40 * MS));
    assert!(sched.all_done());
}

/// `sync` names the next model event: syncing then delivers ALERT's edge at its own time, the
/// edge a wait would see.
/// @relation(PRT-017, scope=function)
#[test]
fn sync_names_the_next_model_event() {
    let (_, _, edge) = native_times();
    let mut sched = scheduler();
    sched.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));
    let fake = external(&mut sched, "mcu", move |mut sim| {
        sim.reply("hello 1 mcu");
        let reply = sim.reply("watch 0 ALERT");
        assert!(
            reply.starts_with("ok 0 ") && reply.ends_with(" high"),
            "{reply}"
        );
        let alert = reply.split(' ').nth(2).unwrap().to_owned();
        assert_eq!(sim.reply("sync 0"), "ok 0 -", "nothing runs on its own yet");
        // The EEPROM write and read-back of native_times, then the ADC configuration.
        let reply = sim.reply("i2c 0 SDA 0x50 w0000aabb");
        let written = number(reply.strip_prefix("ok ").unwrap());
        let reply = sim.reply(&format!("i2c {} SDA 80 w0000 r2", written + 6 * MS));
        let mut t = number(reply.split(' ').nth(1).unwrap());
        for bytes in ADS_CONFIG {
            let reply = sim.reply(&format!("i2c {t} SDA 0x48 w{}", hex(&bytes)));
            t = number(reply.strip_prefix("ok ").unwrap());
        }
        let reply = sim.reply(&format!("sync {t}"));
        let next = number(reply.split(' ').nth(2).unwrap());
        assert_eq!(next, edge, "the conversion's end");
        let (events, reply) = sim.ask(&format!("sync {next}"));
        assert_eq!(events, [format!("event {edge} {alert} low")]);
        assert!(reply.starts_with(&format!("ok {next} ")), "{reply}");
        sim.reply(&format!("bye {next}"))
    });
    sched.run_until(ms(50)).unwrap();
    assert!(fake.join().unwrap().starts_with("ok "));
}

/// `next` covers other initiators: syncing at each `next` hears of their edges at the edges' own
/// times, with nothing in between to poll.
/// @relation(PRT-017, scope=function)
#[test]
fn sync_names_other_initiators_next_change() {
    let mut sched = scheduler();
    pulse_alert(&mut sched);
    let fake = external(&mut sched, "mcu", |mut sim| {
        sim.reply("hello 1 mcu");
        let reply = sim.reply("watch 0 ALERT");
        let alert = reply.split(' ').nth(2).unwrap().to_owned();
        let mut transcript = Vec::new();
        let mut t = 0;
        loop {
            let (events, reply) = sim.ask(&format!("sync {t}"));
            transcript.extend(events);
            let next = reply.split(' ').nth(2).unwrap().to_owned();
            transcript.push(reply);
            let Ok(next) = next.parse() else { break };
            t = next;
        }
        sim.reply(&format!("bye {t}"));
        (alert, transcript)
    });
    sched.run_until(ms(20)).unwrap();
    let (alert, transcript) = fake.join().unwrap();
    assert_eq!(
        transcript,
        [
            format!("ok 0 {}", 5 * MS),
            format!("event {} {alert} low", 5 * MS),
            format!("ok {} {}", 5 * MS, 6 * MS),
            format!("event {} {alert} high", 6 * MS),
            format!("ok {} -", 6 * MS),
        ]
    );
}

/// A reaction at the very time of the external simulator's own drive comes with the next `sync`
/// at that time, and `next` says to sync then.
/// @relation(PRT-017, scope=function)
#[test]
fn reactions_at_the_same_time_come_with_a_sync_then() {
    let mut sched = scheduler();
    sched
        .spawn("echo", |cx| {
            let edge = cx
                .wait_edge("RDY", EdgeDir::Falling, None)
                .unwrap()
                .unwrap();
            assert_eq!(edge, cx.now());
            cx.drive("ALERT", Drive::Low);
        })
        .unwrap();
    let fake = external(&mut sched, "mcu", |mut sim| {
        sim.reply("hello 1 mcu");
        let alert = sim
            .reply("watch 0 ALERT")
            .split(' ')
            .nth(2)
            .unwrap()
            .to_owned();
        assert_eq!(
            sim.reply(&format!("drive {MS} RDY low")),
            format!("ok {MS}")
        );
        let (events, reply) = sim.ask(&format!("sync {MS}"));
        sim.reply(&format!("bye {MS}"));
        (alert, events, reply)
    });
    sched.run_until(ms(20)).unwrap();
    let (alert, events, reply) = fake.join().unwrap();
    assert_eq!(events, [format!("event {MS} {alert} low")]);
    assert_eq!(reply, format!("ok {MS} -"));
}

/// A controller that hands over one byte at a time (QEMU) sends an open transfer: `w +`,
/// `W<byte> +`, `r0 +`, `R1 +`, then the stop; it reads what one request reads, in the same bus
/// time, and an address NACK in the EEPROM's write cycle reaches it.
/// @relation(PRT-017, scope=function)
#[test]
fn i2c_can_come_byte_by_byte() {
    let mut sched = scheduler();
    let fake = external(&mut sched, "mcu", |mut sim| {
        sim.reply("hello 1 mcu");
        let whole = sim.reply("i2c 0 SDA 0x50 w0000 r2");
        let mut t: u64 = number(whole.split(' ').nth(1).unwrap());
        let mut bytes = String::new();
        for op in ["w +", "W00 +", "W00 +", "r0 +", "R1 +", "R1 +", ""] {
            let reply = sim.reply(format!("i2c {t} SDA 0x50 {op}").trim_end());
            let words: Vec<&str> = reply.split(' ').collect();
            assert_eq!(words[0], "ok", "{op}: {reply}");
            t = number(words[1]);
            if op.starts_with('R') {
                bytes.push_str(words[2]);
            }
        }
        let byte_time = t - number(whole.split(' ').nth(1).unwrap());
        // A write starts the write cycle: the address is not acknowledged until it ends.
        let write = sim.reply(&format!("i2c {t} SDA 0x50 w000012"));
        let t = number(write.split(' ').nth(1).unwrap());
        let polled = sim.reply(&format!("i2c {t} SDA 0x50 w +"));
        let t = number(polled.split(' ').nth(1).unwrap());
        let continued = sim.reply(&format!("i2c {t} SDA 0x50 R1"));
        (whole, bytes, byte_time, polled, continued)
    });
    let error = sched.run_until(ms(50)).unwrap_err();
    let (whole, bytes, byte_time, polled, continued) = fake.join().unwrap();
    // 2 + 10 + 2 * 9 + 10 + 2 * 9 + 1 SCL periods at 100 kHz.
    assert_eq!(whole, "ok 570000 ffff");
    assert_eq!(bytes, "ffff");
    assert_eq!(byte_time, 570_000, "the same bus time");
    assert!(polled.starts_with("nack "), "{polled}");
    assert!(
        continued.starts_with("err no open i2c transfer"),
        "{continued}"
    );
    assert!(matches!(error, RunError::External { .. }), "{error:?}");
}

/// An in-process initiator pulls ALERT low at 5 ms and releases it at 6 ms.
fn pulse_alert(sched: &mut Scheduler) {
    sched
        .spawn("probe", |cx| {
            cx.delay(Duration::from_millis(5));
            cx.drive("ALERT", Drive::Low);
            cx.delay(Duration::from_millis(1));
            cx.drive("ALERT", Drive::Released);
        })
        .unwrap();
}

/// Watched edges, then a drive by the external simulator: returns its transcript and the trace.
/// The external simulator is spawned first, so with a quantum it runs ahead of the probe.
fn watch_scenario(quantum: Duration) -> (Vec<String>, Vec<TraceEntry>) {
    let mut sched = scheduler();
    sched.set_quantum(quantum);
    let fake = external(&mut sched, "mcu", |mut sim| {
        let mut transcript = vec![sim.reply("hello 1 mcu")];
        for request in [
            "watch 0 ALERT".to_owned(),
            format!("sync {}", 7 * MS),
            format!("sync {}", 10 * MS),
            format!("drive {} RDY low", 11 * MS),
            format!("net {} RDY", 11 * MS),
            format!("bye {}", 12 * MS),
        ] {
            let (events, reply) = sim.ask(&request);
            transcript.extend(events);
            transcript.push(reply);
        }
        transcript
    });
    pulse_alert(&mut sched);
    sched.run_until(ms(20)).unwrap();
    (fake.join().unwrap(), sched.trace())
}

/// The full name of ALERT, from the first event line.
fn alert_name(transcript: &[String]) -> String {
    transcript
        .iter()
        .find(|l| l.starts_with("event "))
        .unwrap()
        .split(' ')
        .nth(2)
        .unwrap()
        .to_owned()
}

/// @relation(PRT-017, scope=function)
#[test]
fn watched_edges_come_before_the_reply_in_order() {
    let (transcript, _) = watch_scenario(Duration::ZERO);
    let alert = alert_name(&transcript);
    assert_eq!(
        transcript,
        [
            "hello 1 0 0".to_owned(),
            format!("ok 0 {alert} high"),
            format!("event {} {alert} low", 5 * MS),
            format!("event {} {alert} high", 6 * MS),
            format!("ok {} -", 7 * MS),
            format!("ok {} -", 10 * MS),
            format!("ok {}", 11 * MS),
            format!("ok {} low", 11 * MS),
            format!("ok {}", 12 * MS),
        ]
    );
}

/// With a quantum the external simulator runs ahead and hears of the pulse one sync late, still
/// in order and with the pulse's own times.
/// @relation(PRT-015, scope=function)
/// @relation(PRT-017, scope=function)
#[test]
fn with_a_quantum_edges_arrive_late_but_in_order() {
    let (transcript, _) = watch_scenario(Duration::from_millis(8));
    let alert = alert_name(&transcript);
    assert_eq!(
        transcript,
        [
            format!("hello 1 0 {}", 8 * MS),
            format!("ok 0 {alert} high"),
            // Ahead by the quantum: the probe has not run yet, so changes can come from 0 on.
            format!("ok {} 0", 7 * MS),
            format!("event {} {alert} low", 5 * MS),
            format!("event {} {alert} high", 6 * MS),
            format!("ok {} -", 10 * MS),
            format!("ok {}", 11 * MS),
            format!("ok {} low", 11 * MS),
            format!("ok {}", 12 * MS),
        ]
    );
}

/// A probe running ahead with a quantum makes the pulse before the external simulator watches;
/// the pulse is still after the watch's time, so it is reported, and only once its time is due.
/// @relation(PRT-017, scope=function)
#[test]
fn changes_made_ahead_of_time_are_held_until_due() {
    let mut sched = scheduler();
    sched.set_quantum(Duration::from_millis(8));
    pulse_alert(&mut sched); // first: runs to 6 ms before the external simulator starts
    let fake = external(&mut sched, "mcu", |mut sim| {
        sim.reply("hello 1 mcu");
        let mut transcript = Vec::new();
        for request in [
            "watch 0 ALERT".to_owned(),
            format!("sync {}", 5 * MS),
            format!("bye {}", 7 * MS),
        ] {
            let (events, reply) = sim.ask(&request);
            transcript.extend(events);
            transcript.push(reply);
        }
        transcript
    });
    sched.run_until(ms(20)).unwrap();
    let transcript = fake.join().unwrap();
    let alert = alert_name(&transcript);
    assert_eq!(
        transcript,
        [
            format!("ok 0 {alert} high"),
            format!("event {} {alert} low", 5 * MS),
            format!("ok {} -", 5 * MS),
            format!("event {} {alert} high", 6 * MS),
            format!("ok {}", 7 * MS),
        ]
    );
}

/// @relation(PRT-013, scope=function)
/// @relation(PRT-017, scope=function)
#[test]
fn the_same_session_gives_the_same_trace() {
    let first = watch_scenario(Duration::ZERO);
    for _ in 0..5 {
        assert_eq!(watch_scenario(Duration::ZERO), first);
    }
}

fn failing(
    script: impl FnOnce(Fake) -> Option<String> + Send + 'static,
) -> (RunError, Option<String>) {
    let mut sched = scheduler();
    let fake = external(&mut sched, "mcu", script);
    let error = sched.run_until(ms(20)).unwrap_err();
    (error, fake.join().unwrap())
}

/// @relation(PRT-017, scope=function)
#[test]
fn protocol_errors_and_disconnects_stop_the_run() {
    let (error, reply) = failing(|mut sim| {
        sim.reply("hello 1 mcu");
        sim.reply(&format!("sync {}", 2 * MS));
        Some(sim.reply(&format!("sync {MS}")))
    });
    let RunError::External { initiator, message } = error else {
        panic!("{error:?}");
    };
    assert_eq!(initiator, "mcu");
    assert!(message.contains("time went backwards"), "{message}");
    assert_eq!(reply.unwrap(), format!("err {message}"));

    let (error, reply) = failing(|mut sim| Some(sim.reply("hello 2 mcu")));
    assert!(error.to_string().contains("expected \"hello 1"), "{error}");
    assert!(reply.unwrap().starts_with("err "));

    let (error, _) = failing(|mut sim| {
        sim.reply("hello 1 mcu");
        Some(sim.reply("drive 0 NO_SUCH_NET low"))
    });
    assert!(error.to_string().contains("no net NO_SUCH_NET"), "{error}");

    let (error, _) = failing(|mut sim| {
        sim.reply("hello 1 mcu");
        None // the simulator crashes: the socket closes without bye
    });
    assert_eq!(
        error,
        RunError::External {
            initiator: "mcu".into(),
            message: "disconnected at 0".into()
        }
    );
}
