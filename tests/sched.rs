// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Event scheduler: initiators next to the HAT's chip models, in deterministic virtual time.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::indexing_slicing,
    clippy::panic,
    missing_docs
)]

use std::sync::{Arc, Mutex};
use std::time::Duration;

use ads1x1x::{Ads1x1x, TargetAddr, channel};
use weft_parts::Library;
use weft_parts::board::{Rails, kicad};
use weft_parts::sim::{
    Ads1115, At24, Cx, EdgeDir, Message, NetState, RunError, Scheduler, SimTime, TraceEntry,
};

fn scheduler() -> Scheduler {
    let board = kicad::parse(include_str!("fixtures/hat.net"), &[]).unwrap();
    let library = Library::builtin().unwrap();
    let rails = Rails::from_parts(&board, &library);
    Scheduler::new(&board, &library, &rails).unwrap()
}

fn ms(n: u64) -> SimTime {
    SimTime::ZERO + Duration::from_millis(n)
}

/// ADS1115 at 0x48: AIN0 at 0.5 V (code 8000), `Hi_thresh` 7000, continuous conversion with the
/// comparator, so ALERT falls when the first conversion ends. Returns that time.
fn start_comparing(cx: &Cx) -> SimTime {
    cx.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 0.5));
    for bytes in [[0x02, 0x0f, 0xa0], [0x03, 0x1b, 0x58], [0x01, 0x44, 0x80]] {
        cx.transfer("SDA", 0x48, &mut [Message::Write(&bytes)])
            .unwrap();
    }
    cx.with_board(|b| b.bus("SDA").unwrap().next_event().unwrap())
}

/// @relation(PRT-016, scope=function)
#[test]
fn a_wait_resumes_at_the_edge() {
    let mut sched = scheduler();
    let seen = Arc::new(Mutex::new(None));
    let out = Arc::clone(&seen);
    sched
        .spawn("reader", move |cx| {
            let done = start_comparing(&cx);
            let edge = cx
                .wait_edge("ALERT", EdgeDir::Falling, Some(Duration::from_millis(20)))
                .unwrap();
            *out.lock().unwrap() = Some((done, edge, cx.now(), cx.net("ALERT")));
        })
        .unwrap();
    sched.run_until(ms(50)).unwrap();
    let (done, edge, now, level) = seen.lock().unwrap().unwrap();
    assert_eq!(
        edge,
        Some(done),
        "resumed by the edge at the conversion's end"
    );
    assert_eq!(now, done);
    assert_eq!(level, Some(NetState::Low));
    assert!(sched.all_done());
    assert_eq!(sched.now(), ms(50));
}

/// @relation(PRT-016, scope=function)
#[test]
fn a_wait_times_out_exactly() {
    let mut sched = scheduler();
    let seen = Arc::new(Mutex::new(None));
    let out = Arc::clone(&seen);
    sched
        .spawn("waiter", move |cx| {
            cx.delay(Duration::from_micros(3));
            let edge = cx
                .wait_edge("RDY", EdgeDir::Any, Some(Duration::from_millis(7)))
                .unwrap();
            *out.lock().unwrap() = Some((edge, cx.now()));
        })
        .unwrap();
    sched.run_until(ms(20)).unwrap();
    assert_eq!(
        *seen.lock().unwrap(),
        Some((
            None,
            SimTime::ZERO + Duration::from_micros(3) + Duration::from_millis(7)
        ))
    );
}

/// @relation(PRT-013, scope=function)
#[test]
fn model_events_come_before_initiators_at_the_same_time() {
    let mut sched = scheduler();
    let seen = Arc::new(Mutex::new(None));
    let out = Arc::clone(&seen);
    sched
        .spawn("poller", move |cx| {
            let done = start_comparing(&cx);
            cx.delay(done.saturating_duration_since(cx.now()));
            assert_eq!(cx.now(), done);
            // The conversion that ends now is already visible.
            *out.lock().unwrap() = cx.net("ALERT");
        })
        .unwrap();
    sched.run_until(ms(50)).unwrap();
    assert_eq!(*seen.lock().unwrap(), Some(NetState::Low));
}

/// @relation(PRT-013, scope=function)
#[test]
fn initiators_due_at_the_same_time_run_first_in_first_out() {
    let mut sched = scheduler();
    for name in ["a", "b", "c"] {
        sched
            .spawn(name, |cx| {
                for _ in 0..3 {
                    cx.delay(Duration::from_millis(1));
                }
            })
            .unwrap();
    }
    sched.run_until(ms(10)).unwrap();
    let runs: Vec<String> = sched
        .trace()
        .into_iter()
        .filter_map(|e| e.what.strip_prefix("run ").map(str::to_owned))
        .collect();
    assert_eq!(runs.join(""), "abcabcabcabc");
}

/// Two initiators share the I2C bus: one writes the EEPROM and polls through its write cycles,
/// one waits for the ADC's ALERT and reads the result.
fn busy_bus_scenario() -> (Vec<TraceEntry>, Vec<u8>, u16) {
    let mut sched = scheduler();
    let result = Arc::new(Mutex::new(0u16));
    let out = Arc::clone(&result);
    sched
        .spawn("eeprom", |cx| {
            for page in 0..4u8 {
                let mut bytes = vec![0x00, page * 32];
                bytes.extend((0..32).map(|i| page.wrapping_mul(32).wrapping_add(i)));
                cx.transfer("SDA", 0x50, &mut [Message::Write(&bytes)])
                    .unwrap();
                // Acknowledge polling: the address is not acknowledged during `t_WR`.
                while cx
                    .transfer("SDA", 0x50, &mut [Message::Write(&[0x00])])
                    .is_err()
                {
                    cx.delay(Duration::from_micros(300));
                }
            }
        })
        .unwrap();
    sched
        .spawn("adc", move |cx| {
            start_comparing(&cx);
            cx.wait_edge("ALERT", EdgeDir::Falling, None).unwrap();
            let mut raw = [0u8; 2];
            cx.transfer(
                "SDA",
                0x48,
                &mut [Message::Write(&[0x00]), Message::Read(&mut raw)],
            )
            .unwrap();
            *out.lock().unwrap() = u16::from_be_bytes(raw);
        })
        .unwrap();
    sched.run_until(ms(100)).unwrap();
    assert!(sched.all_done(), "{:?}", sched.waiting());
    let memory = sched.with_board(|b| b.chip::<At24>("U2").unwrap().memory()[..128].to_vec());
    let code = *result.lock().unwrap();
    (sched.trace(), memory, code)
}

/// @relation(PRT-013, scope=function)
#[test]
fn the_same_run_gives_the_same_trace() {
    let (first, memory, code) = busy_bus_scenario();
    assert_eq!(memory, (0..128).collect::<Vec<u8>>());
    assert_eq!(code, 8000);
    assert!(first.len() > 50, "{}", first.len());
    for _ in 0..10 {
        assert_eq!(busy_bus_scenario().0, first);
    }
}

/// @relation(PRT-014, scope=function)
#[test]
fn an_embedded_hal_driver_runs_as_an_initiator() {
    let mut sched = scheduler();
    let seen = Arc::new(Mutex::new(None));
    let out = Arc::clone(&seen);
    sched
        .spawn("ads1x1x", move |cx| {
            cx.with_board(|b| b.chip_mut::<Ads1115>("U1").unwrap().set_input(0, 1.0));
            let mut adc = Ads1x1x::new_ads1115(cx.i2c("SDA"), TargetAddr::default());
            let value = nb::block!(adc.read(channel::SingleA0)).unwrap();
            *out.lock().unwrap() = Some((value, cx.now()));
        })
        .unwrap();
    sched.run_until(ms(100)).unwrap();
    let (value, at) = seen.lock().unwrap().unwrap();
    assert_eq!(value, 16000);
    // One conversion at the default 128 SPS, plus the driver's own reads.
    assert!(
        at >= SimTime::ZERO + Duration::from_nanos(7_812_500),
        "{at}"
    );
    assert!(at < ms(10), "{at}");
}

fn resumptions(quantum: Duration) -> usize {
    let mut sched = scheduler();
    sched.set_quantum(quantum);
    sched
        .spawn("ticker", |cx| {
            for _ in 0..100 {
                cx.delay(Duration::from_micros(100));
            }
        })
        .unwrap();
    sched.run_until(ms(20)).unwrap();
    let trace = sched.trace();
    // No run starts more than one quantum after the previous one.
    let runs: Vec<SimTime> = trace
        .iter()
        .filter(|e| e.what == "run ticker")
        .map(|e| e.at)
        .collect();
    for pair in runs.windows(2) {
        let gap = pair[1].saturating_duration_since(pair[0]);
        assert!(
            gap <= quantum + Duration::from_micros(100),
            "{gap:?} > {quantum:?}"
        );
    }
    runs.len()
}

/// @relation(PRT-015, scope=function)
#[test]
fn a_quantum_saves_handovers() {
    assert_eq!(resumptions(Duration::ZERO), 101, "start plus one per delay");
    let decoupled = resumptions(Duration::from_millis(1));
    assert!((10..=12).contains(&decoupled), "{decoupled}");
}

/// @relation(PRT-013, scope=function)
#[test]
fn a_panicking_initiator_stops_the_run() {
    let mut sched = scheduler();
    sched
        .spawn("faulty", |cx| {
            cx.delay(Duration::from_millis(1));
            panic!("driver gave up");
        })
        .unwrap();
    let error = sched.run_until(ms(5)).unwrap_err();
    assert_eq!(
        error,
        RunError::Panicked {
            initiator: "faulty".to_owned(),
            message: "driver gave up".to_owned()
        }
    );
    assert!(sched.all_done());
}

/// @relation(PRT-016, scope=function)
#[test]
fn initiators_left_waiting_are_reported_and_dropped_cleanly() {
    let mut sched = scheduler();
    sched
        .spawn("forever", |cx| {
            cx.wait_edge("LDAC", EdgeDir::Falling, None).unwrap();
            unreachable!("nothing drives LDAC");
        })
        .unwrap();
    sched
        .spawn("typo", |cx| {
            assert!(cx.wait_edge("NO_SUCH_NET", EdgeDir::Any, None).is_err());
        })
        .unwrap();
    sched.run_until(ms(5)).unwrap();
    assert_eq!(sched.waiting(), ["forever waits for Falling on /LDAC"]);
    assert!(!sched.all_done());
    drop(sched); // unwinds the waiting thread instead of hanging
}
