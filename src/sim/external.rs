// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! External initiators: another simulator (QEMU with `-icount`, Renode, a script) joins a
//! [`Scheduler`](super::Scheduler) over a byte stream (weft-design docs/23 §9). See
//! [`Scheduler::spawn_external`](super::Scheduler::spawn_external).
//!
//! # Protocol (version 1)
//!
//! Text lines (UTF-8, `\n`), one request, then one reply. Times are absolute simulated
//! nanoseconds; every request after `hello` carries the external simulator's time `t`, which
//! never goes backwards. The hub lets `t` pass for the initiator (following the quantum rule),
//! then acts at `t`.
//!
//! | Request | Reply |
//! |---|---|
//! | `hello 1 <name>` | `hello 1 <now> <quantum>` |
//! | `sync <t>` | `ok <t> <next>\|-` |
//! | `i2c <t> <bus> <addr> <op>... [+]`, op `w<hex>`, `r<count>`, first op also `W<hex>` or `R<count>` | `ok <end> <hex per read>...` or `nack <end>` |
//! | `spi <t> <bus> <cs> <op>... [+]`, op `w<hex>`, `r<count>`, `x<hex>` or `d<ns>` | `ok <end> <hex per r and x>...` |
//! | `drive <t> <net> high\|low\|released` | `ok <t>` |
//! | `net <t> <net>` | `ok <t> high\|low\|floating\|contention\|none` |
//! | `watch <t> <net>` | `ok <t> <full name> high\|low\|floating\|contention` |
//! | `wait <t> <net> rising\|falling\|any [<timeout>]` | `edge <at>` or `timeout <at>` |
//! | `bye <t>` | `ok <t>`, and the initiator ends |
//!
//! Before every reply the hub sends `event <at> <net> <state>` for each change of a watched net
//! after the `watch` and no later than the reply's time that it has not sent yet, ordered by time.
//! A change another initiator made ahead of time (with a quantum) waits until the external
//! simulator's time reaches it, so the simulator never hears of its own future. Anything else (bad syntax, time going backwards, an unknown
//! net or bus, the stream closing before `bye`) is answered with `err <message>` where possible
//! and stops the run with [`RunError::External`](super::RunError::External).
//!
//! `i2c` runs a transfer: every op is a message, starting with a (repeated) start. A final `+`
//! leaves the transfer open (no stop); the next `i2c` request to the same address continues it,
//! where an uppercase first op (`W`, `R`) continues the open message itself (no repeated start),
//! and a request without ops and without `+` sends the stop. So a controller that hands over one
//! byte at a time (QEMU's I2C slave interface) sends `w +`, then `W<byte> +` for each byte, then
//! the stop.
//!
//! `spi` runs a transaction on the bus on SCK net `bus` with the chip selected by net `cs`: `w`
//! writes, `r` reads (sending 0x00), `x` sends and receives at once, `d` waits with the chip
//! selected. A final `+` keeps the chip selected after the request, and the next `spi` request to
//! it continues the transaction, so a simulator that only sees one byte at a time can send them
//! one by one; a request without ops and without `+` just releases it.
//!
//! `next` in the reply to `sync` is the earliest time anything else can change a net: a model
//! changing state on its own (an ADC conversion ending) or another initiator resuming; `-` if
//! nothing is due. With quantum zero a `sync` also lets the initiators due at `t` run first, so a
//! reaction at `t` to the external simulator's own drive is in the reply. An external simulator
//! that syncs at every `next` hears of every edge at the edge's own time, without polling. With a
//! quantum, `next` can lie before `t`: the simulator runs ahead and hears of changes late
//! (weft-design docs/23 §3.4). `watch` answers with the net's full name, which event lines use,
//! and its state now.
//!
//! The external simulator's lookahead is how far it runs between requests: with quantum `q` it
//! sees another party's edges up to `q` late (docs/23 §3.4), and it decides how often to `sync`.

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::time::Duration;

use super::sched::Cx;
use super::{Drive, Edge, EdgeDir, Message, NetState, SimTime, SpiOp};

/// Protocol version spoken by this hub.
pub const PROTOCOL_VERSION: u32 = 1;

/// Why an external initiator stopped the run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExternalError(pub String);

impl std::fmt::Display for ExternalError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ExternalError {}

fn fail<T>(message: impl Into<String>) -> Result<T, ExternalError> {
    Err(ExternalError(message.into()))
}

struct Session<'a> {
    cx: &'a Cx,
    /// Reply lines not yet written to the stream.
    out: Vec<u8>,
    /// The external simulator's time after the last reply.
    time: SimTime,
    /// Watched nets (full names) and when the watch started: its time and the number of board
    /// edges then. A change counts if it is later, or at the same time but made afterwards.
    watched: BTreeMap<String, (SimTime, usize)>,
    /// Board edges already looked at.
    edges_seen: usize,
    /// Changes of watched nets not sent yet (later than the external simulator's time).
    pending: Vec<Edge>,
}

impl Session<'_> {
    fn send(&mut self, line: &str) {
        self.out.extend_from_slice(line.as_bytes());
        self.out.push(b'\n');
    }

    /// Sends the due changes of watched nets (up to the external simulator's time), then `line`.
    fn reply(&mut self, line: &str) {
        let first = self.edges_seen;
        let (edges, seen) = self.cx.edges_since(first);
        self.edges_seen = seen;
        let watched = &self.watched;
        self.pending.extend(
            edges
                .into_iter()
                .zip(first..)
                .filter(|(e, index)| {
                    watched
                        .get(&e.net)
                        .is_some_and(|&(t, n)| e.at > t || (e.at == t && *index >= n))
                })
                .map(|(e, _)| e),
        );
        // Stable: changes at the same time keep the order they happened in.
        self.pending.sort_by_key(|e| e.at);
        let due = self.pending.partition_point(|e| e.at <= self.time);
        for edge in self.pending.drain(..due).collect::<Vec<_>>() {
            self.send(&format!(
                "event {} {} {}",
                edge.at.as_nanos(),
                edge.net,
                state_word(edge.state)
            ));
        }
        self.send(line);
    }

    /// Moves to the request's time `t`: never backwards, then lets the time pass.
    fn advance(&mut self, t: &str) -> Result<SimTime, ExternalError> {
        let t = SimTime::from_nanos(number(t)?);
        if t < self.time {
            return fail(format!(
                "time went backwards: {} after {}",
                t.as_nanos(),
                self.time.as_nanos()
            ));
        }
        let local = self.cx.now();
        if t > local {
            self.cx.delay(t.saturating_duration_since(local));
        }
        self.time = t;
        Ok(t)
    }

    fn net_name(&self, label: &str) -> Result<String, ExternalError> {
        self.cx
            .net_full_name(label)
            .map_or_else(|| fail(format!("no net {label}")), Ok)
    }

    /// Handles one request; `Ok(false)` after `bye`.
    fn handle(&mut self, line: &str) -> Result<bool, ExternalError> {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["sync", t] => {
                let t = self.advance(t)?;
                self.cx.yield_at_now();
                let next = self
                    .cx
                    .next_change()
                    .map_or_else(|| "-".to_owned(), |n| n.as_nanos().to_string());
                self.reply(&format!("ok {} {next}", t.as_nanos()));
            }
            ["i2c", t, bus, addr, ops @ ..] => self.i2c(t, bus, addr, ops)?,
            ["spi", t, bus, cs, ops @ ..] => self.spi(t, bus, cs, ops)?,
            ["drive", t, net, level] => {
                let drive = match *level {
                    "high" => Drive::High,
                    "low" => Drive::Low,
                    "released" => Drive::Released,
                    _ => return fail(format!("unknown drive {level}")),
                };
                let t = self.advance(t)?;
                if !self.cx.drive(net, drive) {
                    return fail(format!("no net {net}"));
                }
                self.reply(&format!("ok {}", t.as_nanos()));
            }
            ["net", t, net] => {
                let t = self.advance(t)?;
                self.net_name(net)?;
                let state = self.cx.net(net).map_or("none", state_word);
                self.reply(&format!("ok {} {state}", t.as_nanos()));
            }
            ["watch", t, net] => {
                let t = self.advance(t)?;
                let name = self.net_name(net)?;
                // Changes made ahead of time by initiators with a quantum, already on the board.
                let (earlier, now_seen) = self.cx.edges_since(0);
                if !self.watched.contains_key(&name) {
                    self.pending.extend(
                        earlier
                            .into_iter()
                            .take(self.edges_seen)
                            .filter(|e| e.net == name && e.at > t),
                    );
                    // Edges made since the last reply but at or before `t` are older than the
                    // watch; the next pull starts after them for this net.
                    self.watched.insert(name.clone(), (t, now_seen));
                }
                let state = self.cx.net(net).map_or("none", state_word);
                self.reply(&format!("ok {} {name} {state}", t.as_nanos()));
            }
            ["wait", t, net, dir, timeout @ ..] => {
                let dir = match *dir {
                    "rising" => EdgeDir::Rising,
                    "falling" => EdgeDir::Falling,
                    "any" => EdgeDir::Any,
                    _ => return fail(format!("unknown edge {dir}")),
                };
                let timeout = match timeout {
                    [] => None,
                    [ns] => Some(Duration::from_nanos(number(ns)?)),
                    _ => return fail(format!("bad request: {line}")),
                };
                self.advance(t)?;
                let woken = self
                    .cx
                    .wait_edge(net, dir, timeout)
                    .or_else(|e| fail(e.to_string()))?;
                self.time = self.cx.now();
                let word = if woken.is_some() { "edge" } else { "timeout" };
                self.reply(&format!("{word} {}", self.time.as_nanos()));
            }
            ["bye", t] => {
                let t = self.advance(t)?;
                self.reply(&format!("ok {}", t.as_nanos()));
                return Ok(false);
            }
            _ => return fail(format!("bad request: {line}")),
        }
        Ok(true)
    }

    fn spi(&mut self, t: &str, bus: &str, cs: &str, ops: &[&str]) -> Result<(), ExternalError> {
        enum Op {
            Write(Vec<u8>),
            Read(Vec<u8>),
            Exchange(Vec<u8>),
            Delay(Duration),
        }
        let (ops, keep) = match ops {
            [rest @ .., "+"] => (rest, true),
            _ => (ops, false),
        };
        // Parsed before any time passes: a bad request changes nothing.
        let mut parsed = Vec::new();
        for op in ops {
            parsed.push(if let Some(hex) = op.strip_prefix('w') {
                Op::Write(from_hex(hex)?)
            } else if let Some(count) = op.strip_prefix('r') {
                let count = usize::try_from(number(count)?).or_else(|_| fail("read too long"))?;
                Op::Read(vec![0; count])
            } else if let Some(hex) = op.strip_prefix('x') {
                Op::Exchange(from_hex(hex)?)
            } else if let Some(ns) = op.strip_prefix('d') {
                Op::Delay(Duration::from_nanos(number(ns)?))
            } else {
                return fail(format!("bad spi operation {op}"));
            });
        }
        self.advance(t)?;
        if !self.cx.has_spi_bus(bus) {
            return fail(format!("no SPI bus {bus}"));
        }
        let mut spi_ops: Vec<SpiOp<'_>> = parsed
            .iter_mut()
            .map(|op| match op {
                Op::Write(bytes) => SpiOp::Write(bytes),
                Op::Read(buffer) => SpiOp::Read(buffer),
                Op::Exchange(buffer) => SpiOp::TransferInPlace(buffer),
                Op::Delay(d) => SpiOp::Delay(*d),
            })
            .collect();
        let result = self.cx.spi_part(bus, cs, &mut spi_ops, keep);
        drop(spi_ops);
        if let Err(e) = result {
            return fail(e.to_string());
        }
        let end = self.cx.now();
        self.time = end;
        let mut line = format!("ok {}", end.as_nanos());
        for op in &parsed {
            if let Op::Read(bytes) | Op::Exchange(bytes) = op {
                line.push(' ');
                line.push_str(&to_hex(bytes));
            }
        }
        self.reply(&line);
        Ok(())
    }

    fn i2c(&mut self, t: &str, bus: &str, addr: &str, ops: &[&str]) -> Result<(), ExternalError> {
        let address = u16::try_from(number(addr)?).or_else(|_| fail("address too large"))?;
        let (ops, keep_open) = match ops {
            [rest @ .., "+"] => (rest, true),
            _ => (ops, false),
        };
        // Parsed before any time passes: a bad request changes nothing.
        let mut writes = Vec::new();
        let mut reads = Vec::new();
        let mut kinds = Vec::new();
        let mut continue_first = false;
        for (i, op) in ops.iter().enumerate() {
            let continues = op.starts_with(['W', 'R']);
            if continues && i > 0 {
                return fail(format!("only the first op can continue: {op}"));
            }
            continue_first |= continues;
            if let Some(hex) = op.strip_prefix(['w', 'W']) {
                kinds.push(true);
                writes.push(from_hex(hex)?);
            } else if let Some(count) = op.strip_prefix(['r', 'R']) {
                let count = usize::try_from(number(count)?).or_else(|_| fail("read too long"))?;
                kinds.push(false);
                reads.push(vec![0; count]);
            } else {
                return fail(format!("bad i2c operation {op}"));
            }
        }
        self.advance(t)?;
        if !self.cx.has_bus(bus) {
            return fail(format!("no bus {bus}"));
        }
        let mut write_iter = writes.iter();
        let mut read_iter = reads.iter_mut();
        let mut messages: Vec<Message<'_>> = kinds
            .iter()
            .filter_map(|&write| {
                if write {
                    write_iter.next().map(|w| Message::Write(w))
                } else {
                    read_iter.next().map(|r| Message::Read(r))
                }
            })
            .collect();
        let result = if keep_open || continue_first || ops.is_empty() {
            self.cx
                .transfer_part(bus, address, &mut messages, continue_first, keep_open)
        } else {
            self.cx.transfer(bus, address, &mut messages).map_err(Some)
        };
        drop(messages);
        if let Err(None) = result {
            return fail(format!("no open i2c transfer to continue at {addr}"));
        }
        let end = self.cx.now();
        self.time = end;
        let line = match result {
            Ok(()) => {
                let mut line = format!("ok {}", end.as_nanos());
                for read in &reads {
                    line.push(' ');
                    line.push_str(&to_hex(read));
                }
                line
            }
            Err(_) => format!("nack {}", end.as_nanos()),
        };
        self.reply(&line);
        Ok(())
    }
}

fn state_word(state: NetState) -> &'static str {
    match state {
        NetState::High => "high",
        NetState::Low => "low",
        NetState::Floating => "floating",
        NetState::Contention => "contention",
    }
}

/// A decimal number, or hexadecimal with `0x`.
fn number(text: &str) -> Result<u64, ExternalError> {
    let parsed = match text.strip_prefix("0x") {
        Some(hex) => u64::from_str_radix(hex, 16),
        None => text.parse(),
    };
    parsed.or_else(|_| fail(format!("not a number: {text}")))
}

fn from_hex(text: &str) -> Result<Vec<u8>, ExternalError> {
    if !text.len().is_multiple_of(2) {
        return fail(format!("odd number of hex digits: {text}"));
    }
    (0..text.len())
        .step_by(2)
        .map(|i| {
            text.get(i..i + 2)
                .and_then(|b| u8::from_str_radix(b, 16).ok())
                .map_or_else(|| fail(format!("not hex: {text}")), Ok)
        })
        .collect()
}

fn to_hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut text = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        let _ = write!(text, "{b:02x}");
    }
    text
}

/// Serves one external simulator on `stream` as the initiator `cx`, until it says `bye`.
///
/// # Errors
/// On a protocol violation, an I/O error, or the stream closing before `bye`; the external
/// simulator gets `err <message>` first where the stream still works.
/// @relation(PRT-017, scope=function)
pub fn serve<S: Read + Write>(cx: &Cx, stream: S) -> Result<(), ExternalError> {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    let read_line = |reader: &mut BufReader<S>, line: &mut String| {
        line.clear();
        match reader.read_line(line) {
            Ok(0) => fail(format!("disconnected at {}", cx.now().as_nanos())),
            Ok(_) => Ok(line.trim_end().to_owned()),
            Err(e) => fail(format!("read failed: {e}")),
        }
    };
    let hello = read_line(&mut reader, &mut line)?;
    let words: Vec<&str> = hello.split_whitespace().collect();
    let accepted =
        matches!(words.as_slice(), ["hello", v, _name] if *v == PROTOCOL_VERSION.to_string());
    let (edges_seen, now, quantum) = {
        let (_, seen) = cx.edges_since(usize::MAX);
        (seen, cx.now(), cx.quantum())
    };
    let mut session = Session {
        cx,
        out: Vec::new(),
        time: now,
        watched: BTreeMap::new(),
        edges_seen,
        pending: Vec::new(),
    };
    let mut result = if accepted {
        session.send(&format!(
            "hello {PROTOCOL_VERSION} {} {}",
            now.as_nanos(),
            quantum.as_nanos()
        ));
        Ok(())
    } else {
        fail(format!(
            "expected \"hello {PROTOCOL_VERSION} <name>\", got: {hello}"
        ))
    };
    while result.is_ok() {
        flush(&mut reader, &mut session.out)?;
        let request = read_line(&mut reader, &mut line)?;
        match session.handle(&request) {
            Ok(true) => {}
            Ok(false) => break,
            Err(e) => result = Err(e),
        }
    }
    if let Err(e) = &result {
        session.send(&format!("err {e}"));
    }
    flush(&mut reader, &mut session.out)?;
    result
}

/// Writes the buffered reply lines to the stream.
fn flush<S: Read + Write>(
    reader: &mut BufReader<S>,
    out: &mut Vec<u8>,
) -> Result<(), ExternalError> {
    let stream = reader.get_mut();
    stream
        .write_all(out)
        .and_then(|()| stream.flush())
        .or_else(|e| fail(format!("write failed: {e}")))?;
    out.clear();
    Ok(())
}
