// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! 25-series SPI EEPROM (Microchip 25AA/25LC, ST M95, Atmel AT25 with the common command set),
//! after the 25AA02E48 datasheet (DS20002123).
//!
//! Instructions: READ (0x03), WRITE (0x02), WREN (0x06), WRDI (0x04), RDSR (0x05), WRSR (0x01).
//! A write needs the write enable latch (WEL), set by a WREN whose chip select rises after its
//! byte. Data is buffered within the page (the address wraps at the page end) and written when
//! chip select rises; then the write cycle (`t_WC`, 5 ms) runs, during which only RDSR is
//! answered (status bit 0, WIP), and WEL clears. WRSR sets the block protect bits BP1 and BP0
//! (none, upper quarter, upper half, all) the same way. Reads continue sequentially and wrap at
//! the end of memory. On the 25AA02E48 the upper quarter (0xC0 to 0xFF) is always protected and
//! holds a factory EUI-48 node address at 0xFA.
//!
//! Model choices: a write into a protected page (or with WEL clear) changes nothing and starts no
//! cycle, and clears WEL; MISO is 0xFF where the chip leaves it high-impedance. Not modelled: the
//! WP and HOLD pins, and power-up timing.

use std::time::Duration;

use super::{SimTime, SpiTarget};

const READ: u8 = 0x03;
const WRITE: u8 = 0x02;
const WRDI: u8 = 0x04;
const WREN: u8 = 0x06;
const RDSR: u8 = 0x05;
const WRSR: u8 = 0x01;

const WIP: u8 = 1 << 0;
const WEL: u8 = 1 << 1;
const BP_MASK: u8 = 0b1100;

/// MISO while the chip does not drive it.
const IDLE: u8 = 0xff;

/// Where a chip-select frame is.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Frame {
    /// Chip select high.
    Idle,
    /// Waiting for the instruction byte.
    Instruction,
    /// Address bytes still to come for READ or WRITE, and the address so far.
    Address {
        write: bool,
        left: usize,
        address: usize,
    },
    /// Reading from this address on.
    Read(usize),
    /// Writing into the page buffer at this address.
    Write(usize),
    /// RDSR: status on every following byte.
    Status,
    /// WRSR: the next byte is the new status.
    WriteStatus,
    /// WRSR's byte is in.
    StatusWritten(u8),
    /// A one-byte instruction (WREN, WRDI) whose effect waits for chip select to rise.
    Latch(bool),
    /// Anything else, or a further byte after a one-byte instruction: ignored.
    Ignored,
}

/// A 25-series SPI EEPROM.
#[derive(Debug, Clone)]
pub struct Eeprom25 {
    memory: Vec<u8>,
    page: usize,
    address_bytes: usize,
    write_cycle: Duration,
    /// Addresses from here on are always write-protected.
    protected_from: usize,
    status: u8,
    now: SimTime,
    busy_until: Option<SimTime>,
    frame: Frame,
    /// Page buffer of the current WRITE: (address, byte), applied when chip select rises.
    pending: Vec<(usize, u8)>,
    writes: usize,
}

impl Eeprom25 {
    /// An erased (0xFF) EEPROM of `size` bytes with `page`-byte pages. `None` unless both are
    /// powers of two, `page <= size` and `size <= 64 KiB`.
    pub fn new(size: usize, page: usize) -> Option<Self> {
        let valid =
            size.is_power_of_two() && page.is_power_of_two() && page <= size && size <= 64 * 1024;
        valid.then(|| Self {
            memory: vec![0xff; size],
            page,
            address_bytes: if size > 256 { 2 } else { 1 },
            write_cycle: Duration::from_millis(5),
            protected_from: size,
            status: 0,
            now: SimTime::ZERO,
            busy_until: None,
            frame: Frame::Idle,
            pending: Vec::new(),
            writes: 0,
        })
    }

    /// Sets the write cycle time `t_WC`.
    pub fn set_write_cycle(&mut self, t: Duration) {
        self.write_cycle = t;
    }

    /// Protects every address from `address` on, permanently (the 25AA02E48's upper quarter).
    pub fn protect_from(&mut self, address: usize) {
        self.protected_from = address.min(self.memory.len());
    }

    /// Stores bytes as the factory would, ignoring protection.
    pub fn program(&mut self, address: usize, data: &[u8]) {
        for (i, b) in data.iter().enumerate() {
            if let Some(slot) = self.memory.get_mut(address + i) {
                *slot = *b;
            }
        }
    }

    /// The memory contents.
    pub fn memory(&self) -> &[u8] {
        &self.memory
    }

    /// The status register: WIP, WEL, BP1 and BP0.
    pub fn status(&self) -> u8 {
        self.status | if self.busy() { WIP } else { 0 }
    }

    /// Completed write and write-status cycles so far.
    pub fn write_cycles(&self) -> usize {
        self.writes
    }

    fn busy(&self) -> bool {
        self.busy_until.is_some_and(|end| end > self.now)
    }

    /// The first protected address under the block protect bits and the permanent protection.
    fn protection_start(&self) -> usize {
        let size = self.memory.len();
        let bp = match (self.status & BP_MASK) >> 2 {
            0 => size,
            1 => size - size / 4,
            2 => size / 2,
            _ => 0,
        };
        bp.min(self.protected_from)
    }

    fn start_cycle(&mut self) {
        self.status &= !WEL;
        self.busy_until = Some(self.now + self.write_cycle);
        self.writes += 1;
    }
}

impl SpiTarget for Eeprom25 {
    fn advance(&mut self, now: SimTime) {
        self.now = self.now.max(now);
        if self.busy_until.is_some_and(|end| end <= self.now) {
            self.busy_until = None;
        }
    }

    fn next_event(&self) -> Option<SimTime> {
        self.busy_until
    }

    fn select(&mut self) {
        self.frame = Frame::Instruction;
        self.pending.clear();
    }

    /// @relation(PRT-018, scope=function)
    fn transfer(&mut self, mosi: u8) -> u8 {
        let size = self.memory.len();
        match std::mem::replace(&mut self.frame, Frame::Ignored) {
            Frame::Idle => {
                self.frame = Frame::Idle;
                IDLE
            }
            Frame::Instruction => {
                self.frame = match mosi {
                    RDSR => Frame::Status,
                    // While a cycle runs only RDSR is answered.
                    _ if self.busy() => Frame::Ignored,
                    READ | WRITE => Frame::Address {
                        write: mosi == WRITE,
                        left: self.address_bytes,
                        address: 0,
                    },
                    WREN => Frame::Latch(true),
                    WRDI => Frame::Latch(false),
                    WRSR => Frame::WriteStatus,
                    _ => Frame::Ignored,
                };
                IDLE
            }
            Frame::Address {
                write,
                left,
                address,
            } => {
                let address = ((address << 8) | usize::from(mosi)) % size;
                self.frame = match (left, write) {
                    (2.., _) => Frame::Address {
                        write,
                        left: left - 1,
                        address,
                    },
                    (_, true) => Frame::Write(address),
                    (_, false) => Frame::Read(address),
                };
                IDLE
            }
            Frame::Read(address) => {
                self.frame = Frame::Read((address + 1) % size);
                self.memory.get(address).copied().unwrap_or(IDLE)
            }
            Frame::Write(address) => {
                self.pending.retain(|(a, _)| *a != address);
                self.pending.push((address, mosi));
                let page_start = address - address % self.page;
                self.frame = Frame::Write(page_start + (address + 1 - page_start) % self.page);
                IDLE
            }
            Frame::Status => {
                self.frame = Frame::Status;
                self.status()
            }
            Frame::WriteStatus => {
                self.frame = Frame::StatusWritten(mosi);
                IDLE
            }
            Frame::Latch(_) | Frame::StatusWritten(_) | Frame::Ignored => IDLE,
        }
    }

    fn deselect(&mut self) {
        match std::mem::replace(&mut self.frame, Frame::Idle) {
            Frame::Latch(true) => self.status |= WEL,
            Frame::Latch(false) => self.status &= !WEL,
            Frame::Write(_) if self.status & WEL != 0 && !self.pending.is_empty() => {
                let protected = self.protection_start();
                if self.pending.iter().any(|(a, _)| *a >= protected) {
                    self.status &= !WEL;
                } else {
                    for (address, byte) in std::mem::take(&mut self.pending) {
                        if let Some(slot) = self.memory.get_mut(address) {
                            *slot = byte;
                        }
                    }
                    self.start_cycle();
                }
            }
            Frame::StatusWritten(value) if self.status & WEL != 0 => {
                self.status = (self.status & !BP_MASK) | (value & BP_MASK);
                self.start_cycle();
            }
            _ => {}
        }
        self.pending.clear();
    }
}
