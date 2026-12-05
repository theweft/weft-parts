// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! SPI: models on one SCK/MOSI/MISO bus, each selected by its own chip-select net.

use std::any::Any;
use std::collections::BTreeMap;
use std::time::Duration;

use super::{Clock, ClockDomain, SimTime, SpiTarget, VirtualClock};

/// Default SCK frequency: 1 MHz, which every SPI chip here supports.
pub const DEFAULT_SPI_HZ: u64 = 1_000_000;

/// One operation of an SPI transaction, as in embedded-hal's `SpiDevice`.
#[derive(Debug)]
pub enum SpiOp<'a> {
    /// Clock these bytes out on MOSI, ignoring MISO.
    Write(&'a [u8]),
    /// Clock in this many bytes from MISO, sending 0x00.
    Read(&'a mut [u8]),
    /// Full duplex: send the second buffer, receive into the first; the shorter one is padded
    /// (0x00 out, bytes in dropped).
    Transfer(&'a mut [u8], &'a [u8]),
    /// Full duplex in place: each byte is sent and replaced by the byte received.
    TransferInPlace(&'a mut [u8]),
    /// Wait with chip select held.
    Delay(Duration),
}

/// No model on the chip-select net of a transfer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NoTarget(pub String);

impl std::fmt::Display for NoTarget {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "no SPI target selected by {}", self.0)
    }
}

impl std::error::Error for NoTarget {}

/// Two targets on one chip-select net.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChipSelectInUse(pub String);

/// An SPI bus with models attached by chip-select net.
///
/// A transaction selects its target, clocks every byte in 8 SCK periods (MOSI and MISO at the
/// same time) and releases the target, starting at the clock's time or when the previous
/// transaction ended, if that is later; at the end the bus moves the clock there. The target sees
/// each byte at the time its first bit is clocked. Mode (CPOL, CPHA) and bit order are not
/// modelled; setup and hold times neither. A transaction can keep its target selected
/// ([`transfer_part`](Self::transfer_part)), for an external simulator that sends one byte per
/// request.
pub struct SpiBus {
    targets: BTreeMap<String, Box<dyn SpiTarget>>,
    clock: Box<dyn Clock>,
    sck: ClockDomain,
    last_end: SimTime,
    selected: Option<String>,
}

impl std::fmt::Debug for SpiBus {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SpiBus")
            .field("chip_selects", &self.targets.keys())
            .field("sck", &self.sck)
            .field("selected", &self.selected)
            .finish_non_exhaustive()
    }
}

impl Default for SpiBus {
    fn default() -> Self {
        Self::new()
    }
}

impl SpiBus {
    /// An empty bus with its own [`VirtualClock`] at 1 MHz.
    pub fn new() -> Self {
        Self::with_clock(VirtualClock::new())
    }

    /// An empty bus at 1 MHz that takes the time from `clock`.
    /// @relation(PRT-018, scope=function)
    pub fn with_clock(clock: impl Clock + 'static) -> Self {
        Self {
            targets: BTreeMap::new(),
            clock: Box::new(clock),
            sck: ClockDomain::nominal(DEFAULT_SPI_HZ),
            last_end: SimTime::ZERO,
            selected: None,
        }
    }

    /// The SCK clock.
    pub fn speed(&self) -> ClockDomain {
        self.sck
    }

    /// Sets the SCK clock.
    pub fn set_speed(&mut self, sck: ClockDomain) {
        self.sck = sck;
    }

    /// When the last transaction (or part of one) ended.
    pub fn busy_until(&self) -> SimTime {
        self.last_end
    }

    /// The chip-select net of the target a [`transfer_part`](Self::transfer_part) left selected.
    pub fn selected(&self) -> Option<&str> {
        self.selected.as_deref()
    }

    /// The earliest [`SpiTarget::next_event`] of all models.
    pub fn next_event(&self) -> Option<SimTime> {
        self.targets.values().filter_map(|t| t.next_event()).min()
    }

    /// Advances every model to the clock's current time.
    pub fn sync(&mut self) {
        let now = self.clock.now().max(self.last_end);
        for target in self.targets.values_mut() {
            target.advance(now);
        }
    }

    /// Attaches a model selected by net `cs`.
    ///
    /// # Errors
    /// When another model already uses the net.
    pub fn attach(&mut self, cs: &str, target: Box<dyn SpiTarget>) -> Result<(), ChipSelectInUse> {
        if self.targets.contains_key(cs) {
            return Err(ChipSelectInUse(cs.to_owned()));
        }
        self.targets.insert(cs.to_owned(), target);
        Ok(())
    }

    /// The model selected by `cs`, whatever its type.
    pub fn target_dyn(&self, cs: &str) -> Option<&dyn SpiTarget> {
        self.targets.get(cs).map(AsRef::as_ref)
    }

    /// The model selected by `cs`, whatever its type.
    pub fn target_dyn_mut(&mut self, cs: &str) -> Option<&mut dyn SpiTarget> {
        match self.targets.get_mut(cs) {
            Some(target) => Some(target.as_mut()),
            None => None,
        }
    }

    /// The model selected by `cs`, if it is a `T`.
    pub fn target<T: SpiTarget>(&self, cs: &str) -> Option<&T> {
        let target: &dyn Any = self.targets.get(cs)?.as_ref();
        target.downcast_ref()
    }

    /// The model selected by `cs`, if it is a `T`.
    pub fn target_mut<T: SpiTarget>(&mut self, cs: &str) -> Option<&mut T> {
        let target: &mut dyn Any = self.targets.get_mut(cs)?.as_mut();
        target.downcast_mut()
    }

    /// Runs one transaction: select, the operations, release.
    ///
    /// # Errors
    /// When no model is selected by `cs`.
    /// @relation(PRT-018, scope=function)
    pub fn transfer(&mut self, cs: &str, ops: &mut [SpiOp<'_>]) -> Result<(), NoTarget> {
        self.transfer_part(cs, ops, false)
    }

    /// Runs operations with `cs` selected; selects it first unless it still is, and releases it
    /// at the end unless `keep_selected`. Selecting another chip releases the one still selected.
    ///
    /// # Errors
    /// When no model is selected by `cs`.
    /// @relation(PRT-018, scope=function)
    pub fn transfer_part(
        &mut self,
        cs: &str,
        ops: &mut [SpiOp<'_>],
        keep_selected: bool,
    ) -> Result<(), NoTarget> {
        if !self.targets.contains_key(cs) {
            return Err(NoTarget(cs.to_owned()));
        }
        let start = self.clock.now().max(self.last_end);
        if self.selected.as_deref().is_some_and(|s| s != cs) {
            self.release_at(start);
        }
        let sck = self.sck;
        let Some(target) = self.targets.get_mut(cs) else {
            return Err(NoTarget(cs.to_owned()));
        };
        if self.selected.is_none() {
            target.advance(start);
            target.select();
            self.selected = Some(cs.to_owned());
        }
        let mut bits = 0u64;
        let mut waited = Duration::ZERO;
        let mut byte = |mosi: u8, bits: &mut u64, waited: Duration| {
            target.advance(start + sck.cycles(*bits) + waited);
            *bits += 8;
            target.transfer(mosi)
        };
        for op in ops.iter_mut() {
            match op {
                SpiOp::Write(bytes) => {
                    for b in *bytes {
                        byte(*b, &mut bits, waited);
                    }
                }
                SpiOp::Read(buffer) => {
                    for slot in buffer.iter_mut() {
                        *slot = byte(0, &mut bits, waited);
                    }
                }
                SpiOp::Transfer(read, write) => {
                    for i in 0..read.len().max(write.len()) {
                        let miso = byte(write.get(i).copied().unwrap_or(0), &mut bits, waited);
                        if let Some(slot) = read.get_mut(i) {
                            *slot = miso;
                        }
                    }
                }
                SpiOp::TransferInPlace(buffer) => {
                    for slot in buffer.iter_mut() {
                        *slot = byte(*slot, &mut bits, waited);
                    }
                }
                SpiOp::Delay(d) => waited += *d,
            }
        }
        let end = start + sck.cycles(bits) + waited;
        self.last_end = end;
        if !keep_selected {
            self.release_at(end);
        }
        self.clock.advance_to(end);
        Ok(())
    }

    /// Releases the selected target now (or when the last transaction ended), if any.
    pub fn release(&mut self) {
        let at = self.clock.now().max(self.last_end);
        self.release_at(at);
    }

    fn release_at(&mut self, at: SimTime) {
        if let Some(cs) = self.selected.take()
            && let Some(target) = self.targets.get_mut(&cs)
        {
            target.advance(at);
            target.deselect();
        }
    }
}
