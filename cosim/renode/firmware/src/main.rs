// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Firmware for the Renode co-simulation test (weft-design docs/23 §9): an STM32F746 talks to
//! the HAT's EEPROM and ADC, which live in weft-parts behind the hub, through off-the-shelf
//! drivers (`eeprom24x`, `ads1x1x`) on a small driver for the STM32 I2C controller. Results go
//! to USART1 as one line, then `done`.
#![no_std]
#![no_main]

use core::fmt::Write as _;
use core::ptr::{read_volatile, write_volatile};

use ads1x1x::{Ads1x1x, TargetAddr, channel};
use cortex_m::delay::Delay;
use cortex_m_rt::entry;
use eeprom24x::{Eeprom24x, SlaveAddr};
use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

/// SysTick clock of Renode's stm32f746.repl.
const CORE_HZ: u32 = 216_000_000;

mod reg {
    pub const I2C1: usize = 0x4000_5400;
    pub const CR1: usize = 0x00;
    pub const CR2: usize = 0x04;
    pub const ISR: usize = 0x18;
    pub const ICR: usize = 0x1c;
    pub const RXDR: usize = 0x24;
    pub const TXDR: usize = 0x28;
    pub const USART1: usize = 0x4001_1000;
    pub const USART_CR1: usize = 0x00;
    pub const USART_ISR: usize = 0x1c;
    pub const USART_TDR: usize = 0x28;
}

fn rd(addr: usize) -> u32 {
    // SAFETY: a memory-mapped register of the STM32F746.
    unsafe { read_volatile(addr as *const u32) }
}

fn wr(addr: usize, value: u32) {
    // SAFETY: a memory-mapped register of the STM32F746.
    unsafe { write_volatile(addr as *mut u32, value) }
}

const ISR_TXIS: u32 = 1 << 1;
const ISR_RXNE: u32 = 1 << 2;
const ISR_NACKF: u32 = 1 << 4;
const ISR_STOPF: u32 = 1 << 5;
const ISR_TC: u32 = 1 << 6;

/// Polled driver for the STM32 "v2" I2C controller (F7, L4, G0, H7): one hardware transfer per
/// embedded-hal operation, repeated start between them, stop after the last.
struct StmI2c;

#[derive(Debug)]
struct Nack;

impl embedded_hal::i2c::Error for Nack {
    fn kind(&self) -> ErrorKind {
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown)
    }
}

impl StmI2c {
    fn new() -> Self {
        wr(reg::I2C1 + reg::CR1, 1); // PE
        Self
    }

    fn wait(&self, flags: u32) -> Result<u32, Nack> {
        loop {
            let isr = rd(reg::I2C1 + reg::ISR);
            if isr & ISR_NACKF != 0 {
                wr(reg::I2C1 + reg::ICR, ISR_NACKF | ISR_STOPF);
                return Err(Nack);
            }
            if isr & flags != 0 {
                return Ok(isr);
            }
        }
    }

    fn start(&self, address: u8, read: bool, len: usize, last: bool) {
        let mut cr2 = (u32::from(address) << 1) | ((len as u32 & 0xff) << 16) | (1 << 13);
        if read {
            cr2 |= 1 << 10;
        }
        if last {
            cr2 |= 1 << 25; // AUTOEND
        }
        wr(reg::I2C1 + reg::CR2, cr2);
    }
}

impl ErrorType for StmI2c {
    type Error = Nack;
}

impl I2c for StmI2c {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Nack> {
        let count = operations.len();
        for (i, op) in operations.iter_mut().enumerate() {
            let last = i + 1 == count;
            match op {
                Operation::Write(bytes) => {
                    self.start(address, false, bytes.len(), last);
                    for &b in bytes.iter() {
                        self.wait(ISR_TXIS)?;
                        wr(reg::I2C1 + reg::TXDR, u32::from(b));
                    }
                    self.wait(if last { ISR_STOPF } else { ISR_TC })?;
                }
                Operation::Read(buf) => {
                    self.start(address, true, buf.len(), last);
                    for b in buf.iter_mut() {
                        self.wait(ISR_RXNE)?;
                        *b = rd(reg::I2C1 + reg::RXDR) as u8;
                    }
                    self.wait(if last { ISR_STOPF } else { ISR_TC })?;
                }
            }
        }
        wr(reg::I2C1 + reg::ICR, ISR_STOPF);
        Ok(())
    }
}

struct Uart;

impl Uart {
    fn new() -> Self {
        wr(reg::USART1 + reg::USART_CR1, 1 | (1 << 3)); // USART enable, transmitter enable
        Self
    }
}

impl core::fmt::Write for Uart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            while rd(reg::USART1 + reg::USART_ISR) & (1 << 7) == 0 {}
            wr(reg::USART1 + reg::USART_TDR, u32::from(b));
        }
        Ok(())
    }
}

#[entry]
fn main() -> ! {
    let core = cortex_m::Peripherals::take().unwrap();
    let mut delay = Delay::new(core.SYST, CORE_HZ);
    let mut uart = Uart::new();
    let mut i2c = StmI2c::new();

    let mut eeprom = Eeprom24x::new_24x32(&mut i2c, SlaveAddr::default());
    let written = [0xaa, 0xbb, 0xcc, 0xdd];
    let write = eeprom.write_page(0x40, &written).is_ok();
    // The write cycle: the 24C32 does not answer for up to 5 ms. Renode's controller cannot
    // report a NACK, so wait instead of acknowledge polling.
    delay.delay_ms(6);
    let mut back = [0; 4];
    let read = eeprom.read_data(0x40, &mut back).is_ok();

    let mut adc = Ads1x1x::new_ads1115(&mut i2c, TargetAddr::default());
    let mut polls = 0u32;
    let value = loop {
        match adc.read(channel::SingleA0) {
            Ok(v) => break Some(v),
            Err(nb::Error::WouldBlock) => polls += 1,
            Err(nb::Error::Other(_)) => break None,
        }
    };

    let _ = writeln!(
        uart,
        "weft-cosim eeprom_write={write} eeprom_read={read} eeprom={:02x}{:02x}{:02x}{:02x} adc={} polls={polls}",
        back[0],
        back[1],
        back[2],
        back[3],
        value.unwrap_or(i16::MIN),
    );
    let _ = writeln!(uart, "weft-cosim done");
    loop {
        cortex_m::asm::wfi();
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    let _ = writeln!(Uart, "weft-cosim panic");
    loop {
        cortex_m::asm::wfi();
    }
}
