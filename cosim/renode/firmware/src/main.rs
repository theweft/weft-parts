// SPDX-FileCopyrightText: 2026 The weft authors
// SPDX-License-Identifier: MIT

//! Firmware for the Renode co-simulation test (weft-design docs/23 §9): an STM32F746 talks to
//! the HAT's EEPROM and ADC, which live in weft-parts behind the hub, through off-the-shelf
//! drivers (`eeprom24x`, `ads1x1x`) on a small driver for the STM32 I2C controller. PB0 drives
//! the EEPROM's write protect; the ADC's ALERT/RDY reaches PA0 and interrupts through EXTI0.
//! The 25AA02E48 SPI EEPROM sits on SPI1 with its chip select on PA4, driven by the
//! `eeprom25aa02e48` crate. Results go to USART1 as one line, then `done`.
#![no_std]
#![no_main]

use core::fmt::Write as _;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, Ordering};

use ads1x1x::{Ads1x1x, ComparatorQueue, TargetAddr, channel};
use cortex_m::delay::Delay;
use cortex_m_rt::{entry, exception};
use eeprom24x::{Eeprom24x, SlaveAddr};
use eeprom25aa02e48::Eeprom25aa02e48;
use embedded_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};
use embedded_hal::spi::{self, SpiDevice};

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
    pub const GPIOA: usize = 0x4002_0000;
    pub const GPIOB: usize = 0x4002_0400;
    pub const SPI1: usize = 0x4001_3000;
    pub const SPI_CR1: usize = 0x00;
    pub const SPI_SR: usize = 0x08;
    pub const SPI_DR: usize = 0x0c;
    pub const GPIO_MODER: usize = 0x00;
    pub const GPIO_BSRR: usize = 0x18;
    pub const EXTI: usize = 0x4001_3c00;
    pub const EXTI_IMR: usize = 0x00;
    pub const EXTI_FTSR: usize = 0x0c;
    pub const EXTI_PR: usize = 0x14;
    pub const NVIC_ISER0: usize = 0xe000_e100;
}

/// EXTI line 0's interrupt number; SYSCFG maps line 0 to PA0 from reset.
const EXTI0_IRQ: i16 = 6;

/// EXTI0 interrupts taken.
static ALERTS: AtomicU32 = AtomicU32::new(0);

/// Drives PB0 (the EEPROM's WP) as a push-pull output.
fn write_protect(on: bool) {
    let moder = rd(reg::GPIOB + reg::GPIO_MODER);
    wr(reg::GPIOB + reg::GPIO_MODER, (moder & !0b11) | 0b01);
    wr(reg::GPIOB + reg::GPIO_BSRR, if on { 1 } else { 1 << 16 });
}

/// Clears a pending EXTI0 and unmasks it on falling edges (ALERT/RDY is active low).
fn arm_alert() {
    wr(reg::EXTI + reg::EXTI_PR, 1);
    wr(reg::EXTI + reg::EXTI_FTSR, 1);
    wr(reg::EXTI + reg::EXTI_IMR, 1);
    wr(reg::NVIC_ISER0, 1 << EXTI0_IRQ);
}

/// Sleeps until the next ALERT interrupt.
fn wait_alert(seen: u32) {
    loop {
        cortex_m::interrupt::disable();
        if ALERTS.load(Ordering::Relaxed) != seen {
            // SAFETY: interrupts were enabled before.
            unsafe { cortex_m::interrupt::enable() };
            return;
        }
        // Wakes on the pending interrupt even with interrupts masked; it runs once they are on.
        cortex_m::asm::wfi();
        // SAFETY: interrupts were enabled before.
        unsafe { cortex_m::interrupt::enable() };
    }
}

#[exception]
unsafe fn DefaultHandler(irqn: i16) {
    if irqn == EXTI0_IRQ {
        wr(reg::EXTI + reg::EXTI_PR, 1);
        ALERTS.fetch_add(1, Ordering::Relaxed);
    }
}

fn rd(addr: usize) -> u32 {
    // SAFETY: a memory-mapped register of the STM32F746.
    unsafe { read_volatile(addr as *const u32) }
}

fn wr(addr: usize, value: u32) {
    // SAFETY: a memory-mapped register of the STM32F746.
    unsafe { write_volatile(addr as *mut u32, value) }
}

/// Polled driver for the STM32 SPI controller (SPI1, master, 8-bit frames) with its chip select
/// on PA4 as a GPIO: one transaction per embedded-hal `SpiDevice::transaction`.
struct StmSpi;

impl StmSpi {
    fn new() -> Self {
        let moder = rd(reg::GPIOA + reg::GPIO_MODER);
        wr(
            reg::GPIOA + reg::GPIO_MODER,
            (moder & !(0b11 << 8)) | (0b01 << 8),
        );
        Self::select(false);
        // Master, f_PCLK / 64, software slave management (SSM, SSI), enabled.
        wr(
            reg::SPI1 + reg::SPI_CR1,
            (1 << 2) | (0b101 << 3) | (1 << 9) | (1 << 8) | (1 << 6),
        );
        Self
    }

    fn select(on: bool) {
        wr(
            reg::GPIOA + reg::GPIO_BSRR,
            if on { 1 << (4 + 16) } else { 1 << 4 },
        );
    }

    fn byte(out: u8) -> u8 {
        // SAFETY: the data register of SPI1, accessed as a byte for 8-bit frames.
        unsafe { write_volatile((reg::SPI1 + reg::SPI_DR) as *mut u8, out) };
        while rd(reg::SPI1 + reg::SPI_SR) & 1 == 0 {}
        // SAFETY: as above.
        unsafe { read_volatile((reg::SPI1 + reg::SPI_DR) as *const u8) }
    }
}

impl spi::ErrorType for StmSpi {
    type Error = core::convert::Infallible;
}

impl SpiDevice for StmSpi {
    fn transaction(
        &mut self,
        operations: &mut [spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        Self::select(true);
        for op in operations {
            match op {
                spi::Operation::Read(buf) => buf.iter_mut().for_each(|b| *b = Self::byte(0)),
                spi::Operation::Write(bytes) => bytes.iter().for_each(|b| {
                    Self::byte(*b);
                }),
                spi::Operation::Transfer(read, write) => {
                    for i in 0..read.len().max(write.len()) {
                        let b = Self::byte(write.get(i).copied().unwrap_or(0));
                        if let Some(slot) = read.get_mut(i) {
                            *slot = b;
                        }
                    }
                }
                spi::Operation::TransferInPlace(buf) => {
                    buf.iter_mut().for_each(|b| *b = Self::byte(*b));
                }
                spi::Operation::DelayNs(ns) => {
                    cortex_m::asm::delay(ns.saturating_mul(CORE_HZ / 1_000_000) / 1000);
                }
            }
        }
        Self::select(false);
        Ok(())
    }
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

struct Hex<'a>(&'a [u8]);

impl core::fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.0.iter().try_for_each(|b| write!(f, "{b:02x}"))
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
    // With WP high the EEPROM acknowledges a write but keeps its data.
    write_protect(true);
    let _ = eeprom.write_page(0x40, &[0x11, 0x22, 0x33, 0x44]);
    delay.delay_ms(6);
    write_protect(false);
    let mut kept = [0; 4];
    let _ = eeprom.read_data(0x40, &mut kept);

    let mut adc = Ads1x1x::new_ads1115(&mut i2c, TargetAddr::default());
    let mut polls = 0u32;
    let value = loop {
        match adc.read(channel::SingleA0) {
            Ok(v) => break Some(v),
            Err(nb::Error::WouldBlock) => polls += 1,
            Err(nb::Error::Other(_)) => break None,
        }
    };

    // Conversion ready on ALERT/RDY. ads1x1x 0.3.0 enables the comparator queue in
    // use_alert_rdy_pin_as_ready only when it is on already, so from power-up the pin stays
    // high-impedance (ads1x1x-rs issue #36): turn the queue on first. Each of these config writes
    // repeats the start bit, so a conversion may be running when the A1 read begins: read, and
    // while the driver would block, sleep until ALERT/RDY falls.
    let ready = adc.set_comparator_queue(ComparatorQueue::One).is_ok()
        && adc.use_alert_rdy_pin_as_ready().is_ok();
    arm_alert();
    let irq_value = ready
        .then(|| {
            loop {
                let seen = ALERTS.load(Ordering::Relaxed);
                match adc.read(channel::SingleA1) {
                    Ok(v) => break Some(v),
                    Err(nb::Error::WouldBlock) => wait_alert(seen),
                    Err(nb::Error::Other(_)) => break None,
                }
            }
        })
        .flatten();

    // The SPI EEPROM: its EUI-48, then a page written, the write cycle waited out, read back.
    let mut spi_eeprom = Eeprom25aa02e48::new(StmSpi::new());
    let eui = spi_eeprom.read_eui48().unwrap_or([0; 6]);
    let _ = spi_eeprom.write_page(0x20, &[1, 2, 3, 4]);
    delay.delay_ms(6);
    let mut spi_back = [0; 4];
    let _ = spi_eeprom.read(0x20, &mut spi_back);

    let _ = writeln!(
        uart,
        "weft-cosim spi_eui={} spi={}",
        Hex(&eui),
        Hex(&spi_back)
    );
    let _ = writeln!(
        uart,
        "weft-cosim eeprom_write={write} eeprom_read={read} eeprom={} wp_kept={} adc={} polls={polls} adc_irq={} alerts={}",
        Hex(&back),
        Hex(&kept),
        value.unwrap_or(i16::MIN),
        irq_value.unwrap_or(i16::MIN),
        ALERTS.load(Ordering::Relaxed),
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
