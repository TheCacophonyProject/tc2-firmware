//! The "world": everything outside the RP2040 that the mocked HAL talks to. That's
//! the devices on the shared I2C bus (ATtiny and RTC), the Raspberry Pi at the other
//! end of the SPI link, the Lepton, and the passage of time.
//!
//! The mocks reach the world through [`with_world`], so the same firmware build can
//! be run against different worlds:
//!
//! - [`SimulatedWorld`] (the default) is the in-process simulation the tests use,
//!   driven by `TEST_SIM_STATE`.
//! - The emulator (`tc2-firmware-emu`) installs its own world with [`set_world`],
//!   backed by emulated hardware and a real tc2-agent.
//!
//! The RP2040's own peripherals (flash, DMA, PIO) aren't part of the world. They
//! stay in the mocks, so they behave the same whichever world is in use.

extern crate std;
use crate::frame_processing::FrameBuffer;
use crate::tests::mocks::bsp::hal::i2c::{self, I2cError};
use crate::tests::mocks::bsp::hal::sio;
use crate::tests::mocks::fake_shared_spi;
use std::boxed::Box;
use std::cell::RefCell;

pub trait World {
    /// Writes `payload` to `address` on I2C1, the I2C bus shared with the Pi.
    fn i2c_write(&mut self, address: u8, payload: &[u8]) -> Result<(), I2cError>;

    /// Writes `request` to `address` on I2C1, then reads `response.len()` bytes
    /// back into `response`.
    fn i2c_write_read(
        &mut self,
        address: u8,
        request: &[u8],
        response: &mut [u8],
    ) -> Result<(), I2cError>;

    /// Pings the Pi to say a transfer is ready. Returns true if tc2-agent
    /// acknowledged the ping within `timeout_micros`.
    fn ping_rpi(&mut self, timeout_micros: u32) -> bool;

    /// Sends `bytes` to the Pi, which reads them over SPI after a successful ping.
    fn write_to_rpi(&mut self, bytes: &[u8]);

    /// Fills `dst` with the Pi's reply to the last transfer.
    fn read_from_rpi(&mut self, dst: &mut [u8]);

    /// The current value of the RP2040's microsecond timer.
    fn timer_micros(&mut self) -> u64;

    /// Waits for `micros` microseconds.
    fn delay_micros(&mut self, micros: u64);

    /// Waits until the Lepton has its next frame ready.
    fn advance_one_frame(&mut self);

    /// Copies the Lepton's current frame (telemetry and pixels) into `frame_buffer`,
    /// if there is one.
    fn copy_last_frame(&mut self, frame_buffer: &mut Option<&'static mut FrameBuffer>);
}

/// The tests' simulation. The devices, the Pi and the Lepton are all faked using
/// `TEST_SIM_STATE`, and time only moves forward one Lepton frame at a time (delays
/// return immediately).
pub struct SimulatedWorld;

impl World for SimulatedWorld {
    fn i2c_write(&mut self, address: u8, payload: &[u8]) -> Result<(), I2cError> {
        i2c::simulated::write(address, payload)
    }

    fn i2c_write_read(
        &mut self,
        address: u8,
        request: &[u8],
        response: &mut [u8],
    ) -> Result<(), I2cError> {
        i2c::simulated::write_read(address, request, response)
    }

    fn ping_rpi(&mut self, _timeout_micros: u32) -> bool {
        fake_shared_spi::simulated_rpi_answers_ping()
    }

    fn write_to_rpi(&mut self, bytes: &[u8]) {
        let _ = fake_shared_spi::write_to_rpi(bytes);
    }

    fn read_from_rpi(&mut self, dst: &mut [u8]) {
        let _ = fake_shared_spi::read_from_rpi(dst);
    }

    fn timer_micros(&mut self) -> u64 {
        0
    }

    fn delay_micros(&mut self, _micros: u64) {}

    fn advance_one_frame(&mut self) {
        sio::advance_one_frame();
    }

    fn copy_last_frame(&mut self, frame_buffer: &mut Option<&'static mut FrameBuffer>) {
        sio::copy_last_frame(frame_buffer);
    }
}

std::thread_local! {
    /// The world for this thread. Thread-local, so each test thread gets its own.
    static WORLD: RefCell<Box<dyn World>> = RefCell::new(Box::new(SimulatedWorld));
}

/// Replaces the current thread's world. Call it on the thread the firmware will
/// run on.
pub fn set_world(world: Box<dyn World>) {
    WORLD.with(|w| *w.borrow_mut() = world);
}

/// Calls `f` with the current thread's world.
pub fn with_world<R>(f: impl FnOnce(&mut dyn World) -> R) -> R {
    WORLD.with(|w| f(w.borrow_mut().as_mut()))
}
