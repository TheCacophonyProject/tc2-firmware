//! Runs the firmware as the TC2 emulator's RP2040. It runs in the emulator's
//! container, alongside QEMU (which emulates the Pi).
//!
//! The firmware code is the same code the tests run on the mocked HAL. The only
//! difference is the "world" outside the RP2040 that the mocks talk to (see
//! `tests::mocks::world`). Here, that world is:
//!
//! - I2C1 (the bus shared with the Pi): the emulator's device models in
//!   `tc2-emu-hw`, so the firmware and the Pi see the same ATtiny and RTC.
//! - The SPI bus and ping line to the Pi: a real tc2-agent running in the guest with
//!   `--rp2040-link`, reached through QEMU's socket for a virtio-serial port (see
//!   link.rs).
//! - The Lepton: frames from CPTV files, at the real frame rate (see lepton.rs).
//!   Tests can ask it to play a scene through a control port (see control.rs).
//! - Time: real time, not simulated.
//!
//! The RP2040's own peripherals (flash, DMA, PIO) use the same mocks as the tests.
//!
//! tc2-agent can restart the RP2040 by toggling its run pin. When it does, the
//! firmware's next HAL call panics with [`Restart`], which unwinds the firmware back
//! to [`run`]. `run` then starts it again from `real_main`, much as a reset would.

mod control;
mod hw;
mod lepton;
mod link;

extern crate std;
use crate::entry::real_main;
use crate::frame_processing::FrameBuffer;
use crate::tests::mocks::bsp::hal::i2c::I2cError;
use crate::tests::mocks::world::{World, set_world};
use crate::tests::test_state::test_global_state::TEST_SIM_STATE;
use hw::Hw;
use lepton::Lepton;
use link::Link;
use log::{error, info};
use std::boxed::Box;
use std::path::PathBuf;
use std::string::String;
use std::time::{Duration, Instant};
use std::{env, panic, process, thread};

/// The panic payload used to stop the firmware so it can be restarted. It's caught
/// in [`run`], and isn't reported as a panic.
pub struct Restart;

/// Command-line options.
struct Options {
    /// tc2-emu-hw's unix socket, for the RP2040's I2C transactions.
    hw_socket: PathBuf,
    /// QEMU's unix socket for the guest's rp2040 virtio-serial port.
    link_socket: PathBuf,
    /// A CPTV file whose first frame the Lepton shows while no scene is playing. If
    /// not given, a flat frame is used.
    cptv: Option<PathBuf>,
    /// A directory of CPTV files, each a scene the Lepton can be asked to play. A
    /// scene's name is its file name without the extension.
    scenes: Option<PathBuf>,
    /// The address to serve the control port on (see control.rs). If not given,
    /// there's no control port.
    control: Option<String>,
    /// The minimum time to wait for tc2-agent to answer a ping. The firmware may
    /// wait as little as 300µs, which is too short for an emulated Pi, so shorter
    /// waits are raised to this.
    min_ping_wait: Duration,
}

const USAGE: &str = "usage: tc2-firmware-emu [--hw-socket PATH] [--link PATH] [--cptv FILE] \
                     [--scenes DIR] [--control ADDRESS] [--min-ping-wait-ms N]";

impl Options {
    fn parse() -> Options {
        let mut options = Options {
            hw_socket: PathBuf::from("/state/hw-rp2040.sock"),
            link_socket: PathBuf::from("/state/rp2040.sock"),
            cptv: None,
            scenes: None,
            control: None,
            min_ping_wait: Duration::from_millis(200),
        };
        let mut args = env::args().skip(1);
        while let Some(arg) = args.next() {
            let mut value = || {
                args.next().unwrap_or_else(|| {
                    eprintln!("{arg} needs a value\n{USAGE}");
                    process::exit(2)
                })
            };
            match arg.as_str() {
                "--hw-socket" => options.hw_socket = value().into(),
                "--link" => options.link_socket = value().into(),
                "--cptv" => options.cptv = Some(value().into()),
                "--scenes" => options.scenes = Some(value().into()),
                "--control" => options.control = Some(value()),
                "--min-ping-wait-ms" => {
                    let ms: String = value();
                    options.min_ping_wait =
                        Duration::from_millis(ms.parse().unwrap_or_else(|_| {
                            eprintln!("--min-ping-wait-ms: not a number: {ms}\n{USAGE}");
                            process::exit(2)
                        }));
                }
                _ => {
                    eprintln!("{USAGE}");
                    process::exit(2)
                }
            }
        }
        options
    }
}

pub fn run() -> ! {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    let options = Options::parse();
    let control = lepton::SharedControl::default();
    let lepton =
        Lepton::new(options.cptv.as_deref(), options.scenes.as_deref(), control.clone())
            .unwrap_or_else(|e| {
                error!("{e}");
                process::exit(1)
            });
    if let Some(address) = &options.control {
        control::serve(address, control).unwrap_or_else(|e| {
            error!("Control port on {address}: {e}");
            process::exit(1)
        });
    }
    set_world(Box::new(EmulatorWorld {
        hw: Hw::new(options.hw_socket),
        link: Link::connect(options.link_socket),
        lepton,
        min_ping_wait: options.min_ping_wait,
        started: Instant::now(),
    }));

    // Report panics as usual, except for Restart, which is how restarts are
    // signalled rather than an error.
    let report_panic = panic::take_hook();
    panic::set_hook(Box::new(move |info| {
        if !info.payload().is::<Restart>() {
            report_panic(info);
        }
    }));
    loop {
        TEST_SIM_STATE.with(|state| state.borrow_mut().reset_rp2040());
        match panic::catch_unwind(real_main) {
            Ok(()) => info!("Firmware returned, restarting"),
            Err(payload) if payload.is::<Restart>() => info!("Restarted by tc2-agent"),
            // Any other panic is a firmware bug. A real RP2040 would halt; exiting
            // instead makes the failure visible.
            Err(_) => process::exit(101),
        }
    }
}

/// The world outside the RP2040, as the emulator provides it (see the module docs).
struct EmulatorWorld {
    hw: Hw,
    link: Link,
    lepton: Lepton,
    min_ping_wait: Duration,
    /// When the emulator started, which the RP2040's timer counts from.
    started: Instant,
}

impl EmulatorWorld {
    /// If tc2-agent has asked for a restart, stops the firmware by panicking with
    /// [`Restart`]. Called from the `World` methods that talk to devices or wait,
    /// so a restart takes effect at the firmware's next such call.
    fn check_restart(&mut self) {
        if self.link.take_restart() {
            panic::panic_any(Restart);
        }
    }
}

impl World for EmulatorWorld {
    fn i2c_write(&mut self, address: u8, payload: &[u8]) -> Result<(), I2cError> {
        self.check_restart();
        self.hw.tx(address, payload, 0).map(|_| ())
    }

    fn i2c_write_read(
        &mut self,
        address: u8,
        request: &[u8],
        response: &mut [u8],
    ) -> Result<(), I2cError> {
        self.check_restart();
        let data = self.hw.tx(address, request, response.len())?;
        response.copy_from_slice(&data);
        Ok(())
    }

    fn ping_rpi(&mut self, timeout_micros: u32) -> bool {
        self.check_restart();
        let wait = Duration::from_micros(u64::from(timeout_micros)).max(self.min_ping_wait);
        let acknowledged = self.link.ping(wait);
        self.check_restart();
        acknowledged
    }

    fn write_to_rpi(&mut self, bytes: &[u8]) {
        self.link.serve_reads(bytes);
        self.check_restart();
    }

    fn read_from_rpi(&mut self, dst: &mut [u8]) {
        self.link.receive_write(dst);
        self.check_restart();
    }

    #[allow(clippy::cast_possible_truncation)]
    fn timer_micros(&mut self) -> u64 {
        self.started.elapsed().as_micros() as u64
    }

    fn delay_micros(&mut self, micros: u64) {
        self.check_restart();
        thread::sleep(Duration::from_micros(micros));
    }

    fn advance_one_frame(&mut self) {
        self.check_restart();
        self.lepton.wait_for_next_frame();
    }

    fn copy_last_frame(&mut self, frame_buffer: &mut Option<&'static mut FrameBuffer>) {
        if let Some(frame_buffer) = frame_buffer {
            self.lepton.copy_frame(frame_buffer);
        }
    }
}
