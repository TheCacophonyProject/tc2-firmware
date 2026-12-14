//! The entry point for the firmware built for the TC2 emulator (`tc2-firmware-emu`).
//! It runs on the mocked HAL, as the tests do, but instead of the tests' simulation
//! it talks to the emulator's ATtiny and RTC models and a real tc2-agent. See
//! `emulator/mod.rs`.
#![warn(clippy::all, clippy::pedantic)]
mod attiny_rtc_i2c;
mod audio_task;
mod byte_slice_cursor;
mod clock_utils;
mod constants;
mod cptv_encoder;
mod device_config;
mod emulator;
mod entry;
mod event_logger;
mod ext_spi_transfers;
mod formatted_time;
mod frame_processing;
mod lepton;
mod lepton_task;
mod lepton_telemetry;
mod motion_detector;
mod onboard_flash;
mod pdm_filter;
mod pdm_microphone;
mod re_exports;
mod rpi_power;
mod startup_functions;
mod sub_tasks;
mod sun_times;
mod synced_date_time;
mod tests;
mod utils;

fn main() {
    emulator::run();
}
