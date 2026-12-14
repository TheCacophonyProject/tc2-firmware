// The mocks are built whenever the `std` feature is on, because both the tests and
// the emulator (`tc2-firmware-emu`) use them. The tests themselves are only built
// by `cargo test`.
#![cfg(feature = "std")]
#[cfg(test)]
mod helpers;
pub mod mocks;
#[cfg(test)]
mod scheduled_alarm;
pub(crate) mod test_state;
#[cfg(test)]
mod testing;
