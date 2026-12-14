//! Sends the firmware's I2C transactions to the emulator's device models
//! (tc2-emu-hw) over a unix socket. Each transaction is one request followed by one
//! response; the next request isn't sent until the response has arrived.
//!
//! - Request: `[address: u8][read length: u16 LE][write length: u16 LE][write bytes]`
//! - Response: `[status: u8][length: u16 LE][bytes]`. If status is 0, the transaction
//!   succeeded and the bytes are the data read. Any other status means it failed, and
//!   the bytes are a UTF-8 error message.

extern crate std;
use crate::tests::mocks::bsp::hal::i2c::I2cError;
use byteorder::{ByteOrder, LittleEndian};
use log::{info, warn};
use std::io::{Read, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::string::String;
use std::vec::Vec;

pub struct Hw {
    socket: PathBuf,
    stream: Option<UnixStream>,
}

impl Hw {
    pub fn new(socket: PathBuf) -> Hw {
        Hw {
            socket,
            stream: None,
        }
    }

    /// Writes `write` to `address`, then reads `read_len` bytes back.
    ///
    /// If there's no device at `address`, or tc2-emu-hw can't be reached, this
    /// returns an error, just as a NAKed transaction would on real hardware. The
    /// firmware already retries failed transactions, so nothing is retried here.
    pub fn tx(&mut self, address: u8, write: &[u8], read_len: usize) -> Result<Vec<u8>, I2cError> {
        match self.try_tx(address, write, read_len) {
            Ok(Ok(data)) if data.len() == read_len => Ok(data),
            Ok(Ok(data)) => {
                warn!(
                    "I2C {address:#04x}: wanted {read_len} bytes, got {}",
                    data.len()
                );
                Err(I2cError)
            }
            Ok(Err(reason)) => {
                warn!("I2C {address:#04x} {write:02x?}: {reason}");
                Err(I2cError)
            }
            Err(e) => {
                if self.stream.take().is_some() {
                    warn!("Lost tc2-emu-hw at {}: {e}", self.socket.display());
                }
                Err(I2cError)
            }
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn try_tx(
        &mut self,
        address: u8,
        write: &[u8],
        read_len: usize,
    ) -> std::io::Result<Result<Vec<u8>, String>> {
        if self.stream.is_none() {
            self.stream = Some(UnixStream::connect(&self.socket)?);
            info!("Connected to tc2-emu-hw at {}", self.socket.display());
        }
        let stream = self.stream.as_mut().unwrap();
        let mut request = std::vec![address, 0, 0, 0, 0];
        LittleEndian::write_u16(&mut request[1..3], read_len as u16);
        LittleEndian::write_u16(&mut request[3..5], write.len() as u16);
        request.extend_from_slice(write);
        stream.write_all(&request)?;

        let mut header = [0u8; 3];
        stream.read_exact(&mut header)?;
        let mut data = std::vec![0u8; LittleEndian::read_u16(&header[1..3]) as usize];
        stream.read_exact(&mut data)?;
        Ok(if header[0] == 0 {
            Ok(data)
        } else {
            Err(String::from_utf8_lossy(&data).into())
        })
    }
}
