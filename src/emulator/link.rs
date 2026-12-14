//! The RP2040's end of the emulated link to tc2-agent. On real hardware the RP2040
//! and the Pi are connected by a ping line, an SPI bus and the RP2040's run pin; in
//! the emulator, all three are replaced by messages over one socket. tc2-agent's end
//! is enabled with `--rp2040-link` (see rp2040_link.rs in tc2-agent).
//!
//! tc2-agent is the SPI master, so it drives every transfer; the RP2040 only
//! responds. Each message is `[kind: u8][length: u32 LE][payload]`, and is one of:
//!
//! - `PING` (RP2040 -> agent): the RP2040 has a transfer ready.
//! - `ACK` (agent -> RP2040): tc2-agent has answered the ping.
//! - `READ` (agent -> RP2040): tc2-agent clocks in some bytes from the RP2040. The
//!   payload is the byte count (u32 LE), and the RP2040 answers with `DATA`.
//! - `DATA` (RP2040 -> agent): the bytes for a `READ`.
//! - `WRITE` (agent -> RP2040): tc2-agent's reply to a transfer.
//! - `RESTART` (agent -> RP2040): tc2-agent toggled the run pin to restart the
//!   RP2040.
//!
//! The socket is QEMU's, connected to a virtio-serial port in the guest. If it
//! closes (e.g. while QEMU restarts), it's reconnected.
//!
//! On the real hardware the Pi drives the SPI clock, so the RP2040 can't decide how
//! much of a transfer gets read. Its DMA keeps sending the buffer for as long as
//! tc2-agent keeps reading. The transfer ends when tc2-agent has read everything,
//! moves on to something else (such as writing its reply), or stops reading.
//!
//! Also as on the hardware, tc2-agent's reads always get an answer: a read that
//! arrives outside a transfer gets zeros. This matters when the firmware gives up
//! waiting for a ping's `ACK` and tc2-agent answers late: tc2-agent then reads junk
//! and moves on, instead of waiting forever for bytes that will never be sent.

extern crate std;
use byteorder::{ByteOrder, LittleEndian};
use log::{debug, info, warn};
use std::io::{Read, Write};
use std::net::Shutdown;
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use std::vec::Vec;

const PING: u8 = 1;
const ACK: u8 = 2;
const READ: u8 = 3;
const DATA: u8 = 4;
const WRITE: u8 = 5;
const RESTART: u8 = 6;

// The link's progress through a transfer. Stored in `Link::state`, which the
// reader thread also reads and updates.

/// No transfer in progress.
const IDLE: u8 = 0;
/// A ping has been sent, and the firmware is waiting for tc2-agent's `ACK`.
const PINGING: u8 = 1;
/// tc2-agent has acknowledged the ping, and is reading the transfer.
const IN_TRANSFER: u8 = 2;

/// How long tc2-agent has to start reading after its `ACK`, or to send its reply.
const TRANSFER_TIMEOUT: Duration = Duration::from_secs(5);
/// If tc2-agent goes this long between reads, the transfer is over. This mirrors the
/// firmware aborting a stalled DMA transfer.
const STALL_TIMEOUT: Duration = Duration::from_millis(500);

/// The longest a write to tc2-agent may block before it's treated as failed.
///
/// While the guest is powered off, QEMU (run with `-no-shutdown`) is paused and stops
/// reading from the port. Once the socket buffers fill up, a write would block
/// forever, hanging the firmware, when the firmware should instead notice that the
/// Pi isn't answering.
#[cfg(not(test))]
const WRITE_TIMEOUT: Duration = Duration::from_secs(5);
#[cfg(test)]
const WRITE_TIMEOUT: Duration = Duration::from_millis(200);

pub struct Link {
    /// The write half of the current connection, or `None` while disconnected.
    writer: Arc<Mutex<Option<UnixStream>>>,
    /// Messages from tc2-agent, passed on by the reader thread.
    messages: Receiver<(u8, Vec<u8>)>,
    /// Set when tc2-agent asks for a restart; see [`Link::take_restart`].
    restart: Arc<AtomicBool>,
    /// [`IDLE`], [`PINGING`] or [`IN_TRANSFER`]. When there's no transfer in
    /// progress, the reader thread answers `READ`s with zeros itself, and drops any
    /// `ACK` that arrives too late.
    state: Arc<AtomicU8>,
    /// A message that arrived during a transfer and ended it (e.g. tc2-agent's
    /// `WRITE`). It's held here so the next [`Link::receive`] returns it.
    pending: Option<(u8, Vec<u8>)>,
}

impl Link {
    pub fn connect(socket: PathBuf) -> Link {
        let writer = Arc::new(Mutex::new(None));
        let restart = Arc::new(AtomicBool::new(false));
        let (tx, messages) = channel();
        let state = Arc::new(AtomicU8::new(IDLE));
        let reader = Reader {
            writer: writer.clone(),
            messages: tx,
            restart: restart.clone(),
            state: state.clone(),
        };
        thread::spawn(move || reader.keep_connected(&socket));
        Link {
            writer,
            messages,
            restart,
            state,
            pending: None,
        }
    }

    /// Whether tc2-agent has asked for a restart since this was last called.
    pub fn take_restart(&self) -> bool {
        self.restart.swap(false, Ordering::SeqCst)
    }

    fn send(&self, kind: u8, payload: &[u8]) -> bool {
        send(&self.writer, kind, payload)
    }

    /// Waits until `deadline` for the next message from tc2-agent. Returns `None`
    /// on timeout.
    ///
    /// A `RESTART` isn't returned. The reader thread has already recorded it for
    /// [`Link::take_restart`], and the message only serves to end the wait early with
    /// `None`. If the restart has already been taken, the message is left over from
    /// before it, so it's skipped; otherwise the firmware would restart twice.
    fn receive(&mut self, deadline: Instant) -> Option<(u8, Vec<u8>)> {
        if let Some(message) = self.pending.take() {
            return Some(message);
        }
        loop {
            let timeout = deadline.saturating_duration_since(Instant::now());
            match self.messages.recv_timeout(timeout) {
                Ok((RESTART, _)) if self.restart.load(Ordering::SeqCst) => return None,
                Ok((RESTART, _)) => {}
                Ok(message) => return Some(message),
                Err(RecvTimeoutError::Timeout | RecvTimeoutError::Disconnected) => return None,
            }
        }
    }

    /// Pings tc2-agent. Returns true if it acknowledged the ping within `wait`.
    pub fn ping(&mut self, wait: Duration) -> bool {
        // Any messages still queued belong to an earlier transfer that was abandoned.
        // Clear them out, answering any reads with zeros so tc2-agent isn't left
        // waiting.
        self.state.store(IDLE, Ordering::SeqCst);
        self.pending = None;
        while let Ok((kind, payload)) = self.messages.try_recv() {
            match kind {
                // The reader thread has already recorded a RESTART. If it's been taken
                // since, this one is stale and is dropped.
                RESTART if self.restart.load(Ordering::SeqCst) => return false,
                RESTART => {}
                READ => {
                    debug!("Answering a stale read from tc2-agent with zeros");
                    if !self.send(DATA, &zeros(&payload)) {
                        return false;
                    }
                }
                _ => debug!("Dropping stale message {kind} from tc2-agent"),
            }
        }
        self.state.store(PINGING, Ordering::SeqCst);
        if !self.send(PING, &[]) {
            self.state.store(IDLE, Ordering::SeqCst);
            return false;
        }
        let deadline = Instant::now() + wait;
        loop {
            match self.receive(deadline) {
                Some((ACK, _)) => return true,
                Some((kind, _)) => warn!("Expected ACK from tc2-agent, got {kind}"),
                None => break,
            }
        }
        // Timed out. Give up on the ping by moving from PINGING back to IDLE, so the
        // reader thread drops any ACK that arrives from now on. If the state is no
        // longer PINGING, the reader thread got an ACK just before the timeout and
        // has already moved to IN_TRANSFER, so that ACK is on its way: wait for it
        // (unless a restart was asked for, which ends the ping regardless).
        if self
            .state
            .compare_exchange(PINGING, IDLE, Ordering::SeqCst, Ordering::SeqCst)
            .is_ok()
            || self.restart.load(Ordering::SeqCst)
        {
            return false;
        }
        matches!(
            self.receive(Instant::now() + TRANSFER_TIMEOUT),
            Some((ACK, _))
        )
    }

    /// Answers tc2-agent's reads with successive chunks of `bytes` (the buffer the
    /// firmware's DMA would send), until the transfer ends as described in the
    /// module docs. Any part of a read beyond the end of `bytes` gets zeros.
    pub fn serve_reads(&mut self, bytes: &[u8]) {
        self.serve_transfer_reads(bytes);
        self.state.store(IDLE, Ordering::SeqCst);
    }

    fn serve_transfer_reads(&mut self, bytes: &[u8]) {
        let mut cursor = 0;
        let mut wait = TRANSFER_TIMEOUT;
        while cursor < bytes.len() {
            match self.receive(Instant::now() + wait) {
                Some((READ, count)) => {
                    let count = zeros(&count).len();
                    let mut data =
                        bytes[cursor.min(bytes.len())..(cursor + count).min(bytes.len())].to_vec();
                    data.resize(count, 0);
                    cursor += count;
                    if !self.send(DATA, &data) {
                        return;
                    }
                    wait = STALL_TIMEOUT;
                }
                Some(message) => {
                    // Something other than a READ (usually tc2-agent's WRITE reply)
                    // means tc2-agent has read all it wants. Keep the message for
                    // the next receive().
                    self.pending = Some(message);
                    return;
                }
                None => {
                    debug!(
                        "tc2-agent stopped reading at {cursor} of {} bytes",
                        bytes.len()
                    );
                    return;
                }
            }
        }
    }

    /// Fills `dst` with tc2-agent's reply to the transfer it just read. If no reply
    /// arrives, `dst` is filled with zeros, which the firmware treats as an invalid
    /// reply.
    pub fn receive_write(&mut self, dst: &mut [u8]) {
        dst.fill(0);
        match self.receive(Instant::now() + TRANSFER_TIMEOUT) {
            Some((WRITE, reply)) => {
                let n = reply.len().min(dst.len());
                dst[..n].copy_from_slice(&reply[..n]);
            }
            Some((kind, _)) => warn!("Expected WRITE from tc2-agent, got {kind}"),
            None => debug!("No reply from tc2-agent"),
        }
    }
}

fn send(writer: &Mutex<Option<UnixStream>>, kind: u8, payload: &[u8]) -> bool {
    let mut writer = writer.lock().unwrap();
    let Some(stream) = writer.as_mut() else {
        return false;
    };
    let mut message = Vec::with_capacity(5 + payload.len());
    message.push(kind);
    let mut length = [0u8; 4];
    #[allow(clippy::cast_possible_truncation)]
    LittleEndian::write_u32(&mut length, payload.len() as u32);
    message.extend_from_slice(&length);
    message.extend_from_slice(payload);
    if stream.write_all(&message).is_ok() {
        return true;
    }
    // The write failed or timed out, possibly after sending part of the message, so
    // the stream is no longer in sync and can't be used again. Shut it down: the
    // reader thread then sees the connection close, and reconnects.
    let _ = stream.shutdown(Shutdown::Both);
    *writer = None;
    false
}

/// Runs on its own thread: keeps the socket connected, reads tc2-agent's messages,
/// and passes them on to the [`Link`]. Some messages are handled here instead; see
/// [`Reader::handle`].
struct Reader {
    writer: Arc<Mutex<Option<UnixStream>>>,
    messages: Sender<(u8, Vec<u8>)>,
    restart: Arc<AtomicBool>,
    state: Arc<AtomicU8>,
}

impl Reader {
    fn keep_connected(&self, socket: &PathBuf) {
        loop {
            let mut stream = match UnixStream::connect(socket) {
                Ok(stream) => stream,
                Err(e) => {
                    debug!("Connecting to {}: {e}", socket.display());
                    thread::sleep(Duration::from_secs(1));
                    continue;
                }
            };
            info!(
                "Connected to the guest's rp2040 port at {}",
                socket.display()
            );
            let _ = stream.set_write_timeout(Some(WRITE_TIMEOUT));
            *self.writer.lock().unwrap() = stream.try_clone().ok();
            while let Some((kind, payload)) = read_message(&mut stream) {
                if !self.handle(kind, payload) {
                    return;
                }
            }
            info!("Guest's rp2040 port closed");
            *self.writer.lock().unwrap() = None;
        }
    }

    /// Handles one message from tc2-agent, passing it on to the [`Link`] unless it's
    /// dealt with here. Returns false once the [`Link`] has been dropped, which stops
    /// the reader thread.
    fn handle(&self, kind: u8, payload: Vec<u8>) -> bool {
        match kind {
            RESTART => self.restart.store(true, Ordering::SeqCst),
            // tc2-agent starts reading straight after its ACK, so the transfer has to
            // be marked as started here, before those reads arrive (otherwise they'd
            // be answered with zeros below). If the firmware has already given up on
            // the ping, the ACK is late, and is dropped.
            ACK => {
                if self
                    .state
                    .compare_exchange(PINGING, IN_TRANSFER, Ordering::SeqCst, Ordering::SeqCst)
                    .is_err()
                {
                    debug!("Dropping a late ACK from tc2-agent");
                    return true;
                }
            }
            READ if self.state.load(Ordering::SeqCst) != IN_TRANSFER => {
                debug!("Answering a read outside a transfer with zeros");
                send(&self.writer, DATA, &zeros(&payload));
                return true;
            }
            _ => {}
        }
        self.messages.send((kind, payload)).is_ok()
    }
}

fn read_message(stream: &mut UnixStream) -> Option<(u8, Vec<u8>)> {
    let mut header = [0u8; 5];
    stream.read_exact(&mut header).ok()?;
    let mut payload = std::vec![0u8; LittleEndian::read_u32(&header[1..5]) as usize];
    stream.read_exact(&mut payload).ok()?;
    Some((header[0], payload))
}

/// A buffer of zeros as long as the byte count in a `READ`'s `payload` (empty if the
/// payload isn't a valid u32).
fn zeros(payload: &[u8]) -> Vec<u8> {
    let count = if payload.len() == 4 {
        LittleEndian::read_u32(payload) as usize
    } else {
        0
    };
    std::vec![0u8; count]
}

#[cfg(test)]
mod tests {
    //! In these tests, `Agent` plays tc2-agent's end of the link.
    use super::*;
    use std::os::unix::net::UnixListener;

    struct Agent {
        stream: UnixStream,
    }

    impl Agent {
        fn send(&mut self, kind: u8, payload: &[u8]) {
            let mut message = std::vec![kind];
            message.extend_from_slice(&u32::try_from(payload.len()).unwrap().to_le_bytes());
            message.extend_from_slice(payload);
            self.stream.write_all(&message).unwrap();
        }

        fn expect(&mut self, kind: u8) -> Vec<u8> {
            let (got, payload) = read_message(&mut self.stream).expect("message from the RP2040");
            assert_eq!(got, kind, "message kind");
            payload
        }

        fn read(&mut self, count: u32) -> Vec<u8> {
            self.send(READ, &count.to_le_bytes());
            self.expect(DATA)
        }

        fn expect_nothing(&mut self) {
            self.stream.set_nonblocking(true).unwrap();
            let mut byte = [0u8; 1];
            assert!(
                self.stream.read(&mut byte).is_err(),
                "unexpected message from the RP2040"
            );
            self.stream.set_nonblocking(false).unwrap();
        }
    }

    fn connected() -> (Link, Agent) {
        let dir = std::env::temp_dir().join(std::format!(
            "tc2-firmware-emu-link-{}-{:?}",
            std::process::id(),
            thread::current().id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let socket = dir.join("rp2040.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let link = Link::connect(socket);
        let (stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        // The link isn't usable until its reader thread has stored the connection's
        // write half.
        while link.writer.lock().unwrap().is_none() {
            thread::sleep(Duration::from_millis(1));
        }
        (link, Agent { stream })
    }

    /// The transfer header: type, length and CRC, each twice.
    const HEADER_LENGTH: usize = 18;

    /// A buffer as the firmware's DMA would send it: a header, then `payload_length`
    /// bytes of payload, then 100 more bytes (the DMA buffer is usually bigger than
    /// the data in it).
    fn transfer(payload_length: u32) -> Vec<u8> {
        let mut bytes = std::vec![0x42u8; HEADER_LENGTH + payload_length as usize + 100];
        bytes[0] = 9;
        bytes[1] = 9;
        bytes[2..6].copy_from_slice(&payload_length.to_le_bytes());
        bytes[6..10].copy_from_slice(&payload_length.to_le_bytes());
        for (i, b) in bytes[HEADER_LENGTH..].iter_mut().enumerate() {
            *b = (i % 251) as u8;
        }
        bytes
    }

    #[test]
    fn acknowledged_ping_then_reads_get_the_transfer() {
        let (mut link, mut agent) = connected();
        let bytes = transfer(3000);
        let expected = bytes.clone();
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            // Read the way tc2-agent does: a fixed-size first read (which includes
            // the header), then a second read for the rest of the payload.
            let first = agent.read(2066);
            let rest = agent.read(3018 - 2066);
            agent.send(WRITE, &[1, 2, 3, 4]);
            (first, rest)
        });
        assert!(link.ping(Duration::from_secs(1)));
        link.serve_reads(&bytes);
        let mut reply = [0u8; 8];
        link.receive_write(&mut reply);
        let (first, rest) = agent.join().unwrap();
        assert_eq!(first, expected[..2066]);
        assert_eq!(rest, expected[2066..3018]);
        assert_eq!(reply, [1, 2, 3, 4, 0, 0, 0, 0]);
    }

    #[test]
    fn reads_past_a_short_transfer_get_zeros() {
        let (mut link, mut agent) = connected();
        let bytes = transfer(10);
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            let first = agent.read(2066);
            // The first read covered the whole transfer, so it's over. This read
            // arrives outside a transfer, so the reader thread answers it with zeros.
            let after = agent.read(16);
            (first, after)
        });
        assert!(link.ping(Duration::from_secs(1)));
        link.serve_reads(&bytes);
        let (first, after) = agent.join().unwrap();
        assert_eq!(first[..28], bytes[..28]);
        assert_eq!(first.len(), 2066);
        assert_eq!(after, std::vec![0u8; 16]);
    }

    #[test]
    fn late_ack_of_an_abandoned_ping_is_dropped_and_its_reads_get_zeros() {
        let (mut link, mut agent) = connected();
        assert!(!link.ping(Duration::from_millis(20)));
        agent.expect(PING);
        // tc2-agent acknowledges the ping after the firmware has given up on it, then
        // starts reading. It should get zeros, not hang.
        agent.send(ACK, &[]);
        assert_eq!(agent.read(2066), std::vec![0u8; 2066]);

        // The late ACK mustn't be mistaken for an answer to the next ping.
        let bytes = transfer(10);
        let expected = bytes.clone();
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            agent.read(u32::try_from(expected.len()).unwrap())
        });
        assert!(link.ping(Duration::from_secs(1)));
        link.serve_reads(&bytes);
        assert_eq!(agent.join().unwrap(), bytes);
    }

    #[test]
    fn transfer_read_to_the_end_finishes_without_waiting() {
        // As with a raw frame, tc2-agent reads the whole buffer and sends no reply.
        // serve_reads should return as soon as the last byte is read, rather than
        // waiting for STALL_TIMEOUT.
        let (mut link, mut agent) = connected();
        let bytes = transfer(39_040);
        let expected = bytes.clone();
        let total = u32::try_from(bytes.len()).unwrap();
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            let mut read = agent.read(2066);
            read.extend(agent.read(total - 2066));
            read
        });
        assert!(link.ping(Duration::from_secs(1)));
        let started = Instant::now();
        link.serve_reads(&bytes);
        assert!(started.elapsed() < STALL_TIMEOUT, "waited for more reads");
        assert_eq!(agent.join().unwrap(), expected);
    }

    #[test]
    fn stalled_transfer_ends_and_later_reads_get_zeros() {
        let (mut link, mut agent) = connected();
        let bytes = transfer(39_040);
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            // Read only the start of the transfer, then stop reading.
            assert_eq!(agent.read(2066).len(), 2066);
            agent
        });
        assert!(link.ping(Duration::from_secs(1)));
        let started = Instant::now();
        link.serve_reads(&bytes);
        assert!(started.elapsed() >= STALL_TIMEOUT);
        let mut agent = agent.join().unwrap();
        assert_eq!(agent.read(64), std::vec![0u8; 64]);
    }

    #[test]
    fn restart_ends_a_ping_and_is_reported_once() {
        let (mut link, mut agent) = connected();
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(RESTART, &[]);
            agent
        });
        assert!(!link.ping(Duration::from_secs(5)));
        assert!(link.take_restart());
        assert!(!link.take_restart());
        agent.join().unwrap().expect_nothing();
    }

    #[test]
    fn a_taken_restart_does_not_end_the_next_ping() {
        let (mut link, mut agent) = connected();
        agent.send(RESTART, &[]);
        let deadline = Instant::now() + Duration::from_secs(2);
        while !link.restart.load(Ordering::SeqCst) {
            assert!(Instant::now() < deadline, "restart never arrived");
            thread::sleep(Duration::from_millis(5));
        }
        // The firmware acts on the restart, leaving the message queued.
        assert!(link.take_restart());
        let agent = thread::spawn(move || {
            agent.expect(PING);
            agent.send(ACK, &[]);
            agent
        });
        assert!(link.ping(Duration::from_secs(5)));
        assert!(!link.take_restart());
        agent.join().unwrap();
    }

    #[test]
    fn ping_fails_fast_without_a_connection() {
        let dir =
            std::env::temp_dir().join(std::format!("tc2-firmware-emu-none-{}", std::process::id()));
        let mut link = Link::connect(dir.join("missing.sock"));
        let started = Instant::now();
        assert!(!link.ping(Duration::from_secs(5)));
        assert!(started.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn a_write_that_blocks_closes_the_connection() {
        // The agent never reads, as when the Pi is powered off and QEMU is paused.
        // A large write fills the socket buffers and blocks until WRITE_TIMEOUT.
        let (mut link, _agent) = connected();
        let started = Instant::now();
        assert!(!link.send(DATA, &std::vec![0u8; 16 << 20]));
        assert!(started.elapsed() < Duration::from_secs(5));
        assert!(link.writer.lock().unwrap().is_none());
        assert!(!link.ping(Duration::from_secs(5)), "and pings fail at once");
    }
}
