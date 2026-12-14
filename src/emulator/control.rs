//! The firmware emulator's control port, which lets tests change what the Lepton
//! sees. It's a line-based protocol over TCP: the client sends one request per line,
//! and gets one reply line back for each.
//!
//! - `scenes`: replies with the names of all available scenes, separated by spaces.
//! - `play NAME`: plays the named scene, then returns to the held frame.
//! - `hold`: stops any scene and returns to the held frame straight away.
//! - `status`: replies with `hold`, `entering NAME` or `playing NAME`.
//!
//! `play` and `hold` reply `ok`; bad requests get a reply starting with `error`.

extern crate std;
use super::lepton::{Request, SharedControl};
use log::{info, warn};
use std::format;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpListener;
use std::string::{String, ToString};
use std::thread;

pub fn serve(address: &str, control: SharedControl) -> std::io::Result<()> {
    let listener = TcpListener::bind(address)?;
    info!("Control port on {address}");
    thread::spawn(move || {
        for stream in listener.incoming() {
            let Ok(stream) = stream else { continue };
            let control = control.clone();
            thread::spawn(move || {
                let Ok(mut writer) = stream.try_clone() else {
                    return;
                };
                for line in BufReader::new(stream).lines() {
                    let Ok(line) = line else { return };
                    let reply = reply_to(&line, &control);
                    if writeln!(writer, "{reply}").is_err() {
                        return;
                    }
                }
            });
        }
    });
    Ok(())
}

fn reply_to(line: &str, control: &SharedControl) -> String {
    let mut control = control.lock().unwrap();
    match line.trim().split_once(' ').unwrap_or((line.trim(), "")) {
        ("scenes", _) => control.scenes.join(" "),
        ("status", _) => control.status.clone(),
        ("hold", _) => {
            control.request = Some(Request::Hold);
            "ok".to_string()
        }
        ("play", name) if control.scenes.iter().any(|scene| scene == name) => {
            control.request = Some(Request::Play(name.to_string()));
            "ok".to_string()
        }
        ("play", name) => format!("error: no scene {name:?}"),
        _ => {
            warn!("Control port: unknown request {line:?}");
            format!("error: unknown request {line:?}")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use std::net::TcpStream;

    fn ask(stream: &mut TcpStream, request: &str) -> String {
        writeln!(stream, "{request}").unwrap();
        let mut reply = std::vec::Vec::new();
        let mut byte = [0u8; 1];
        while stream.read_exact(&mut byte).is_ok() && byte[0] != b'\n' {
            reply.push(byte[0]);
        }
        String::from_utf8(reply).unwrap()
    }

    #[test]
    fn requests_reach_the_lepton() {
        let control = SharedControl::default();
        control.lock().unwrap().scenes = std::vec!["cat".to_string(), "dog".to_string()];
        control.lock().unwrap().status = "hold".to_string();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap().to_string();
        drop(listener);
        serve(&address, control.clone()).unwrap();
        let mut stream = TcpStream::connect(&address).unwrap();

        assert_eq!(ask(&mut stream, "scenes"), "cat dog");
        assert_eq!(ask(&mut stream, "status"), "hold");
        assert_eq!(ask(&mut stream, "play cat"), "ok");
        assert_eq!(
            control.lock().unwrap().request,
            Some(Request::Play("cat".into()))
        );
        assert!(ask(&mut stream, "play bird").starts_with("error"));
        assert_eq!(ask(&mut stream, "hold"), "ok");
        assert_eq!(control.lock().unwrap().request, Some(Request::Hold));
        assert!(ask(&mut stream, "nonsense").starts_with("error"));
    }
}
