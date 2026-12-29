//! A server whose log takes no line: standard error is a pipe that is full and that nobody reads, as a file on a busy
//! disk takes none for seconds.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::process::{Child, Command};
use std::time::Duration;

use pm_api::host::{EXCHANGE_HEADER, SESSION_HEADER};
use pm_server::{KERNEL_PATH, RELEASE_PATH, STOP_PATH};

/// How long a reply may take before the test takes it for held back: far above what a request without work takes on a
/// machine under load.
const PATIENCE: Duration = Duration::from_secs(30);

/// The bytes that fill the pipe, written until it takes no more.
const FILLING: [u8; 4096] = [b'\n'; 4096];

/// Ends the server when the test ends, whether it passes or not.
struct Running(Child);

impl Drop for Running {
    fn drop(&mut self) {
        self.0.kill().expect("the server runs until it is ended");
        self.0.wait().expect("the server can be waited for");
    }
}

/// The status of the reply to a POST of `body` to `path`, on a connection of its own.
fn status_of(port: u16, path: &str, exchange: u64, body: &str) -> String {
    let mut connection = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).expect("the server listens");
    connection.set_read_timeout(Some(PATIENCE)).expect("a time above zero");
    write!(
        connection,
        "POST {path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n{SESSION_HEADER}: main\r\n\
         {EXCHANGE_HEADER}: {exchange}\r\nContent-Length: {}\r\n\r\n{body}",
        body.len()
    )
    .expect("the server takes the request");
    let mut reply = Vec::new();
    connection.read_to_end(&mut reply).expect("the reply waits for the log");
    String::from_utf8_lossy(&reply)
        .lines()
        .next()
        .unwrap_or_default()
        .to_owned()
}

#[test]
fn requests_are_answered_while_the_log_takes_no_line() {
    let port = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
        .and_then(|free| free.local_addr())
        .expect("a free port")
        .port();
    let bugs = std::env::temp_dir().join(format!("pm-server-log-{port}"));
    let (reader, mut writer) = std::io::pipe().expect("a pipe");
    let server = Running(
        Command::new(env!("CARGO_BIN_EXE_pm-server"))
            .args(["--port", &port.to_string(), "--bugs"])
            .arg(&bugs)
            .stderr(writer.try_clone().expect("a second end to write to"))
            .spawn()
            .expect("the server starts"),
    );
    // The first line says that the server listens. From then on nobody reads.
    let mut log = BufReader::new(reader);
    let mut first = String::new();
    log.read_line(&mut first).expect("the first line of the log");
    assert!(first.contains(" on http://"), "{first}");
    let filling = std::thread::spawn(move || while writer.write_all(&FILLING).is_ok() {});

    // The line of the first request blocks the log for all that follow, a stop among them.
    for exchange in 1..4 {
        assert_eq!(status_of(port, KERNEL_PATH, exchange, "no message"), "HTTP/1.1 200 OK");
        assert_eq!(status_of(port, STOP_PATH, exchange, ""), "HTTP/1.1 204 No Content");
    }

    assert_eq!(status_of(port, RELEASE_PATH, 4, ""), "HTTP/1.1 204 No Content");
    drop(server);
    drop(log);
    filling.join().expect("the pipe without a reader takes no more");
    std::fs::remove_dir_all(&bugs).expect("the directory the server made");
}
