//! The debug server: `pm-server [--port <port>] [--bugs <directory>]`.
//!
//! Listens on the loopback interface only (it is a tool for the developer's machine, without authentication) and
//! handles requests on one thread per hardware thread: the requests of different sessions (pages) side by side, those
//! of one session one after the other. Every request is logged to standard error with its session, its size, the size
//! of the reply and the time it took.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

use std::num::NonZeroUsize;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use pm_server::{DEFAULT_PORT, DirectorySink, KERNEL_PATH, SESSION_HEADER, Sessions, log};
use tiny_http::{Header, Method, Response, Server, StatusCode};

/// The interface the server listens on: loopback, so that only the machine itself reaches it.
const HOST: &str = "127.0.0.1";

/// The name of the directory of reproduction files in the temporary directory of the system, unless `--bugs` names
/// another.
const BUG_DIRECTORY: &str = "purrametric-bugs";

/// Milliseconds per second, to log times in ms. A unit conversion.
const MILLIS_PER_SECOND: f64 = 1e3;

/// The exit status after a wrong command line, two as for tools such as `grep` and `diff`.
const STATUS_USAGE: i32 = 2;
/// The exit status when the server cannot start: its directory of reproduction files or its port is unusable.
const STATUS_START_FAILED: i32 = 1;

/// HTTP status of a reply.
const STATUS_OK: u16 = 200;
/// HTTP status of a request without the session header.
const STATUS_BAD_REQUEST: u16 = 400;
/// HTTP status of a request whose handling panicked past the guard of every request.
const STATUS_INTERNAL_ERROR: u16 = 500;
/// HTTP status of a request for another path.
const STATUS_NOT_FOUND: u16 = 404;
/// HTTP status of a request that is no POST.
const STATUS_METHOD_NOT_ALLOWED: u16 = 405;

/// The command line.
struct Options {
    port: u16,
    bugs: PathBuf,
}

/// Reads the command line.
///
/// # Errors
/// A text for the user of the tool if an option is unknown or its value missing or invalid.
fn options() -> Result<Options, String> {
    let mut options = Options {
        port: DEFAULT_PORT,
        bugs: std::env::temp_dir().join(BUG_DIRECTORY),
    };
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--port" => {
                let port = value()?;
                options.port = port.parse().map_err(|_| format!("{port} is no port"))?;
            }
            "--bugs" => options.bugs = PathBuf::from(value()?),
            _ => {
                return Err(format!(
                    "unknown option {arg}; usage: pm-server [--port <port>] [--bugs <directory>]"
                ));
            }
        }
    }
    Ok(options)
}

fn main() {
    pm_server::debug::keep_exports();
    let options = match options() {
        Ok(options) => options,
        Err(message) => {
            log(format_args!("{message}"));
            std::process::exit(STATUS_USAGE);
        }
    };
    let sink = match DirectorySink::new(&options.bugs) {
        Ok(sink) => sink,
        Err(error) => {
            log(format_args!(
                "cannot use {} for reproduction files: {error}",
                options.bugs.display()
            ));
            std::process::exit(STATUS_START_FAILED);
        }
    };
    let address = format!("{HOST}:{}", options.port);
    let server = match Server::http(&address) {
        Ok(server) => server,
        Err(error) => {
            log(format_args!("cannot listen on {address}: {error}"));
            std::process::exit(STATUS_START_FAILED);
        }
    };
    log(format_args!(
        "pm-server {} on http://{address}{KERNEL_PATH}, reproduction files in {}",
        pm_api::KERNEL_VERSION,
        options.bugs.display()
    ));
    let sessions = Sessions::new(Arc::new(sink));
    let threads = std::thread::available_parallelism().map_or(1, NonZeroUsize::get);
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| serve(&server, &sessions));
        }
    });
}

/// Answers the requests that reach this thread, until the server stops listening. A request whose handling panics is
/// answered with status 500; the thread goes on with the next one, and the panicked session is dropped (see
/// [`Sessions::handle`]).
fn serve(server: &Server, sessions: &Sessions) {
    for mut request in server.incoming_requests() {
        let response = catch_unwind(AssertUnwindSafe(|| respond(sessions, &mut request)))
            .unwrap_or_else(|_| status(STATUS_INTERNAL_ERROR, "the request panicked"));
        if let Err(error) = request.respond(response) {
            log(format_args!("cannot answer: {error}"));
        }
    }
}

/// The response to one HTTP request.
fn respond(sessions: &Sessions, request: &mut tiny_http::Request) -> Response<std::io::Cursor<Vec<u8>>> {
    if request.url() != KERNEL_PATH {
        return status(STATUS_NOT_FOUND, "not found");
    }
    if *request.method() != Method::Post {
        return status(STATUS_METHOD_NOT_ALLOWED, "POST only");
    }
    let Some(session) = request
        .headers()
        .iter()
        .find(|h| h.field.equiv(SESSION_HEADER))
        .map(|h| h.value.to_string())
    else {
        return status(STATUS_BAD_REQUEST, "no session header");
    };
    let mut body = Vec::new();
    if let Err(error) = request.as_reader().read_to_end(&mut body) {
        return status(STATUS_BAD_REQUEST, &format!("cannot read the body: {error}"));
    }
    let start = Instant::now();
    let reply = sessions.handle(&session, &body);
    log(format_args!(
        "{session}: {} bytes -> {} bytes in {:.1} ms",
        body.len(),
        reply.len(),
        start.elapsed().as_secs_f64() * MILLIS_PER_SECOND
    ));
    let content_type = Header::from_bytes("Content-Type", "application/octet-stream").expect("a valid header");
    Response::from_data(reply)
        .with_status_code(StatusCode(STATUS_OK))
        .with_header(content_type)
}

/// A response with a status and a text for the developer.
fn status(code: u16, text: &str) -> Response<std::io::Cursor<Vec<u8>>> {
    Response::from_data(text.as_bytes().to_vec()).with_status_code(StatusCode(code))
}
