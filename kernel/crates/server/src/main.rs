//! The debug server: `pm-server [--port <port>] [--bugs <directory>]`.
//!
//! Listens on the loopback interface only (it is a tool for the developer's machine, without authentication) and
//! handles every request on a thread of its own: the requests of different sessions (pages) side by side, those of one
//! session one after the other, and a stop while its session works. The threads only carry requests; the kernel's
//! parallel work runs on its pool. Every request is logged to standard error with its session, its size, the size of
//! the reply and the times it took to arrive, to handle and to answer; the line is written once the request is
//! answered, so that no reply waits for the log.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]
// The session holds sketches down to the surfaces of their curves: that it can be sent to another thread is asked through
// more types in each other than the 128 the compiler follows by default.
#![recursion_limit = "256"]

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use pm_api::host::{DirectorySink, EXCHANGE_HEADER, SESSION_HEADER, Sessions, log};
use pm_server::{DEFAULT_PORT, KERNEL_PATH, RELEASE_PATH, STOP_PATH};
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
/// HTTP status of an acknowledged stop or release with an empty reply.
const STATUS_NO_CONTENT: u16 = 204;
/// HTTP status of a request without the session header or the exchange header.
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
    std::thread::scope(|scope| {
        // The threads of the requests under way. Each is joined once it has ended, none is left to end on its own (as the
        // helpers of `pm_trace`): the C library of Linux reads the memory of a thread whose handle is dropped while the
        // thread may give it back.
        let mut answering: Vec<std::thread::ScopedJoinHandle<'_, ()>> = Vec::new();
        for request in server.incoming_requests() {
            for ended in answering.extract_if(.., |thread| thread.is_finished()) {
                ended.join().expect("a request that panics is answered as such");
            }
            let sessions = &sessions;
            // A thread the system refuses drops its request, which closes the connection: that request finds the
            // kernel unreachable, and the server goes on with the next.
            match std::thread::Builder::new().spawn_scoped(scope, move || answer(sessions, request)) {
                Ok(thread) => answering.push(thread),
                Err(error) => log(format_args!("cannot start a thread for a request: {error}")),
            }
        }
    });
}

/// The response to a request, held in memory.
type Reply = Response<std::io::Cursor<Vec<u8>>>;

/// What the log says of a request that reached a session.
enum Done {
    /// The session handled the request.
    Handled {
        session: String,
        request_bytes: usize,
        reply_bytes: usize,
        /// The time until the whole body was read.
        arrived: Duration,
        /// The time in the session, with the wait for the request before it.
        worked: Duration,
    },
    /// The session was told to stop its work through the exchange of this number.
    Stopped { session: String, exchange: u64 },
    /// The page retired the session.
    Released { session: String },
}

/// Answers one request, on its own thread, and logs it then: standard error may be a file on a disk that is busy, and
/// a write to it can take seconds. A request whose handling panics is answered with status 500, and the panicked
/// session is dropped (see [`Sessions::handle`]).
fn answer(sessions: &Sessions, mut request: tiny_http::Request) {
    let (response, done) = catch_unwind(AssertUnwindSafe(|| respond(sessions, &mut request)))
        .unwrap_or_else(|_| (status(STATUS_INTERNAL_ERROR, "the request panicked"), None));
    let start = Instant::now();
    let answered = request.respond(response);
    let sent = start.elapsed();
    match done {
        Some(Done::Handled {
            session,
            request_bytes,
            reply_bytes,
            arrived,
            worked,
        }) => log(format_args!(
            "{session}: {request_bytes} bytes -> {reply_bytes} bytes in {:.1} ms, arrived in {:.1} ms, sent in {:.1} ms",
            millis(worked),
            millis(arrived),
            millis(sent)
        )),
        Some(Done::Stopped { session, exchange }) => log(format_args!("{session}: stop through exchange {exchange}")),
        Some(Done::Released { session }) => log(format_args!("{session}: released")),
        None => {}
    }
    if let Err(error) = answered {
        log(format_args!("cannot answer: {error}"));
    }
}

/// A time in ms, for the log.
fn millis(time: Duration) -> f64 {
    time.as_secs_f64() * MILLIS_PER_SECOND
}

/// The value of the header `name` of a request, if it has it.
fn header(request: &tiny_http::Request, name: &'static str) -> Option<String> {
    request
        .headers()
        .iter()
        .find(|h| h.field.equiv(name))
        .map(|h| h.value.to_string())
}

/// The response to one HTTP request, and what the log says of it if it reached a session.
fn respond(sessions: &Sessions, request: &mut tiny_http::Request) -> (Reply, Option<Done>) {
    let refused = |code: u16, text: &str| (status(code, text), None);
    if !matches!(request.url(), KERNEL_PATH | STOP_PATH | RELEASE_PATH) {
        return refused(STATUS_NOT_FOUND, "not found");
    }
    if *request.method() != Method::Post {
        return refused(STATUS_METHOD_NOT_ALLOWED, "POST only");
    }
    let Some(session) = header(request, SESSION_HEADER) else {
        return refused(STATUS_BAD_REQUEST, "no session header");
    };
    let Some(exchange) = header(request, EXCHANGE_HEADER).and_then(|value| value.parse::<u64>().ok()) else {
        return refused(STATUS_BAD_REQUEST, "no exchange header with a number");
    };
    if request.url() == RELEASE_PATH {
        sessions.release(&session);
        return (status(STATUS_NO_CONTENT, ""), Some(Done::Released { session }));
    }
    if request.url() == STOP_PATH {
        sessions.stop(&session, exchange);
        return (status(STATUS_NO_CONTENT, ""), Some(Done::Stopped { session, exchange }));
    }
    let start = Instant::now();
    let mut body = Vec::new();
    if let Err(error) = request.as_reader().read_to_end(&mut body) {
        return refused(STATUS_BAD_REQUEST, &format!("cannot read the body: {error}"));
    }
    let arrived = start.elapsed();
    let reply = sessions.handle(&session, exchange, &body);
    let done = Done::Handled {
        session,
        request_bytes: body.len(),
        reply_bytes: reply.len(),
        arrived,
        worked: start.elapsed().saturating_sub(arrived),
    };
    let content_type = Header::from_bytes("Content-Type", "application/octet-stream").expect("a valid header");
    let response = Response::from_data(reply)
        .with_status_code(StatusCode(STATUS_OK))
        .with_header(content_type);
    (response, Some(done))
}

/// A response with a status and a text for the developer.
fn status(code: u16, text: &str) -> Reply {
    Response::from_data(text.as_bytes().to_vec()).with_status_code(StatusCode(code))
}
