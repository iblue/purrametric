//! Hosting sessions natively, for a transport that serves several UIs from one process (the debug server over HTTP,
//! the desktop app over the IPC of its webview): one [`Session`] per ID, the requests of different sessions side by
//! side and those of one session one after the other, a stop of the exchanges of a session up to a number, and the
//! reproduction files of bugs in a directory.
//!
//! Every request carries the number of its exchange, which the UI counts up with every exchange. A stop names the
//! last exchange it stops: the one running stops at the kernel's next check and is answered with the error `Stopped`,
//! and one that has not started yet starts stopped. The session lives on, unchanged by the stopped exchange.
//!
//! [`Sessions`] keeps the sessions; [`DirectorySink`] writes the reproduction files; [`log`] writes the host's log.

use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};

use crate::file::write_bug;
use crate::{BugFile, BugId, BugSink, Session, SessionConfig, StopToken};

/// The header under which a transport carries the ID of the session of a request (HTTP, or the IPC of a webview).
pub const SESSION_HEADER: &str = "X-Session";

/// The header under which a transport carries the number of an exchange: of a request, or the last exchange a stop
/// stops.
pub const EXCHANGE_HEADER: &str = "X-Exchange";

/// The prefix of the name of a reproduction file; the number of the bug and [`BUG_FILE_SUFFIX`] follow.
const BUG_FILE_PREFIX: &str = "bug-";

/// The suffix of the name of a reproduction file.
const BUG_FILE_SUFFIX: &str = ".json";

/// The first number of a bug in an empty directory.
const FIRST_BUG: u64 = 1;

/// Writes a line to the host's log on standard error.
///
/// The log is for the developer and never changes an answer: a line that cannot be written is dropped, and the request
/// it reports is answered all the same. Standard error may refuse a write when it is closed, or when it is a pipe that
/// a parent process left non-blocking and its reader lags behind until the pipe is full (a runtime that reads the
/// output of the host does so).
pub fn log(line: fmt::Arguments<'_>) {
    write_line(&mut io::stderr().lock(), line);
}

/// Writes a line to `out`, or drops it if `out` refuses; see [`log`].
fn write_line(out: &mut impl Write, line: fmt::Arguments<'_>) {
    // A refused line is dropped, as `log` describes.
    let _ = writeln!(out, "{line}");
}

/// Writes every reproduction file into a directory, as `bug-<number>.json`, numbered on from the files already there.
///
/// Invariant: `next` lies above the number of every file of the directory that this sink knows of. Established by
/// [`DirectorySink::new`].
pub struct DirectorySink {
    directory: PathBuf,
    next: AtomicU64,
}

impl DirectorySink {
    /// A sink into `directory`, created if it does not exist.
    ///
    /// # Errors
    /// The error of the file system if the directory cannot be created or read.
    pub fn new(directory: &Path) -> std::io::Result<DirectorySink> {
        fs::create_dir_all(directory)?;
        let mut next = FIRST_BUG;
        for entry in fs::read_dir(directory)? {
            let name = entry?.file_name();
            let number = name
                .to_str()
                .and_then(|n| n.strip_prefix(BUG_FILE_PREFIX))
                .and_then(|n| n.strip_suffix(BUG_FILE_SUFFIX))
                .and_then(|n| n.parse::<u64>().ok());
            if let Some(number) = number {
                next = next.max(number + 1);
            }
        }
        Ok(DirectorySink {
            directory: directory.to_path_buf(),
            next: AtomicU64::new(next),
        })
    }

    /// The path of the file of a bug.
    pub fn path(&self, id: BugId) -> PathBuf {
        self.directory
            .join(format!("{BUG_FILE_PREFIX}{}{BUG_FILE_SUFFIX}", id.number))
    }
}

impl BugSink for DirectorySink {
    /// Writes the file; if the file system refuses, the bug keeps its number and the refusal goes to the log, because
    /// the session must go on either way.
    fn write(&self, file: BugFile) -> BugId {
        let id = BugId {
            number: self.next.fetch_add(1, Ordering::Relaxed),
        };
        let path = self.path(id);
        match fs::write(&path, write_bug(&file)) {
            Ok(()) => log(format_args!("bug {}: reproduction file {}", id.number, path.display())),
            Err(error) => log(format_args!(
                "bug {}: cannot write {}: {error}",
                id.number,
                path.display()
            )),
        }
        id
    }
}

/// One session of the host, with the stops asked for its exchanges. The stops have a lock of their own, apart from
/// that of the session, which the running exchange holds for as long as it works.
struct Slot {
    session: Mutex<Session>,
    stops: Mutex<Stops>,
}

/// The stops of the exchanges of one session.
///
/// Invariant: `running` holds the token and the number of the exchange that holds the lock of the session, if one
/// does; its token is set if its number is at most `stopped_through`. Established by [`Slot::begin`] and kept by
/// [`Slot::stop_through`].
#[derive(Default)]
struct Stops {
    running: Option<(u64, StopToken)>,
    /// The highest exchange number a stop named; none before the first stop.
    stopped_through: Option<u64>,
}

impl Slot {
    fn new(session: Session) -> Slot {
        Slot {
            session: Mutex::new(session),
            stops: Mutex::new(Stops::default()),
        }
    }

    /// Records `exchange` as the running exchange and returns its token, set already if a stop named it before it
    /// started. The exchange holds the lock of the session.
    fn begin(&self, exchange: u64) -> Running<'_> {
        let token = StopToken::new();
        let mut stops = self.stops.lock().unwrap_or_else(PoisonError::into_inner);
        if stops.stopped_through.is_some_and(|through| exchange <= through) {
            token.stop();
        }
        stops.running = Some((exchange, token.clone()));
        Running { slot: self, token }
    }

    /// Stops the exchanges up to `exchange`: the running one if its number is at most `exchange`, and those that
    /// start later with such a number.
    fn stop_through(&self, exchange: u64) {
        let mut stops = self.stops.lock().unwrap_or_else(PoisonError::into_inner);
        stops.stopped_through = Some(stops.stopped_through.map_or(exchange, |through| through.max(exchange)));
        if let Some((number, token)) = &stops.running
            && *number <= exchange
        {
            token.stop();
        }
    }
}

/// The exchange that runs in a session: dropping it, also when the exchange unwinds, records that none runs, so that
/// its token dies with it.
struct Running<'a> {
    slot: &'a Slot,
    token: StopToken,
}

impl Drop for Running<'_> {
    fn drop(&mut self) {
        self.slot.stops.lock().unwrap_or_else(PoisonError::into_inner).running = None;
    }
}

/// The sessions of the host by their IDs, shared by the threads that handle requests.
///
/// Invariants: every session was opened by a handshake under its ID; a session handles one request at a time. The
/// first is established by [`Sessions::handle`], the second by the lock of each session. The map is locked only to
/// find or open a session, never while a request works, so the requests of different sessions run side by side and a
/// stop reaches a session while it works.
pub struct Sessions {
    sink: Arc<dyn BugSink>,
    sessions: Mutex<BTreeMap<String, Arc<Slot>>>,
}

impl Sessions {
    /// No sessions; new ones write their reproduction files into `sink`.
    pub fn new(sink: Arc<dyn BugSink>) -> Sessions {
        Sessions {
            sink,
            sessions: Mutex::new(BTreeMap::new()),
        }
    }

    /// Handles the request of exchange `exchange` of the session `id`: a handshake under an unknown ID opens a new
    /// session, any other request
    /// under an unknown ID is answered with `SessionLost`, so that the UI opens a new session and restores its part
    /// (e.g. after the host restarted). A session whose request panicked past the guard of the request (a bug of the
    /// session itself, whose state may then be half changed) is dropped, and its requests are answered with
    /// `SessionLost` as well.
    ///
    /// The request is answered with the error `Stopped` if [`Sessions::stop`] names its exchange before it ends,
    /// and the session is then unchanged.
    ///
    /// Requests of one session wait for each other in the order they take its lock; the UI sends them one at a time.
    ///
    /// # Cost
    /// O(log sessions) to find the session under the lock of the map, plus the request under the lock of the session.
    pub fn handle(&self, id: &str, exchange: u64, request: &[u8]) -> Vec<u8> {
        let slot = {
            let mut sessions = self.sessions.lock().unwrap_or_else(PoisonError::into_inner);
            match sessions.get(id) {
                Some(session) => session.clone(),
                None => {
                    if !Session::opens_session(request) {
                        return Session::lost(request);
                    }
                    let slot = Arc::new(Slot::new(Session::new(SessionConfig::new(self.sink.clone()))));
                    sessions.insert(id.to_string(), slot.clone());
                    slot
                }
            }
        };
        let Ok(mut session) = slot.session.lock() else {
            let mut sessions = self.sessions.lock().unwrap_or_else(PoisonError::into_inner);
            if sessions.get(id).is_some_and(|current| Arc::ptr_eq(current, &slot)) {
                sessions.remove(id);
            }
            return Session::lost(request);
        };
        let running = slot.begin(exchange);
        session.handle(request, &running.token)
    }

    /// Stops the exchanges of the session `id` up to `exchange`: the one that runs, if its number is at most
    /// `exchange`, at the kernel's next check, and one that starts later with such a number at its first. A stop for
    /// a session that does not exist changes nothing. Never waits for a running request.
    ///
    /// # Cost
    /// O(log sessions) under the lock of the map, then O(1) under the lock of the session's stops.
    pub fn stop(&self, id: &str, exchange: u64) {
        let slot = self
            .sessions
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .get(id)
            .cloned();
        if let Some(slot) = slot {
            slot.stop_through(exchange);
        }
    }

    /// Releases the session of a page that has gone away, including its part, undo history
    /// and previews. An unknown ID has no effect. Any exchange still holding the old slot
    /// is stopped at its next check and releases its reference when it ends.
    ///
    /// # Preconditions
    /// The owner has retired this ID. A new page chooses a new ID.
    ///
    /// # Cost
    /// O(log sessions) under the map lock. Destruction of the part runs outside that lock.
    pub fn release(&self, id: &str) {
        let slot = self.sessions.lock().unwrap_or_else(PoisonError::into_inner).remove(id);
        if let Some(slot) = slot {
            slot.stop_through(u64::MAX);
        }
    }

    /// The number of open sessions.
    pub fn len(&self) -> usize {
        self.sessions.lock().unwrap_or_else(PoisonError::into_inner).len()
    }

    /// True if no session is open.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests {
    use pm_protocol::{PROTOCOL_VERSION, split_envelope};

    use super::*;

    /// Counts nothing; the tests cause no bug in a feature.
    struct Unused;

    impl BugSink for Unused {
        fn write(&self, _file: BugFile) -> BugId {
            panic!("no bug in these tests")
        }
    }

    const NEW_PART: &[u8] = br#"{"id":2,"body":{"type":"newPart"}}"#;

    /// The handshake of a UI of this protocol version.
    fn hello() -> Vec<u8> {
        format!(r#"{{"id":1,"body":{{"type":"hello","version":{PROTOCOL_VERSION}}}}}"#).into_bytes()
    }

    fn header(envelope: &[u8]) -> String {
        let parts = split_envelope(envelope).expect("an envelope");
        String::from_utf8(parts.header.to_vec()).expect("UTF-8")
    }

    /// A log that refuses every write, as a full non-blocking pipe does.
    struct Full;

    impl Write for Full {
        fn write(&mut self, _buf: &[u8]) -> io::Result<usize> {
            Err(io::ErrorKind::WouldBlock.into())
        }

        fn flush(&mut self) -> io::Result<()> {
            Err(io::ErrorKind::WouldBlock.into())
        }
    }

    #[test]
    fn a_line_of_the_log_ends_with_a_line_break() {
        let mut out = Vec::new();
        write_line(&mut out, format_args!("s1: {} bytes", 7));
        assert_eq!(out, b"s1: 7 bytes\n");
    }

    #[test]
    fn a_line_the_log_refuses_is_dropped_without_a_panic() {
        write_line(&mut Full, format_args!("s1: {} bytes", 7));
    }

    #[test]
    fn a_handshake_opens_a_session_and_other_requests_need_one() {
        let sessions = Sessions::new(Arc::new(Unused));
        assert!(header(&sessions.handle("a", 1, NEW_PART)).contains(r#""type":"sessionLost""#));
        assert!(sessions.is_empty());
        assert!(header(&sessions.handle("a", 2, &hello())).contains(r#""type":"hello""#));
        assert!(header(&sessions.handle("a", 3, NEW_PART)).contains(r#""type":"part""#));
        assert!(header(&sessions.handle("b", 1, NEW_PART)).contains(r#""type":"sessionLost""#));
        sessions.handle("b", 2, &hello());
        assert_eq!(sessions.len(), 2);
    }

    #[test]
    fn an_exchange_a_stop_named_before_it_started_starts_stopped() {
        let sessions = Sessions::new(Arc::new(Unused));
        sessions.handle("a", 1, &hello());
        sessions.stop("a", 2);
        assert!(header(&sessions.handle("a", 2, NEW_PART)).contains(r#""type":"stopped""#));
        assert!(
            header(&sessions.handle("a", 3, NEW_PART)).contains(r#""type":"part""#),
            "the session lives on, and a later exchange is not stopped"
        );
    }

    #[test]
    fn a_stop_ends_only_the_running_exchange_up_to_its_number() {
        let slot = Slot::new(Session::new(SessionConfig::new(Arc::new(Unused))));
        let running = slot.begin(5);
        slot.stop_through(4);
        assert!(!running.token.is_stopped(), "a stop of an earlier exchange");
        slot.stop_through(5);
        assert!(running.token.is_stopped());
        drop(running);
        assert!(!slot.begin(6).token.is_stopped(), "a later exchange");
        assert!(slot.begin(5).token.is_stopped(), "an exchange the stop named");
    }

    #[test]
    fn a_stop_for_an_unknown_session_changes_nothing() {
        let sessions = Sessions::new(Arc::new(Unused));
        sessions.stop("a", 1);
        assert!(sessions.is_empty());
        sessions.handle("a", 2, &hello());
        assert!(header(&sessions.handle("a", 3, NEW_PART)).contains(r#""type":"part""#));
    }

    #[test]
    fn closing_a_page_stops_only_its_exchanges_and_releases_its_session() {
        let sessions = Sessions::new(Arc::new(Unused));
        for id in ["a", "b"] {
            sessions.handle(id, 1, &hello());
        }
        let slot = sessions.sessions.lock().unwrap()["a"].clone();
        let running = slot.begin(2);
        sessions.release("a");
        sessions.release("a");
        assert!(running.token.is_stopped());
        assert_eq!(sessions.len(), 1);
        assert!(header(&sessions.handle("a", 3, NEW_PART)).contains(r#""type":"sessionLost""#));
        assert!(header(&sessions.handle("b", 2, NEW_PART)).contains(r#""type":"part""#));
        drop(running);
        assert!(slot.begin(3).token.is_stopped());
        assert_eq!(Arc::strong_count(&slot), 1);
    }

    #[test]
    fn sessions_on_several_threads_each_keep_their_own_part() {
        const THREADS: usize = 8;
        let sessions = Sessions::new(Arc::new(Unused));
        std::thread::scope(|scope| {
            for thread in 0..THREADS {
                let sessions = &sessions;
                scope.spawn(move || {
                    let id = format!("s{thread}");
                    assert!(header(&sessions.handle(&id, 1, &hello())).contains(r#""type":"hello""#));
                    assert!(header(&sessions.handle(&id, 2, NEW_PART)).contains(r#""type":"part""#));
                });
            }
        });
        assert_eq!(sessions.len(), THREADS);
    }

    #[test]
    fn a_session_whose_request_panicked_is_lost_and_opens_again_with_a_handshake() {
        let sessions = Sessions::new(Arc::new(Unused));
        sessions.handle("a", 1, &hello());
        let slot = sessions.sessions.lock().expect("not poisoned")["a"].clone();
        std::thread::scope(|scope| {
            let panicked = scope.spawn(|| {
                let _guard = slot.session.lock().expect("not poisoned");
                panic!("a request panics while it holds the session");
            });
            assert!(panicked.join().is_err());
        });
        assert!(header(&sessions.handle("a", 2, NEW_PART)).contains(r#""type":"sessionLost""#));
        assert!(sessions.is_empty());
        sessions.handle("a", 3, &hello());
        assert!(header(&sessions.handle("a", 4, NEW_PART)).contains(r#""type":"part""#));
    }

    #[test]
    fn bug_files_are_numbered_on_from_the_directory() {
        let directory = std::env::temp_dir().join(format!("pm-api-host-test-{}", std::process::id()));
        fs::create_dir_all(&directory).expect("a temporary directory");
        fs::write(directory.join("bug-4.json"), "{}").expect("writes");
        fs::write(directory.join("other.json"), "{}").expect("writes");
        let sink = DirectorySink::new(&directory).expect("reads");
        assert_eq!(sink.next.load(Ordering::Relaxed), 5);
        assert_eq!(sink.path(BugId { number: 5 }), directory.join("bug-5.json"));
        fs::remove_dir_all(&directory).expect("removes");
    }
}
