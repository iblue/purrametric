//! The native kernel behind a local HTTP server, for debugging: the UI (with `?kernel=http`) posts every request to
//! `/api/kernel` with the ID of its session in the header `X-Session` and receives the envelope of the reply as the
//! body. The kernel runs natively, so it can run under a debugger, and a bug in a feature is caught at its boundary
//! and leaves a reproduction file in a directory instead of ending the session.
//!
//! [`Sessions`] keeps one session per ID; [`DirectorySink`] writes the reproduction files; [`debug`] offers a debugger
//! the functions that draw the values it holds. The HTTP loop is in the binary.
//!
//! The crate embeds gdb's pretty printers of the kernel's common types (`gdb/printers.py`) into every program built
//! with it, so that gdb loads them with the program, once the program's directory is a safe path of gdb's auto-load.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]
#![debugger_visualizer(gdb_script_file = "../gdb/printers.py")]

pub mod debug;

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use pm_api::file::write_bug;
use pm_api::{BugFile, BugId, BugSink, FontSource, Session, SessionConfig};

/// The port the server listens on unless the command line names another: the port the development server of the web
/// app forwards `/api` to. Above the well-known ports and away from the common ports of development servers (3000,
/// 5173, 8000, 8080), so that it rarely needs changing.
pub const DEFAULT_PORT: u16 = 7001;

/// The path of the kernel's endpoint.
pub const KERNEL_PATH: &str = "/api/kernel";

/// The header that names the session.
pub const SESSION_HEADER: &str = "X-Session";

/// The prefix of the name of a reproduction file; the number of the bug and [`BUG_FILE_SUFFIX`] follow.
const BUG_FILE_PREFIX: &str = "bug-";

/// The suffix of the name of a reproduction file.
const BUG_FILE_SUFFIX: &str = ".json";

/// The first number of a bug in an empty directory.
const FIRST_BUG: u64 = 1;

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
            Ok(()) => eprintln!("bug {}: reproduction file {}", id.number, path.display()),
            Err(error) => eprintln!("bug {}: cannot write {}: {error}", id.number, path.display()),
        }
        id
    }
}

/// The sessions of the server by their IDs.
///
/// Invariant: every session was opened by a handshake under its ID. Established by [`Sessions::handle`].
pub struct Sessions {
    sink: Arc<dyn BugSink>,
    fonts: Arc<dyn FontSource>,
    sessions: BTreeMap<String, Session>,
}

impl Sessions {
    /// No sessions; new ones write their reproduction files into `sink` and take the fonts of texts from `fonts`.
    pub fn new(sink: Arc<dyn BugSink>, fonts: Arc<dyn FontSource>) -> Sessions {
        Sessions {
            sink,
            fonts,
            sessions: BTreeMap::new(),
        }
    }

    /// Handles a request of the session `id`: a handshake under an unknown ID opens a new session, any other request
    /// under an unknown ID is answered with `SessionLost`, so that the UI opens a new session and restores its part
    /// (e.g. after the server restarted).
    ///
    /// # Cost
    /// O(log sessions) to find the session, plus the request.
    pub fn handle(&mut self, id: &str, request: &[u8]) -> Vec<u8> {
        if !self.sessions.contains_key(id) {
            if !Session::opens_session(request) {
                return Session::lost(request);
            }
            let session = Session::new(SessionConfig {
                fonts: self.fonts.clone(),
                ..SessionConfig::new(self.sink.clone())
            });
            self.sessions.insert(id.to_string(), session);
        }
        self.sessions
            .get_mut(id)
            .expect("the session exists or was just opened")
            .handle(request)
    }

    /// The number of open sessions.
    pub fn len(&self) -> usize {
        self.sessions.len()
    }

    /// True if no session is open.
    pub fn is_empty(&self) -> bool {
        self.sessions.is_empty()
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

    #[test]
    fn a_handshake_opens_a_session_and_other_requests_need_one() {
        let mut sessions = Sessions::new(Arc::new(Unused), Arc::new(pm_api::NoFonts));
        assert!(header(&sessions.handle("a", NEW_PART)).contains(r#""type":"sessionLost""#));
        assert!(sessions.is_empty());
        assert!(header(&sessions.handle("a", &hello())).contains(r#""type":"hello""#));
        assert!(header(&sessions.handle("a", NEW_PART)).contains(r#""type":"part""#));
        assert!(header(&sessions.handle("b", NEW_PART)).contains(r#""type":"sessionLost""#));
        sessions.handle("b", &hello());
        assert_eq!(sessions.len(), 2);
    }

    #[test]
    fn bug_files_are_numbered_on_from_the_directory() {
        let directory = std::env::temp_dir().join(format!("pm-server-test-{}", std::process::id()));
        fs::create_dir_all(&directory).expect("a temporary directory");
        fs::write(directory.join("bug-4.json"), "{}").expect("writes");
        fs::write(directory.join("other.json"), "{}").expect("writes");
        let sink = DirectorySink::new(&directory).expect("reads");
        assert_eq!(sink.next.load(Ordering::Relaxed), 5);
        assert_eq!(sink.path(BugId { number: 5 }), directory.join("bug-5.json"));
        fs::remove_dir_all(&directory).expect("removes");
    }
}
