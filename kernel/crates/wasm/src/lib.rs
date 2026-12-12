//! The kernel as a WebAssembly module for the browser: one instance is one session.
//!
//! The ABI uses only numbers (`u32`, addresses into the module's linear memory), so the host needs no bindings
//! generator:
//!
//! ```text
//! memory                        the linear memory (exported by the toolchain)
//! pm_alloc(len) -> ptr          space for a request of `len` bytes; the host writes the JSON there
//! pm_request(ptr, len) -> len   handles the request at `ptr` and returns the length of the reply's envelope
//! pm_reply() -> ptr             the address of that envelope, valid until the next call of pm_alloc
//! pm_build() -> ptr             the address of the version of the build, UTF-8
//! pm_build_len() -> len         its length
//! ```
//!
//! and imports `env.pm_panic(ptr, len)`, which receives the message of a panic before the module traps. The module is
//! built with `panic = "abort"` (profile `web`): WebAssembly has no unwinding, so a bug that the native kernel catches
//! at the boundary of a feature ends the instance here; the host notices the trap, starts a new instance and restores
//! the part from its last saved state.
//!
//! The session gets no trace: the protocol has no request that delivers recordings, so nothing would read them, and
//! without a trace the kernel reads no clock. WebAssembly without a host has none; the ABI gets an import for one
//! together with a request for traces.
//!
//! [`Kernel`] is the target independent part (the buffers and the session) and is tested natively; only the exports
//! and the import live in [`exports`], compiled for `wasm32`.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

use std::sync::Arc;

use pm_api::{BugFile, BugId, BugSink, Session, SessionConfig, StopToken};

#[cfg(target_arch = "wasm32")]
pub mod exports;

/// The sink of reproduction files in the browser. With `panic = "abort"` the boundary of a feature never catches a
/// bug, so no file arrives here; the part needs a sink all the same, and this one only counts.
#[derive(Default)]
struct Uncaught(std::sync::atomic::AtomicU64);

impl BugSink for Uncaught {
    fn write(&self, _file: BugFile) -> BugId {
        BugId {
            number: self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1,
        }
    }
}

/// The session of an instance and the buffers of the ABI.
///
/// Invariant: `request` is the buffer the last [`Kernel::alloc`] handed out, `reply` the envelope of the last
/// request. Established by [`Kernel::new`] and kept by the methods.
pub struct Kernel {
    session: Session,
    request: Vec<u8>,
    reply: Vec<u8>,
}

impl Default for Kernel {
    fn default() -> Kernel {
        Kernel::new()
    }
}

impl Kernel {
    /// A kernel with a new session.
    pub fn new() -> Kernel {
        Kernel {
            session: Session::new(SessionConfig::new(Arc::new(Uncaught::default()))),
            request: Vec::new(),
            reply: Vec::new(),
        }
    }

    /// Space for a request of `len` bytes, zeroed; the host writes the request there. The previous reply is dropped.
    ///
    /// # Cost
    /// One allocation of `len` bytes.
    pub fn alloc(&mut self, len: usize) -> *mut u8 {
        self.reply = Vec::new();
        self.request = vec![0; len];
        self.request.as_mut_ptr()
    }

    /// Handles the request in the buffer and returns the length of the reply.
    ///
    /// # Preconditions
    /// `address` and `len` are those of the buffer the last [`Kernel::alloc`] handed out.
    ///
    /// # Cost
    /// That of the request.
    pub fn request(&mut self, address: usize, len: usize) -> usize {
        assert!(
            address == self.request.as_ptr() as usize && len == self.request.len(),
            "a request lies in the buffer pm_alloc handed out"
        );
        // A panic ends the instance in WebAssembly, so a request is never stopped in place: the worker is ended
        // instead. The token is never set.
        self.reply = self.session.handle(&self.request, &StopToken::new());
        self.reply.len()
    }

    /// The address of the last reply.
    pub fn reply(&self) -> *const u8 {
        self.reply.as_ptr()
    }

    /// The request buffer, for the tests, which write it as the host does.
    #[cfg(test)]
    fn buffer(&mut self) -> &mut [u8] {
        &mut self.request
    }

    /// The last reply, for the tests, which read it as the host does.
    #[cfg(test)]
    fn reply_bytes(&self) -> &[u8] {
        &self.reply
    }
}

#[cfg(test)]
mod tests {
    use pm_protocol::PROTOCOL_VERSION;

    use super::*;

    /// The handshake of a UI of this protocol version.
    fn hello() -> Vec<u8> {
        format!(r#"{{"id":1,"body":{{"type":"hello","version":{PROTOCOL_VERSION}}}}}"#).into_bytes()
    }

    fn send(kernel: &mut Kernel, request: &[u8]) -> serde_header::Header {
        let address = kernel.alloc(request.len()) as usize;
        kernel.buffer().copy_from_slice(request);
        let len = kernel.request(address, request.len());
        assert_eq!(len, kernel.reply_bytes().len());
        serde_header::read(kernel.reply_bytes())
    }

    /// Reads the JSON header of an envelope as text, without the protocol crate's types: what the host sees.
    mod serde_header {
        /// The text of the header.
        pub struct Header(pub String);

        pub fn read(envelope: &[u8]) -> Header {
            let parts = pm_protocol::split_envelope(envelope).expect("an envelope");
            Header(String::from_utf8(parts.header.to_vec()).expect("UTF-8"))
        }
    }

    #[test]
    fn a_request_written_into_the_buffer_is_answered() {
        let mut kernel = Kernel::new();
        let header = send(&mut kernel, &hello());
        assert!(header.0.contains(r#""type":"hello""#), "{}", header.0);
        assert!(header.0.contains(pm_api::KERNEL_VERSION));
        let header = send(&mut kernel, br#"{"id":2,"body":{"type":"newPart"}}"#);
        assert!(header.0.contains(r#""id":2"#));
        assert!(header.0.contains(r#""type":"part""#), "{}", header.0);
    }

    #[test]
    #[should_panic(expected = "a request lies in the buffer pm_alloc handed out")]
    fn a_request_elsewhere_is_a_bug_of_the_host() {
        let mut kernel = Kernel::new();
        let hello = hello();
        let address = kernel.alloc(hello.len()) as usize;
        kernel.request(address + 1, hello.len());
    }

    #[test]
    fn a_new_buffer_drops_the_reply() {
        let mut kernel = Kernel::new();
        send(&mut kernel, &hello());
        kernel.alloc(1);
        assert!(kernel.reply_bytes().is_empty());
    }
}
