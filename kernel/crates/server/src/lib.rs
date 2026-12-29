//! The native kernel behind a local HTTP server, for debugging: the UI (with `?kernel=http`) posts every request to
//! `/api/kernel` with the ID of its session in the header `X-Session` and receives the envelope of the reply as the
//! body. The kernel runs natively, so it can run under a debugger, and a bug in a feature is caught at its boundary
//! and leaves a reproduction file in a directory instead of ending the session.
//!
//! Every request carries the number of its exchange in the header `X-Exchange`, which the UI counts up with every
//! exchange. A POST to `/api/kernel/stop` with the session's header and an exchange number stops the exchanges of the
//! session up to that number: the one running stops at the kernel's next check and is answered with the error `Stopped`, and one
//! that has not started yet starts stopped. The session lives on, unchanged by the stopped exchange.
//! A POST to `/api/kernel/release` retires the session when the page closes or reloads.
//!
//! The sessions, their stops and the reproduction files are hosted by `pm_api::host`; this crate names the endpoints
//! and headers of HTTP, and [`debug`] offers a debugger the functions that draw the values it holds. The HTTP loop is
//! in the binary.
//!
//! The crate embeds gdb's pretty printers of the kernel's common types (`gdb/printers.py`) into every program built
//! with it, so that gdb loads them with the program, once the program's directory is a safe path of gdb's auto-load.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]
#![debugger_visualizer(gdb_script_file = "../gdb/printers.py")]

pub mod debug;

/// The port the server listens on unless the command line names another: the port the development server of the web
/// app forwards `/api` to. Above the well-known ports and away from the common ports of development servers (3000,
/// 5173, 8000, 8080), so that it rarely needs changing.
pub const DEFAULT_PORT: u16 = 7001;

/// The path of the kernel's endpoint.
pub const KERNEL_PATH: &str = "/api/kernel";

/// The path that stops the exchanges of a session up to a number.
pub const STOP_PATH: &str = "/api/kernel/stop";

/// The path that releases the memory owned by a retired session.
pub const RELEASE_PATH: &str = "/api/kernel/release";
