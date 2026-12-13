//! The desktop app's program: starts the app; see the library for what it is.

// Without a console window on Windows in the distributed app; a development build keeps it for the log.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    std::process::exit(pm_desktop::run());
}
