//! Generates what the shell's configuration (`tauri.conf.json5`) describes into the build: the context of the app, its
//! icons and, on Windows, its resources.

fn main() {
    tauri_build::build();
}
