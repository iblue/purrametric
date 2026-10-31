//! gdb's pretty printers of the kernel's types (`gdb/printers.py`, embedded by the crate) against a program built with
//! the crate: the test runs itself under gdb, the run under gdb stops at a sample of the types, and gdb prints it.
//! Needs gdb, as the debugger of the debug tools does.

use std::path::Path;
use std::process::Command;

use pm_api::debug::{Name, Token, Vec3, World};
use pm_api::names::NameTable;

/// The variable that makes the run under gdb build the sample and stop at it, instead of starting gdb again.
const SAMPLE_VARIABLE: &str = "PM_PRINTERS_SAMPLE";

/// The name of the test, which the run under gdb runs alone.
const TEST: &str = "gdb_shows_the_kernels_types_as_a_developer_reads_them";

/// How many vertices the sample's world gets: more than a leaf of an arena holds, so that the root is an inner node.
const VERTICES: u32 = 20;

/// The comment that marks the line gdb stops at.
const STOP_MARK: &str = "// gdb stops here";

/// Where the run under gdb stops: gdb prints the sample from here.
#[inline(never)]
fn stop_here<T>(sample: &T) {
    std::hint::black_box(sample); // gdb stops here
}

/// The line of the stop in this file, which gdb breaks at: gdb resolves no name of a generic function of Rust.
fn stop_line() -> usize {
    include_str!("printers.rs")
        .lines()
        .position(|l| l.ends_with(STOP_MARK))
        .expect("the stop is marked")
        + 1
}

/// Builds the sample and stops at it.
fn sample() {
    pm_server::debug::keep_exports();
    let mut world = World::new();
    let mut vertex = None;
    for i in 0..VERTICES {
        let name = Name::numbered(None, Token::Extrude, i + 1);
        vertex = Some(world.add_vertex(Vec3::new(f64::from(i), 0.0, 0.0), None, Some(name)));
    }
    let name = Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::Circle, 2);
    let mut table = NameTable::new();
    table.id(&name);
    table.id(&Name::numbered(None, Token::Extrude, 4));
    let sample = (world, vertex, name, table, Vec3::new(0.5, 0.0, -1.0));
    stop_here(&sample);
}

/// The directory of the standard library's printers of the toolchain, which the printer of a map uses for `Vec`.
fn rust_printers() -> String {
    let output = Command::new("rustc")
        .args(["--print", "sysroot"])
        .output()
        .expect("rustc runs");
    let sysroot = String::from_utf8(output.stdout).expect("a path in UTF-8");
    Path::new(sysroot.trim()).join("lib/rustlib/etc").display().to_string()
}

#[test]
#[cfg_attr(
    not(debug_assertions),
    ignore = "a Release build has line tables only (debug = 1 in the workspace): gdb sees no variable to print"
)]
fn gdb_shows_the_kernels_types_as_a_developer_reads_them() {
    if std::env::var_os(SAMPLE_VARIABLE).is_some() {
        sample();
        return;
    }
    let program = std::env::current_exe().expect("the path of the test");
    let directory = program.parent().expect("a directory of the test").display().to_string();
    let printers = rust_printers();
    // Before the program loads: where gdb may load its scripts from.
    let settings = [
        "set debuginfod enabled off".to_string(),
        format!("add-auto-load-safe-path {directory}"),
        format!("add-auto-load-safe-path {printers}"),
        format!("dir {printers}"),
    ];
    let commands = [
        format!("break printers.rs:{}", stop_line()),
        "run".to_string(),
        "print sample.__0.vertices".to_string(),
        "print sample.__1".to_string(),
        "print sample.__2".to_string(),
        "print sample.__3.ids".to_string(),
        "print sample.__4".to_string(),
    ];
    let mut gdb = Command::new("gdb");
    gdb.args(["-q", "-batch", "-nx"]);
    for setting in &settings {
        gdb.args(["-iex", setting]);
    }
    for command in &commands {
        gdb.args(["-ex", command]);
    }
    let output = gdb
        .args(["--args"])
        .arg(&program)
        .args(["--exact", TEST, "--nocapture", "--test-threads=1"])
        .env(SAMPLE_VARIABLE, "1")
        .output()
        .expect("gdb runs; the pretty printers are tested in gdb");
    let printed = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    let line = |n: usize| {
        printed
            .lines()
            .find(|l| l.starts_with(&format!("${n} = ")))
            .unwrap_or_else(|| panic!("gdb printed ${n}; it printed:\n{printed}"))
            .to_string()
    };
    let vertices = line(1);
    assert!(
        vertices.starts_with(&format!("$1 = {VERTICES} live = {{VertexId(0) = ")),
        "{vertices}"
    );
    assert!(
        vertices.contains(&format!("VertexId({}) = ", VERTICES - 1)),
        "{vertices}"
    );
    assert_eq!(
        line(2),
        format!(
            "$2 = core::option::Option<pm_topology::ids::VertexId>::Some(VertexId({}))",
            VERTICES - 1
        )
    );
    assert!(
        line(3).starts_with("$3 = Sketch 1 / Circle 2 = {body = "),
        "{}",
        line(3)
    );
    let ids = line(4);
    // Numbering a name numbers the names it embeds first: Sketch 1 is in the table too.
    assert!(ids.starts_with("$4 = 3 entries = {"), "{ids}");
    assert!(
        ids.contains("[Sketch 1 / Circle 2 = ") && ids.contains("[Extrude 4 = "),
        "{ids}"
    );
    assert_eq!(line(5), "$5 = (0.5, 0, -1)");
}
