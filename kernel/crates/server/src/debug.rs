//! What a debugger calls in the stopped kernel to draw a value it holds: per kind of value an exported function that
//! takes the value's address and returns the address of an envelope of a `DebugView` (see `pm_api::debug`), whose
//! length [`pm_debug_len`] then gives. The debugger reads the envelope from memory and hands it to the debug tools.
//!
//! The functions are always part of the debug server, which is a tool for the developer's machine and never part of
//! the product (that runs the kernel as WebAssembly); behind a feature of the build, the checks of the workspace would
//! never compile them. Nothing in the program calls them, so [`keep_exports`] keeps them in the binary. The table of
//! their names ([`renderers`]) is written for the UI, so that it calls the names the program exports.
//!
//! Unsafe code, allowed where it occurs:
//!
//! - `#[unsafe(no_mangle)]` on the functions: the debugger finds them by their plain names; the names carry the prefix
//!   `pm_debug_` and are unique in the program.
//! - The dereference of the address: the debugger passes the address of a live value of the function's type in the
//!   stopped program, taken from the type it reports for the variable.
//!
//! A panic while drawing (e.g. of a world in the middle of an operation, whose loops are not closed yet) is caught
//! here, before it would leave an `extern "C"` function and abort the program; the envelope then says why nothing was
//! drawn. So is a stop of the request the kernel was stopped in, which the drawing reaches at its first check.
//!
//! Besides drawing, the kernel gives the debugger the text of a name ([`pm_debug_name_text`]), which the pretty
//! printer of names shows (see the gdb script of this crate), so that the debugger shows the same text as the logs
//! instead of formatting names a second time.

use std::sync::{Mutex, PoisonError};

use pm_api::debug::{
    BodyId, BodyRef, Curve, DebugTarget, EdgeId, EdgeRef, FaceId, FaceRef, LaneId, LoopId, Name, PCurve, ShellId,
    State, Surface, TopologyKind, TraceObject, Vec3, VertexId, VertexRef, World, debug_failure_envelope,
    debug_target_envelope,
};
use pm_api::{Bug, Stop};

/// The function that gives the length of the envelope the last drawing returned, by its path, as the debugger calls
/// it in the language of the program.
pub const LENGTH_FUNCTION: &str = concat!(module_path!(), "::pm_debug_len");

/// The envelope of the last drawing; its address is what the drawing returned.
static DRAWN: Mutex<Vec<u8>> = Mutex::new(Vec::new());

/// A value a debugger can draw.
trait Drawable {
    /// What the value is drawn as.
    fn target(&self) -> DebugTarget<'_>;
}

/// Draws a value, keeps the envelope and returns its address; a panic becomes an envelope that says why.
///
/// The exported functions call it without a closure of their own: a closure in their body would make the debugger
/// see their path as a module (of the closure) instead of a function it can call.
fn render<T: Drawable>(value: &T) -> *const u8 {
    let draw = std::panic::AssertUnwindSafe(|| debug_target_envelope(value.target()));
    let envelope =
        std::panic::catch_unwind(draw).unwrap_or_else(|payload| debug_failure_envelope(abort_text(&*payload)));
    let mut drawn = DRAWN.lock().unwrap_or_else(PoisonError::into_inner);
    *drawn = envelope;
    drawn.as_ptr()
}

/// The text the last call of [`pm_debug_name_text`] returned; its address is what the call returned. Apart from
/// [`DRAWN`], so that a printer showing a name between the calls of a drawing does not replace its envelope.
static TEXT: Mutex<String> = Mutex::new(String::new());

/// The text of a name as the logs show it ([`Name::to_text`]), UTF-8 at the returned address; [`pm_debug_text_len`]
/// gives its length. A panic (e.g. of a name the debugger reads from memory not yet written) becomes a text that says
/// why.
///
/// # Safety
/// `value` is the address of a live name, which nothing changes during the call: the debugger passes the address of a
/// value of the stopped program.
#[allow(
    unsafe_code,
    reason = "a function the debugger finds by its plain name; see the module"
)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn pm_debug_name_text(value: *const Name) -> *const u8 {
    #[allow(unsafe_code, reason = "the address the debugger passes; see the module")]
    // SAFETY: the precondition of the function.
    let name = unsafe { &*value };
    let mut shown = TEXT.lock().unwrap_or_else(PoisonError::into_inner);
    *shown = name_text(name);
    shown.as_ptr()
}

/// The text of a name, or why it could not be formatted. Apart from [`pm_debug_name_text`] for the same reason as
/// [`render`]: a closure in the body of an export would hide the export from the debugger.
fn name_text(name: &Name) -> String {
    let format = std::panic::AssertUnwindSafe(|| name.to_text());
    std::panic::catch_unwind(format).unwrap_or_else(|payload| format!("not formatted: {}", abort_text(&*payload)))
}

/// Why a call of the debugger into the stopped kernel ended without a result: the request it stopped in was stopped
/// from outside (the kernel checked the stop inside the call), or the text of the panic.
fn abort_text(abort: &(dyn std::any::Any + Send)) -> &str {
    if Stop::is_stop(abort) {
        return "the request was stopped";
    }
    Bug::message(abort).unwrap_or("a panic without a message")
}

/// The length of the text the last call of [`pm_debug_name_text`] returned, in bytes.
#[allow(
    unsafe_code,
    reason = "a function the debugger finds by its plain name; see the module"
)]
#[unsafe(no_mangle)]
pub extern "C" fn pm_debug_text_len() -> usize {
    TEXT.lock().unwrap_or_else(PoisonError::into_inner).len()
}

/// The length of the envelope the last drawing returned, in bytes.
#[allow(
    unsafe_code,
    reason = "a function the debugger finds by its plain name; see the module"
)]
#[unsafe(no_mangle)]
pub extern "C" fn pm_debug_len() -> usize {
    DRAWN.lock().unwrap_or_else(PoisonError::into_inner).len()
}

/// The lifetime that the name of a type with a lifetime parameter carries in Rust (e.g. `FaceRef<'_>`).
const ERASED_LIFETIME: &str = "<'_>";

/// The name of a type as the debugger reports it: the debug information has no lifetimes, so a handle like
/// `FaceRef<'_>` is `FaceRef` there.
fn debugger_name(type_name: &str) -> String {
    type_name.replace(ERASED_LIFETIME, "")
}

/// Declares per kind of value what it is drawn as, its exported function and its entry of [`renderers`], from one
/// list, so that the names the UI calls are the names the program exports.
macro_rules! renderers {
    ($($(#[$doc:meta])* $function:ident: $ty:ty => |$value:ident| $target:expr;)*) => {
        /// The functions a debugger calls to draw a value: (the value's type as the debugger names it, the function by
        /// its path).
        pub fn renderers() -> Vec<(String, &'static str)> {
            vec![$((
                debugger_name(std::any::type_name::<$ty>()),
                concat!(module_path!(), "::", stringify!($function)),
            )),*]
        }

        $(
            impl Drawable for $ty {
                fn target(&self) -> DebugTarget<'_> {
                    let $value = self;
                    $target
                }
            }

            $(#[$doc])*
            ///
            /// # Safety
            /// `value` is the address of a live value of this type, which nothing changes during the call: the
            /// debugger passes the address of a variable of the stopped program.
            #[allow(unsafe_code, reason = "a function the debugger finds by its plain name; see the module")]
            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn $function(value: *const $ty) -> *const u8 {
                #[allow(unsafe_code, reason = "the address the debugger passes; see the module")]
                // SAFETY: the precondition of the function.
                render(unsafe { &*value })
            }
        )*

        /// Keeps the functions of [`renderers`] in the binary.
        fn keep_renderers() {
            $(std::hint::black_box($function as unsafe extern "C" fn(*const $ty) -> *const u8);)*
        }
    };
}

/// An ID together with the world it means, as a debugger draws it.
struct InWorld<'a> {
    world: &'a World,
    object: TraceObject,
}

impl Drawable for InWorld<'_> {
    fn target(&self) -> DebugTarget<'_> {
        DebugTarget::Object(self.world, self.object)
    }
}

/// Declares per kind of ID its exported function, which draws the object of an ID in a world, and its entry of
/// [`object_renderers`], from one list, as [`renderers!`] does for values.
macro_rules! object_renderers {
    ($($function:ident: $ty:ty => $kind:ident;)*) => {
        /// The functions a debugger calls to draw the object of an ID in a world: (the ID's type as the debugger names
        /// it, the function by its path). Each takes the index of the ID (as its pretty printer shows it, e.g. 16 of
        /// `EdgeId(16)`) and the address of the world, so that an ID is drawn wherever the debugger shows it, also in a
        /// container that gives it no expression.
        pub fn object_renderers() -> Vec<(String, &'static str)> {
            vec![$((std::any::type_name::<$ty>().to_string(), concat!(module_path!(), "::", stringify!($function)))),*]
        }

        $(
            #[doc = concat!("Draws the object of a `", stringify!($ty), "` with the index `index` in `world`.")]
            ///
            /// # Safety
            /// `world` is the address of a live world, which nothing changes during the call: the debugger passes the
            /// address of a variable of the stopped program.
            #[allow(unsafe_code, reason = "a function the debugger finds by its plain name; see the module")]
            #[unsafe(no_mangle)]
            pub unsafe extern "C" fn $function(index: u32, world: *const World) -> *const u8 {
                #[allow(unsafe_code, reason = "the address the debugger passes; see the module")]
                // SAFETY: the precondition of the function.
                let world = unsafe { &*world };
                render(&InWorld { world, object: TraceObject::new(TopologyKind::$kind, index) })
            }
        )*

        /// Keeps the functions of [`object_renderers`] in the binary.
        fn keep_object_renderers() {
            $(std::hint::black_box($function as unsafe extern "C" fn(u32, *const World) -> *const u8);)*
        }
    };
}

/// Keeps the exported functions in the binary, which nothing else in the program calls. Called once by `main`.
pub fn keep_exports() {
    keep_renderers();
    keep_object_renderers();
    std::hint::black_box(pm_debug_len as extern "C" fn() -> usize);
    std::hint::black_box(pm_debug_name_text as unsafe extern "C" fn(*const Name) -> *const u8);
    std::hint::black_box(pm_debug_text_len as extern "C" fn() -> usize);
}

renderers! {
    /// Draws a `Vec3`, a point or a vector, as an arrow from the origin with its tip marked.
    pm_debug_vector: Vec3 => |v| DebugTarget::Vector(*v);
    /// Draws a curve.
    pm_debug_curve: Curve => |c| DebugTarget::Curve(c);
    /// Draws a curve of the parameter plane in its parameter plane.
    pm_debug_pcurve: PCurve => |c| DebugTarget::PCurve(c);
    /// Draws a surface.
    pm_debug_surface: Surface => |s| DebugTarget::Surface(s);
    /// Draws a world.
    pm_debug_world: World => |w| DebugTarget::World(w);
    /// Draws the world of a state.
    pm_debug_state: State => |s| DebugTarget::State(s);
    /// Draws the faces of a body.
    pm_debug_body: BodyRef<'static> => |b| DebugTarget::Body(*b);
    /// Draws a face.
    pm_debug_face: FaceRef<'static> => |f| DebugTarget::Face(*f);
    /// Draws the curve of an edge.
    pm_debug_edge: EdgeRef<'static> => |e| DebugTarget::Edge(*e);
    /// Draws the point of a vertex.
    pm_debug_vertex: VertexRef<'static> => |v| DebugTarget::Vertex(*v);
}

object_renderers! {
    pm_debug_body_id: BodyId => Body;
    pm_debug_shell_id: ShellId => Shell;
    pm_debug_face_id: FaceId => Face;
    pm_debug_loop_id: LoopId => Loop;
    pm_debug_lane_id: LaneId => Lane;
    pm_debug_edge_id: EdgeId => Edge;
    pm_debug_vertex_id: VertexId => Vertex;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes the table of the functions next to the protocol's TypeScript types, so that the UI calls the names the
    /// program exports instead of a copy.
    #[test]
    fn export_debug_renderers() {
        let table = |renderers: Vec<(String, &str)>| -> String {
            renderers
                .iter()
                .map(|(ty, function)| format!("  '{ty}': '{function}',\n"))
                .collect()
        };
        let entries = table(renderers());
        let objects = table(object_renderers());
        let text = format!(
            "// Generated by pm-server (test export_debug_renderers). Do not edit.\n\n\
             /**\n * The function of the debug server a debugger calls to draw a value, by the value's type as the\n \
             * debugger names it: it takes the value's address and returns the address of the envelope of a \
             DebugView.\n \
             */\n\
             export const DEBUG_RENDERERS: Readonly<Record<string, string>> = {{\n{entries}}};\n\n\
             /**\n * The function of the debug server a debugger calls to draw the object of an ID in a world, by \
             the\n \
             * ID's type as the debugger names it: it takes the index of the ID and the address of the world \
             and\n \
             * returns the address of the envelope of a DebugView.\n \
             */\n\
             export const DEBUG_OBJECT_RENDERERS: Readonly<Record<string, string>> = {{\n{objects}}};\n\n\
             /** The function that returns the length of the envelope the last drawing returned, in bytes. */\n\
             export const DEBUG_LENGTH_FUNCTION = '{LENGTH_FUNCTION}';\n"
        );
        let dir = std::env::var("TS_RS_EXPORT_DIR").expect("set in kernel/.cargo/config.toml");
        std::fs::write(std::path::Path::new(&dir).join("DebugRenderers.ts"), text).expect("generated dir is writable");
    }

    #[test]
    fn the_table_names_the_types_as_the_debugger_does() {
        let table = renderers();
        assert!(table.contains(&(
            "pm_geometry::curve::Curve".to_string(),
            "pm_server::debug::pm_debug_curve"
        )));
        assert!(table.contains(&(
            "pm_topology::handles::FaceRef".to_string(),
            "pm_server::debug::pm_debug_face"
        )));
        assert!(
            table
                .iter()
                .all(|(_, function)| function.starts_with("pm_server::debug::pm_debug_"))
        );
        assert_eq!(LENGTH_FUNCTION, "pm_server::debug::pm_debug_len");
    }

    /// A value whose drawing aborts, as a world in the middle of an operation can.
    struct Broken;

    impl Drawable for Broken {
        fn target(&self) -> DebugTarget<'_> {
            panic!("the loops cross")
        }
    }

    #[test]
    fn a_name_gives_its_text_as_the_logs_show_it() {
        let name = Name::numbered(None, pm_api::debug::Token::Extrude, 3);
        #[allow(unsafe_code, reason = "calls an export as the debugger does")]
        // SAFETY: the address of a live name.
        let address = unsafe { pm_debug_name_text(&name) };
        let length = pm_debug_text_len();
        #[allow(unsafe_code, reason = "reads the text as the debugger does")]
        // SAFETY: the text lives in TEXT until the next call, which no other test makes.
        let text = unsafe { std::slice::from_raw_parts(address, length) };
        assert_eq!(std::str::from_utf8(text), Ok("Extrude 3"));
    }

    #[test]
    fn a_drawing_returns_its_envelope_and_a_panic_its_reason() {
        let vector = Vec3::X;
        #[allow(unsafe_code, reason = "calls an export as the debugger does")]
        // SAFETY: the address of a live vector.
        let address = unsafe { pm_debug_vector(&vector) };
        let length = pm_debug_len();
        {
            let drawn = DRAWN.lock().unwrap_or_else(PoisonError::into_inner);
            assert_eq!((address, length), (drawn.as_ptr(), drawn.len()));
        }
        render(&Broken);
        let failed = DRAWN.lock().unwrap_or_else(PoisonError::into_inner).clone();
        assert!(String::from_utf8_lossy(&failed).contains("not drawn: the loops cross"));
    }
}
