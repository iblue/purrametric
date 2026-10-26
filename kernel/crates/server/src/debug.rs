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
//! drawn.

use std::sync::{Mutex, PoisonError};

use pm_api::debug::{
    BodyRef, Curve, DebugTarget, EdgeRef, FaceRef, State, Surface, Vec3, VertexRef, World, debug_failure_envelope,
    debug_target_envelope,
};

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
    let envelope = std::panic::catch_unwind(draw).unwrap_or_else(|payload| {
        let detail = payload
            .downcast_ref::<String>()
            .map(String::as_str)
            .or_else(|| payload.downcast_ref::<&str>().copied())
            .unwrap_or("a panic without a message");
        debug_failure_envelope(detail)
    });
    let mut drawn = DRAWN.lock().unwrap_or_else(PoisonError::into_inner);
    *drawn = envelope;
    drawn.as_ptr()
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
            vec![$((debugger_name(std::any::type_name::<$ty>()), concat!(module_path!(), "::", stringify!($function)))),*]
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

        /// Keeps the exported functions in the binary, which nothing else in the program calls. Called once by `main`.
        pub fn keep_exports() {
            $(std::hint::black_box($function as unsafe extern "C" fn(*const $ty) -> *const u8);)*
            std::hint::black_box(pm_debug_len as extern "C" fn() -> usize);
        }
    };
}

renderers! {
    /// Draws a point.
    pm_debug_point: Vec3 => |p| DebugTarget::Point(*p);
    /// Draws a curve.
    pm_debug_curve: Curve => |c| DebugTarget::Curve(c);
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes the table of the functions next to the protocol's TypeScript types, so that the UI calls the names the
    /// program exports instead of a copy.
    #[test]
    fn export_debug_renderers() {
        let entries: String = renderers()
            .iter()
            .map(|(ty, function)| format!("  '{ty}': '{function}',\n"))
            .collect();
        let text = format!(
            "// Generated by pm-server (test export_debug_renderers). Do not edit.\n\n\
             /**\n * The function of the debug server a debugger calls to draw a value, by the value's type as the\n \
             * debugger names it: it takes the value's address and returns the address of the envelope of a DebugView.\n \
             */\n\
             export const DEBUG_RENDERERS: Readonly<Record<string, string>> = {{\n{entries}}};\n\n\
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
    fn a_drawing_returns_its_envelope_and_a_panic_its_reason() {
        let point = Vec3::X;
        #[allow(unsafe_code, reason = "calls an export as the debugger does")]
        // SAFETY: the address of a live point.
        let address = unsafe { pm_debug_point(&point) };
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
