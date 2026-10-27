//! The exports and the import of the module. The unsafe code of the WebAssembly kernel lives here, in two kinds, each
//! allowed where it occurs (the native debug server has its own, for the debugger):
//!
//! - `#[unsafe(no_mangle)]` on the exports: the host finds them by their plain names, and an unmangled name could
//!   clash with another symbol of the same name; the names carry the prefix `pm_` and are unique in the module.
//! - The call of the import `pm_panic`: foreign code, which the compiler cannot check. The host reads `len` bytes at
//!   `ptr` and returns; both lie in a string that lives for the call.
//!
//! The instance is single threaded (WebAssembly without threads), so the kernel lives in a `Mutex` that is never
//! contended; it takes the place of a `static mut`, which would need unsafe code at every access.

use std::sync::{Mutex, Once, PoisonError};

use pm_api::KERNEL_VERSION;

use crate::Kernel;

#[link(wasm_import_module = "env")]
#[allow(unsafe_code, reason = "the declaration of the host's import; see the module")]
unsafe extern "C" {
    /// Receives the message of a panic, UTF-8 at `ptr` with `len` bytes, before the module traps.
    fn pm_panic(ptr: *const u8, len: usize);
}

/// The kernel of the instance, created by the first call.
static KERNEL: Mutex<Option<Kernel>> = Mutex::new(None);

/// Installs the panic hook once.
static HOOK: Once = Once::new();

/// Runs `f` on the kernel of the instance, creating it and installing the panic hook first if needed.
fn with_kernel<T>(f: impl FnOnce(&mut Kernel) -> T) -> T {
    HOOK.call_once(|| {
        std::panic::set_hook(Box::new(|info| report(&info.to_string())));
    });
    let mut kernel = KERNEL.lock().unwrap_or_else(PoisonError::into_inner);
    f(kernel.get_or_insert_with(Kernel::new))
}

/// Hands the message of a panic to the host.
fn report(message: &str) {
    #[allow(unsafe_code, reason = "the call of the host's import; see the module")]
    // SAFETY: the host reads `message.len()` bytes at its address, which stay valid for the call, and keeps no
    // pointer to them.
    unsafe {
        pm_panic(message.as_ptr(), message.len());
    }
}

/// An address of the linear memory as the ABI passes it: addresses of `wasm32` are 32 bits wide.
fn address(ptr: *const u8) -> u32 {
    u32::try_from(ptr as usize).expect("an address of wasm32 has 32 bits")
}

/// Space for a request of `len` bytes; see the ABI in the crate.
#[allow(unsafe_code, reason = "an export the host finds by its plain name; see the module")]
#[unsafe(no_mangle)]
pub extern "C" fn pm_alloc(len: u32) -> u32 {
    with_kernel(|k| address(k.alloc(len as usize)))
}

/// Handles the request at `ptr` and returns the length of the reply; see the ABI in the crate.
#[allow(unsafe_code, reason = "an export the host finds by its plain name; see the module")]
#[unsafe(no_mangle)]
pub extern "C" fn pm_request(ptr: u32, len: u32) -> u32 {
    with_kernel(|k| {
        let reply = k.request(ptr as usize, len as usize);
        u32::try_from(reply).expect("a reply is smaller than the 4 GiB of a wasm32 memory")
    })
}

/// The address of the last reply.
#[allow(unsafe_code, reason = "an export the host finds by its plain name; see the module")]
#[unsafe(no_mangle)]
pub extern "C" fn pm_reply() -> u32 {
    with_kernel(|k| address(k.reply()))
}

/// The address of the version of the build.
#[allow(unsafe_code, reason = "an export the host finds by its plain name; see the module")]
#[unsafe(no_mangle)]
pub extern "C" fn pm_build() -> u32 {
    address(KERNEL_VERSION.as_ptr())
}

/// The length of the version of the build in bytes.
#[allow(unsafe_code, reason = "an export the host finds by its plain name; see the module")]
#[unsafe(no_mangle)]
pub extern "C" fn pm_build_len() -> u32 {
    u32::try_from(KERNEL_VERSION.len()).expect("a version is short")
}
