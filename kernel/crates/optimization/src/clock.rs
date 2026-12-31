//! Elapsed time in seconds for the layout, fitting and shape optimization deadlines.
//! Only differences on one host enter the search. Checkpoints store the selected shape.

/// A monotonic reading relative to an unspecified origin.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn seconds() -> f64 {
    const NANOS_PER_SECOND: f64 = 1_000_000_000.0;
    pm_trace::monotonic_clock() as f64 / NANOS_PER_SECOND
}

/// The worker supplies the same monotonic time scale as the interactive preview.
#[cfg(target_arch = "wasm32")]
pub(crate) fn seconds() -> f64 {
    const MILLIS_PER_SECOND: f64 = 1000.0;
    #[link(wasm_import_module = "env")]
    #[allow(unsafe_code, reason = "a scalar clock import without pointers or caller obligations")]
    unsafe extern "C" {
        safe fn pm_now() -> f64;
    }
    pm_now() / MILLIS_PER_SECOND
}

#[cfg(test)]
mod tests {
    #[test]
    fn readings_do_not_decrease() {
        let start = super::seconds();
        assert!(start.is_finite() && start <= super::seconds());
    }
}
