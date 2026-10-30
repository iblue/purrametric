//! A build of tests (`--test`): its comparisons are checks, not decisions, and nothing is reported, neither in a
//! `#[cfg(test)]` module nor in a test function.

#[cfg(test)]
mod tests {
    #[test]
    fn a_test_module_compares_freely() {
        let (a, b): (f64, f64) = (0.1 + 0.2, 0.3);
        assert!(a > b && a.max(b) == a);
        assert_eq!(pm_numerics::compare_exact(a, b, ""), std::cmp::Ordering::Greater);
    }
}

#[test]
fn a_test_function_compares_freely() {
    assert!(1.5f64.min(2.0) < 2.0);
}
