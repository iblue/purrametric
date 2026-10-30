//! Comparison operators: on floats reported, on integers, `usize`, `Ordering` and constants not.

use std::cmp::Ordering;

const SMALL: f64 = 1e-5;
const LARGE: f64 = 1e-3;

/// A point with a derived comparison: the `==` the derive generates is not reported.
#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct Point {
    x: f64,
}

fn floats(a: f64, b: f64, c: f32, d: &f64) -> bool {
    let less = a < b;
    let at_most = a <= b;
    let greater = a > 0.0;
    let at_least = a >= b;
    let equal = a == b;
    let unequal = c != 1.0;
    let behind_a_reference = *d < a || d == &b;
    less && at_most && greater && at_least && equal && unequal && behind_a_reference
}

fn checked(a: f64, b: f64) {
    assert!(a < b, "a precondition is a comparison too");
    assert_eq!(a, b);
}

fn ranges_and_patterns(t: f64, n: usize) -> bool {
    let in_range = (0.0..=1.0).contains(&t) || (..2.0).contains(&t);
    let matched = match t {
        0.0 => false,
        0.5..=1.0 => true,
        _ => in_range,
    };
    let integers = (0..3).contains(&n) && matches!(n, 0..=2);
    matched && integers
}

fn integers(i: i32, n: usize, o: Ordering) -> bool {
    i < 3 && n >= 2 && n != 0 && o == Ordering::Less && o != Ordering::Equal
}

fn constants(p: Point, q: Point) -> bool {
    const ORDERED: bool = SMALL < LARGE;
    const { assert!(SMALL < LARGE) };
    let constant_operands = SMALL < LARGE && 1.0 < 2.0;
    ORDERED && constant_operands && p == q
}

#[cfg_attr(
    dylint_lib = "float_comparison",
    allow(float_comparison, reason = "an exception said at its item")
)]
fn allowed(a: f64, b: f64) -> bool {
    a < b
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_test_compares_freely() {
        assert!(0.1 + 0.2 > 0.3);
    }
}

fn main() {
    let p = Point { x: 1.0 };
    let _ = (
        floats(1.0, 2.0, 3.0, &4.0),
        integers(1, 2, Ordering::Less),
        constants(p, p),
        allowed(1.0, 2.0),
        ranges_and_patterns(0.5, 1),
        p.x,
    );
    checked(1.0, 2.0);
}
