//! Comparisons of values of floating-point numbers, whose comparison compares the numbers exactly, reported; those of
//! integers, and of the types of a higher crate, which ask for an identity or a variant, not.

use pm_numerics::{Vec2, Vec3};

#[derive(Clone, Copy, PartialEq)]
struct Count {
    n: u32,
}

#[derive(Clone, Copy, PartialEq)]
enum Containment {
    Inside,
    Boundary(f64),
}

fn compare(a: Vec3, b: Vec2, m: Option<f64>, t: (f64, u32), v: [f64; 2], c: Count, s: Containment) {
    let _ = a == Vec3::ZERO;
    let _ = b != Vec2::ZERO;
    let _ = m == Some(1.0);
    let _ = t == (1.0, 2);
    let _ = v == [0.0, 1.0];
    let _ = a.eq(&Vec3::X);
    let _ = c == Count { n: 1 };
    let _ = Some(1) == Some(2);
    let _ = (1, 2) == (1, 2);
    let _ = s == Containment::Inside;
}

fn main() {
    let _ = Containment::Boundary(0.5);
    compare(Vec3::X, Vec2::ZERO, None, (0.0, 1), [0.0; 2], Count { n: 1 }, Containment::Inside);
}
