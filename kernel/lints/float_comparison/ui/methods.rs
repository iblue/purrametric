//! Comparing methods: on floats reported, called or passed as a function, and in the closures of sorting; on
//! integers not.

fn floats(a: f64, b: f64, c: f32) -> f64 {
    let ordered = a.partial_cmp(&b).is_some() && a.total_cmp(&b).is_lt();
    let signs = a.is_sign_negative() || b.is_sign_positive() || c.signum() > 0.0;
    let operators_as_methods = a.lt(&b) || a.eq(&b);
    if ordered && signs && operators_as_methods {
        a.min(b).max(0.0).clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

fn functions(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values.iter().copied().fold(0.0, f64::max)
}

fn closures(values: &mut [f64]) -> Option<f64> {
    values.sort_by(|a, b| b.partial_cmp(a).expect("numbers"));
    values.iter().copied().max_by(|a, b| a.total_cmp(b))
}

fn integers(i: i32, n: usize, values: &mut [usize]) -> usize {
    let found = values.binary_search_by(|v| v.cmp(&n)).is_ok();
    let _ = (i.max(0).signum(), i.clamp(-2, 2), found);
    n.min(values.len())
}

fn main() {
    let mut values = [2.0, 1.0];
    let mut indices = [2, 1];
    let _ = (
        floats(1.0, 2.0, 3.0),
        functions(&mut values),
        closures(&mut values),
        integers(1, 2, &mut indices),
    );
}
