//! Exceptions of the lint: at an item it stays silent; below an item it is reported, also where it silences the
//! comparison it stands at.

#[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "the example of an exception at an item"))]
fn at_an_item(a: f64, b: f64) -> bool {
    a < b
}

fn below_an_item(a: f64, b: f64) -> bool {
    #[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "at a statement"))]
    let less = a < b;
    #[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "at an expression"))]
    {
        less || a > b
    }
}

fn main() {
    at_an_item(0.5, 1.5);
    below_an_item(0.5, 1.5);
}
