//! The sign rule, the one place where `facing` and `direction` become signs. Every method of the layer takes its
//! signs from here:
//!
//! - the tangent of a curve follows the direction of travel;
//! - the normal of a face, and with it the normal curvature, follows the facing;
//! - the tangent in the parameter plane follows both: the direction of travel, and the side of view of the facing.

use pm_topology::{Direction, Facing};

/// +1 along the edge, −1 against it: the sign of the tangent in space.
pub(crate) fn tangent(direction: Direction) -> f64 {
    match direction {
        Direction::Along => 1.0,
        Direction::Against => -1.0,
    }
}

/// +1 for `Outward`, −1 for `Inward`: the sign of the normal of the face against the normal of the surface.
pub(crate) fn normal(facing: Facing) -> f64 {
    match facing {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    }
}

/// The sign of the normal curvature: it follows the normal.
pub(crate) fn curvature(facing: Facing) -> f64 {
    normal(facing)
}

/// The sign of the tangent in the parameter plane with the face on the left: the direction of travel, reversed once
/// more when the face is seen from the other side of the surface.
pub(crate) fn uv_tangent(facing: Facing, direction: Direction) -> f64 {
    tangent(direction) * normal(facing)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_of_signs() {
        let rows = [
            (Facing::Outward, Direction::Along, 1.0, 1.0, 1.0, 1.0),
            (Facing::Outward, Direction::Against, -1.0, 1.0, -1.0, 1.0),
            (Facing::Inward, Direction::Along, 1.0, -1.0, -1.0, -1.0),
            (Facing::Inward, Direction::Against, -1.0, -1.0, 1.0, -1.0),
        ];
        for (f, d, t, n, uv, k) in rows {
            assert_eq!((tangent(d), normal(f), uv_tangent(f, d), curvature(f)), (t, n, uv, k));
        }
    }
}
