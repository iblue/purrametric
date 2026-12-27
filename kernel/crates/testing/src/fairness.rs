//! How often the curvature of a Face swings along the lines of its parameters: the measure by which a part test holds a
//! Face to be fair, where its volume and its area say nothing about ripples.

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_geometry::ParameterAxis;
use pm_numerics::{Vec2, compare_exact, larger_exact, largest_exact, part_bound, smallest_exact, swings_above};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

/// The share of the range of the curvature along a line below which a swing shows in no reflection; likewise the share
/// of the curvature itself below which its whole range along the line does not.
pub const VISIBLE_SWING: f64 = 0.02;

/// The intervals into which a line of a Face is divided to look at its curvature: some thirty per interval of a surface
/// with as many knots as a fill has, so that no swing between two knots is missed.
pub const CURVATURE_PLACES: usize = 600;

/// How often the mean curvature of `face` swings visibly ([`VISIBLE_SWING`]) along the line on which the parameter
/// `along` runs over the whole range of the Face and the other one is fixed.
///
/// A line on which the curvature rises to one place and falls again has one swing, one on which it only rises has none,
/// and each dip or ripple on the way adds one ([`pm_numerics::swings`]). The facing of the Face does not matter. A line
/// whose curvature ranges over less than [`VISIBLE_SWING`] of its largest value has none, so that the rounding
/// on a cylinder does not count.
///
/// # Parameters
/// - `face`: the Face; of a trimmed one the line runs over the box of its loops, beyond them too.
/// - `along`: the parameter that runs.
/// - `share`: where the other parameter is fixed, as a share of its range, between 0 at its start and 1 at its end.
///
/// # Returns
/// The number of swings; places without a curvature (a pole) are passed over.
///
/// # Preconditions
/// `share` lies in [0, 1].
///
/// # Cost
/// [`CURVATURE_PLACES`] evaluations of the second derivatives.
pub fn curvature_swings(face: FaceRef<'_>, along: ParameterAxis, share: f64) -> usize {
    assert!(
        (0.0..=1.0).contains(&share),
        "a share of the range of a parameter lies in [0, 1]"
    );
    let range = face.uv_box();
    let (from, to) = (range.min, range.max);
    let curvature = |k: usize| {
        let at = match along {
            ParameterAxis::U => Vec2::new(
                part_bound(from.x, to.x, CURVATURE_PLACES, k),
                from.y + (to.y - from.y) * share,
            ),
            ParameterAxis::V => Vec2::new(
                from.x + (to.x - from.x) * share,
                part_bound(from.y, to.y, CURVATURE_PLACES, k),
            ),
        };
        face.curvature_at(at).map(|curvature| curvature.mean())
    };
    let along_line: Vec<f64> = (0..=CURVATURE_PLACES).filter_map(curvature).collect();
    let reason = "curvatures along one line, the ends of their range";
    let highest = largest_exact(along_line.iter().copied(), f64::NEG_INFINITY, reason);
    let lowest = smallest_exact(along_line.iter().copied(), f64::INFINITY, reason);
    let seen = VISIBLE_SWING * larger_exact(highest, -lowest, "the largest size of a curvature along the line");
    match compare_exact(
        highest - lowest,
        seen,
        "a range against the share that decides whether it is seen",
    ) {
        Ordering::Greater => swings_above(&along_line, VISIBLE_SWING).len(),
        Ordering::Less | Ordering::Equal => 0,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::sync::Arc;

    use pm_geometry::{Curve, Cylinder, Ellipse, ExtrusionSurface, Frame, Surface};
    use pm_naming::{Name, Token};
    use pm_numerics::Vec3;
    use pm_operations::prelude::*;
    use pm_topology::{Facing, World};

    use super::*;

    /// The swings along u and along v half way across the rectangle from `low` to `high` on `surface`.
    fn swings_on(surface: Surface, low: Vec2, high: Vec2, facing: Facing) -> [usize; 2] {
        let mut world = World::new();
        let corners = vec![low, Vec2::new(high.x, low.y), high, Vec2::new(low.x, high.y)];
        let name = |token| Name::numbered(None, token, 1);
        let body = world
            .surface_sheet(surface, &[corners], facing, name(Token::Face), name(Token::Body))
            .expect("corners apart");
        let face = world.body(body).faces().next().expect("a face");
        ParameterAxis::ALL.map(|along| curvature_swings(face, along, 0.5))
    }

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn the_curvature_round_an_elliptic_tube_swings_with_its_vertices() {
        let tube = || {
            let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(ellipse, Vec3::Z)))
        };
        for facing in [Facing::Outward, Facing::Inward] {
            // over a quarter from a sharp vertex to a flat one the curvature only falls
            let quarter = swings_on(tube(), Vec2::new(0.0, 0.0), Vec2::new(0.25 * TAU, 5.0), facing);
            assert_eq!(quarter, [0, 0], "{facing:?}");
            // over three quarters it turns at two vertices between its ends
            let most = swings_on(tube(), Vec2::new(0.0, 0.0), Vec2::new(0.75 * TAU, 5.0), facing);
            assert_eq!(most, [2, 0], "{facing:?}");
        }
    }

    #[test]
    fn the_rounding_of_an_even_curvature_is_no_swing() {
        // (oblique in space, so that the curvature is rounded at every place)
        let oblique = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 2.0), Vec3::X).expect("not parallel");
        let tube = Surface::Cylinder(Cylinder::new(oblique, 7.0));
        let swings = swings_on(tube, Vec2::new(0.1, 0.0), Vec2::new(2.0, 5.0), Facing::Outward);
        assert_eq!(swings, [0, 0]);
    }

    #[test]
    #[should_panic(expected = "lies in [0, 1]")]
    fn a_line_beside_the_face_is_a_bug() {
        let mut world = World::new();
        let tube = Surface::Cylinder(Cylinder::new(frame(), 1.0));
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| Vec2::new(u, v));
        let name = |token| Name::numbered(None, token, 1);
        let body = world
            .surface_sheet(
                tube,
                &[corners.to_vec()],
                Facing::Outward,
                name(Token::Face),
                name(Token::Body),
            )
            .expect("corners apart");
        let face = world.body(body).faces().next().expect("a face");
        curvature_swings(face, ParameterAxis::U, 1.5);
    }
}
