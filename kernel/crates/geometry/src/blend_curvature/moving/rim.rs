//! Reduced equations on an oblique rim for comparison with the full system.

use super::*;
use crate::{BlendSurface, Cylinder, Ellipse, Plane};

/// On the oblique rim only the polar angle is additionally unknown.
const REDUCED: usize = LAYOUT + 1;

/// The geometry of the test rim. The centre lies inside the cylinder
/// and below the plane. The course is their ellipse of intersection.
struct Rim<'a> {
    wall: &'a Cylinder,
    plane: &'a Plane,
}

impl Course for Ellipse {
    /// Value and tangent at an angle on the rim.
    fn point_and_tangent<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; 2] {
        let [c, s] = radial(u);
        let frame = self.frame();
        let a = Jet3::constant(Range::coordinates_of(frame.x()));
        let b = Jet3::constant(Range::coordinates_of(frame.y()));
        let edge = Jet3::constant(Range::coordinates_of(frame.origin()))
            .plus(a.times(c.scaled(self.major())))
            .plus(b.times(s.scaled(self.minor())));
        let tangent = b.times(c.scaled(self.minor())).minus(a.times(s.scaled(self.major())));
        [edge, tangent]
    }

    fn divisions(&self, a: f64, b: f64) -> Vec<f64> {
        crate::periodic::angle_spans(a, b)
    }
}

impl Supports<REDUCED> for Rim<'_> {
    fn contact_levers(&self, out: &mut [f64]) {
        out[0] = self.wall.radius();
    }

    fn springs<const N: usize>(
        &self,
        state: State<Jet<Range, N>, REDUCED>,
        r: Jet<Range, N>,
        [cos, sin]: [Jet<Range, N>; 2],
        [edge, tangent]: [Jet3<Range, N>; 2],
    ) -> Option<Springs<N, REDUCED>> {
        let constant = <Jet<Range, N> as JetScalar>::constant;
        let phi = state[LAYOUT];
        let [c, s] = radial(phi);
        let frame = self.wall.frame();
        let [a, b, z] = [frame.x(), frame.y(), frame.z()].map(|v| Jet3::constant(Range::coordinates_of(v)));
        let x = a.times(c).plus(b.times(s));
        let meridian = b.times(c).minus(a.times(s));
        let n = Jet3::constant(Range::coordinates_of(self.plane.frame().z()));
        let base =
            Jet3::constant(Range::coordinates_of(frame.origin())).plus(x.times(constant(self.wall.radius()).minus(r)));
        let height = Jet3::constant(Range::coordinates_of(self.plane.frame().origin()))
            .minus(base)
            .dot(n)
            .minus(r)
            .over(z.dot(n));
        let centre = base.plus(z.times(height));
        let y = n.minus(x.times(cos)).times(sin.reciprocal());
        let projection = y.dot(meridian);
        let k = projection.times(projection).over(constant(self.wall.radius()));
        let zero = constant(0.0);
        Some(Springs {
            centre,
            x,
            other: n,
            curvatures: [k, zero],
            equations: [zero, zero, zero, zero, centre.minus(edge).dot(tangent)],
        })
    }
}

/// Check one interval of a G2 net against the moving normal section
/// on an inclined circular cylinder. The same three station solutions
/// can be reused by adjoining intervals with a common end solution.
///
/// # Parameters
/// - `patches` is one full row of the net, including both continuations.
/// - `blend` gives the supports, the Edge and its size law.
/// - `shape` is the transition share.
/// - `solutions` are the solved ball at the start, exact midpoint and end.
///
/// # Returns
/// An upper bound on the position error over the full interval if the
/// section branch, its orientation and the moving overlaps are resolved.
/// The accompanying lower bounds give the normalized continuation on
/// each side, limited by both the fitted row and the moving transitions.
/// None where the proof needs a shorter interval or the branch is unresolved.
///
/// # Preconditions
/// The row consists of polynomial biquintics on the same longitudinal
/// span with the springs at ±1. The Edge is the elliptical intersection
/// of the cylinder and the plane in that order. The stations belong to that span
/// and use continuous cylinder angles. The two end parameters are ordered
/// and admit a resolvable midpoint. Material lies inside the wall
/// and below the plane. The section has a positive radius and 0 < shape ≤ 1.
///
/// # Cost
/// A fixed number of interval evaluations of the layout system, then
/// O(patches) comparisons of fixed degree. Four bounded length integrals
/// on an arc of at most one revolution. Scratch storage for the knots of
/// those integrals, the layout rule and the three sampled sections.
///
/// # Examples
/// ```
/// # #[cfg(feature = "test-support")]
/// # fn check(row: &[pm_geometry::Patch], blend: &pm_geometry::BlendSurface, data: [pm_geometry::SectionSolution; 3]) {
/// use pm_geometry::test_support::rim_section_error;
/// use pm_numerics::FIT_ACCURACY;
///
/// if let Some(bound) = rim_section_error(row,blend,0.5,data) {
///     let _accepted = bound.position.value() <= FIT_ACCURACY && bound.reach.iter().all(|r| r.value() > 0.0);
///     // A larger bound requires refinement or an independent check.
/// }
/// # }
/// ```
pub fn rim_section_error(
    patches: &[Patch],
    blend: &BlendSurface,
    shape: f64,
    solutions: [SectionSolution; 3],
) -> Option<CurvatureBounds> {
    let (
        BlendSupport::Surface(Surface::Cylinder(wall), NormalSide::Negative),
        BlendSupport::Surface(Surface::Plane(plane), NormalSide::Negative),
        Curve::Ellipse(course),
    ) = (blend.left(), blend.right(), blend.edge())
    else {
        panic!("the rim is the intersection of the wall and the top plane");
    };
    Motion::new(blend.definition(), Rim { wall, plane }, *course, shape).check(
        patches,
        solutions,
        None,
        |_| true,
        &OverlapHint::new(),
    )
}
