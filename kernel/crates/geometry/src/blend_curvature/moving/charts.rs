//! A moving section on two smooth charts. The four spring
//! coordinates are independent unknowns. Coincidence of the offsets
//! supplies three equations and the normal plane of the guide one.

#[cfg(any(test, feature = "test-support"))]
mod polynomial;
mod smooth;
#[cfg(any(test, feature = "test-support"))]
pub use polynomial::PolynomialSections;
pub use smooth::RowProofs;

use super::*;
use crate::surface_curve::Form;

/// Four coordinates of the ball and four variables in the section plane.
const FULL: usize = LAYOUT + 2 * 2;

/// A regular Surface with the normal oriented towards the ball.
/// The two levers convert the correction box to chart parameters.
trait Support {
    fn levers(&self, uv: Vec2) -> [f64; 2];
    fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> Option<(Jet3<Range, N>, Form<N>)>;
}

/// Both charts use normals pointing from the contact to the ball.
struct Pair<S>([S; 2]);

impl<S: Support> Supports<FULL> for Pair<S> {
    fn contact_levers(&self, contacts: &[f64], out: &mut [f64]) {
        let places = contacts.as_chunks::<2>().0;
        for ((pair, &[u, v]), chart) in out.as_chunks_mut::<2>().0.iter_mut().zip(places).zip(&self.0) {
            pair.copy_from_slice(&chart.levers(Vec2::new(u, v)));
        }
    }

    fn springs<const N: usize>(
        &self,
        state: State<Jet<Range, N>, FULL>,
        radius: Jet<Range, N>,
        [cos, sin]: [Jet<Range, N>; 2],
        [edge, tangent]: [Jet3<Range, N>; 2],
    ) -> Option<Springs<N, FULL>> {
        let at = |i: usize| {
            let start = LAYOUT + 2 * i;
            self.0[i].at([state[start], state[start + 1]])
        };
        let (p, a) = at(0)?;
        let (q, b) = at(1)?;
        let centre = p.plus(a.normal.times(radius));
        let difference = centre.minus(q.plus(b.normal.times(radius)));
        let zero = Jet::constant(Range::point(0.0));
        let minus_one = Jet::constant(Range::point(-1.0));
        let [x, other] = [a.normal, b.normal].map(|n| n.times(minus_one));
        // At the root the unit tangent of the trace at either spring
        // is the projection of the opposite radius divided by sin θ.
        // Its sign is immaterial in the quadratic form.
        let curvature = |f: Form<N>, n: Jet3<Range, N>, m: Jet3<Range, N>| {
            let t = m.minus(n.times(cos)).times(sin.reciprocal());
            t.dot(t.mapped(&f.columns))
        };
        let curvatures = [curvature(a, x, other), curvature(b, other, x)];
        let equations = [
            zero,
            zero,
            zero,
            zero,
            centre.minus(edge).dot(tangent),
            difference.coordinate(0),
            difference.coordinate(1),
            difference.coordinate(2),
        ];
        Some(Springs {
            centre,
            x,
            other,
            curvatures,
            equations,
        })
    }
}
