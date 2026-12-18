//! Inversion of the fitted G2 net over its full knot range, including the end polynomials.

use super::*;

/// Exercise the general projection without supplying a starting point.
/// Each span contributes its centre. Also include the two springs, the
/// ends of the continuations and the centre of each longitudinal join.
///
/// # Preconditions
/// The bands are the complete, ordered pieces of a shared transverse fit.
pub(super) fn check(bands: &[Surface]) {
    let nets: Vec<_> = bands
        .iter()
        .map(|band| {
            let Surface::Nurbs(n) = band else { unreachable!() };
            n.as_ref()
        })
        .collect();
    let [max_u, max_v] = NurbsSurface::inverse_bounds(&nets).expect("a single inverse over the fitted bands");
    for (band, n) in bands.iter().zip(nets) {
        let u = n.u_knots();
        let v = n.v_knots();
        let projection = crate::surface_distance::OntoSurface::new(band, n.knot_range());
        let target = crate::PROJECTION_TARGET;

        for (_, u0, u1) in u.intervals() {
            let middle = Range::new(u0, u1).middle();
            let (lo, hi) = v.range();
            let places = [lo, -1.0, 1.0, hi]
                .into_iter()
                .chain(v.intervals().map(|(_, a, b)| Range::new(a, b).middle()));
            for (x, y) in places
                .map(|y| (middle, y))
                .chain([u0, u1].into_iter().map(|x| (x, 0.0)))
            {
                let p = band.eval(x, y);
                let (uv, _) = projection.project(p);
                let x2 = u.period().map_or(uv.x, |period| unroll(uv.x, x, period));
                let distance = band.eval(uv.x, uv.y).dist(p);
                assert!(
                    distance <= target,
                    "at ({x},{y}) projected to {uv:?}, distance {distance}"
                );
                assert!(
                    (x - x2).abs() <= target * max_u.value() && (y - uv.y).abs() <= target * max_v.value(),
                    "at ({x},{y}) projected to {uv:?}"
                );
            }
        }
    }
}
