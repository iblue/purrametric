//! The walls round a fill's gap: the direction the face beside a piece leaves its edge in, and whether every piece
//! asked for tangency stands on such a wall.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]

use pm_numerics::cos;

use super::*;

/// Samples along an edge at which its wall is looked at.
const WALL_SAMPLES: usize = 8;

/// The ribbon at a boundary sample: the direction the face beside leaves its edge in, away from it, and the face's
/// normal (a fill left apart: toward the plane's normal `nrm`).
pub(super) fn ribbon(src: &MeowSource, fe: &FillEdge, t: f64, nrm: Vec3) -> Option<(Vec3, Vec3)> {
    let b = src.beside(fe.edge)?;
    let r = -src.toward_face(fe.edge, t);
    let r = if !fe.joins && r.dot(nrm) < 0.0 { -r } else { r };
    let n = b.normal(b.pcurve.eval(t));
    (r.len2() > 0.5).then_some((r, n))
}

/// Whether every edge asked for tangency has its wall standing round the gap: the wall leaving it within
/// `Policy::dome_tilt` of the plane's normal, at samples along it.
pub(super) fn dome_walls(src: &MeowSource, chain: &[FillEdge], nrm: Vec3) -> bool {
    let tangent: Vec<&FillEdge> = chain
        .iter()
        .filter(|fe| fe.continuity > MeowContinuity::G0 && src.beside(fe.edge).is_some())
        .collect();
    !tangent.is_empty()
        && tangent.iter().all(|fe| {
            let ed = &src.edges[fe.edge];
            (0..=WALL_SAMPLES).all(|i| {
                ribbon(src, fe, ed.t0 + (ed.t1 - ed.t0) * i as f64 / WALL_SAMPLES as f64, nrm)
                    .is_some_and(|(r, _)| r.dot(nrm) >= cos(Policy::DEFAULT.dome_tilt))
            })
        })
}
