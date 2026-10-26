//! Aligning the curves of a loop on a periodic surface, where every curve in the parameter plane has a
//! representation per multiple of the period and different creators deliver different ones.
//!
//! The normalization of the start makes the representation unique: two operations that build the same loop get the
//! same numbers, and comparing versions reports no change where there is none. Aligning lies here and not in the
//! topology, because it evaluates geometry (the periods of the surface, the ends of the curves).

use pm_geometry::{PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::Vec2;

/// A lane before it exists: without topology, only what aligning needs.
///
/// Invariant: t0 ≤ t1. Established by the creator.
///
/// # Cost
/// 96 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct LoopPiece {
    /// The curve in the parameter plane, in the direction of its edge.
    pub pcurve: PCurve,
    /// Start of the range of the edge.
    pub t0: f64,
    /// End of the range of the edge.
    pub t1: f64,
    /// The loop runs through the curve from t1 to t0.
    pub reversed: bool,
}

impl LoopPiece {
    /// The start in the direction of travel.
    fn start(&self) -> Vec2 {
        self.pcurve.eval(if self.reversed { self.t1 } else { self.t0 })
    }

    /// The end in the direction of travel.
    fn end(&self) -> Vec2 {
        self.pcurve.eval(if self.reversed { self.t0 } else { self.t1 })
    }
}

/// The multiple of `period` nearest to `offset`, as a count; 0 for a direction without a period.
fn periods_in(offset: f64, period: Option<f64>) -> f64 {
    period.map_or(0.0, |p| (offset / p).round())
}

/// See [`crate::GeometricAlgorithmsSurface::align_loop`]. Every curve is moved once, by the sum of the shift that
/// connects it to its predecessor and the normalization of the whole loop, so that a moved curve carries one rounding
/// only.
///
/// # Cost
/// O(pieces): two evaluations per piece, one allocation for the result.
pub(crate) fn align_loop(surface: &Surface, pieces: &[LoopPiece]) -> Vec<PCurve> {
    let (pu, pv) = surface.periods();
    if (pu.is_none() && pv.is_none()) || pieces.is_empty() {
        return pieces.iter().map(|p| p.pcurve.clone()).collect();
    }
    for piece in pieces {
        assert!(
            piece.t0 <= piece.t1,
            "a piece runs over t0 <= t1, got [{}, {}]",
            piece.t0,
            piece.t1
        );
    }
    let period = Vec2::new(pu.unwrap_or(0.0), pv.unwrap_or(0.0));
    let mut counts = Vec::with_capacity(pieces.len());
    counts.push((0.0, 0.0));
    let mut previous_end = pieces[0].end();
    for piece in &pieces[1..] {
        let offset = previous_end - piece.start();
        let count = (periods_in(offset.x, pu), periods_in(offset.y, pv));
        counts.push(count);
        let end = piece.end();
        previous_end = Vec2::new(end.x + count.0 * period.x, end.y + count.1 * period.y);
    }
    let first = pieces[0].start();
    let normal = (
        pu.map_or(0.0, |p| -(first.x / p).floor()),
        pv.map_or(0.0, |p| -(first.y / p).floor()),
    );
    pieces
        .iter()
        .zip(counts)
        .map(|(piece, (cu, cv))| {
            let (nu, nv) = (cu + normal.0, cv + normal.1);
            if nu == 0.0 && nv == 0.0 {
                piece.pcurve.clone()
            } else {
                piece.pcurve.shifted(Vec2::new(nu * period.x, nv * period.y))
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    use pm_geometry::{Cylinder, Frame, Line2, Plane};
    use pm_numerics::Vec3;

    use super::*;

    fn line(origin: Vec2, direction: Vec2) -> PCurve {
        PCurve::Line2(Line2::new(origin, direction))
    }

    fn cylinder() -> Surface {
        Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ))
    }

    #[test]
    fn a_loop_on_a_cylinder_becomes_a_chain_starting_in_the_first_period() {
        // A rectangle on the mantle from u = 3π/2 over the seam to u = 5π/2, with the pieces delivered in various
        // representations.
        let pieces = vec![
            LoopPiece {
                pcurve: line(Vec2::new(3.0 * FRAC_PI_2 + TAU, 0.0), Vec2::new(1.0, 0.0)),
                t0: 0.0,
                t1: PI,
                reversed: false,
            },
            LoopPiece {
                pcurve: line(Vec2::new(FRAC_PI_2, 0.0), Vec2::new(0.0, 1.0)),
                t0: 0.0,
                t1: 1.0,
                reversed: false,
            },
            LoopPiece {
                pcurve: line(Vec2::new(3.0 * FRAC_PI_2 - TAU, 1.0), Vec2::new(1.0, 0.0)),
                t0: 0.0,
                t1: PI,
                reversed: true,
            },
            LoopPiece {
                pcurve: line(Vec2::new(3.0 * FRAC_PI_2, 0.0), Vec2::new(0.0, 1.0)),
                t0: 0.0,
                t1: 1.0,
                reversed: true,
            },
        ];
        let aligned = align_loop(&cylinder(), &pieces);
        let travelled: Vec<LoopPiece> = pieces
            .iter()
            .zip(&aligned)
            .map(|(p, c)| LoopPiece {
                pcurve: c.clone(),
                ..p.clone()
            })
            .collect();
        let first = travelled[0].start();
        assert!((0.0..TAU).contains(&first.x));
        for w in travelled.windows(2) {
            assert!((w[0].end() - w[1].start()).length() < 1e-12);
        }
        assert!((travelled[3].end() - travelled[0].start()).length() < 1e-12);
    }

    #[test]
    fn a_ring_ends_one_period_beside_its_start() {
        let pieces = vec![LoopPiece {
            pcurve: line(Vec2::new(-TAU, 2.0), Vec2::new(1.0, 0.0)),
            t0: 0.5,
            t1: 0.5 + TAU,
            reversed: false,
        }];
        let aligned = align_loop(&cylinder(), &pieces);
        assert!((aligned[0].eval(0.5) - Vec2::new(0.5, 2.0)).length() < 1e-12);
    }

    #[test]
    fn without_a_period_the_curves_come_back_unchanged() {
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let pieces = vec![LoopPiece {
            pcurve: line(Vec2::new(-10.0, 2.0), Vec2::new(1.0, 0.0)),
            t0: 0.0,
            t1: 1.0,
            reversed: false,
        }];
        assert_eq!(align_loop(&plane, &pieces), vec![pieces[0].pcurve.clone()]);
        assert!(align_loop(&cylinder(), &[]).is_empty());
    }
}
