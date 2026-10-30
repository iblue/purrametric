//! Aligning the curves of a loop on a periodic surface, where every curve in the parameter plane has a
//! representation per multiple of the period and different creators deliver different ones.
//!
//! The normalization of the start makes the representation unique: two operations that build the same loop get the
//! same numbers, and comparing versions reports no change where there is none. A path that is to join a loop is
//! aligned to the place where it attaches instead. Aligning lies here and not in the
//! topology, because it evaluates geometry (the periods of the surface, the ends of the curves).

use pm_geometry::{PCurve, PCurveEval, Surface, SurfaceEval, periods_between, periods_from};
use std::cmp::Ordering;

use pm_numerics::{Vec2, compare_exact};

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

/// See [`crate::GeometricAlgorithmsSurface::align_loop`]. Every curve is moved once, by the sum of the shift that
/// connects it to its predecessor and the normalization of the whole loop, so that a moved curve carries one rounding
/// only.
///
/// # Cost
/// O(pieces): two evaluations per piece, one allocation for the result.
pub(crate) fn align_loop(surface: &Surface, pieces: &[LoopPiece], anchor: Option<Vec2>) -> Vec<PCurve> {
    let (pu, pv) = surface.periods();
    if (pu.is_none() && pv.is_none()) || pieces.is_empty() {
        return pieces.iter().map(|p| p.pcurve.clone()).collect();
    }
    for piece in pieces {
        assert!(
            compare_exact(
                piece.t0,
                piece.t1,
                "the ends of a piece, whose order its invariant states as given"
            ) != Ordering::Greater,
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
        let start = piece.start();
        let count = (
            pu.map_or(0.0, |p| periods_between(start.x, previous_end.x, p)),
            pv.map_or(0.0, |p| periods_between(start.y, previous_end.y, p)),
        );
        counts.push(count);
        let end = piece.end();
        previous_end = Vec2::new(end.x + count.0 * period.x, end.y + count.1 * period.y);
    }
    let first = pieces[0].start();
    let shift = |from: f64, period: Option<f64>, to: Option<f64>| {
        period.map_or(0.0, |p| match to {
            Some(to) => periods_between(from, to, p),
            None => periods_from(from, 0.0, p),
        })
    };
    let normal = (
        shift(first.x, pu, anchor.map(|a| a.x)),
        shift(first.y, pv, anchor.map(|a| a.y)),
    );
    pieces
        .iter()
        .zip(counts)
        .map(|(piece, (cu, cv))| {
            let (nu, nv) = (cu + normal.0, cv + normal.1);
            // Whole numbers of periods: no shift exactly where both are zero.
            let unshifted = compare_exact(nu, 0.0, "a whole number of periods, exact in f64") == Ordering::Equal
                && compare_exact(nv, 0.0, "a whole number of periods, exact in f64") == Ordering::Equal;
            if unshifted {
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
        let aligned = align_loop(&cylinder(), &pieces, None);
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
        let aligned = align_loop(&cylinder(), &pieces, None);
        assert!((aligned[0].eval(0.5) - Vec2::new(0.5, 2.0)).length() < 1e-12);
    }

    #[test]
    fn a_path_with_an_anchor_begins_there_and_is_the_unanchored_chain_moved_by_whole_periods() {
        // Two pieces of a path on the mantle, the second delivered a period off; anchored two periods below.
        let pieces = vec![
            LoopPiece {
                pcurve: line(Vec2::new(1.0, 0.0), Vec2::new(1.0, 0.0)),
                t0: 0.0,
                t1: 1.0,
                reversed: false,
            },
            LoopPiece {
                pcurve: line(Vec2::new(2.0 + TAU, 0.0), Vec2::new(0.0, 1.0)),
                t0: 0.0,
                t1: 1.0,
                reversed: false,
            },
        ];
        let anchor = Vec2::new(1.0 - 2.0 * TAU, 0.0);
        let anchored = align_loop(&cylinder(), &pieces, Some(anchor));
        let free = align_loop(&cylinder(), &pieces, None);
        assert!((anchored[0].eval(0.0) - anchor).length() < 1e-12);
        assert!((anchored[0].eval(1.0) - anchored[1].eval(0.0)).length() < 1e-12);
        for (a, f) in anchored.iter().zip(&free) {
            let d = a.eval(0.5) - f.eval(0.5);
            assert!((d.x + 2.0 * TAU).abs() < 1e-12 && d.y.abs() < 1e-12, "{d:?}");
        }
        // Anchored where the chain lies without one: the same chain.
        assert_eq!(align_loop(&cylinder(), &pieces, Some(free[0].eval(0.0))), free);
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
        assert_eq!(align_loop(&plane, &pieces, None), vec![pieces[0].pcurve.clone()]);
        assert_eq!(
            align_loop(&plane, &pieces, Some(Vec2::new(5.0, 5.0))),
            vec![pieces[0].pcurve.clone()]
        );
        assert!(align_loop(&cylinder(), &[], None).is_empty());
    }
}
