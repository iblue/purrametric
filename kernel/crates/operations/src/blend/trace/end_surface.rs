//! The Surface of the end Face that closes a blend across its Edge, and its cuts with the Surfaces beside it.
//!
//! An end Face holds the Vertex where the chain ends, both contacts there and every rim on an Edge of the body that
//! bounds it. A plane does so wherever these rims are straight or lie in it. A curved rim leaves that plane: the end
//! Face is then the rim carried along the chord from the Vertex to the other contact. Of a straight rim this is the
//! plane again.

use pm_face_algorithms::settle_uncertain;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Hints, IntersectionError, SearchRegion};
use pm_geometry::{Curve, Line, PCurve, PCurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{Box2, Box3, Vec2, Vec3};
use pm_topology::FaceRef;

use super::branch_between;

/// The Surface of an end Face.
#[derive(Clone, Debug)]
pub(super) enum EndSurface {
    /// A plane through the Vertex and both contacts.
    Flat(Plane),
    /// A curved rim carried along the chord from the Vertex to the contact on the other support.
    Ruled(RuledEnd),
}

/// A rim carried along a chord.
///
/// Invariant: `surface` holds the rim and every line along `chord` through it; `corners` are the places of the Vertex,
/// of the contact on the rim and of the other contact on it, in this order. Established by [`EndSurface::ruled`].
#[derive(Clone, Debug)]
pub(super) struct RuledEnd {
    surface: Surface,
    chord: Vec3,
    corners: [Vec2; 3],
}

/// A boundary of an end Face. The intersection with the adjacent Surface supplies the
/// Curve between the prescribed corners and its PCurve on that Surface in the same parameter.
pub(super) struct SectionRim {
    /// The curve, over [t0, t1].
    pub curve: Curve,
    pub t0: f64,
    pub t1: f64,
    /// True when the Curve runs from the first prescribed corner to the second.
    pub forward: bool,
    /// Its curve on the support.
    pub on_support: PCurve,
    /// Its deviation from the support, zero for an exact curve.
    pub deviation: f64,
}

impl EndSurface {
    /// The Surface that the Curve `rim` sweeps along the chord `across` from the Vertex of the end, at its parameter
    /// `from`, to the contact on the other support. The contact on the rim lies at its parameter `to`.
    ///
    /// The blend leaves the other support tangentially, and the chord lies in that support where it is plane: the cut
    /// with the blend then touches the line through the Vertex in the other contact. A rim whose Curve goes on beyond
    /// the Vertex has that touch inside the Surface instead of on its boundary.
    ///
    /// # Preconditions
    /// `across` is longer than `tol`; the tangent of the rim runs along it nowhere between `from` and `to`.
    ///
    /// # Cost
    /// O(1), and a copy of the Curve of the rim, which is shared where it holds data.
    pub(super) fn ruled(rim: &Curve, [from, to]: [f64; 2], across: Vec3, tol: f64) -> EndSurface {
        let chord = across
            .normalized()
            .expect("a contact of a blend lies a strip width from the Vertex where it ends");
        let swept = rim.extrude(across, tol);
        let corners = [
            swept.start.eval(from),
            swept.start.eval(to),
            swept.side(from).eval(across.length()),
        ];
        EndSurface::Ruled(RuledEnd {
            surface: swept.surface,
            chord,
            corners,
        })
    }

    /// The Surface as it is stored with the end Face.
    pub(super) fn surface(&self) -> Surface {
        match self {
            EndSurface::Flat(plane) => Surface::Plane(*plane),
            EndSurface::Ruled(ruled) => ruled.surface.clone(),
        }
    }

    /// The normal of the Surface at the Vertex.
    pub(super) fn normal(&self) -> Vec3 {
        match self {
            EndSurface::Flat(plane) => plane.frame().z(),
            EndSurface::Ruled(ruled) => {
                let [at, ..] = ruled.corners;
                ruled.surface.normal(at.x, at.y)
            }
        }
    }

    /// Whether the Surface holds the straight line between two of its points that lie `chord` apart, within `tol`.
    fn holds_chord(&self, chord: Vec3, tol: f64) -> bool {
        match self {
            EndSurface::Flat(_) => true,
            EndSurface::Ruled(ruled) => chord
                .normalized()
                .is_some_and(|along| along.is_parallel_within(ruled.chord, chord.length(), tol)),
        }
    }

    /// The part of the parameter plane in which a cut between the points `from` and `to` of the Surface is sought: as far
    /// beyond them as they lie apart.
    fn region(&self, from: Vec3, to: Vec3) -> Box2 {
        let reach = from.dist(to);
        match self {
            EndSurface::Flat(plane) => {
                Box2::from_points([from, to].map(|p| plane.frame().local(p).xy())).expanded(reach)
            }
            EndSurface::Ruled(ruled) => {
                let beyond = ruled.surface.parameter_reach(ruled.corners, reach);
                let corners = ruled.corners.into_iter();
                ruled
                    .surface
                    .held_at_ends(Box2::from_points(corners.flat_map(|p| [p - beyond, p + beyond])))
            }
        }
    }

    /// The cut of this Surface with `surface` between two corners. Trace it from the corners over the given parameter
    /// `region` of `surface`, within a chord length of the corners; other cuts of both Surfaces there are not sought.
    /// With a support Face, resolve uncertain regions against its Loops. On a planar Surface the chord between the
    /// projected corners gives the cut directly where this Surface holds it.
    ///
    /// # Preconditions
    /// The corners are distinct and lie on both Surfaces within their tolerances.
    ///
    /// # Errors
    /// [`IntersectionError`] if the cut fails, [`IntersectionError::NotConverged`] at `to` if no branch runs between
    /// both points.
    ///
    /// # Cost
    /// O(1) for a chord on a plane; otherwise the branches through both corners.
    pub(super) fn cut(
        &self,
        surface: &Surface,
        region: Box2,
        support: Option<FaceRef<'_>>,
        [from, to]: [Vec3; 2],
        tol: f64,
    ) -> Result<SectionRim, IntersectionError> {
        if let Surface::Plane(on) = surface
            && self.holds_chord(to - from, tol)
        {
            // Both points lie on the plane within their tolerances (the vertex) and the fit of the contact curve (the
            // contact point): the line runs between their feet on it, which those tolerances cover.
            let foot = |p: Vec3| p - on.frame().z() * (p - on.frame().origin()).dot(on.frame().z());
            let (from, to) = (foot(from), foot(to));
            let chord = to - from;
            let direction = chord
                .normalized()
                .expect("the contact point of a blend lies a strip width from the vertex where it ends");
            let line = Curve::Line(Line::new(from, direction));
            // Between the feet the line lies in the plane; its curve there moves its points by the rounding at most.
            let (on_support, shift) = line.on_plane(on, 0.0, chord.length());
            return Ok(SectionRim {
                curve: line,
                t0: 0.0,
                t1: chord.length(),
                forward: true,
                on_support,
                deviation: shift,
            });
        }
        let reach = from.dist(to);
        let search = SearchRegion {
            uv_a: self.region(from, to),
            uv_b: region,
            space: Box3::from_points([from, to]).expanded(reach),
        };
        let hints = Hints {
            through: vec![from, to],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = self.surface().intersect_through(surface, &search, &hints, tol)?;
        let (k, forward) = branch_between(&x).ok_or(IntersectionError::NotConverged(to))?;
        // The search reaches beyond the support: a region left undecided beside it, at which the branch does not end,
        // concerns nothing of it.
        settle_uncertain(&x, [None, support], tol, |i| i == k)?;
        let b = &x.branches[k];
        Ok(SectionRim {
            curve: b.curve.clone(),
            t0: b.t0,
            t1: b.t1,
            forward,
            on_support: b.pcurve_b.clone(),
            deviation: b.deviation,
        })
    }

    /// The curve over [t0, t1] in the parameter plane of this Surface: exact in a plane that holds it within the linear
    /// resolution, which the tolerance of every Edge covers.
    ///
    /// # Preconditions
    /// The curve lies on the Surface within its tolerance.
    ///
    /// # Errors
    /// [`IntersectionError`] if a curve that has no exact form there cannot be fitted.
    ///
    /// # Cost
    /// O(1) for an exact curve in a plane, otherwise a fit.
    pub(super) fn pcurve(&self, curve: &Curve, t0: f64, t1: f64) -> Result<PCurve, IntersectionError> {
        if let EndSurface::Flat(plane) = self
            && let Some((pcurve, _)) = curve.in_plane(plane, t0, t1)
        {
            return Ok(pcurve);
        }
        curve
            .pcurve_on(&self.surface(), t0, t1, false)
            .map(|(pcurve, _)| pcurve)
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Curve, CurveEval, Frame, Line, PCurveEval, Plane, Surface, SurfaceEval};
    use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, sqrt};
    use pm_topology::World;

    use super::EndSurface;
    use crate::blend_tests::{ArcWall, arc_at_a_side};

    /// The radius of the arc that is carried.
    const RADIUS: f64 = 4.0;

    /// The arc of [`RADIUS`] about (0, 4, 0) in the plane z = 0, carried from its start at the origin as far as half a
    /// radian on, and along the chord down to (0, 0, −2); with these three points.
    fn carried() -> (EndSurface, [Vec3; 3]) {
        let mut world = World::new();
        let (body, _) = arc_at_a_side(&mut world, ArcWall::Upright, true);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.middle().coincides(Vec3::new(RADIUS, RADIUS, 0.0), LINEAR_RESOLUTION))
            .expect("the arc of the floor");
        let start = rim
            .vertices()
            .find(|v| v.point().coincides(Vec3::ZERO, LINEAR_RESOLUTION))
            .expect("the arc starts at the edge");
        let (from, away) = rim.leaving(start.id());
        let to = if away.dot(rim.curve().derivative(from)) > 0.0 {
            from + 0.5
        } else {
            from - 0.5
        };
        let far = Vec3::new(0.0, 0.0, -2.0);
        let end = EndSurface::ruled(rim.curve(), [from, to], far - start.point(), LINEAR_RESOLUTION);
        (end, [start.point(), rim.curve().eval(to), far])
    }

    #[test]
    fn a_carried_rim_holds_its_corners_and_the_chord_through_them() {
        let (end, [start, on_rim, far]) = carried();
        let EndSurface::Ruled(ruled) = &end else {
            panic!("a curved rim is carried")
        };
        for (at, corner) in ruled.corners.iter().zip([start, on_rim, far]) {
            assert!(ruled.surface.eval(at.x, at.y).coincides(corner, LINEAR_RESOLUTION));
        }
        // The normal at the Vertex, square to the rim and to the chord.
        assert!(end.normal().cross(Vec3::Y).length() < 1e-12);
        assert!(end.holds_chord(far - start, LINEAR_RESOLUTION));
        assert!(!end.holds_chord(on_rim - start, LINEAR_RESOLUTION));
    }

    #[test]
    fn a_carried_rim_cuts_a_plane_in_the_chord_or_in_a_curve() {
        let (end, [start, on_rim, far]) = carried();
        // The side x = 0 through the axis: along the chord.
        let side = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"),
        ));
        let everywhere = Box2::from_points([Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)]);
        let straight = end
            .cut(&side, everywhere, None, [start, far], LINEAR_RESOLUTION)
            .expect("the chord");
        assert!(matches!(straight.curve, Curve::Line(_)) && straight.forward);
        // A plane through the contact on the rim and the other one, along y: an arc of an ellipse on the cylinder, from
        // corner to corner.
        let over = on_rim - far;
        let normal = over.cross(Vec3::Y).normalized().expect("not parallel");
        let slope = Surface::Plane(Plane::new(Frame::new(far, normal, Vec3::Y).expect("not parallel")));
        let bent = end
            .cut(&slope, everywhere, None, [on_rim, far], LINEAR_RESOLUTION)
            .expect("the arc between both");
        let (first, last) = if bent.forward {
            (bent.t0, bent.t1)
        } else {
            (bent.t1, bent.t0)
        };
        assert!(bent.curve.eval(first).coincides(on_rim, 1e-6) && bent.curve.eval(last).coincides(far, 1e-6));
        let middle = bent.curve.eval((bent.t0 + bent.t1) / 2.0);
        let (x, y) = (middle.x, middle.y - RADIUS);
        assert!((sqrt(x * x + y * y) - RADIUS).abs() < 1e-6);
        let on = bent.on_support.eval((bent.t0 + bent.t1) / 2.0);
        assert!(slope.eval(on.x, on.y).coincides(middle, 1e-6));
        // And its curve on the carried rim, in the same parameter.
        let pcurve = end.pcurve(&bent.curve, bent.t0, bent.t1).expect("on the cylinder");
        let at = pcurve.eval((bent.t0 + bent.t1) / 2.0);
        assert!(end.surface().eval(at.x, at.y).coincides(middle, 1e-6));
    }

    #[test]
    fn a_flat_end_cuts_a_plane_in_the_chord_and_holds_it_exactly() {
        let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let end = EndSurface::Flat(Plane::new(frame));
        let top = Surface::Plane(Plane::new(Frame::new(Vec3::Z, Vec3::Z, Vec3::X).expect("not parallel")));
        let (from, to) = (Vec3::Z, Vec3::Z + Vec3::Y * 3.0);
        let everywhere = Box2::from_points([Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)]);
        let cut = end
            .cut(&top, everywhere, None, [from, to], LINEAR_RESOLUTION)
            .expect("the chord");
        assert_eq!((cut.t0, cut.t1, cut.forward), (0.0, 3.0, true));
        assert_eq!(cut.curve, Curve::Line(Line::new(from, Vec3::Y)));
        assert_eq!(end.normal(), Vec3::X);
        let pcurve = end.pcurve(&cut.curve, 0.0, 3.0).expect("in the plane");
        let at = pcurve.eval(3.0);
        assert!(end.surface().eval(at.x, at.y).coincides(to, LINEAR_RESOLUTION));
    }
}
