//! Loops of pieces of entities: the boundaries of regions and profiles, with the area they enclose.

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece, Polygon};
use pm_geometry::{Curve, CurveEval};
use pm_naming::Name;
use pm_numerics::{Box3, CONSTRAINT_TARGET, LINEAR_RESOLUTION, Vec3};

use crate::error::SketchError;
use crate::order::{Departure, departure};

/// A piece of an entity in a loop, and of every other entity lying on it: a stretch that several entities share is a
/// piece of each of them.
///
/// Invariant: t0 < t1, and the range lies in the range of the entity's curve (for a circle up to a multiple of the
/// period); `others` holds the pieces of the other entities lying on the segment ([`EntityPiece`]). Established by
/// `regions` and `profiles`.
///
/// # Cost
/// The curve and 56 bytes, without an allocation where the segment lies on one entity; where it lies on several, one
/// allocation of 32 bytes per piece of another entity.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchSegment {
    /// The curve of the entity in the coordinates of the sketch (z = 0).
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
    /// The loop runs through the curve from t1 to t0.
    pub reversed: bool,
    /// The name of the entity whose curve the segment is, the first of those it lies on: in a loop of regions the one
    /// of the smallest name. What is made of the segment as a new place is named after it (a point on it, a derived
    /// curve of it); what is made of the segment as a whole is named after all of them ([`SketchSegment::name`]).
    pub entity: Name,
    /// The pieces of the other entities lying on the segment, empty for a segment of one entity.
    pub others: Vec<EntityPiece>,
}

/// The piece of an entity that lies on a segment besides the entity of the segment's curve
/// ([`SketchSegment::others`]): the segment is a piece of that entity too, over this range of its curve.
///
/// Invariant: t0 < t1 within the range of the entity's curve (on a closed curve up to a multiple of the period), and
/// every point of the piece lies on the segment within the linear resolution. In a loop of regions, one edge of the
/// arrangement, the piece covers the whole segment; in a loop of a profile, where consecutive segments of one entity
/// are joined, it may cover a part of it. Established by `regions` and `profiles`.
///
/// # Cost
/// 32 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct EntityPiece {
    /// The name of the entity.
    pub entity: Name,
    /// Start of the range on the entity's curve.
    pub t0: f64,
    /// End of the range on the entity's curve.
    pub t1: f64,
    /// The loop runs through the entity's curve from t1 to t0.
    pub reversed: bool,
}

/// A closed loop: segments in the direction of travel, the area to their left.
///
/// Invariant: `corners[i]` is the point at the start of `segments[i]` (the node of the regions);
/// `corners` is empty exactly for a loop of one segment on a closed curve. Established by `regions` and `profiles`.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchLoop {
    /// The segments in the direction of travel.
    pub segments: Vec<SketchSegment>,
    /// The point at the start of each segment; empty for a loop of one segment on a closed curve.
    pub corners: Vec<Vec3>,
}

impl SketchSegment {
    /// A segment of the curve of one entity.
    pub fn of(entity: Name, curve: Curve, t0: f64, t1: f64, reversed: bool) -> SketchSegment {
        SketchSegment {
            curve,
            t0,
            t1,
            reversed,
            entity,
            others: Vec::new(),
        }
    }

    /// The names of the entities the segment lies on: that of its curve first, then the others in the order of
    /// [`SketchSegment::others`] (an entity with several pieces on a joined segment once per piece).
    ///
    /// # Cost
    /// O(1) per name; no allocation.
    pub fn entities(&self) -> impl Iterator<Item = &Name> {
        std::iter::once(&self.entity).chain(self.others.iter().map(|o| &o.entity))
    }

    /// The pieces of the entities the segment lies on, each with its range along the curve of its entity: that of the
    /// segment's own curve first, then [`SketchSegment::others`]. Whoever looks for the pieces of an entity, e.g. to
    /// place a point by a parameter along it, takes them from here, whichever entity is the segment's first.
    ///
    /// # Cost
    /// O(1) per piece, a copy of its name (a counted reference).
    pub fn pieces(&self) -> impl Iterator<Item = EntityPiece> + '_ {
        let own = EntityPiece {
            entity: self.entity.clone(),
            t0: self.t0,
            t1: self.t1,
            reversed: self.reversed,
        };
        std::iter::once(own).chain(self.others.iter().cloned())
    }

    /// The name of what is made of the segment as a whole, e.g. the edge of a sheet: the name of its entity, or, where
    /// it lies on several, their merged name ([`Name::merged_or_single`]), so that what is named after the edge is
    /// named after each of them.
    ///
    /// # Cost
    /// Nothing for a segment of one entity; otherwise one name and the sorting of the entities.
    pub fn name(&self) -> Name {
        if self.others.is_empty() {
            return self.entity.clone();
        }
        Name::merged_or_single(self.entities().cloned().collect())
    }

    /// The same segment travelled the other way: its own piece and every piece of another entity on it reversed, their
    /// curves and ranges kept.
    ///
    /// # Cost
    /// O(1) per piece; no allocation.
    pub fn backwards(mut self) -> SketchSegment {
        self.reversed = !self.reversed;
        for other in &mut self.others {
            other.reversed = !other.reversed;
        }
        self
    }

    /// The parameter at the start of the segment in the direction of travel.
    pub fn start_parameter(&self) -> f64 {
        if self.reversed { self.t1 } else { self.t0 }
    }

    /// The parameter at the end of the segment in the direction of travel.
    pub fn end_parameter(&self) -> f64 {
        if self.reversed { self.t0 } else { self.t1 }
    }

    /// A box that surely contains the segment.
    pub fn bounding_box(&self) -> Box3 {
        self.curve.bounding_box(self.t0, self.t1)
    }

    /// The derivative of the curve at the parameter `t` in the direction of travel: turned around where the segment runs
    /// against its curve.
    ///
    /// # Cost
    /// One derivative of the curve.
    pub(crate) fn travel_at(&self, t: f64) -> Vec3 {
        let along = self.curve.derivative(t);
        if self.reversed { -along } else { along }
    }

    /// How the segment leaves its start.
    pub(crate) fn departure(&self) -> Departure<'_> {
        departure(&self.curve, self.start_parameter(), self.end_parameter())
    }

    /// How the segment, reversed, leaves its end: the direction it arrives from.
    pub(crate) fn return_departure(&self) -> Departure<'_> {
        departure(&self.curve, self.end_parameter(), self.start_parameter())
    }

    /// The arc length of the segment.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the entity where the length of a curve without a closed form does not
    /// converge.
    ///
    /// # Cost
    /// That of [`CurveEval::length`].
    pub(crate) fn length(&self) -> Result<f64, SketchError> {
        self.curve
            .length(self.t0, self.t1)
            .map_err(|_| SketchError::Degenerate(self.entity.clone()))
    }
}

impl SketchLoop {
    /// The polygon of the loop for a triangulation: per segment its points sampled within `chord` and `angle`
    /// ([`GeometricAlgorithmsCurve::sample`]) in the direction of travel without the last one, which is the start of
    /// the next segment; the first point of each segment is its corner, so that consecutive segments meet
    /// exactly. No side may be split.
    ///
    /// A point of a segment near a corner that lies on the neighbouring segment there within the linear resolution is
    /// left out, as the regions decide positions: where two curves touch at a corner, the region has no width, and a
    /// solved tangency leaves one curve across the other within the target of the solver, so that a point of it a
    /// hair from the corner (e.g. where the sampling breaks a circle at a quadrant point) would make the polygon cross
    /// itself. Points farther from the neighbour lie on the side of it the regions decided.
    ///
    /// # Preconditions
    /// `chord` > 0; `angle` > 0.
    ///
    /// # Cost
    /// The sampling of every segment, and per end of a segment the projection of its points onto the neighbour up to
    /// the first one off it ([`GeometricAlgorithmsCurve::leading_on`]), usually one; one allocation per segment and
    /// two for the polygon.
    pub fn polygon(&self, chord: f64, angle: f64) -> Polygon {
        let mut points = Vec::new();
        let n = self.segments.len();
        // A loop of one segment has no other segment at its corner.
        let neighbours = !self.corners.is_empty() && n > 1;
        for (i, segment) in self.segments.iter().enumerate() {
            let mut parameters = segment.curve.sample(segment.t0, segment.t1, chord, Some(angle));
            if segment.reversed {
                parameters.reverse();
            }
            parameters.pop();
            let mut inner = &parameters[1.min(parameters.len())..];
            if neighbours {
                let (previous, next) = (&self.segments[(i + n - 1) % n], &self.segments[(i + 1) % n]);
                let curve = &segment.curve;
                let after = curve.leading_on(
                    inner.iter().copied(),
                    &previous.curve,
                    previous.t0,
                    previous.t1,
                    LINEAR_RESOLUTION,
                );
                inner = &inner[after..];
                let before = curve.leading_on(
                    inner.iter().rev().copied(),
                    &next.curve,
                    next.t0,
                    next.t1,
                    LINEAR_RESOLUTION,
                );
                inner = &inner[..inner.len() - before];
            }
            if let Some(&first) = parameters.first() {
                points.push(
                    self.corners
                        .get(i)
                        .copied()
                        .unwrap_or_else(|| segment.curve.eval(first))
                        .xy(),
                );
            }
            points.extend(inner.iter().map(|&t| segment.curve.eval(t).xy()));
        }
        Polygon::closed(points, false)
    }

    /// The pieces of the loop as a loop of curves in a plane ([`PlanarLoop`]), in its direction of travel: what tells
    /// its area, the points to try whether it lies inside another one ([`PlanarLoop::probes`]) and its winding
    /// ([`PlanarLoop::winding`]).
    ///
    /// # Cost
    /// O(segments), one allocation.
    pub(crate) fn pieces(&self) -> Vec<PlanarPiece<'_>> {
        self.segments
            .iter()
            .map(|segment| PlanarPiece {
                curve: &segment.curve,
                t0: segment.t0,
                t1: segment.t1,
                reversed: segment.reversed,
            })
            .collect()
    }

    /// The signed area: positive if the loop runs counterclockwise seen from +z. The part of curves without a closed
    /// form is integrated to the constraint target over the diagonal of the box of the loop, a hundredth of the width
    /// below which an area has no sense.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the entity of a segment whose integral does not converge.
    ///
    /// # Cost
    /// O(segments): a closed form per line, circle, ellipse and NURBS curve without weights, a quadrature per other
    /// segment.
    pub fn signed_area(&self) -> Result<f64, SketchError> {
        let size = self
            .segments
            .iter()
            .fold(Box3::empty(), |bounds, s| bounds.union(&s.bounding_box()))
            .diagonal();
        let target = CONSTRAINT_TARGET * size;
        let ring = PlanarLoop {
            pieces: &self.pieces(),
            corners: &self.corners,
        };
        ring.signed_area(Vec3::Z, target).map_err(|_| {
            // The piece whose integral failed names the entity.
            let share = target / self.segments.len() as f64;
            let failed = self
                .segments
                .iter()
                .find(|s| s.curve.area_vector_over(s.t0, s.t1, share).is_err());
            SketchError::Degenerate(failed.unwrap_or(&self.segments[0]).entity.clone())
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};
    use std::sync::Arc;

    use pm_geometry::{Circle, Ellipse, Frame, KnotVector, Line, NurbsCurve};
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::sketch_name;

    fn segment(curve: Curve, t0: f64, t1: f64, reversed: bool) -> SketchSegment {
        SketchSegment::of(sketch_name(), curve, t0, t1, reversed)
    }

    fn line(a: Vec3, b: Vec3) -> SketchSegment {
        let d = b - a;
        let length = d.length();
        segment(Curve::Line(Line::new(a, d * (1.0 / length))), 0.0, length, false)
    }

    #[test]
    fn a_segment_backwards_reverses_every_piece_on_it_and_keeps_their_ranges() {
        let a = Vec3::new(0.0, 0.0, 0.0);
        let b = Vec3::new(2.0, 0.0, 0.0);
        // One entity: only its own direction turns, twice back to the start.
        let lone = line(a, b);
        let back = lone.clone().backwards();
        assert!(back.reversed);
        assert_eq!(
            (back.start_parameter(), back.end_parameter()),
            (lone.end_parameter(), lone.start_parameter())
        );
        assert_eq!(back.clone().backwards(), lone);
        // Two entities, the other one running against the curve: both turn, the ranges stay.
        let mut shared = line(a, b);
        shared.others.push(EntityPiece {
            entity: Name::numbered(None, pm_naming::Token::Line, 2),
            t0: 1.0,
            t1: 3.0,
            reversed: true,
        });
        let back = shared.clone().backwards();
        let pieces: Vec<(f64, f64, bool)> = back.pieces().map(|p| (p.t0, p.t1, p.reversed)).collect();
        assert_eq!(pieces, vec![(0.0, 2.0, true), (1.0, 3.0, false)]);
        assert_eq!(back.backwards(), shared);
    }

    #[test]
    fn a_square_counterclockwise_has_positive_area() {
        let p = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 3.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
        ];
        let square = SketchLoop {
            segments: (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect(),
            corners: p.to_vec(),
        };
        assert!((square.signed_area().expect("converges") - 6.0).abs() < 1e-12);
        let reversed = SketchLoop {
            segments: square
                .segments
                .iter()
                .map(|s| SketchSegment {
                    reversed: true,
                    ..s.clone()
                })
                .collect(),
            corners: Vec::new(),
        };
        assert!((reversed.signed_area().expect("converges") + 6.0).abs() < 1e-12);
    }

    /// A quarter of the circle of radius 10 about the origin from (0, 10) clockwise to a hair past its quadrant point
    /// (10, 0), then a vertical line down at `x` and a line back up to the start: the corners and the loop.
    fn quarter_and_side(x: f64) -> SketchLoop {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let hair = 1e-9;
        let arc = segment(Curve::Circle(Circle::new(frame, 10.0)), -hair, PI / 2.0, true);
        let corners = vec![
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(x, -10.0 * hair, 0.0),
            Vec3::new(x, -20.0, 0.0),
        ];
        SketchLoop {
            segments: vec![arc, line(corners[1], corners[2]), line(corners[2], corners[0])],
            corners,
        }
    }

    #[test]
    fn a_point_on_the_neighbour_at_a_corner_is_left_out_of_the_polygon() {
        // The side crosses the circle by less than the linear resolution and touches it there; the point the sampling
        // puts at the quadrant (10, 0), a hair before the corner, lies on the side within the resolution.
        let touching = quarter_and_side(10.0 - 5e-9).polygon(0.01, 0.2);
        assert!(
            touching.points.iter().all(|p| p.x <= 10.0 - 5e-9 || p.y < 0.0),
            "{:?}",
            touching.points
        );
        // The general case: away from the side, every point of the sampling stays.
        let apart = quarter_and_side(30.0).polygon(0.01, 0.2);
        assert_eq!(apart.points.len(), touching.points.len() + 1);
        assert!(apart.points.contains(&pm_numerics::Vec2::new(10.0, 0.0)));
        for (a, b) in touching.points.iter().zip(&apart.points) {
            if a.y > 0.0 {
                assert_eq!(a, b);
            }
        }
    }

    /// The area of the loop of one segment on a closed curve.
    fn area(segment: &SketchSegment) -> f64 {
        let ring = SketchLoop {
            segments: vec![segment.clone()],
            corners: Vec::new(),
        };
        ring.signed_area().expect("a closed form")
    }

    #[test]
    fn a_curve_with_weights_has_its_area_and_its_length_by_quadrature() {
        // A quarter of a circle of radius 2 about the origin, exactly as a quadratic with the weight cos 45° in its
        // middle, closed by its two radii: against the closed form of the circle, both ways round.
        let (start, corner, end) = (Vec3::X * 2.0, Vec3::new(2.0, 2.0, 0.0), Vec3::Y * 2.0);
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("one span");
        let weights = vec![1.0, sqrt(0.5), 1.0];
        let arc = NurbsCurve::new(Arc::new(knots), vec![start, corner, end], weights).expect("regular");
        let arc = segment(Curve::Nurbs(Arc::new(arc)), 0.0, 1.0, false);
        assert!((arc.length().expect("converges") - PI).abs() < 1e-9);
        let sector = SketchLoop {
            segments: vec![arc, line(end, Vec3::ZERO), line(Vec3::ZERO, start)],
            corners: vec![start, end, Vec3::ZERO],
        };
        assert!((sector.signed_area().expect("converges") - PI).abs() < 1e-7);
        let back = SketchLoop {
            segments: sector.segments.iter().rev().map(|s| s.clone().backwards()).collect(),
            corners: Vec::new(),
        };
        assert!((back.signed_area().expect("converges") + PI).abs() < 1e-7);
    }

    #[test]
    fn circles_and_ellipses_have_their_area_off_the_origin() {
        let frame = Frame::new(Vec3::new(3.0, -1.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = segment(Curve::Circle(Circle::new(frame, 2.0)), 0.0, TAU, false);
        assert!((area(&circle) - 4.0 * PI).abs() < 1e-12);
        let clockwise = Frame::new(Vec3::new(3.0, -1.0, 0.0), -Vec3::Z, Vec3::X).expect("not parallel");
        let circle = segment(Curve::Circle(Circle::new(clockwise, 2.0)), 0.0, TAU, false);
        assert!((area(&circle) + 4.0 * PI).abs() < 1e-12);
        let ellipse = segment(Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0)), 0.0, TAU, true);
        assert!((area(&ellipse) + 3.0 * PI).abs() < 1e-12);
        // A half disc: the arc and its chord.
        let half = SketchLoop {
            segments: vec![
                segment(Curve::Circle(Circle::new(frame, 2.0)), 0.0, PI, false),
                line(Vec3::new(1.0, -1.0, 0.0), Vec3::new(5.0, -1.0, 0.0)),
            ],
            corners: Vec::new(),
        };
        assert!((half.signed_area().expect("converges") - 2.0 * PI).abs() < 1e-12);
    }
}
