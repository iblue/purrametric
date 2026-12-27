//! Cut the corner between two Lines of a planar or spatial sketch straight ([`crate::corner`]).
//!
//! The chamfer is a Line between a point on each of the two, held by its distances from the sharp corner: the first
//! number is the distance on the first Line, and the second end follows from the way ([`ChamferSize`]). Each number is a
//! dimension, and the two take away the freedom the two new points bring.
//!
//! | Way | On the second Line | Holds it |
//! |---|---|---|
//! | equal | as far from the corner as on the first | `EqualDistance` |
//! | two distances | at the second distance | `PointPointDistance` |
//! | distance and angle | where the chamfer leaves the first Line at the angle, inside the triangle it cuts off | `Angle` |
//!
//! An Arc takes no chamfer: along it the distance from the corner would be a chord, not the length cut off, and the
//! angle would have no Line to lie at.

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_naming::Name;
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, sin_cos};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::corner::Corner;
use crate::curve::beyond_resolution;
use crate::entity::{EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The number of objects every chamfer creates first: the Line, its two ends, and four constraints (the corner on both
/// Lines, the first distance and what holds the second end).
pub const CHAMFER_CREATES: usize = 7;

/// How a chamfer is measured. The first distance is that from the sharp corner to the end on the first Line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferSize {
    /// The same distance on both Lines.
    Equal {
        /// The distance in mm, > 0.
        distance: f64,
    },
    /// A distance on each Line.
    Distances {
        /// The distance on the first Line in mm, > 0.
        first: f64,
        /// The distance on the second Line in mm, > 0.
        second: f64,
    },
    /// A distance on the first Line and the angle there.
    DistanceAngle {
        /// The distance on the first Line in mm, > 0.
        distance: f64,
        /// The angle between the first Line and the chamfer in radians, in (0, π), inside the triangle that is cut off.
        angle: f64,
    },
}

impl Sketch {
    /// Cuts the corner `corner` (see the module) in this working copy, `first` being the Line the first distance lies
    /// on. Returns the names it created: the Line, from its end on the first Line to that on the second, these two
    /// ends, the `PointOnCurve` of the corner on both Lines in the order of their IDs, the first distance and what
    /// holds the second end. What keeps the middles of the Lines on them follows ([`Sketch::cut_back`]).
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for a distance or an angle out of its range or not finite. Those of
    /// [`Sketch::corner_at`]. [`SketchError::WrongEntityKind`] with a segment that is no Line, and with `first` if it
    /// does not end at the corner. [`SketchError::Degenerate`] with the Line that is not longer than what is cut off
    /// it, or that the chamfer does not reach at the angle; with the corner for a distance below the linear resolution.
    ///
    /// # Cost
    /// That of [`Sketch::corner_at`], and constant time to place the Line.
    pub(crate) fn chamfer_corner(
        &mut self,
        corner: SketchPointId,
        first: EntityId,
        size: ChamferSize,
    ) -> Result<Vec<Name>, SketchError> {
        size.check()?;
        let first_name = self.entity(first).name.clone();
        let corner = self.corner_at(corner)?;
        for &curve in &corner.curves {
            self.line(curve)?;
        }
        let Some(side) = corner.were.iter().position(|&line| line == first) else {
            return Err(SketchError::WrongEntityKind(first_name));
        };
        let first = corner.curves[side];
        let distances = self.chamfer_distances(&corner, side, size)?;
        let (mut at, mut places) = ([0.0; 2], [Vec3::ZERO; 2]);
        for (side, distance) in distances.into_iter().enumerate() {
            if !beyond_resolution(distance) {
                return Err(SketchError::Degenerate(self.point(corner.point).name.clone()));
            }
            let piece = &corner.chain.pieces()[side];
            let place = self.point(corner.point).position + away(&corner, side) * distance;
            let (foot, gap) = piece.curve.project(place, piece.t0, piece.t1);
            match classify(gap, LINEAR_RESOLUTION) {
                Comparison::Greater => {
                    return Err(SketchError::Degenerate(self.entity(corner.curves[side]).name.clone()));
                }
                Comparison::Less | Comparison::Within => {}
            }
            at[side] = foot;
            places[side] = self.place_inside(&corner, side, foot)?;
        }
        let construction = corner.curves.iter().all(|&l| self.entity(l).construction);
        let (start, start_name) = self.insert_point(places[side]);
        let (end, end_name) = self.insert_point(places[1 - side]);
        let ends = if side == 0 { [start, end] } else { [end, start] };
        let extra = self.cut_back(&corner, ends, at)?;
        let geometry = EntityGeometry::Line(LineEntity { start, end });
        let name = self.new_entity_name(geometry.token());
        let chamfer = self.insert_checked_entity(name.clone(), geometry, construction)?;
        self.join_seeds(corner.curves, chamfer)?;
        self.join_in_offsets(corner.curves, chamfer);
        let distance = |end, value| {
            Constraint::Value(ValueConstraint::PointPointDistance {
                a: corner.point,
                b: end,
                value,
            })
        };
        let second = match size {
            ChamferSize::Equal { .. } => Constraint::Geometric(GeometricConstraint::EqualDistance {
                a: corner.point,
                b: start,
                c: corner.point,
                d: end,
            }),
            ChamferSize::Distances { second, .. } => distance(end, second),
            ChamferSize::DistanceAngle { angle, .. } => Constraint::Value(ValueConstraint::Angle {
                line_a: first,
                line_b: chamfer,
                value: angle,
                // The angle lies between the way from the end to the corner and the chamfer, which is the direction of
                // a Line that ends there and the reverse one of a Line that starts there.
                supplementary: self.entity(first).geometry.ends().is_some_and(|(s, _)| s == start),
            }),
        };
        let mut created = vec![name, start_name, end_name];
        let held = corner
            .on_supports()
            .into_iter()
            .chain([distance(start, size.first()), second]);
        for constraint in held {
            self.check_constraint(&constraint)?;
            created.push(self.insert_constraint(constraint).1);
        }
        assert_eq!(
            created.len(),
            CHAMFER_CREATES,
            "a chamfer creates its Line, two ends and four constraints"
        );
        created.extend(extra);
        Ok(created)
    }

    /// The distances from the corner to the ends of the chamfer on its two segments, in their order; `side` is that of
    /// the first Line.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the second Line if a chamfer at the angle does not reach it.
    fn chamfer_distances(&self, corner: &Corner, side: usize, size: ChamferSize) -> Result<[f64; 2], SketchError> {
        let first = size.first();
        let second = match size {
            ChamferSize::Equal { distance } => distance,
            ChamferSize::Distances { second, .. } => second,
            ChamferSize::DistanceAngle { angle, .. } => {
                // The law of sines in the triangle cut off, whose third angle is π less the angle and that of the
                // corner: its sine is that of their sum.
                let (u, v) = (away(corner, side), away(corner, 1 - side));
                let (sin, cos) = sin_cos(angle);
                let opposite = sin * u.dot(v) + cos * u.cross(v).length();
                match classify(opposite, ANGULAR_RESOLUTION) {
                    Comparison::Greater => first * sin / opposite,
                    Comparison::Less | Comparison::Within => {
                        let second = corner.curves[1 - side];
                        return Err(SketchError::Degenerate(self.entity(second).name.clone()));
                    }
                }
            }
        };
        Ok(if side == 0 { [first, second] } else { [second, first] })
    }
}

impl ChamferSize {
    /// The distance on the first Line.
    fn first(self) -> f64 {
        match self {
            ChamferSize::Equal { distance } | ChamferSize::DistanceAngle { distance, .. } => distance,
            ChamferSize::Distances { first, .. } => first,
        }
    }

    /// Checks the ranges of the numbers.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] with the range the first number out of its own had to be in.
    fn check(self) -> Result<(), SketchError> {
        let positive = |value: f64| {
            if ValueRange::Positive.contains(value) {
                Ok(())
            } else {
                Err(SketchError::OutOfRange(ValueRange::Positive))
            }
        };
        positive(self.first())?;
        match self {
            ChamferSize::Equal { .. } => Ok(()),
            ChamferSize::Distances { second, .. } => positive(second),
            ChamferSize::DistanceAngle { angle, .. } => {
                if ValueRange::HalfTurn.contains(angle) && ValueRange::Positive.contains(angle) {
                    Ok(())
                } else {
                    Err(SketchError::OutOfRange(ValueRange::HalfTurn))
                }
            }
        }
    }
}

/// The direction from the corner along its segment `side`, a unit vector.
fn away(corner: &Corner, side: usize) -> Vec3 {
    let piece = &corner.chain.pieces()[side];
    if side == 0 {
        piece.tangent_at(piece.end_parameter()) * -1.0
    } else {
        piece.tangent_at(piece.start_parameter())
    }
}
