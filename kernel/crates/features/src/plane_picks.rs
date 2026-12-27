//! Which construction planes picked objects determine: the objects in the order the user picked them, without saying
//! which one plays which part, give the ways to make a plane of them, the one meant first in front. Classing an object
//! by its geometry and choosing among the ways happen here and nowhere else.

use std::cell::Cell;

use pm_analysis::{Element, Shape, prelude::*};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::axis_choice::AxisChoice;
use crate::error::FeatureError;
use crate::feature::Feature;
use crate::plane_choice::{BasePlane, PlaneChoice, PointChoice};
use crate::plane_feature::{AngleFrom, PlaneDefinition, PlaneFeature, PlaneMiddle};
use crate::reference::{FeaturesReference, Located, Need, Resolution};
use crate::regeneration::Regeneration;
use crate::state::State;

/// An object picked for a construction plane: a value of the world, or an object of the model by its reference.
#[derive(Clone, Debug, PartialEq)]
pub enum PlanePick {
    /// One of the base planes through the origin of the world.
    Base(BasePlane),
    /// The origin of the world.
    Origin,
    /// An object of the model, of any kind.
    On(Reference),
}

/// What a picked object gives a construction plane, in the order in which a pair of picks is read: a plane before a
/// line, a line before a curve, a curve before a point.
#[derive(Clone, Debug, PartialEq)]
enum Given {
    /// A plane: a base plane, a planar face or a construction plane.
    Plane(PlaneChoice),
    /// A straight line with its middle: a straight edge or line of a sketch.
    Line(Reference),
    /// A circle or an arc: a curve with an axis, which stands for a line.
    Circle(Reference),
    /// The axis of a face of revolution, which stands for a line without ends.
    Axis(Reference),
    /// A curve of another kind.
    Curve(Reference),
    /// A point: the origin, a vertex, a point of a sketch, a construction point or a point of a construction curve.
    Point(PointChoice),
}

impl Given {
    /// What `pick` gives in `input`; none for an object that gives a construction plane nothing (a free-form face, a
    /// sphere, a region, a body, a point entity) or whose geometry is not found.
    ///
    /// # Cost
    /// The resolution of the reference and, for a face, the reading of its shape.
    fn of(input: &State, pick: &PlanePick) -> Option<Given> {
        let reference = match pick {
            PlanePick::Base(plane) => return Some(Given::Plane(PlaneChoice::Base(*plane))),
            PlanePick::Origin => return Some(Given::Point(PointChoice::Origin)),
            PlanePick::On(reference) => reference.clone(),
        };
        let hit = reference.resolve(input, Need::One).ok()?.hits[0];
        match hit {
            Located::Plane(_) => Some(Given::Plane(PlaneChoice::On(reference))),
            Located::Face(face) => match input.world().shape(Element::Face(face)) {
                Shape::Plane { .. } => Some(Given::Plane(PlaneChoice::On(reference))),
                Shape::Cylinder { .. } | Shape::Cone { .. } | Shape::Torus { .. } => Some(Given::Axis(reference)),
                Shape::Sphere { .. } | Shape::Line { .. } | Shape::Circle { .. } | Shape::Point(_) | Shape::Free => {
                    None
                }
            },
            Located::Vertex(_) | Located::SketchPoint(..) | Located::Point(_) | Located::CurvePoint(..) => {
                Some(Given::Point(PointChoice::On(reference)))
            }
            Located::Edge(_) | Located::SketchEntity(..) => match input.curve_of(hit).ok()? {
                Some((Curve::Line(_), ..)) => Some(Given::Line(reference)),
                Some((Curve::Circle(_), ..)) => Some(Given::Circle(reference)),
                // An entity of a Surface Sketch can lie on several faces: a curve of several pieces.
                _ => input.curve_pieces(hit).ok()?.map(|_| Given::Curve(reference)),
            },
            Located::Curve(_) => Some(Given::Curve(reference)),
            Located::Body(_)
            | Located::Sketch(_)
            | Located::Region(..)
            | Located::SketchPiece(..)
            | Located::EdgePiece(..) => None,
        }
    }

    /// The place of the object in a pair, by the order of the variants; the three that stand for a line share one.
    fn rank(&self) -> u8 {
        match self {
            Given::Plane(_) => 0,
            Given::Line(_) | Given::Circle(_) | Given::Axis(_) => 1,
            Given::Curve(_) => 2,
            Given::Point(_) => 3,
        }
    }
}

/// Whether the point `point` lies on the curve of `on`, within the tolerances of both.
///
/// # Errors
/// Those of the resolution and of the geometry of both.
///
/// # Cost
/// A projection onto every piece of the curve.
fn lies_on(input: &State, point: &PointChoice, on: &Reference) -> Result<bool, FeatureError> {
    let through: Vec3 = point.chosen(input, |reference| resolved(input, reference))?;
    let hit = resolved(input, on)?.hits[0];
    let pieces = input.curve_pieces(hit)?.unwrap_or_default();
    Ok(pieces.iter().any(|piece| {
        let (t, _) = piece.curve.project(through, piece.t0, piece.t1);
        let gap = (piece.curve.eval(t) - through).length();
        match classify(gap, piece.tol + LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }))
}

/// The one object of `reference` in `input`.
///
/// # Errors
/// [`FeatureError::Reference`] if it does not resolve to one.
fn resolved(input: &State, reference: &Reference) -> Result<Resolution, FeatureError> {
    reference
        .resolve(input, Need::One)
        .map_err(|error| FeatureError::Reference(0, error))
}

impl PlaneDefinition {
    /// The ways to make a construction plane of the objects `picks` in `input`, each complete and making a plane there,
    /// the one meant first in front; none if the objects determine no plane together. A way with a free number takes
    /// it from `distance` (in mm) or `angle` (in rad).
    ///
    /// The table reads a pair in the order plane, line, curve, point, whichever was picked first; of two of the same
    /// kind the first picked comes first, which gives the normal its side. A circle, an arc and a face of revolution
    /// stand for their axis wherever the table says line.
    ///
    /// | Picked | Ways, the first in front |
    /// |---|---|
    /// | plane | parallel at `distance` |
    /// | straight line | at `angle` about it; perpendicular through its middle |
    /// | circle, arc | the plane it lies in; at `angle` about its axis |
    /// | face of revolution | at `angle` about its axis |
    /// | other curve | the plane it lies in, or the one it comes nearest to where it is not quite flat |
    /// | two planes | in the middle: halfway between parallel ones, bisecting crossing ones |
    /// | plane, line | through the line at `angle` from the plane |
    /// | plane, point | parallel through the point |
    /// | two lines | through the first, parallel to the second; through both where they lie in one plane |
    /// | two circles or arcs | through the axes of both; the plane they lie in |
    /// | curves otherwise: another kind among them, or more than two | the plane they lie in together, or come nearest to |
    /// | line, point | perpendicular to the line through the point; through both |
    /// | circle or arc, point on it | perpendicular to the curve at the point; perpendicular to the axis; through axis and point |
    /// | circle or arc, point off it and off its axis | perpendicular to the axis; perpendicular to the curve; through axis and point |
    /// | circle or arc, point on its axis | perpendicular to the axis |
    /// | other curve, point | perpendicular to the curve at the place nearest to the point |
    /// | two points | halfway between them |
    /// | three points | through them |
    /// | anything else | none |
    ///
    /// A way of the table that makes no plane of these very objects is left out: two lines on each other, a point on
    /// the line for the plane through both, three points on one line, a line along the normal of the plane its angle is
    /// measured from.
    ///
    /// # Preconditions
    /// No object is picked twice.
    ///
    /// # Cost
    /// The resolution of the references, and one regeneration of a plane feature ([`PlaneFeature::regenerate`]) per
    /// way.
    pub fn of_picks(input: &State, picks: &[PlanePick], distance: f64, angle: f64) -> Vec<PlaneDefinition> {
        let Some(mut given) = picks
            .iter()
            .map(|pick| Given::of(input, pick))
            .collect::<Option<Vec<Given>>>()
        else {
            return Vec::new();
        };
        given.sort_by_key(Given::rank);
        PlaneDefinition::in_table(input, &given, distance, angle)
            .into_iter()
            .filter(|definition| definition.makes_plane(input))
            .collect()
    }

    /// The ways the table of [`PlaneDefinition::of_picks`] has for `given`, sorted by [`Given::rank`], whether or not
    /// they make a plane.
    fn in_table(input: &State, given: &[Given], distance: f64, angle: f64) -> Vec<PlaneDefinition> {
        let about = |line: &Reference, from: Option<AngleFrom>, angle: f64| PlaneDefinition::AtAngle {
            line: AxisChoice::On(line.clone()),
            from,
            angle,
            reverse: false,
        };
        let normal_to_line = |line: &Reference, point: &PointChoice| PlaneDefinition::NormalToLine {
            line: line.clone(),
            point: point.clone(),
        };
        let normal_to_curve = |curve: &Reference, point: &PointChoice| PlaneDefinition::NormalToCurve {
            curve: curve.clone(),
            point: point.clone(),
        };
        // The angle 0 is the plane through the line and what the angle is measured from.
        let through_both =
            |line: &Reference, point: &PointChoice| about(line, Some(AngleFrom::Point(point.clone())), 0.0);
        let middle = |of: PlaneMiddle| PlaneDefinition::Middle { of };
        match given {
            [Given::Plane(base)] => vec![PlaneDefinition::Offset {
                base: base.clone(),
                distance,
                reverse: false,
            }],
            [Given::Line(line)] => vec![
                about(line, None, angle),
                middle(PlaneMiddle::Line { line: line.clone() }),
            ],
            [Given::Circle(line)] => vec![
                PlaneDefinition::OfCurves {
                    curves: vec![line.clone()],
                },
                about(line, None, angle),
            ],
            [Given::Axis(line)] => vec![about(line, None, angle)],
            [Given::Plane(first), Given::Plane(second)] => vec![middle(PlaneMiddle::Planes {
                first: first.clone(),
                second: second.clone(),
                other_bisector: false,
            })],
            [
                Given::Plane(plane),
                Given::Line(line) | Given::Circle(line) | Given::Axis(line),
            ] => vec![about(line, Some(AngleFrom::Plane(plane.clone())), angle)],
            [Given::Plane(base), Given::Point(point)] => vec![PlaneDefinition::ThroughPoint {
                base: base.clone(),
                point: point.clone(),
            }],
            [Given::Circle(first), Given::Circle(second)] => vec![
                about(first, Some(AngleFrom::Line(second.clone())), 0.0),
                PlaneDefinition::OfCurves {
                    curves: vec![first.clone(), second.clone()],
                },
            ],
            [
                Given::Line(first) | Given::Circle(first) | Given::Axis(first),
                Given::Line(second) | Given::Circle(second) | Given::Axis(second),
            ] => vec![about(first, Some(AngleFrom::Line(second.clone())), 0.0)],
            [Given::Line(line) | Given::Axis(line), Given::Point(point)] => {
                vec![normal_to_line(line, point), through_both(line, point)]
            }
            [Given::Circle(circle), Given::Point(point)] => {
                let both = through_both(circle, point);
                if !both.makes_plane(input) {
                    // The point lies on the axis, as near to every place of the circle.
                    return vec![normal_to_line(circle, point)];
                }
                let (across, along) = (normal_to_line(circle, point), normal_to_curve(circle, point));
                if lies_on(input, point, circle).unwrap_or(false) {
                    vec![along, across, both]
                } else {
                    vec![across, along, both]
                }
            }
            [Given::Curve(curve), Given::Point(point)] => vec![normal_to_curve(curve, point)],
            [Given::Point(first), Given::Point(second)] => vec![middle(PlaneMiddle::Points {
                first: first.clone(),
                second: second.clone(),
            })],
            [Given::Point(a), Given::Point(b), Given::Point(c)] => vec![PlaneDefinition::ThreePoints {
                points: [a.clone(), b.clone(), c.clone()],
            }],
            _ => {
                let curve = |given: &Given| match given {
                    Given::Line(curve) | Given::Circle(curve) | Given::Curve(curve) => Some(curve.clone()),
                    Given::Plane(_) | Given::Axis(_) | Given::Point(_) => None,
                };
                let curves: Option<Vec<Reference>> = given.iter().map(curve).collect();
                match curves {
                    Some(curves) if !curves.is_empty() => vec![PlaneDefinition::OfCurves { curves }],
                    _ => Vec::new(),
                }
            }
        }
    }

    /// Whether a plane feature with this definition regenerates on `input`.
    ///
    /// # Cost
    /// That of [`PlaneFeature::regenerate`]; the context clones `input` in O(1).
    fn makes_plane(&self, input: &State) -> bool {
        // The name reaches no state that is kept: the context is dropped with the plane it made.
        let name = Name::numbered(None, Token::Plane, 0);
        let feature = Feature::Plane(PlaneFeature::new(name, self.clone(), false));
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(&feature, input, &[], &[], &operation);
        feature.regenerate(&mut ctx).is_ok()
    }
}
