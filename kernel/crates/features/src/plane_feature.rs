//! The plane feature: a construction plane, an object of its own with a name (e.g. Plane 1), made from objects of the
//! model. Sketches lie on it and further planes are made from it as from a base plane or a planar face; it puts the
//! plane into the state and leaves the world unchanged.

use std::cmp::Ordering;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, CurvePart, CurvesPlane, JointKind, Line, NearestPlane, Plane, Surface};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact,
    compare_with_tolerance, cos, equal_exact, sin, smallest_exact,
};
use pm_operations::BoundaryCurve;
use pm_topology::FaceId;

use crate::axis_choice::{AxisChoice, ChosenAxis};
use crate::error::{FeatureError, FeatureWarning, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::parameter::{FeatureParameter, NumberSlot, ParameterGeometry, ParameterLocation};
use crate::plane_choice::{BasePlane, ChosenPlane, PLANE_EXTENT, PlaneChoice, PointChoice};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::state::{PlaneEntry, RangedCurve, State};

/// How many times as wide as far off it curves that are not quite flat lie in the plane they come nearest to, at least,
/// for it to be their plane: below, another plane turned by about a fiftieth of a radian, a degree, comes as near to
/// them, and they look twisted, not flat. A pure number, for curves of any size.
const FLAT_SPREAD: f64 = 50.0;

/// How a construction plane is made. Each construction brings its own references and parameters; the same object (a
/// plane with a name) results from all of them.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneDefinition {
    /// Parallel to a plane, moved along its normal.
    Offset {
        /// The plane it is parallel to.
        base: PlaneChoice,
        /// How far along the normal of `base`, in mm, at least 0.
        distance: f64,
        /// Move against the normal of `base` instead of along it. Like the direction of an extrusion: the distance
        /// has no sign, the switch turns the side, so that a plane on the material side of a face needs no
        /// plane in between.
        reverse: bool,
    },
    /// Parallel to a plane, through a point.
    ThroughPoint {
        /// The plane it is parallel to.
        base: PlaneChoice,
        /// The point it passes through.
        point: PointChoice,
    },
    /// Through three points. Their order decides the side of the normal, (third − first) × (second − first).
    ThreePoints {
        /// The points.
        points: [PointChoice; 3],
    },
    /// Perpendicular to a line, through a point. The normal runs along the line.
    NormalToLine {
        /// The line: a straight edge or line of a sketch, or a circle, an arc or a face of revolution for its axis.
        line: Reference,
        /// The point it passes through.
        point: PointChoice,
    },
    /// Perpendicular to a curve at the place nearest to a point, through that point. The normal is the tangent of the
    /// curve there, in the direction of the curve.
    NormalToCurve {
        /// The curve: an edge, an entity of a sketch or a construction curve ([`PlaneFeature::CURVE_KINDS`]).
        curve: Reference,
        /// The point it passes through.
        point: PointChoice,
    },
    /// The plane curves lie in together, e.g. of an arc, or of the edges around an opening. Curves that are not quite
    /// flat give the plane they come nearest to, with a warning that says how far they leave it
    /// ([`FeatureWarning::PlaneNearCurves`]).
    OfCurves {
        /// The curves, at least one: edges, entities of a sketch or construction curves
        /// ([`PlaneFeature::CURVE_KINDS`]).
        curves: Vec<Reference>,
    },
    /// In the middle of objects.
    Middle {
        /// Of what.
        of: PlaneMiddle,
    },
    /// Through a line, at an angle about it.
    AtAngle {
        /// The line: a base axis, or an object that gives a line ([`AxisChoice::chosen`]: a straight edge or line of
        /// a sketch, a circle or an arc for its axis, a face of revolution for its axis, a dimension of a sketch).
        line: AxisChoice,
        /// What the angle is measured from; without it the plane of the rule of [`zero_normal`].
        from: Option<AngleFrom>,
        /// The angle in rad, about the line as its direction says; any number.
        angle: f64,
        /// Turn the other way, as for an offset.
        reverse: bool,
    },
    /// A plane given as a value, made from no object of the part: e.g. the plane of a face of another component of an
    /// assembly, taken into the part's coordinates when the part is edited in the assembly. It does not follow
    /// anything; whoever set it sets it anew.
    Fixed {
        /// A point of the plane, in mm, in the coordinates of the part.
        point: Vec3,
        /// The unit normal of the plane.
        normal: Vec3,
    },
}

holds_references!(PlaneDefinition:
    PlaneDefinition::Offset { base, .. } => [base],
    PlaneDefinition::ThroughPoint { base, point } => [base, point],
    PlaneDefinition::ThreePoints { points } => [points],
    PlaneDefinition::NormalToLine { line, point } => [line, point],
    PlaneDefinition::NormalToCurve { curve, point } => [curve, point],
    PlaneDefinition::OfCurves { curves } => [curves],
    PlaneDefinition::Middle { of } => [of],
    PlaneDefinition::AtAngle { line, from, .. } => [line, from],
    PlaneDefinition::Fixed { .. } => [],
);

/// What a construction plane lies in the middle of.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneMiddle {
    /// Between two planes ([`ChosenPlane::between`]).
    Planes {
        /// The plane whose normal counts.
        first: PlaneChoice,
        /// The other plane.
        second: PlaneChoice,
        /// Of crossing planes the other of their two bisecting planes; parallel planes have one plane between them.
        other_bisector: bool,
    },
    /// Perpendicular to a line through its middle, the normal along the line.
    Line {
        /// A straight edge or line of a sketch.
        line: Reference,
    },
    /// Perpendicular to the way between two points through its middle, the normal from `first` to `second`.
    Points {
        /// The point it comes from.
        first: PointChoice,
        /// The point it goes to.
        second: PointChoice,
    },
}

holds_references!(PlaneMiddle:
    PlaneMiddle::Planes { first, second, .. } => [first, second],
    PlaneMiddle::Line { line } => [line],
    PlaneMiddle::Points { first, second } => [first, second],
);

/// What the angle of a plane about a line is measured from, which gives the plane at the angle 0.
#[derive(Clone, Debug, PartialEq)]
pub enum AngleFrom {
    /// From a plane: at the angle 0 the plane through the line that the plane is parallel to as far as the line allows,
    /// its normal against that of the plane.
    Plane(PlaneChoice),
    /// From a point: at the angle 0 the plane through the line and the point.
    Point(PointChoice),
    /// From a second line, an object as for [`PlaneDefinition::NormalToLine`]: at the angle 0 the plane through the
    /// line, parallel to the second one; through both lines if they are parallel, its normal as for a point of the
    /// second.
    Line(Reference),
}

holds_references!(AngleFrom:
    AngleFrom::Plane(plane) => [plane],
    AngleFrom::Point(point) => [point],
    AngleFrom::Line(line) => [line],
);

/// A line in space with where it lies: the place the construction takes on it, its unit direction, and how far it
/// reaches about that place, by which a mark of an angle gets its size.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PlaneAxis {
    /// The middle of a line, the centre of a circle; for a line without an extent of its own the origin of the line
    /// ([`ChosenAxis::Line`]).
    place: Vec3,
    /// From the start of a line to its end; the axis of a circle.
    direction: Vec3,
    /// The length of a line, the radius of a circle; none for a line without an extent of its own (a base axis, the
    /// axis of a face, the line of a dimension).
    reach: Option<f64>,
}

impl PlaneAxis {
    /// The axis of the part of `line` between the parameters `t0` and `t1`, which measure length along it.
    fn of_line(line: &Line, t0: f64, t1: f64) -> PlaneAxis {
        PlaneAxis {
            place: line.eval((t0 + t1) / 2.0),
            direction: line.direction(),
            reach: Some(t1 - t0),
        }
    }
}

/// The unit normal of the plane through a line with the unit direction `direction` at the angle 0, where nothing tells
/// what the angle is measured from: of the three axes the one the base plane nearest to the line gives, X for Front, Z
/// for Right, Y for Top, crossed with the direction. It depends on the line alone, so that the plane does not change
/// with where a sketch of the line lies.
///
/// # Preconditions
/// `direction` has length 1.
///
/// # Cost
/// O(1).
fn zero_normal(direction: Vec3) -> Vec3 {
    let axis = match BasePlane::nearest(direction) {
        BasePlane::Front => Vec3::X,
        BasePlane::Right => Vec3::Z,
        BasePlane::Top => Vec3::Y,
    };
    axis.cross(direction)
        .normalized()
        .expect("the axis lies nearer to the base plane of the line than to its normal")
}

/// The plane through the place `place` on a line with the unit direction `direction` whose normal is `zero`, a unit
/// vector perpendicular to the line, turned by `angle` about the direction.
///
/// # Preconditions
/// `direction` and `zero` have length 1 and are perpendicular.
///
/// # Cost
/// O(1).
fn turned_about(place: Vec3, direction: Vec3, zero: Vec3, angle: f64) -> ChosenPlane {
    let normal = zero * cos(angle) + direction.cross(zero) * sin(angle);
    ChosenPlane::free(place, normal)
}

/// The normal, not of unit length, of the plane through the axis `axis` and the point `point`, as d × (point − axis);
/// none if the point lies on the line within the linear resolution.
///
/// # Cost
/// O(1).
fn through_point(axis: &PlaneAxis, point: Vec3) -> Option<Vec3> {
    let across = (point - axis.place).perpendicular_to(axis.direction);
    match classify(across.length(), LINEAR_RESOLUTION) {
        Comparison::Greater => Some(axis.direction.cross(across)),
        Comparison::Less | Comparison::Within => None,
    }
}

/// The objects of a plane feature in the order of its references, resolved in its input, with the points by which they
/// give the plane its place ([`ChosenPlane::place_about`]).
struct PlaneInputs<'c, 'r> {
    ctx: &'c mut Regeneration<'r>,
    next: usize,
    /// Points of the objects read so far that the plane runs through, along or beside: a point itself, the ends of a
    /// line, the corners of the box of a face, the places on a circle and on the edge of a placed plane along their
    /// axes. What an angle is only measured from and values without an extent (a base plane, a base axis) add none.
    around: Vec<Vec3>,
}

impl<'c, 'r> PlaneInputs<'c, 'r> {
    /// The objects of the feature of `ctx`, none read yet.
    fn new(ctx: &'c mut Regeneration<'r>) -> PlaneInputs<'c, 'r> {
        PlaneInputs {
            ctx,
            next: 0,
            around: Vec::new(),
        }
    }

    /// Takes the number of the next reference.
    fn index(&mut self) -> usize {
        self.next += 1;
        self.next - 1
    }

    /// The plane of a choice an angle is measured from: it gives the plane made no place.
    ///
    /// # Errors
    /// Those of [`PlaneChoice`].
    fn measured_from(&mut self, choice: &PlaneChoice) -> Result<ChosenPlane, FeatureError> {
        self.plane_and_object(choice).map(|(plane, _)| plane)
    }

    /// The plane of a choice the plane made lies along or between: its face or its own place joins the points of the
    /// place.
    ///
    /// # Errors
    /// Those of [`PlaneChoice`].
    fn plane(&mut self, choice: &PlaneChoice) -> Result<ChosenPlane, FeatureError> {
        let (plane, object) = self.plane_and_object(choice)?;
        match object {
            Some(Located::Face(face)) => self.add_face(face),
            Some(Located::Plane(p)) => {
                let entry = self.ctx.input().plane_at(p);
                if let Some(place) = entry.place {
                    let (x, y) = (entry.frame.x() * place.reach, entry.frame.y() * place.reach);
                    self.around.extend([x, -x, y, -y].map(|to| place.centre + to));
                }
            }
            _ => {}
        }
        Ok(plane)
    }

    /// The plane of a choice and the object it is taken from, none for a base plane.
    ///
    /// # Errors
    /// Those of [`PlaneChoice`].
    fn plane_and_object(&mut self, choice: &PlaneChoice) -> Result<(ChosenPlane, Option<Located>), FeatureError> {
        let index = if choice.reference().is_some() { self.index() } else { 0 };
        let input = self.ctx.input();
        let ctx = &mut *self.ctx;
        let mut hit = None;
        let plane = choice.chosen(input, |_| {
            let resolution = ctx.resolve_among(index, &PlaneChoice::KINDS, Need::One)?;
            hit = Some(resolution.hits[0]);
            Ok(resolution)
        })?;
        Ok((plane, hit))
    }

    /// Adds the corners of the box of `face` to the points of the place.
    ///
    /// # Cost
    /// The box of the face, O(lanes of the face).
    fn add_face(&mut self, face: FaceId) {
        let bounds = self.ctx.input().world().face(face).bounding_box(&Transform::IDENTITY);
        self.around.extend(bounds.corners());
    }

    /// Adds the points of `ranged`, a line or a circle, to those of the place: the ends of a line, the places on a
    /// circle along the axes of its frame, also where an arc does not reach them.
    fn add_curve(&mut self, ranged: &RangedCurve) {
        match ranged {
            (Curve::Line(line), t0, t1) => self.around.extend([line.eval(*t0), line.eval(*t1)]),
            (Curve::Circle(circle), ..) => {
                let frame = circle.frame();
                let (x, y) = (frame.x() * circle.radius(), frame.y() * circle.radius());
                self.around.extend([x, -x, y, -y].map(|to| frame.origin() + to));
            }
            _ => {}
        }
    }

    /// The point of a choice.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] if it does not resolve to one vertex or point of a sketch.
    fn point(&mut self, choice: &PointChoice) -> Result<Vec3, FeatureError> {
        let index = if choice.reference().is_some() { self.index() } else { 0 };
        let input = self.ctx.input();
        let ctx = &mut *self.ctx;
        let point = choice.chosen(input, |_| ctx.resolve_among(index, &PointChoice::KINDS, Need::One))?;
        self.around.push(point);
        Ok(point)
    }

    /// The curve of a reference to an edge or an entity of a sketch, with its range and the object.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`FeatureError::Sketch`] if the entity gives no curve. An object without a curve,
    /// a point entity, is `None`.
    fn curve(&mut self) -> Result<(Option<RangedCurve>, Located), FeatureError> {
        let index = self.index();
        let kinds = [EntityKind::Edge, EntityKind::SketchEntity];
        let hit = self.ctx.resolve_among(index, &kinds, Need::One)?.hits[0];
        Ok((self.ctx.input().curve_of(hit)?, hit))
    }

    /// The pieces of the curve of the next reference, of the kinds [`PlaneFeature::CURVE_KINDS`], with the object
    /// ([`State::curve_pieces`]); none for an object without a curve, a point entity.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`FeatureError::Sketch`] if the entity gives no curve.
    fn chain(&mut self) -> Result<(Option<Vec<BoundaryCurve>>, Located), FeatureError> {
        let index = self.index();
        let hit = self
            .ctx
            .resolve_among(index, &PlaneFeature::CURVE_KINDS, Need::One)?
            .hits[0];
        Ok((self.ctx.input().curve_pieces(hit)?, hit))
    }

    /// The pieces of the curves of the next `count` references, of the kinds [`PlaneFeature::CURVE_KINDS`], with the
    /// planes that hold curves by their making, in the order of the curves: of an entity the plane of its sketch, of an
    /// Edge those of its planar Faces, their normals out of the material. Such a plane tells which side it faces.
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`FeatureError::Sketch`] if an entity gives no curve; [`ParameterError::NoCurve`]
    /// for an object without a curve, a point entity.
    fn curves(&mut self, count: usize) -> Result<(Vec<BoundaryCurve>, Vec<Plane>), FeatureError> {
        let (mut pieces, mut planes) = (Vec::new(), Vec::new());
        for _ in 0..count {
            let (chain, hit) = self.chain()?;
            let input = self.ctx.input();
            let Some(chain) = chain else {
                return Err(FeatureError::Parameter(ParameterError::NoCurve {
                    object: input.name_of(hit),
                }));
            };
            pieces.extend(chain);
            match hit {
                Located::SketchEntity(sketch, _) => planes.push(Plane::new(*input.sketch_at(sketch).sketch.frame())),
                Located::Edge(edge) => {
                    for lane in input.world().edge(edge).lanes() {
                        if let Surface::Plane(_) = lane.face().surface() {
                            let plane = ChosenPlane::of_located(input, Located::Face(lane.face().id()))?;
                            planes.push(Plane::new(plane.frame(false)));
                        }
                    }
                }
                _ => {}
            }
        }
        Ok((pieces, planes))
    }

    /// The line of a choice, by the one rule of [`AxisChoice::chosen`]: a base axis, a straight edge or line of a
    /// sketch, the axis of a circle, an arc or a face of revolution, the line of a dimension. Its place and reach are
    /// those of the curve where the object is an edge or an entity of a sketch ([`PlaneAxis`]).
    ///
    /// # Errors
    /// Those of [`AxisChoice::chosen`]; [`ParameterError::NoAxis`] for an object that gives no line (a planar face, a
    /// plane, a sketch, a curve of another kind).
    fn axis(&mut self, choice: &AxisChoice) -> Result<PlaneAxis, FeatureError> {
        let index = if choice.reference().is_some() { self.index() } else { 0 };
        let input = self.ctx.input();
        let ctx = &mut *self.ctx;
        let mut hit = None;
        let (chosen, object) = choice.chosen(input, |_| {
            let resolution = ctx.resolve_among(index, &AxisChoice::KINDS, Need::One)?;
            hit = Some(resolution.hits[0]);
            Ok(resolution)
        })?;
        let Some(ChosenAxis::Line(line)) = chosen else {
            return Err(FeatureError::Parameter(ParameterError::NoAxis {
                object: object.expect("a base axis gives a line"),
            }));
        };
        let ranged = match hit {
            Some(curve @ (Located::Edge(_) | Located::SketchEntity(..))) => input.curve_of(curve)?,
            _ => None,
        };
        if let Some(ranged) = &ranged {
            self.add_curve(ranged);
        } else if let Some(Located::Face(face)) = hit {
            self.add_face(face);
        }
        Ok(match ranged {
            Some((Curve::Line(line), t0, t1)) => PlaneAxis::of_line(&line, t0, t1),
            Some((Curve::Circle(circle), ..)) => PlaneAxis {
                place: circle.frame().origin(),
                direction: circle.frame().z(),
                reach: Some(circle.radius()),
            },
            _ => PlaneAxis {
                place: line.origin(),
                direction: line.direction(),
                reach: None,
            },
        })
    }

    /// The axis of the next reference, a line of [`PlaneInputs::axis`].
    ///
    /// # Errors
    /// Those of [`PlaneInputs::axis`].
    fn axis_of(&mut self, reference: &Reference) -> Result<PlaneAxis, FeatureError> {
        self.axis(&AxisChoice::On(reference.clone()))
    }

    /// The straight line of a reference.
    ///
    /// # Errors
    /// Those of [`PlaneInputs::curve`]; [`ParameterError::NoAxis`] for another curve.
    fn line(&mut self) -> Result<PlaneAxis, FeatureError> {
        let (curve, hit) = self.curve()?;
        let Some(ranged @ (Curve::Line(line), t0, t1)) = &curve else {
            return Err(self.no_axis(hit));
        };
        self.add_curve(ranged);
        Ok(PlaneAxis::of_line(line, *t0, *t1))
    }

    /// The error of an object without an axis.
    fn no_axis(&self, object: Located) -> FeatureError {
        FeatureError::Parameter(ParameterError::NoAxis {
            object: self.ctx.input().name_of(object),
        })
    }
}

/// The plane of the curves `pieces`, with how far they leave it where they are not flat within their tolerances:
///
/// | Curves | Plane | Its side |
/// |---|---|---|
/// | on one line, also of a plane in `known` | [`ParameterError::PlaneUndetermined`]: every plane through it holds them | |
/// | in one of `known` | that plane | the side it faces |
/// | in one plane ([`Plane::of_curves`]) | that plane | that of the nearest base plane |
/// | in none, [`FLAT_SPREAD`] times as wide as far off the plane they come nearest to ([`Plane::nearest_to_curves`]) | that one, and how far they leave it | that of the nearest base plane |
/// | in none, farther off it | [`ParameterError::CurvesInNoPlane`] | |
///
/// # Preconditions
/// At least one piece.
///
/// # Errors
/// See the table.
///
/// # Cost
/// Twice that of [`Plane::of_curves`] and, for curves in no plane, that of [`Plane::nearest_to_curves`].
fn plane_of_curves(pieces: &[BoundaryCurve], known: &[Plane]) -> Result<(ChosenPlane, Option<f64>), FeatureError> {
    let parts: Vec<CurvePart<'_>> = pieces
        .iter()
        .map(|piece| CurvePart {
            curve: &piece.curve,
            t0: piece.t0,
            t1: piece.t1,
            tol: piece.tol,
        })
        .collect();
    let without_side = |plane: &Plane| {
        let normal = plane.frame().z();
        let outward = BasePlane::nearest(normal).normal();
        let along = match classify(normal.dot(outward), ANGULAR_RESOLUTION) {
            Comparison::Greater => normal,
            Comparison::Less => -normal,
            Comparison::Within => panic!("a direction lies within 55° of the normal of the nearest base plane"),
        };
        ChosenPlane::free(plane.frame().origin(), along)
    };
    let known = match Plane::of_curves(&parts, known) {
        CurvesPlane::Known(index) => Some(known[index].frame()),
        CurvesPlane::In(_) | CurvesPlane::Straight { .. } | CurvesPlane::Off(_) | CurvesPlane::AtTolerance(_) => None,
    };
    match (Plane::of_curves(&parts, &[]), known) {
        (CurvesPlane::Straight { .. }, _) => Err(undetermined()),
        (_, Some(frame)) => Ok((ChosenPlane::free(frame.origin(), frame.z()), None)),
        (CurvesPlane::In(plane), None) => Ok((without_side(&plane), None)),
        (CurvesPlane::Off(_) | CurvesPlane::AtTolerance(_), None) => {
            let NearestPlane {
                plane,
                deviation,
                width,
            } = Plane::nearest_to_curves(&parts);
            match compare_with_tolerance(width, FLAT_SPREAD * deviation, LINEAR_RESOLUTION) {
                Comparison::Greater => Ok((without_side(&plane), Some(deviation))),
                Comparison::Less | Comparison::Within => {
                    Err(FeatureError::Parameter(ParameterError::CurvesInNoPlane { deviation }))
                }
            }
        }
        (CurvesPlane::Known(_), None) => unreachable!("no plane is known where none is given"),
    }
}

/// The place of the curve `pieces` of the object `hit` nearest to `through` and the unit tangent there, in the
/// direction of the curve: the nearest place on each piece ([`CurveEval::project`]); the pieces whose distance lies
/// within the sum of the tolerances of the nearest piece and of that piece from the smallest are nearest, and their
/// places must be one within those tolerances. None where the nearest places lie apart (the point determines no
/// place), at a [`JointKind::Corner`] of a construction curve (the place within the tolerance of the joint), which has
/// two tangents, and where the derivative vanishes.
///
/// # Preconditions
/// `pieces` are those of `hit` ([`State::curve_pieces`]), at least one.
///
/// # Cost
/// A projection onto every piece; O(points) for the joints of a construction curve.
fn tangent_nearest(input: &State, hit: Located, pieces: &[BoundaryCurve], through: Vec3) -> Option<(Vec3, Vec3)> {
    let places: Vec<(f64, Vec3, f64)> = pieces
        .iter()
        .map(|piece| {
            let (t, _) = piece.curve.project(through, piece.t0, piece.t1);
            let at = piece.curve.eval(t);
            (t, at, (at - through).length())
        })
        .collect();
    let smallest = smallest_exact(
        places.iter().map(|place| place.2),
        f64::INFINITY,
        "the distances to the pieces, an anchor: the pieces within their tolerances of it are taken next",
    );
    let first = places
        .iter()
        .position(|place| equal_exact(&place.2, &smallest, "the smallest of these distances, found above"))
        .expect("the smallest distance is one of them");
    let nearest: Vec<usize> = (0..pieces.len())
        .filter(|&k| {
            let tol = pieces[first].tol + pieces[k].tol;
            match compare_with_tolerance(places[k].2, smallest, tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
        })
        .collect();
    let at = places[first].1;
    if !nearest
        .iter()
        .all(|&k| places[k].1.coincides(at, pieces[first].tol + pieces[k].tol))
    {
        return None;
    }
    if let Located::Curve(c) = hit {
        let entry = input.curve_at(c);
        let corner = (0..entry.point_names().len())
            .any(|k| entry.joint(k) == Some(JointKind::Corner) && entry.point(k).coincides(at, entry.tolerance(k)));
        if corner {
            return None;
        }
    }
    let tangent = pieces[first].curve.derivative(places[first].0).normalized()?;
    Some((at, tangent))
}

/// The error of references that determine no plane.
fn undetermined() -> FeatureError {
    FeatureError::Parameter(ParameterError::PlaneUndetermined)
}

/// A construction plane.
///
/// Invariant: none beyond its fields; the distance is checked when the feature regenerates, so that a negative one is
/// a failure of the feature the user can repair.
///
/// # Cost
/// About 100 bytes: the header, the definition with up to three references and numbers, two flags.
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneFeature {
    header: FeatureHeader,
    definition: PlaneDefinition,
    flip: bool,
}

feature_accessors!(
    /// The references, in the order the fields of the definition name them; a base plane and the origin have none.
    PlaneFeature { definition }
);

impl PlaneFeature {
    /// The kinds of objects the curve of a plane normal to a curve takes: an Edge, an entity of a sketch, a
    /// construction curve.
    pub const CURVE_KINDS: [EntityKind; 3] = [EntityKind::Edge, EntityKind::SketchEntity, EntityKind::Curve];

    /// A plane feature named `name` (e.g. Plane 1, drawn with [`crate::Part::new_feature_name`]), not suppressed and
    /// shown. `flip` reverses the normal of the plane: sketches on it look at it from the other side, and planes offset
    /// from it go the other way.
    pub fn new(name: Name, definition: PlaneDefinition, flip: bool) -> PlaneFeature {
        PlaneFeature {
            header: FeatureHeader::new(name),
            definition,
            flip,
        }
    }

    /// The numbers the plane has as it is, to read or write: the distance of an offset plane, the angle of a plane at
    /// an angle.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.definition {
            PlaneDefinition::Offset { distance, .. } => {
                vec![(FeatureParameter::Distance, NumberSlot::length(distance))]
            }
            PlaneDefinition::AtAngle { angle, .. } => vec![(FeatureParameter::Angle, NumberSlot::angle(angle))],
            PlaneDefinition::ThroughPoint { .. }
            | PlaneDefinition::ThreePoints { .. }
            | PlaneDefinition::NormalToLine { .. }
            | PlaneDefinition::NormalToCurve { .. }
            | PlaneDefinition::OfCurves { .. }
            | PlaneDefinition::Middle { .. }
            | PlaneDefinition::Fixed { .. } => Vec::new(),
        }
    }

    /// How the plane is made.
    pub fn definition(&self) -> &PlaneDefinition {
        &self.definition
    }

    /// True if the normal is reversed.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The plane of the definition in the input, before `flip`; `inputs`, of which nothing is read yet, then holds the
    /// points of its place.
    ///
    /// # Errors
    /// See [`PlaneFeature::regenerate`].
    ///
    /// # Cost
    /// The resolution of the references and, for a face, a box of it; for a curve a projection onto it.
    fn plane(&self, inputs: &mut PlaneInputs<'_, '_>) -> Result<ChosenPlane, FeatureError> {
        match &self.definition {
            PlaneDefinition::Offset {
                base,
                distance,
                reverse,
            } => {
                let negative = distance.is_nan()
                    || compare_exact(
                        *distance,
                        0.0,
                        "a distance as the user gave it, checked against the rule of the parameter: 0 lies on the source",
                    ) == Ordering::Less;
                if negative {
                    return Err(FeatureError::Parameter(ParameterError::DistanceNegative {
                        distance: *distance,
                    }));
                }
                let source = inputs.plane(base)?;
                Ok(source.offset(if *reverse { -distance } else { *distance }))
            }
            PlaneDefinition::ThroughPoint { base, point } => {
                let source = inputs.plane(base)?;
                let through = inputs.point(point)?;
                Ok(source.offset((through - source.origin).dot(source.normal)))
            }
            PlaneDefinition::ThreePoints { points } => {
                let [a, b, c] = points;
                let (a, b, c) = (inputs.point(a)?, inputs.point(b)?, inputs.point(c)?);
                ChosenPlane::through_points(a, b, c).ok_or_else(undetermined)
            }
            PlaneDefinition::NormalToLine { line, point } => {
                let axis = inputs.axis_of(line)?;
                let through = inputs.point(point)?;
                Ok(ChosenPlane::free(through, axis.direction))
            }
            PlaneDefinition::NormalToCurve { point, .. } => {
                let (pieces, hit) = inputs.chain()?;
                let Some(pieces) = pieces else {
                    return Err(FeatureError::Parameter(ParameterError::NoCurve {
                        object: inputs.ctx.input().name_of(hit),
                    }));
                };
                let through = inputs.point(point)?;
                let (at, tangent) =
                    tangent_nearest(inputs.ctx.input(), hit, &pieces, through).ok_or_else(undetermined)?;
                inputs.around.push(at);
                Ok(ChosenPlane::free(through, tangent))
            }
            PlaneDefinition::OfCurves { curves } => {
                if curves.is_empty() {
                    return Err(undetermined());
                }
                let (pieces, known) = inputs.curves(curves.len())?;
                let (plane, deviation) = plane_of_curves(&pieces, &known)?;
                for piece in &pieces {
                    let bounds = piece.curve.bounding_box(piece.t0, piece.t1);
                    inputs.around.extend(bounds.corners());
                }
                if let Some(deviation) = deviation {
                    inputs.ctx.warn(FeatureWarning::PlaneNearCurves { deviation });
                }
                Ok(plane)
            }
            PlaneDefinition::Middle { of } => match of {
                PlaneMiddle::Planes {
                    first,
                    second,
                    other_bisector,
                } => {
                    let (first, second) = (inputs.plane(first)?, inputs.plane(second)?);
                    Ok(first.between(&second, *other_bisector))
                }
                PlaneMiddle::Line { .. } => {
                    let line = inputs.line()?;
                    Ok(ChosenPlane::free(line.place, line.direction))
                }
                PlaneMiddle::Points { first, second } => {
                    let (a, b) = (inputs.point(first)?, inputs.point(second)?);
                    let normal = (b - a).normalized().filter(|_| !a.coincides(b, LINEAR_RESOLUTION));
                    let normal = normal.ok_or_else(undetermined)?;
                    Ok(ChosenPlane::free((a + b) * 0.5, normal))
                }
            },
            PlaneDefinition::AtAngle { angle, reverse, .. } => {
                if !angle.is_finite() {
                    return Err(undetermined());
                }
                let (axis, zero) = self.angle_zero(inputs)?;
                Ok(turned_about(
                    axis.place,
                    axis.direction,
                    zero,
                    if *reverse { -angle } else { *angle },
                ))
            }
            PlaneDefinition::Fixed { point, normal } => {
                let unit = point.is_finite()
                    && normal.is_finite()
                    && compare_with_tolerance(normal.length(), 1.0, ANGULAR_RESOLUTION) == Comparison::Within;
                if !unit {
                    return Err(undetermined());
                }
                inputs.around.push(*point);
                Ok(ChosenPlane::free(*point, *normal))
            }
        }
    }

    /// The axis of a plane at an angle, and the unit normal at the angle 0.
    ///
    /// # Errors
    /// See [`PlaneFeature::regenerate`].
    fn angle_zero(&self, inputs: &mut PlaneInputs<'_, '_>) -> Result<(PlaneAxis, Vec3), FeatureError> {
        let PlaneDefinition::AtAngle { line, from, .. } = &self.definition else {
            panic!("only a plane at an angle has an angle");
        };
        let axis = inputs.axis(line)?;
        let d = axis.direction;
        let zero = match from {
            None => Some(zero_normal(d)),
            Some(AngleFrom::Plane(plane)) => {
                let normal = inputs.measured_from(plane)?.normal;
                (!d.is_parallel_within(normal, PLANE_EXTENT, LINEAR_RESOLUTION)).then(|| -normal.perpendicular_to(d))
            }
            Some(AngleFrom::Point(point)) => {
                let through = inputs.point(point)?;
                through_point(&axis, through)
            }
            Some(AngleFrom::Line(second)) => {
                let second = inputs.axis_of(second)?;
                if d.is_parallel_within(second.direction, PLANE_EXTENT, LINEAR_RESOLUTION) {
                    through_point(&axis, second.place)
                } else {
                    Some(d.cross(second.direction))
                }
            }
        };
        let zero = zero.and_then(Vec3::normalized).ok_or_else(undetermined)?;
        Ok((axis, zero))
    }

    /// Regenerates the plane:
    ///
    /// 1. **Plane** by the definition, in the input:
    ///    - [`PlaneDefinition::Offset`]: a distance below 0 or not a number is [`ParameterError::DistanceNegative`], 0
    ///      gives the plane of the source; the source moved along its normal as the source has it, against it with
    ///      `reverse`.
    ///    - [`PlaneDefinition::ThroughPoint`]: the plane moved to the point, keeping its normal.
    ///    - [`PlaneDefinition::ThreePoints`]: the plane through them, as [`ChosenPlane::through_points`] has it.
    ///    - [`PlaneDefinition::NormalToLine`], [`PlaneDefinition::NormalToCurve`]: the direction of the line or the
    ///      tangent of the curve at the place nearest to the point as the normal, through the point.
    ///    - [`PlaneDefinition::OfCurves`]: the plane that holds the curves, or, where they are not quite flat, the one
    ///      they come nearest to with the warning [`FeatureWarning::PlaneNearCurves`] ([`plane_of_curves`]).
    ///    - [`PlaneDefinition::Middle`]: see [`PlaneMiddle`].
    ///    - [`PlaneDefinition::AtAngle`]: the plane at the angle 0 ([`AngleFrom`], [`zero_normal`]) turned about the line,
    ///      against its direction with `reverse`.
    ///    - [`PlaneDefinition::Fixed`]: the plane through its point with its normal; a normal not of length 1 within
    ///      the angular resolution, or a number that is not finite, is [`ParameterError::PlaneUndetermined`].
    /// 2. **Frame** by the rule of the frame of a sketch ([`ChosenPlane::frame`]): the origin the projection of the
    ///    origin of the world onto the plane, the normal reversed with `flip`. Fills a gap: the documentation knows planes
    ///    from references only as an open question; the frame of a construction plane is the one a sketch on it gets, so
    ///    that a sketch on a plane at distance 0 lies exactly as on its source.
    /// 3. **Place**, where the plane is drawn ([`ChosenPlane::place_about`]): about the objects of its definition as
    ///    they lie on it, but not about the plane an angle is only measured from; none where they have no extent (a
    ///    base plane, a base axis). It changes no sketch on the plane.
    /// 4. **State:** the plane joins the planes of the state; the world does not change.
    ///
    /// # Errors
    /// [`ParameterError::DistanceNegative`]; [`FeatureError::Reference`] with the index of the reference, with
    /// [`crate::ReferenceError::WrongKind`] if it is not of a kind its place takes; [`ParameterError::NotPlanarFace`];
    /// [`ParameterError::NoAxis`]; [`ParameterError::NoCurve`]; [`ParameterError::CurvesInNoPlane`];
    /// [`FeatureError::Sketch`] if an entity gives no curve; [`ParameterError::PlaneUndetermined`].
    ///
    /// # Cost
    /// The resolution of the references and, for a face, a box of it, O(lanes of the face); for a curve a projection
    /// onto it; for the plane of curves that of [`Plane::of_curves`] and, where they are not flat, a sampling of them;
    /// O(1) otherwise.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let mut inputs = PlaneInputs::new(ctx);
        let plane = self.plane(&mut inputs)?;
        let place = plane.place_about(&inputs.around);
        ctx.state_mut().push_plane(PlaneEntry {
            name: self.header.name().clone(),
            frame: plane.frame(self.flip),
            parallel_to_z: plane.parallel_to_z,
            place,
        });
        Ok(())
    }

    /// Where the numbers of the plane lie in `ctx`'s input ([`crate::Feature::parameter_locations`]):
    ///
    /// - An offset: the distance as [`FeatureParameter::Distance`] on the line from the origin of the source (the
    ///   projection of the origin of the world onto it) along its normal, against it with `reverse`, so that the point at
    ///   the distance is the origin of the plane.
    /// - A plane at an angle: the angle as [`FeatureParameter::Angle`] on the circle about the line through the place
    ///   on the line, with the reach of the line as its radius, against the direction with `reverse`, so that the point
    ///   at the angle lies in the plane; none about a line without an extent of its own (a base axis, the axis of a
    ///   face, the line of a dimension), which gives the circle no radius.
    /// - The others have no number.
    ///
    /// # Errors
    /// Those of resolving the references, as for [`PlaneFeature::regenerate`].
    ///
    /// # Cost
    /// That of resolving the references.
    pub fn parameter_locations(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let mut inputs = PlaneInputs::new(ctx);
        match &self.definition {
            PlaneDefinition::Offset { base, reverse, .. } => {
                let source = inputs.plane(base)?;
                let direction = if *reverse { -source.normal } else { source.normal };
                Ok(vec![ParameterLocation {
                    parameter: FeatureParameter::Distance,
                    geometry: ParameterGeometry::linear(source.origin, direction, 1.0),
                }])
            }
            PlaneDefinition::AtAngle { reverse, .. } => {
                let (axis, zero) = self.angle_zero(&mut inputs)?;
                let about = if *reverse { -axis.direction } else { axis.direction };
                let from = axis.reach.map(|reach| axis.direction.cross(zero) * reach);
                Ok(from
                    .and_then(|from| ParameterGeometry::angular(axis.place, about, from, 1.0))
                    .map(|geometry| ParameterLocation {
                        parameter: FeatureParameter::Angle,
                        geometry,
                    })
                    .into_iter()
                    .collect())
            }
            PlaneDefinition::ThroughPoint { .. }
            | PlaneDefinition::ThreePoints { .. }
            | PlaneDefinition::NormalToLine { .. }
            | PlaneDefinition::NormalToCurve { .. }
            | PlaneDefinition::OfCurves { .. }
            | PlaneDefinition::Middle { .. }
            | PlaneDefinition::Fixed { .. } => Ok(Vec::new()),
        }
    }

    /// Where an application draws the numbers of the plane in `ctx`'s input ([`crate::Feature::parameter_marks`]): as
    /// [`PlaneFeature::parameter_locations`] has them, but the distance of an offset on the parallel line through the
    /// middle of its source as it is drawn (of a face, or of the place of a construction plane), so that the mark
    /// stands at the part also where the origin of the world lies far off. The value 0 lies in the source on both
    /// lines.
    ///
    /// # Errors
    /// Those of [`PlaneFeature::parameter_locations`].
    ///
    /// # Cost
    /// That of [`PlaneFeature::parameter_locations`] and, for a face, a box of it.
    pub fn parameter_marks(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<ParameterLocation>, FeatureError> {
        let PlaneDefinition::Offset { base, reverse, .. } = &self.definition else {
            return self.parameter_locations(ctx);
        };
        let mut inputs = PlaneInputs::new(ctx);
        let source = inputs.plane(base)?;
        let middle = source
            .place_about(&inputs.around)
            .map_or(source.origin, |place| place.centre);
        let direction = if *reverse { -source.normal } else { source.normal };
        Ok(vec![ParameterLocation {
            parameter: FeatureParameter::Distance,
            geometry: ParameterGeometry::linear(middle, direction, 1.0),
        }])
    }
}
