//! What the solver of an old sketch held, as constraints of the kernel: every condition becomes the constraint that
//! holds the same condition, on the points and entities the translation of the geometry made. A sketch is translated
//! with all its conditions or not at all: a condition without a counterpart makes the sketch unsupported.
//!
//! What the old solver held: the points it did not solve (`fixed`), the radius of a circle or an ellipse that follows
//! the model (`ext`, `from`), and the constraints. "A point" below is a point by its id, a point entity (its point), or
//! a circle, an arc or an ellipse (its centre).
//!
//! | Old | It names | Constraint of the kernel |
//! |---|---|---|
//! | a fixed point that is not the origin of the kernel's sketch | | `Fix` |
//! | a circle that follows the model | | `Radius` with the radius it has |
//! | an ellipse that follows the model | | `PointPointDistance` of its centre and the end of its second semi-axis |
//! | `coincident`, `concentric` | two points | the two are one point ([`unite`]) |
//! | `horizontal`, `vertical`; `alongX`, `alongY`, `alongZ` in a 3D sketch | a line, or two points | `HorizontalLine`, `VerticalLine`, `DepthLine` or the same of two points, by the axis of the kernel's frame the old axis lies along ([`Axes`]) |
//! | `pointOnLine` | a point, a line | `PointOnCurve` |
//! | `pointOnCircle` | a point; a circle, an arc or an ellipse | `PointOnCurve` |
//! | `midpoint` | a point, a line | `Midpoint` |
//! | `parallel`, `perpendicular`, `collinear` | two lines | `Parallel`, `Perpendicular`, `Collinear` |
//! | `equal` | two lines; two of circle and arc | `EqualLength`; `EqualRadius` |
//! | `symmetric` | two points, a line | `Symmetric` |
//! | `corner` (3D sketch) | a point, two lines | `PointOnCurve` on each line |
//! | `tangent` | two of line, circle and arc | `Tangent` |
//! | `tangent` (3D sketch) | a line and an open spline through points, an end of the spline an end of the line | `Tangent` of the line and the leg of the end of the spline, to the handle where the old curve left that end ([`shaped_ends`]) |
//! | `g1`, `g2`, `g3` | an open spline by control points; a line, an arc or an open spline by control points | `Tangent`, `CurvatureContinuous`, `G3` |
//! | `tension` | a spline by control points, its end `at` | `DistanceRatio`: the first leg at that end over the chord between the ends, in as many parts as the degree |
//! | `onCurve` | a point; a line, an arc or an open spline by control points | `CurveFraction` |
//! | `fix`, `pierce` | a point | `Fix` |
//! | `distance` | two points | `PointPointDistance` |
//! | `hdist`, `vdist` | two points | `HorizontalDistance`, `VerticalDistance`, by the axes |
//! | `pldist` | a point, a line | `PointLineDistance` |
//! | `radius`, `diameter` | a circle or an arc | `Radius`, `Diameter` |
//! | `radius` | an ellipse | `PointPointDistance` of its centre and the end of its second semi-axis |
//! | `angle` | two lines | `Angle` of the sector of the two lines that has the value in the solved sketch ([`sector`]) |
//!
//! The old solvers of the planar and of the 3D sketch know different kinds: `horizontal`, `vertical`, `hdist`, `vdist`,
//! `pldist`, `symmetric`, `pointOnCircle`, `concentric`, `diameter` and `pierce` are kinds of a planar sketch, `alongX`,
//! `alongY`, `alongZ` and `corner` of a 3D sketch; in the other sketch they have no counterpart.
//!
//! Every other kind and every other combination has no counterpart. A relation between two points that are one point
//! of the kernel holds nothing and is left out; a dimension between them, and a constraint on an entity that has no
//! curve in the kernel (a line whose ends are one point), have no counterpart.
//!
//! A dimension has the value of the file as its kind takes it (a length in mm, an angle in degrees, a ratio plain), or
//! follows its expression (`expr`) with the value the expression has under the variables of the part. A value the
//! dimension of the kernel does not take has no counterpart.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_expression::{Expression, NumberKind, VariableValues};
use pm_geometry::{CubicEnds, Frame};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact, largest_exact};
use pm_sketch::{
    Constraint, ContentConstraint, EntityGeometry, GeometricConstraint as G, SketchContent, SketchSpace,
    ValueConstraint as V,
};
use serde_json::Value;

use super::document::{OldFeature, old_number};
use super::unsupported;
use crate::TranslationError;

/// The id of the origin of an old sketch.
pub(super) const ORIGIN: &str = "O";

/// The smallest lever over which the axes of the old frame and of the kernel's are compared, in mm: a sketch whose
/// points all lie nearer to its origin is compared over a millimetre.
const AXES_LEVER: f64 = 1.0;

/// How the axes of the old sketch lie in the frame the kernel gives it, which decides what the old "horizontal" and
/// "vertical" are in the kernel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Axes {
    /// The old x axis along the kernel's x axis, either way: horizontal is horizontal.
    Same,
    /// The old x axis along the kernel's y axis, either way: horizontal is vertical and vertical horizontal.
    Swapped,
    /// The old x axis along neither: the kernel has no counterpart for a horizontal or a vertical of the old sketch.
    Turned,
}

/// An axis of a sketch of the kernel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Axis {
    X,
    Y,
    Z,
}

impl Axes {
    /// How the axes of the frame `old` lie in the frame `kernel` of the same plane, compared over `size`, the largest
    /// distance of a point of the sketch from the origin (at least [`AXES_LEVER`]): along an axis where the angle times
    /// that lever stays within the linear resolution.
    ///
    /// # Preconditions
    /// Both frames lie in one plane; `size` is finite and not negative.
    pub fn of(old: &Frame, kernel: &Frame, size: f64) -> Axes {
        let lever = largest_exact(
            [size],
            AXES_LEVER,
            "the size of a sketch against the floor of its lever: at a tie either",
        );
        let x = kernel.local_vector(old.x());
        if x.is_parallel_within(Vec3::X, lever, LINEAR_RESOLUTION) {
            Axes::Same
        } else if x.is_parallel_within(Vec3::Y, lever, LINEAR_RESOLUTION) {
            Axes::Swapped
        } else {
            Axes::Turned
        }
    }

    /// The axis of the kernel's frame the old x axis (`along_x`) or the old y axis lies along; none where the frames
    /// are turned against each other.
    fn axis(self, along_x: bool) -> Option<Axis> {
        match (self, along_x) {
            (Axes::Same, true) | (Axes::Swapped, false) => Some(Axis::X),
            (Axes::Same, false) | (Axes::Swapped, true) => Some(Axis::Y),
            (Axes::Turned, _) => None,
        }
    }
}

/// Whether the old solver of a sketch in `space` knows the kind `kind` of constraint: some kinds are those of a planar
/// sketch only, some those of a 3D sketch only (see the module); every other kind is judged where it is translated.
fn known(kind: &str, space: SketchSpace) -> bool {
    match kind {
        "horizontal" | "vertical" | "hdist" | "vdist" | "pldist" | "symmetric" | "pointOnCircle" | "concentric"
        | "diameter" | "pierce" => space == SketchSpace::Planar,
        "alongX" | "alongY" | "alongZ" | "corner" => space == SketchSpace::Spatial,
        _ => true,
    }
}

/// The ids of the points of the old sketch `f` in `space` as they lie after `coincident` and `concentric`, which make
/// two points one: every point of a group related by them takes the place of the first fixed point of the group in the
/// order of the file, else of its first point. `positions` holds the place of every point by its id; a relation that
/// names anything but two points of `positions` (an entity for its centre) is resolved by `center`, the id of the
/// centre point of an entity.
///
/// # Errors
/// [`TranslationError::Malformed`] for a `coincident` or `concentric` without two references, or with one that names
/// no point.
///
/// # Cost
/// O(points · relations): groups are merged by relabelling, which a sketch of a few hundred points bears.
pub(super) fn unite<'a>(
    f: &OldFeature<'a>,
    space: SketchSpace,
    positions: &mut BTreeMap<&'a str, Vec3>,
    center: &dyn Fn(&str) -> Option<&'a str>,
) -> Result<(), TranslationError> {
    let listed = |key: &str| f.get(key).and_then(Value::as_array).into_iter().flatten();
    let order: Vec<&'a str> = listed("points")
        .filter_map(|p| p.get("id").and_then(Value::as_str))
        .collect();
    let fixed: BTreeSet<&str> = listed("points")
        .filter(|p| p.get("fixed").and_then(Value::as_bool) == Some(true))
        .filter_map(|p| p.get("id").and_then(Value::as_str))
        .collect();
    // The group of every point, named by one of its members.
    let mut group: BTreeMap<&'a str, &'a str> = order.iter().map(|&id| (id, id)).collect();
    for c in listed("constraints") {
        if !matches!(kind_of(c), "coincident" | "concentric") || !known(kind_of(c), space) {
            continue;
        }
        let point = |k: usize| -> Result<&'a str, TranslationError> {
            let id = reference(c, k)?;
            let id = if positions.contains_key(id) {
                Some(id)
            } else {
                center(id)
            };
            id.and_then(|id| group.get_key_value(id).map(|(&key, _)| key))
                .ok_or_else(|| TranslationError::Malformed(format!("the constraint {} names no point", id_of(c))))
        };
        let (a, b) = (group[point(0)?], group[point(1)?]);
        if a != b {
            for g in group.values_mut().filter(|g| **g == b) {
                *g = a;
            }
        }
    }
    // The place of a group: that of its first fixed point, else of its first point.
    let mut place: BTreeMap<&str, (bool, Vec3)> = BTreeMap::new();
    for &id in &order {
        let (Some(&g), Some(&at)) = (group.get(id), positions.get(id)) else {
            continue;
        };
        let is_fixed = fixed.contains(id);
        match place.get(g) {
            Some((true, _)) => {}
            Some((false, _)) if !is_fixed => {}
            _ => {
                place.insert(g, (is_fixed, at));
            }
        }
    }
    for &id in &order {
        if let (Some(g), Some(at)) = (group.get(id), positions.get_mut(id))
            && let Some(&(_, joined)) = place.get(g)
        {
            *at = joined;
        }
    }
    Ok(())
}

/// The end of an open spline through points of an old 3D sketch that a `tangent` with a line shaped: the old curve
/// left that end along the line, continued beyond the shared point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct ShapedEnd<'a> {
    /// The id of the `tangent` that shaped the end.
    pub constraint: &'a str,
    /// The id of the point the line and the spline share: the end of the spline.
    pub shared: &'a str,
    /// The id of the other end of the line.
    pub far: &'a str,
}

/// Per id of an open spline through points of the old sketch `f`, the `tangent` with a line that shaped each of its two
/// ends (start, end), as the old 3D sketch made its curve: a `tangent` of a line and the spline whose end is an end of
/// the line, by the ids of the points, makes the spline leave that end along the line; of several such at one end the
/// last in the order of the file does. A planar sketch's splines have no shaped ends: its old curve did not read them.
///
/// # Cost
/// O(constraints · entities), over the few tangents of a sketch.
pub(super) fn shaped_ends<'a>(f: &OldFeature<'a>, space: SketchSpace) -> BTreeMap<&'a str, [Option<ShapedEnd<'a>>; 2]> {
    let mut shaped: BTreeMap<&'a str, [Option<ShapedEnd<'a>>; 2]> = BTreeMap::new();
    if space == SketchSpace::Planar {
        return shaped;
    }
    let entities: Vec<&'a Value> = f
        .get("entities")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .collect();
    let entity = |id: &str| {
        entities
            .iter()
            .copied()
            .find(|e| e.get("id").and_then(Value::as_str) == Some(id))
    };
    let text = |e: &'a Value, key: &str| e.get(key).and_then(Value::as_str);
    for c in f.get("constraints").and_then(Value::as_array).into_iter().flatten() {
        let refs: Vec<&'a str> = c
            .get("refs")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .collect();
        let (Some(constraint), "tangent", [a, b]) = (c.get("id").and_then(Value::as_str), kind_of(c), refs.as_slice())
        else {
            continue;
        };
        for (spline_id, line_id) in [(*a, *b), (*b, *a)] {
            let (Some(spline), Some(line)) = (entity(spline_id), entity(line_id)) else {
                continue;
            };
            let closed = spline.get("closed").and_then(Value::as_bool) == Some(true);
            if text(spline, "type") != Some("spline") || closed || text(line, "type") != Some("line") {
                continue;
            }
            let fit: Vec<&'a str> = spline
                .get("pts")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect();
            let (Some(&first), Some(&last), Some(p1), Some(p2)) =
                (fit.first(), fit.last(), text(line, "p1"), text(line, "p2"))
            else {
                continue;
            };
            for (shared, far) in [(p1, p2), (p2, p1)] {
                for (k, end) in [first, last].into_iter().enumerate() {
                    if shared == end {
                        shaped.entry(spline_id).or_default()[k] = Some(ShapedEnd {
                            constraint,
                            shared,
                            far,
                        });
                    }
                }
            }
        }
    }
    shaped
}

/// The ids of the points the constraints of the old sketch `f` name directly (their references and `at`) among
/// `points`, in the order of the file, each once: the points the translation of the geometry has to make although no
/// entity may be built on them.
pub(super) fn named_points<'a>(f: &OldFeature<'a>, points: &BTreeMap<&'a str, Vec3>) -> Vec<&'a str> {
    let mut named = Vec::new();
    for c in f.get("constraints").and_then(Value::as_array).into_iter().flatten() {
        let references = c.get("refs").and_then(Value::as_array).into_iter().flatten();
        for id in references.chain(c.get("at")).filter_map(Value::as_str) {
            if let Some((&id, _)) = points.get_key_value(id)
                && !named.contains(&id)
            {
                named.push(id);
            }
        }
    }
    named
}

/// The sketch of the kernel that the geometry of an old sketch became, as the constraints refer to it.
///
/// Invariant: every name of `points` and `entities` names an object of `content`; `origin` is the origin of the
/// sketch. Established by the translation of the geometry.
pub(super) struct Translated<'a> {
    /// Per id of an old point the point of the kernel; two old points at one place share one.
    pub points: &'a BTreeMap<String, Name>,
    /// Per id of an old entity the entity of the kernel: of a leg of a control polygon the leg the kernel made.
    pub entities: &'a BTreeMap<String, Name>,
    /// The content of the sketch of the kernel: the geometry of its entities and the places of its points.
    pub content: &'a SketchContent,
    /// The name of the origin of the sketch.
    pub origin: Name,
    /// The space of the sketch, which decides the kinds of constraints its old solver knew.
    pub space: SketchSpace,
    /// How the old axes lie in the frame of the kernel; in a 3D sketch both frames are the world's.
    pub axes: Axes,
    /// The values of the variables of the part, which the expressions of the dimensions are evaluated with.
    pub values: &'a VariableValues,
    /// Per id of an old open spline through points, the `tangent` that shaped each of its ends ([`shaped_ends`]),
    /// where the translation of the geometry put a handle.
    pub shaped: &'a BTreeMap<&'a str, [Option<ShapedEnd<'a>>; 2]>,
}

/// A constraint of the kernel with the expression its dimension follows.
pub(super) type Held = (Constraint<Name, Name>, Option<Expression>);

impl Translated<'_> {
    /// The conditions the solver of the old sketch `f` held, as constraints of the kernel, in this order: the fixed
    /// points, the sizes of what follows the model, then the constraints in the order of the file (see the module).
    /// Every dimension among them has a value its kind takes.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a condition without a counterpart; [`TranslationError::Malformed`] for a
    /// constraint without the references or the value of its kind, or with a reference that names nothing.
    ///
    /// # Cost
    /// O(constraints · log objects) after one index of the content.
    pub fn held(&self, f: &OldFeature<'_>) -> Result<Vec<Held>, TranslationError> {
        let index = Index::of(self.content);
        let listed = |key: &str| f.get(key).and_then(Value::as_array).into_iter().flatten();
        let mut held: Vec<Held> = Vec::new();
        // The points fixed so far: one Fix per point, whatever fixes it.
        let mut fixed: Vec<Name> = Vec::new();
        let mut fix = |point: Name, held: &mut Vec<Held>| {
            if point != self.origin && !fixed.contains(&point) {
                fixed.push(point.clone());
                held.push((Constraint::Geometric(G::Fix { point }), None));
            }
        };
        for p in listed("points") {
            let id = p.get("id").and_then(Value::as_str).unwrap_or_default();
            if p.get("fixed").and_then(Value::as_bool) == Some(true)
                && let Some(point) = self.points.get(id)
            {
                fix(point.clone(), &mut held);
            }
        }
        for e in listed("entities") {
            let follows = ["ext", "from"].iter().any(|k| e.get(*k).is_some_and(|v| !v.is_null()));
            let id = e.get("id").and_then(Value::as_str).unwrap_or_default();
            if let (true, Some(name)) = (follows, self.entities.get(id)) {
                held.extend(self.held_size(name, &index));
            }
        }
        for c in listed("constraints") {
            let kind = kind_of(c);
            if !known(kind, self.space) {
                return Err(unsupported(format!(
                    "the constraint {kind} in a {:?} sketch, as {} names it",
                    self.space,
                    id_of(c)
                )));
            }
            match kind {
                "coincident" | "concentric" => {}
                "fix" | "pierce" => fix(self.point(c, 0, &index)?, &mut held),
                _ => held.extend(self.constraint(c, &index)?),
            }
        }
        for (constraint, _) in &held {
            constraint
                .check_value()
                .map_err(|e| unsupported(format!("a dimension the kernel does not take: {e:?}")))?;
        }
        Ok(held)
    }

    /// What holds the size of the entity `name`, which follows the model: the radius of a circle, the second semi-axis
    /// of an ellipse; nothing for an entity whose points alone give its size.
    fn held_size(&self, name: &Name, index: &Index<'_>) -> Option<Held> {
        match index.geometry(name)? {
            EntityGeometry::Circle(circle) => Some((
                Constraint::Value(V::Radius {
                    circle: name.clone(),
                    value: circle.radius,
                }),
                None,
            )),
            EntityGeometry::Ellipse(ellipse) => Some((
                Constraint::Value(V::PointPointDistance {
                    a: ellipse.center.clone(),
                    b: ellipse.minor.clone(),
                    value: index.place(&ellipse.center).dist(index.place(&ellipse.minor)),
                }),
                None,
            )),
            _ => None,
        }
    }

    /// The constraints of the kernel for the old constraint `c`, which is none of those that make points one or fix
    /// one: usually one, two for a `corner`, none for a relation between two points that are one point.
    fn constraint(&self, c: &Value, index: &Index<'_>) -> Result<Vec<Held>, TranslationError> {
        let kind = kind_of(c);
        let none = || unsupported(format!("the constraint {kind} of the sketch as {} names it", id_of(c)));
        let point = |k: usize| self.point(c, k, index);
        let entity = |k: usize| self.entity(c, k, index);
        let line = |k: usize| -> Result<Name, TranslationError> {
            match entity(k)? {
                (name, EntityGeometry::Line(_)) => Ok(name),
                _ => Err(none()),
            }
        };
        let round = |k: usize| -> Result<Name, TranslationError> {
            match entity(k)? {
                (name, EntityGeometry::Circle(_) | EntityGeometry::Arc(_)) => Ok(name),
                _ => Err(none()),
            }
        };
        let geometric = |g: G<Name, Name>| Ok(vec![(Constraint::Geometric(g), None)]);
        // A relation of two points along an axis, or of a line: void between two points that are one.
        let along = |axis: Option<Axis>| -> Result<Vec<Held>, TranslationError> {
            let axis = axis.ok_or_else(none)?;
            let count = c.get("refs").and_then(Value::as_array).map_or(0, Vec::len);
            if count == 1 {
                let line = line(0)?;
                return geometric(match axis {
                    Axis::X => G::HorizontalLine { line },
                    Axis::Y => G::VerticalLine { line },
                    Axis::Z => G::DepthLine { line },
                });
            }
            let (a, b) = (point(0)?, point(1)?);
            if a == b {
                return Ok(Vec::new());
            }
            geometric(match axis {
                Axis::X => G::HorizontalPoints { a, b },
                Axis::Y => G::VerticalPoints { a, b },
                Axis::Z => G::DepthPoints { a, b },
            })
        };
        // Two points a dimension measures between: one point of the kernel twice measures nothing.
        let apart = || -> Result<(Name, Name), TranslationError> {
            let (a, b) = (point(0)?, point(1)?);
            if a == b { Err(none()) } else { Ok((a, b)) }
        };
        let dimension =
            |number: NumberKind, make: &dyn Fn(f64) -> V<Name, Name>| -> Result<Vec<Held>, TranslationError> {
                let (value, expression) = self.value(c, number)?;
                Ok(vec![(Constraint::Value(make(value)), expression)])
            };
        match kind {
            "horizontal" => along(self.axes.axis(true)),
            "vertical" => along(self.axes.axis(false)),
            "alongX" => along(Some(Axis::X)),
            "alongY" => along(Some(Axis::Y)),
            "alongZ" => along(Some(Axis::Z)),
            "pointOnLine" => geometric(G::PointOnCurve {
                point: point(0)?,
                curve: line(1)?,
            }),
            "pointOnCircle" => match entity(1)? {
                (curve, EntityGeometry::Circle(_) | EntityGeometry::Arc(_) | EntityGeometry::Ellipse(_)) => {
                    geometric(G::PointOnCurve {
                        point: point(0)?,
                        curve,
                    })
                }
                _ => Err(none()),
            },
            "midpoint" => geometric(G::Midpoint {
                point: point(0)?,
                curve: line(1)?,
            }),
            "parallel" => geometric(G::Parallel {
                line_a: line(0)?,
                line_b: line(1)?,
            }),
            "perpendicular" => geometric(G::Perpendicular {
                curve_a: line(0)?,
                curve_b: line(1)?,
            }),
            "collinear" => geometric(G::Collinear {
                line_a: line(0)?,
                line_b: line(1)?,
            }),
            "equal" => match (entity(0)?.1, entity(1)?.1) {
                (EntityGeometry::Line(_), EntityGeometry::Line(_)) => geometric(G::EqualLength {
                    line_a: line(0)?,
                    line_b: line(1)?,
                }),
                _ => geometric(G::EqualRadius {
                    a: round(0)?,
                    b: round(1)?,
                }),
            },
            "symmetric" => geometric(G::Symmetric {
                a: point(0)?,
                b: point(1)?,
                line: line(2)?,
            }),
            "corner" => Ok([1, 2]
                .into_iter()
                .map(|k| {
                    Ok((
                        Constraint::Geometric(G::PointOnCurve {
                            point: point(0)?,
                            curve: line(k)?,
                        }),
                        None,
                    ))
                })
                .collect::<Result<Vec<Held>, TranslationError>>()?),
            "tangent" => {
                if let Some(held) = self.leg_tangents(c, index)? {
                    return Ok(held);
                }
                let touching = |k: usize| -> Result<Name, TranslationError> {
                    match entity(k)? {
                        (name, EntityGeometry::Line(_) | EntityGeometry::Circle(_) | EntityGeometry::Arc(_)) => {
                            Ok(name)
                        }
                        _ => Err(none()),
                    }
                };
                geometric(G::Tangent {
                    curve_a: touching(0)?,
                    curve_b: touching(1)?,
                })
            }
            "g1" | "g2" | "g3" => {
                let curve_a = match entity(0)? {
                    (name, EntityGeometry::ControlPointSpline(spline)) if !spline.closed => name,
                    _ => return Err(none()),
                };
                // The pairs the kernel's constraints take: a fixed curve (a curved edge taken into the sketch) for G2
                // and G3, not for G1, which holds it only at a point the sketch puts on it.
                let curve_b = match entity(1)? {
                    (name, EntityGeometry::Line(_) | EntityGeometry::Arc(_)) => name,
                    (name, EntityGeometry::ControlPointSpline(spline)) if !spline.closed => name,
                    (name, EntityGeometry::FixedCurve(_)) if kind != "g1" => name,
                    _ => return Err(none()),
                };
                geometric(match kind {
                    "g1" => G::Tangent { curve_a, curve_b },
                    "g2" => G::CurvatureContinuous { curve_a, curve_b },
                    _ => G::G3 { curve_a, curve_b },
                })
            }
            "tension" => {
                let (_, EntityGeometry::ControlPointSpline(spline)) = entity(0)? else {
                    return Err(none());
                };
                let at = self.point_named(c.get("at").and_then(Value::as_str), c, index)?;
                let (Some(first), Some(last)) = (spline.points.first(), spline.points.last()) else {
                    return Err(none());
                };
                let n = spline.points.len();
                // The control point next to the end `at`, with which it spans the first leg there.
                let next = if spline.closed || n < 2 {
                    return Err(none());
                } else if at == *first {
                    spline.points[1].clone()
                } else if at == *last {
                    spline.points[n - 2].clone()
                } else {
                    return Err(none());
                };
                let parts = u32::try_from(spline.degree).map_err(|_| none())?;
                let (first, last) = (first.clone(), last.clone());
                dimension(NumberKind::Plain, &|value| V::DistanceRatio {
                    a: at.clone(),
                    b: next.clone(),
                    c: first.clone(),
                    d: last.clone(),
                    parts,
                    value,
                })
            }
            "onCurve" => {
                let curve = match entity(1)? {
                    (name, EntityGeometry::Line(_) | EntityGeometry::Arc(_)) => name,
                    (name, EntityGeometry::ControlPointSpline(spline)) if !spline.closed => name,
                    _ => return Err(none()),
                };
                let point = point(0)?;
                dimension(NumberKind::Plain, &|value| V::CurveFraction {
                    point: point.clone(),
                    curve: curve.clone(),
                    value,
                })
            }
            "distance" => {
                let (a, b) = apart()?;
                dimension(NumberKind::Length, &|value| V::PointPointDistance {
                    a: a.clone(),
                    b: b.clone(),
                    value,
                })
            }
            "hdist" | "vdist" => {
                let axis = self.axes.axis(kind == "hdist").ok_or_else(none)?;
                let (a, b) = apart()?;
                dimension(NumberKind::Length, &|value| match axis {
                    Axis::X => V::HorizontalDistance {
                        a: a.clone(),
                        b: b.clone(),
                        value,
                    },
                    Axis::Y => V::VerticalDistance {
                        a: a.clone(),
                        b: b.clone(),
                        value,
                    },
                    Axis::Z => V::DepthDistance {
                        a: a.clone(),
                        b: b.clone(),
                        value,
                    },
                })
            }
            "pldist" => {
                let (point, line) = (point(0)?, line(1)?);
                dimension(NumberKind::Length, &|value| V::PointLineDistance {
                    point: point.clone(),
                    line: line.clone(),
                    value,
                })
            }
            "radius" | "diameter" => match entity(0)? {
                (circle, EntityGeometry::Circle(_) | EntityGeometry::Arc(_)) => {
                    dimension(NumberKind::Length, &|value| match kind {
                        "radius" => V::Radius {
                            circle: circle.clone(),
                            value,
                        },
                        _ => V::Diameter {
                            circle: circle.clone(),
                            value,
                        },
                    })
                }
                (_, EntityGeometry::Ellipse(ellipse)) if kind == "radius" => {
                    let (a, b) = (ellipse.center.clone(), ellipse.minor.clone());
                    dimension(NumberKind::Length, &|value| V::PointPointDistance {
                        a: a.clone(),
                        b: b.clone(),
                        value,
                    })
                }
                _ => Err(none()),
            },
            "angle" => {
                let (line_a, line_b) = (line(0)?, line(1)?);
                let direction = |name: &Name| match index.geometry(name) {
                    Some(EntityGeometry::Line(l)) => index.place(&l.end) - index.place(&l.start),
                    _ => Vec3::ZERO,
                };
                let between = direction(&line_a).angle(direction(&line_b));
                let (value, expression) = self.value(c, NumberKind::Angle)?;
                Ok(vec![(
                    Constraint::Value(V::Angle {
                        line_a,
                        line_b,
                        value,
                        supplementary: sector(between, value),
                    }),
                    expression,
                )])
            }
            _ => Err(none()),
        }
    }

    /// The constraints of the kernel for the old `tangent` `c` of a line and an open spline through points: per end of
    /// the spline it shaped ([`shaped_ends`]), `Tangent` of the leg of that end, from the end to the handle the
    /// translation of the geometry put where the old curve left the end, and the line. The two share the end, so the
    /// kernel holds the leg along the line, and with it the direction the spline leaves the end in. None for a
    /// `tangent` that names no line and spline through points.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a `tangent` that shaped no end of the spline: in a planar sketch, whose old
    /// curve did not read it; where the line ends at no end of the spline, which the old solver refused; where a later
    /// `tangent` shaped the end, so that this one held nothing. [`TranslationError::Malformed`] for a missing reference.
    fn leg_tangents(&self, c: &Value, index: &Index<'_>) -> Result<Option<Vec<Held>>, TranslationError> {
        let (a, b) = (self.entity(c, 0, index)?, self.entity(c, 1, index)?);
        let (k, spline, line) = match (a.1, b.1) {
            (EntityGeometry::InterpolatingSpline(spline), EntityGeometry::Line(_)) => (0, spline, b.0),
            (EntityGeometry::Line(_), EntityGeometry::InterpolatingSpline(spline)) => (1, spline, a.0),
            _ => return Ok(None),
        };
        let held_nothing = || {
            unsupported(format!(
                "the constraint tangent of the sketch as {} names it, which shaped no end of the spline",
                id_of(c)
            ))
        };
        let shaped = self.shaped.get(reference(c, k)?).ok_or_else(held_nothing)?;
        let (CubicEnds::Open(handles), Some(first), Some(last)) =
            (&spline.ends, spline.points.first(), spline.points.last())
        else {
            return Err(held_nothing());
        };
        let mut held = Vec::new();
        for ((end, handle), point) in shaped.iter().zip(handles).zip([first, last]) {
            if end.is_none_or(|end| end.constraint != id_of(c)) {
                continue;
            }
            let leg = handle
                .as_ref()
                .and_then(|handle| leg(self.content, point, handle, &[]))
                .ok_or_else(held_nothing)?;
            held.push((
                Constraint::Geometric(G::Tangent {
                    curve_a: leg.clone(),
                    curve_b: line.clone(),
                }),
                None,
            ));
        }
        if held.is_empty() {
            return Err(held_nothing());
        }
        Ok(Some(held))
    }

    /// The value of the dimension `c` as a number of `kind` takes it, and the expression it follows: the value of its
    /// expression (`expr`) under the variables of the part where it has one, else its `value`.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a dimension without a value; those of [`old_number`].
    fn value(&self, c: &Value, kind: NumberKind) -> Result<(f64, Option<Expression>), TranslationError> {
        let given = c
            .get("expr")
            .filter(|e| e.is_string())
            .or_else(|| c.get("value").filter(|v| v.is_number()))
            .ok_or_else(|| TranslationError::Malformed(format!("the dimension {} without a value", id_of(c))))?;
        let number = old_number(Some(given), 0.0, kind, self.values)?;
        Ok((number.real(), number.expression))
    }

    /// The point of the kernel that reference `k` of the old constraint `c` names: a point by its id, the point of a
    /// point entity, the centre of a circle, an arc or an ellipse.
    fn point(&self, c: &Value, k: usize, index: &Index<'_>) -> Result<Name, TranslationError> {
        self.point_named(Some(reference(c, k)?), c, index)
    }

    /// The point of the kernel the id `id` of the old constraint `c` names (see [`Translated::point`]).
    fn point_named(&self, id: Option<&str>, c: &Value, index: &Index<'_>) -> Result<Name, TranslationError> {
        let nothing = || TranslationError::Malformed(format!("the constraint {} names no point", id_of(c)));
        let id = id.ok_or_else(nothing)?;
        if let Some(point) = self.points.get(id) {
            return Ok(point.clone());
        }
        match self.entities.get(id).and_then(|e| index.geometry(e)) {
            Some(EntityGeometry::Point(p)) => Ok(p.point.clone()),
            Some(EntityGeometry::Circle(c)) => Ok(c.center.clone()),
            Some(EntityGeometry::Arc(a)) => Ok(a.center.clone()),
            Some(EntityGeometry::Ellipse(e)) => Ok(e.center.clone()),
            _ => Err(nothing()),
        }
    }

    /// The entity of the kernel that reference `k` of the old constraint `c` names, with its geometry.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for an old entity that has no curve in the kernel;
    /// [`TranslationError::Malformed`] for a missing reference.
    fn entity<'i>(
        &self,
        c: &Value,
        k: usize,
        index: &Index<'i>,
    ) -> Result<(Name, &'i EntityGeometry<Name>), TranslationError> {
        let id = reference(c, k)?;
        let found = self
            .entities
            .get(id)
            .and_then(|name| Some((name.clone(), index.geometry(name)?)));
        found.ok_or_else(|| {
            unsupported(format!(
                "the constraint {} on {id}, which is no entity of the kernel",
                id_of(c)
            ))
        })
    }
}

/// Whether the old angle `value` (in rad) of two lines whose directions enclose the angle `between` in the solved
/// sketch is the angle to the reverse of the second line (`supplementary` of the kernel's angle), π − `between`, and
/// not the angle between the directions: the one of the two nearer to the value, at a tie the angle between the
/// directions. A solved old sketch has the value in exactly one of the two, in both at a right angle.
pub(super) fn sector(between: f64, value: f64) -> bool {
    let plain = (between - value).abs();
    let reverse = (std::f64::consts::PI - between - value).abs();
    compare_exact(
        reverse,
        plain,
        "the distances of one value from the two sectors of two lines, choosing a branch: at a tie both hold it",
    ) == Ordering::Less
}

/// The geometry of the entities and the places of the points of a content, by name.
struct Index<'a> {
    /// The geometry of every entity.
    entities: BTreeMap<&'a Name, &'a EntityGeometry<Name>>,
    /// The place of every point but the origin, which lies at the origin.
    points: BTreeMap<&'a Name, Vec3>,
}

impl<'a> Index<'a> {
    /// The index of `content`.
    ///
    /// # Cost
    /// O(objects · log objects), two maps.
    fn of(content: &'a SketchContent) -> Index<'a> {
        Index {
            entities: content.entities.iter().map(|e| (&e.name, &e.geometry)).collect(),
            points: content.points.iter().map(|p| (&p.name, p.position)).collect(),
        }
    }

    /// The geometry of the entity `name`.
    fn geometry(&self, name: &Name) -> Option<&'a EntityGeometry<Name>> {
        self.entities.get(name).copied()
    }

    /// The place of the point `name`; the origin of the sketch, which the content does not list, lies at the origin.
    fn place(&self, name: &Name) -> Vec3 {
        self.points.get(name).copied().unwrap_or(Vec3::ZERO)
    }
}

/// The kernel's leg between the control points `a` and `b` of a spline of `content`: the construction line on these
/// two points, either way, that `taken` does not name yet.
///
/// # Cost
/// O(entities · taken).
pub(super) fn leg<'a>(content: &'a SketchContent, a: &Name, b: &Name, taken: &[&Name]) -> Option<&'a Name> {
    content
        .entities
        .iter()
        .filter(|e| e.construction && !taken.contains(&&e.name))
        .find(|e| match &e.geometry {
            EntityGeometry::Line(l) => (l.start == *a && l.end == *b) || (l.start == *b && l.end == *a),
            _ => false,
        })
        .map(|e| &e.name)
}

/// The content `content` of the sketch named `sketch` with the constraints `held` after its own, each named by the
/// next number of the content.
///
/// # Cost
/// O(constraints).
pub(super) fn with_constraints(mut content: SketchContent, sketch: &Name, held: Vec<Held>) -> SketchContent {
    for (constraint, expression) in held {
        let number = content.counters.next(Token::Constraint);
        content.constraints.push(ContentConstraint {
            name: Name::numbered(Some(sketch.clone()), Token::Constraint, number),
            constraint,
            label: None,
            expression,
        });
    }
    content
}

/// The kind of the old constraint `c`; empty where it has none.
fn kind_of(c: &Value) -> &str {
    c.get("type").and_then(Value::as_str).unwrap_or_default()
}

/// The id of the old constraint `c`, for a message; empty where it has none.
fn id_of(c: &Value) -> &str {
    c.get("id").and_then(Value::as_str).unwrap_or_default()
}

/// Reference `k` of the old constraint `c`.
///
/// # Errors
/// [`TranslationError::Malformed`] where the constraint has no such reference.
fn reference(c: &Value, k: usize) -> Result<&str, TranslationError> {
    c.get("refs")
        .and_then(Value::as_array)
        .and_then(|refs| refs.get(k))
        .and_then(Value::as_str)
        .ok_or_else(|| TranslationError::Malformed(format!("the constraint {} lacks reference {k}", id_of(c))))
}

#[cfg(test)]
mod tests;
