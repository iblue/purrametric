//! The points a pointer snaps to that are no points of a sketch: where curves cross, the quadrants of circles, where a
//! line from an anchor touches a circle or stands perpendicular on a curve, the middles and centres of curves outside
//! the sketch. A user interface fans out in pixels between them; what they are is geometry, and it belongs here.
//!
//! Each kind of point says what it is by the curves it lies on, and the application makes the relations of a snap from
//! that. The points are decisions about what is offered, not about the model: the solver then satisfies the relations.
//!
//! The curves are placed by value ([`SnapCurve`]), not as entities of a sketch, so that the edges of the model,
//! projected into the plane, are offered like the curves of the sketch before the sketch takes them in.
//!
//! Where the flat of a Surface Sketch goes around, every turn shown is the main turn once more, and the points are
//! offered on each: turn k offers the points of the copies of the curves on turn k, moved there by Rᵏ. A point that
//! moves with its curves (a crossing, the middle and the centre of a curve outside) is found once and moved there. The
//! quadrants lie along the axes of the flat and the tangent points and feet depend on the anchor where it is, which
//! stay where they are when the curves move: these are found on the copies.

use pm_geometric_algorithms::Turns;
use pm_geometry::{Circle, Curve, CurveEval, Line, representative_up_to};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Motion2, Placement, Range, Vec3, classify, compare_with_tolerance, sqrt,
};
use std::f64::consts::TAU;
use std::ops::RangeInclusive;

use crate::curve::{EntityCurve, NamedCurve, PlacedCurve, placed_curve};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::graph::intersections;
use crate::sketch::{Sketch, SketchSpace};

/// A curve to offer points of, placed in the plane of the sketch.
///
/// Invariant: the positions of `geometry` lie in the plane z = 0 of the sketch. The sketch supplies its solved
/// points directly. For a projection of an Edge or an earlier sketch the state supplies `source` only when
/// the corresponding points on the original Curve project to the points offered by the image.
#[derive(Clone, Debug, PartialEq)]
pub struct SnapCurve {
    /// The entity of the sketch, or the object outside it.
    pub name: Name,
    /// Its kind at its positions.
    pub geometry: EntityGeometry<Vec3>,
    /// For the image of a curve outside the plane, where that curve has the points the image offers of it; none for a
    /// curve in the plane or a segment between projected extrema, whose points lie where its geometry has them.
    pub source: Option<SourcePoints>,
}

/// Where a curve outside the plane of a sketch has its middle and its centre, in the coordinates of the sketch: off the
/// plane z = 0 by the height of the curve above it. A pointer finds the middle and the centre of such a curve where the
/// curve is drawn, and the point it snaps to is their image in the plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SourcePoints {
    /// The point in the middle of the range of the curve.
    pub middle: Vec3,
    /// The centre of a circle, an arc or an ellipse; none for a line.
    pub center: Option<Vec3>,
}

/// The axis through the centre of a circle that a quadrant lies on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SnapAxis {
    /// The x axis of the sketch: the quadrant has the y of the centre.
    Horizontal,
    /// The y axis of the sketch: the quadrant has the x of the centre.
    Vertical,
}

/// What a point to snap to is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SnapKind {
    /// Where two curves cross or touch; at least the first curve is one of the sketch.
    Intersection {
        /// The first curve.
        curve_a: Name,
        /// The second curve.
        curve_b: Name,
        /// The turn of the flat of a Surface Sketch on which the second curve passes the point, counted from the turn
        /// of the first: where the first curve meets a copy of the second, or of itself; 0 where both meet on one turn,
        /// as in every other sketch.
        turn: i32,
    },
    /// An outermost point of a circle or an arc along an axis of the sketch.
    Quadrant {
        /// The circle or arc.
        curve: Name,
        /// The axis through its centre.
        axis: SnapAxis,
    },
    /// Where a line from the anchor touches a circle or an arc.
    Tangent {
        /// The circle or arc.
        curve: Name,
    },
    /// Where a line from the anchor stands perpendicular on a curve.
    Foot {
        /// The curve.
        curve: Name,
        /// Whether the curve is a circle or an arc, which the line then runs through the centre of; else a line.
        round: bool,
    },
    /// The middle of a straight curve outside the sketch. The middle of a line of the sketch needs no kernel.
    Midpoint {
        /// The curve.
        curve: Name,
    },
    /// The middle of an arc outside the sketch, a point of its reference geometry.
    ArcMiddle {
        /// The arc.
        curve: Name,
    },
    /// The centre of a circle or an arc outside the sketch, a point of its reference geometry. The centre of a circle
    /// of the sketch is a point of the sketch.
    Center {
        /// The circle or arc.
        curve: Name,
    },
}

/// A point to snap to.
///
/// Invariant: `position` lies in the plane z = 0; `seen` is `position` but for the middle and the centre of a curve
/// outside the plane (see [`SourcePoints`]). Established by [`snap_points`].
#[derive(Clone, Debug, PartialEq)]
pub struct SnapPoint {
    /// Where, in the coordinates of the sketch.
    pub position: Vec3,
    /// Where a pointer finds it, in the coordinates of the sketch: where the curve it belongs to has it.
    pub seen: Vec3,
    /// What it is.
    pub kind: SnapKind,
    /// The turn of the flat of a Surface Sketch it is offered on: the curves it names are seen on this turn (the second
    /// curve of a crossing on this turn plus the turn of the crossing). 0 in every other sketch.
    pub turn: i32,
}

impl SnapPoint {
    /// The point of the main turn offered on the turn `turn`, whose motion `motion` moves it there.
    fn on_turn(self, motion: &Motion2, turn: i32) -> SnapPoint {
        let moved = |p: Vec3| motion.apply(p.xy()).with_z(p.z);
        SnapPoint {
            position: moved(self.position),
            seen: moved(self.seen),
            turn,
            ..self
        }
    }
}

impl Sketch {
    /// The entities of the sketch that have a curve, construction geometry included, placed at their solved positions.
    ///
    /// # Returns
    /// One curve per entity that is no point entity, ascending by ID.
    ///
    /// # Cost
    /// O(entities); the list is allocated.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::Sketch;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("x is not parallel to z");
    /// let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// assert!(sketch.snap_curves().is_empty());
    /// ```
    pub fn snap_curves(&self) -> Vec<SnapCurve> {
        self.own_entities()
            .filter(|(_, e)| !matches!(e.geometry, EntityGeometry::Point(_)))
            .map(|(_, e)| SnapCurve {
                name: e.name.clone(),
                geometry: e.geometry.map(|&p| self.point(p).position),
                source: None,
            })
            .collect()
    }
}

/// The points a pointer can snap to among curves.
///
/// Of the curves of the sketch and of those outside it: the quadrants; with an anchor, the tangent points and the feet.
/// Of the curves of the sketch only: the intersections with each other and with the curves outside it, not those
/// outside with each other, which would be as many as the model has edges and which relate nothing of the sketch. Of
/// the curves outside only: the middles and centres; the centre and the middle of an arc of the sketch are points of
/// it, and the middle of its line is half the sum of two points it holds. An entity without a valid curve at its
/// positions offers nothing. Where the flat of a Surface Sketch goes around, two curves also meet where one meets a
/// copy of the other on another turn, or of itself, as the regions find them: such a point is offered on both curves,
/// where each passes it on its own turn. Every turn of `shown` offers the points of the main turn for the anchor seen
/// from it (module doc).
///
/// # Parameters
/// - `inside`: the curves of the sketch (see [`Sketch::snap_curves`]).
/// - `outside`: the curves outside the sketch, projected into its plane.
/// - `anchor`: where a line being drawn starts, if one is.
/// - `turns`: how the flat of the sketch goes around ([`Sketch::turns`]).
/// - `shown`: the turns the points are offered on.
///
/// # Returns
/// The points per turn of `shown`, ascending: first the intersections, ascending by the curves, then per curve in the
/// order of `inside` and `outside`.
///
/// # Preconditions
/// The positions of the curves and the anchor lie in the plane z = 0 and are finite.
///
/// # Errors
/// [`SketchError::IntersectionFailed`] with the names of the first pair whose intersection fails.
///
/// # Cost
/// O(n log n) for the candidates of n curves and one intersection per candidate pair, once; per turn shown O(1) per
/// curve and the intersections moved there. The lists are allocated.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::Turns;
/// use pm_naming::{Name, Token};
/// use pm_numerics::Vec3;
/// use pm_sketch::{CircleEntity, EntityGeometry, SnapCurve, SnapKind, snap_points};
///
/// let circle = SnapCurve {
///     name: Name::numbered(None, Token::Circle, 1),
///     geometry: EntityGeometry::Circle(CircleEntity { center: Vec3::ZERO, radius: 2.0 }),
///     source: None,
/// };
/// let points = snap_points(&[circle], &[], None, Turns::None, 0..=0).expect("a single curve intersects nothing");
/// // The four quadrants.
/// assert_eq!(points.len(), 4);
/// assert!(matches!(points[0].kind, SnapKind::Quadrant { .. }));
/// ```
pub fn snap_points(
    inside: &[SnapCurve],
    outside: &[SnapCurve],
    anchor: Option<Vec3>,
    turns: Turns,
    shown: RangeInclusive<i32>,
) -> Result<Vec<SnapPoint>, SketchError> {
    /// The curves with a valid curve at their positions, placed.
    fn placed(curves: &[SnapCurve]) -> Vec<(Name, PlacedCurve, &SnapCurve)> {
        curves
            .iter()
            .filter_map(|c| {
                let curve = placed_curve(&c.geometry).ok().flatten()?;
                Some((c.name.clone(), curve, c))
            })
            .collect()
    }
    let (inner, outer) = (placed(inside), placed(outside));
    let crossed = crossings(&inner, &outer, turns)?;
    let mut middles = Vec::new();
    for (name, _, curve) in &outer {
        middle_and_centre(name, curve, &mut middles);
    }
    let mut points = Vec::new();
    for turn in shown {
        let motion = turns.power(turn);
        let forward = motion.in_space();
        points.extend(crossed.iter().map(|point| point.clone().on_turn(&motion, turn)));
        for (name, curve, _) in inner.iter().chain(&outer) {
            // The copy on this turn, with the parameters of the curve: a rigid motion keeps them.
            let copy = |moved: Curve| PlacedCurve {
                curve: moved,
                t0: curve.t0,
                t1: curve.t1,
                closed: curve.closed,
            };
            match &curve.curve {
                Curve::Circle(_) => {
                    let copy = copy(curve.curve.transformed(&forward));
                    let Curve::Circle(circle) = &copy.curve else {
                        unreachable!("a rigid motion moves a circle to a circle")
                    };
                    quadrants(name, &copy, circle, turn, &mut points);
                    if let Some(anchor) = anchor {
                        from_anchor_to_round(name, &copy, circle, anchor, turn, &mut points);
                    }
                }
                Curve::Line(_) => {
                    if let Some(anchor) = anchor {
                        let copy = copy(curve.curve.transformed(&forward));
                        let Curve::Line(line) = &copy.curve else {
                            unreachable!("a rigid motion moves a line to a line")
                        };
                        foot_on_line(name, &copy, line, anchor, turn, &mut points);
                    }
                }
                Curve::Ellipse(_) | Curve::Nurbs(_) => {}
                other => {
                    panic!("a sketch entity has a line, a circle, an ellipse or a spline as its curve, got {other:?}")
                }
            }
        }
        points.extend(middles.iter().map(|point| point.clone().on_turn(&motion, turn)));
    }
    Ok(points)
}

/// Where the curves of the sketch cross each other and those outside it, in the flat and on other turns by `turns`; a
/// crossing with a copy on both curves.
fn crossings(
    inner: &[(Name, PlacedCurve, &SnapCurve)],
    outer: &[(Name, PlacedCurve, &SnapCurve)],
    turns: Turns,
) -> Result<Vec<SnapPoint>, SketchError> {
    let arranged: Vec<NamedCurve> = inner
        .iter()
        .chain(outer)
        .map(|(name, curve, _)| NamedCurve {
            name: name.clone(),
            curve: EntityCurve {
                curve: curve.curve.clone(),
                t0: curve.t0,
                t1: curve.t1,
                closed: curve.closed,
                start: None,
                end: None,
            },
        })
        .collect();
    let (hits, _) = intersections(&arranged, inner.len(), SketchSpace::Planar, turns)?;
    let crossing = |position: Vec3, a: usize, b: usize, turn: i32| SnapPoint {
        position,
        seen: position,
        kind: SnapKind::Intersection {
            curve_a: arranged[a].name.clone(),
            curve_b: arranged[b].name.clone(),
            turn,
        },
        turn: 0,
    };
    let mut points = Vec::with_capacity(hits.len());
    for hit in hits {
        points.push(crossing(hit.position, hit.a, hit.b, hit.turn));
        if hit.turn != 0 {
            // The other curve passes the point moved back to its own turn.
            let back = turns.power(-hit.turn).apply(hit.position.xy()).with_z(0.0);
            points.push(crossing(back, hit.b, hit.a, -hit.turn));
        }
    }
    Ok(points)
}

/// True if the point `at` on the circle of a round curve lies on the curve: on a circle always, on an arc within its
/// range, whose ends count, as the parameter of a measured point does not tell them apart.
fn lies_on_round(curve: &PlacedCurve, circle: &Circle, at: Vec3) -> bool {
    if curve.closed {
        return true;
    }
    let parameter = representative_up_to(circle.frame().local(at).azimuth(), TAU, TAU);
    // The start of an arc lies at the parameter 0, which the representative up to a full turn puts at its end.
    let holds = |t: f64| matches!(Range::new(curve.t0, curve.t1).holds(t), Placement::Within);
    holds(parameter) || holds(parameter - TAU)
}

/// The outermost points of a circle or an arc along the axes of the sketch, as far as the arc reaches them, offered on
/// the turn `turn`.
fn quadrants(name: &Name, curve: &PlacedCurve, circle: &Circle, turn: i32, points: &mut Vec<SnapPoint>) {
    let (center, radius) = (circle.frame().origin(), circle.radius());
    for (direction, axis) in [
        (Vec3::X, SnapAxis::Horizontal),
        (-Vec3::X, SnapAxis::Horizontal),
        (Vec3::Y, SnapAxis::Vertical),
        (-Vec3::Y, SnapAxis::Vertical),
    ] {
        let at = center + direction * radius;
        if lies_on_round(curve, circle, at) {
            points.push(SnapPoint {
                position: at,
                seen: at,
                kind: SnapKind::Quadrant {
                    curve: name.clone(),
                    axis,
                },
                turn,
            });
        }
    }
}

/// The tangent points from `anchor` to a circle or an arc, and the feet: the points of its circle on the line through
/// the anchor and its centre, offered on the turn `turn`. An anchor on the circle or at its centre offers no tangent
/// points, and at its centre no feet either: there is no such line, or every line is one.
fn from_anchor_to_round(
    name: &Name,
    curve: &PlacedCurve,
    circle: &Circle,
    anchor: Vec3,
    turn: i32,
    points: &mut Vec<SnapPoint>,
) {
    let (center, radius) = (circle.frame().origin(), circle.radius());
    let distance = anchor.dist(center);
    match classify(distance, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => return,
        Comparison::Greater => {}
    }
    let along = (anchor - center) * (1.0 / distance);
    let beside = Vec3::new(-along.y, along.x, 0.0);
    let mut offer = |at: Vec3, kind: SnapKind| {
        if lies_on_round(curve, circle, at) {
            points.push(SnapPoint {
                position: at,
                seen: at,
                kind,
                turn,
            });
        }
    };
    match compare_with_tolerance(distance, radius, LINEAR_RESOLUTION) {
        Comparison::Greater => {
            // In the right triangle of the centre, the anchor and the tangent point: the radius is the leg next to the
            // centre, so its foot on the hypotenuse lies r²/d from the centre, and the point r·h/d beside it.
            let height = sqrt(distance * distance - radius * radius);
            let foot = center + along * (radius * radius / distance);
            let aside = beside * (radius * height / distance);
            for at in [foot + aside, foot - aside] {
                offer(at, SnapKind::Tangent { curve: name.clone() });
            }
        }
        Comparison::Less | Comparison::Within => {}
    }
    for at in [center + along * radius, center - along * radius] {
        if !at.coincides(anchor, LINEAR_RESOLUTION) {
            offer(
                at,
                SnapKind::Foot {
                    curve: name.clone(),
                    round: true,
                },
            );
        }
    }
}

/// The foot of `anchor` on a line, if it lies within the line and off the anchor, offered on the turn `turn`.
fn foot_on_line(name: &Name, curve: &PlacedCurve, line: &Line, anchor: Vec3, turn: i32, points: &mut Vec<SnapPoint>) {
    let t = (anchor - line.origin()).dot(line.direction());
    let at = line.origin() + line.direction() * t;
    if matches!(Range::new(curve.t0, curve.t1).holds(t), Placement::Within) && !at.coincides(anchor, LINEAR_RESOLUTION)
    {
        points.push(SnapPoint {
            position: at,
            seen: at,
            kind: SnapKind::Foot {
                curve: name.clone(),
                round: false,
            },
            turn,
        });
    }
}

/// The middle of a curve outside the sketch and its centre, each seen where the source of the curve has it.
fn middle_and_centre(name: &Name, curve: &SnapCurve, points: &mut Vec<SnapPoint>) {
    let mut offer = |position: Vec3, seen: Option<Vec3>, kind: SnapKind| {
        points.push(SnapPoint {
            position,
            seen: seen.unwrap_or(position),
            kind,
            turn: 0,
        });
    };
    let middle = curve.source.map(|s| s.middle);
    let center = curve.source.and_then(|s| s.center);
    match &curve.geometry {
        EntityGeometry::Line(line) => offer(
            (line.start + line.end) * 0.5,
            middle,
            SnapKind::Midpoint { curve: name.clone() },
        ),
        EntityGeometry::Arc(arc) => {
            offer(arc.mid, middle, SnapKind::ArcMiddle { curve: name.clone() });
            offer(arc.center, center, SnapKind::Center { curve: name.clone() });
        }
        EntityGeometry::Circle(circle) => offer(circle.center, center, SnapKind::Center { curve: name.clone() }),
        EntityGeometry::Point(_)
        | EntityGeometry::Ellipse(_)
        | EntityGeometry::EllipticalArc(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::Text(_)
        | EntityGeometry::FixedCurve(_)
        | EntityGeometry::FixedPlane(_) => {}
    }
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_numerics::Vec2;

    use super::*;
    use crate::entity::{ArcEntity, CircleEntity, LineEntity, PointEntity};

    fn name(token: Token, number: u32) -> Name {
        Name::numbered(None, token, number)
    }

    fn at(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    fn line(number: u32, start: Vec3, end: Vec3) -> SnapCurve {
        SnapCurve {
            name: name(Token::Line, number),
            geometry: EntityGeometry::Line(LineEntity { start, end }),
            source: None,
        }
    }

    fn circle(number: u32, center: Vec3, radius: f64) -> SnapCurve {
        SnapCurve {
            name: name(Token::Circle, number),
            geometry: EntityGeometry::Circle(CircleEntity { center, radius }),
            source: None,
        }
    }

    /// The quarter of a circle of radius 2 around the origin from (2, 0) over the first quadrant to (0, 2).
    fn quarter_arc(number: u32) -> SnapCurve {
        let mid = at(1.0, 1.0) * (2.0 / sqrt(2.0));
        SnapCurve {
            name: name(Token::Arc, number),
            geometry: EntityGeometry::Arc(ArcEntity {
                center: Vec3::ZERO,
                start: at(2.0, 0.0),
                mid,
                end: at(0.0, 2.0),
            }),
            source: None,
        }
    }

    fn of_kind(points: &[SnapPoint], kind: impl Fn(&SnapKind) -> bool) -> Vec<Vec3> {
        points.iter().filter(|p| kind(&p.kind)).map(|p| p.position).collect()
    }

    fn assert_near(actual: Vec3, expected: Vec3) {
        assert!(actual.coincides(expected, 1e-9), "{actual:?} against {expected:?}");
    }

    #[test]
    fn crossing_lines_of_the_sketch_offer_their_intersection() {
        let a = line(1, at(-1.0, 0.0), at(1.0, 0.0));
        let b = line(2, at(0.0, -1.0), at(0.0, 1.0));
        let points = snap_points(&[a, b], &[], None, Turns::None, 0..=0).expect("lines intersect");
        assert_eq!(points.len(), 1);
        assert_near(points[0].position, Vec3::ZERO);
        assert_eq!(
            points[0].kind,
            SnapKind::Intersection {
                curve_a: name(Token::Line, 1),
                curve_b: name(Token::Line, 2),
                turn: 0,
            }
        );
    }

    #[test]
    fn a_curve_of_the_sketch_crosses_a_curve_outside_it() {
        let inside = line(1, at(-1.0, 0.0), at(1.0, 0.0));
        let outside = line(2, at(0.0, -1.0), at(0.0, 1.0));
        let points = snap_points(&[inside], &[outside], None, Turns::None, 0..=0).expect("lines intersect");
        assert_eq!(
            of_kind(&points, |k| matches!(k, SnapKind::Intersection { .. })).len(),
            1
        );
    }

    #[test]
    fn curves_outside_the_sketch_do_not_cross_each_other_here() {
        let a = line(1, at(-1.0, 0.0), at(1.0, 0.0));
        let b = line(2, at(0.0, -1.0), at(0.0, 1.0));
        let points = snap_points(&[], &[a, b], None, Turns::None, 0..=0).expect("nothing to intersect");
        assert!(of_kind(&points, |k| matches!(k, SnapKind::Intersection { .. })).is_empty());
    }

    #[test]
    fn a_circle_offers_four_quadrants_with_their_axes() {
        let points = snap_points(&[circle(1, at(1.0, 1.0), 2.0)], &[], None, Turns::None, 0..=0)
            .expect("no intersection to fail");
        let horizontal = of_kind(&points, |k| {
            matches!(
                k,
                SnapKind::Quadrant {
                    axis: SnapAxis::Horizontal,
                    ..
                }
            )
        });
        let vertical = of_kind(&points, |k| {
            matches!(
                k,
                SnapKind::Quadrant {
                    axis: SnapAxis::Vertical,
                    ..
                }
            )
        });
        assert_eq!(horizontal, vec![at(3.0, 1.0), at(-1.0, 1.0)]);
        assert_eq!(vertical, vec![at(1.0, 3.0), at(1.0, -1.0)]);
    }

    #[test]
    fn an_arc_offers_the_quadrants_it_reaches() {
        let points = snap_points(&[quarter_arc(1)], &[], None, Turns::None, 0..=0).expect("no intersection to fail");
        let quadrants = of_kind(&points, |k| matches!(k, SnapKind::Quadrant { .. }));
        // Its two ends, at (2, 0) and (0, 2); not the far sides of its circle.
        assert_eq!(quadrants.len(), 2);
        assert_near(quadrants[0], at(2.0, 0.0));
        assert_near(quadrants[1], at(0.0, 2.0));
    }

    #[test]
    fn the_tangent_points_from_an_anchor_outside_a_circle() {
        // From (5, 0) to a circle of radius 3: the right triangle with sides 3, 4, 5 gives a foot at 9/5 and 12/5 beside.
        let anchor = at(5.0, 0.0);
        let points = snap_points(&[circle(1, Vec3::ZERO, 3.0)], &[], Some(anchor), Turns::None, 0..=0)
            .expect("no intersection to fail");
        let tangents = of_kind(&points, |k| matches!(k, SnapKind::Tangent { .. }));
        assert_eq!(tangents.len(), 2);
        assert_near(tangents[0], at(1.8, 2.4));
        assert_near(tangents[1], at(1.8, -2.4));
        for point in tangents {
            // The radius stands perpendicular on the line from the anchor.
            assert!(point.dot(anchor - point).abs() < 1e-9);
        }
    }

    #[test]
    fn an_anchor_on_or_inside_a_circle_has_no_tangent_points() {
        for anchor in [at(3.0, 0.0), at(1.0, 0.0)] {
            let points = snap_points(&[circle(1, Vec3::ZERO, 3.0)], &[], Some(anchor), Turns::None, 0..=0)
                .expect("nothing to fail");
            assert!(of_kind(&points, |k| matches!(k, SnapKind::Tangent { .. })).is_empty());
        }
    }

    #[test]
    fn the_tangent_points_on_an_arc_are_those_within_it() {
        // The line that touches the circle of radius 2 at 45°, three units along it from there: of the two tangent
        // points of the circle, only that one lies within the quarter.
        let touch = at(1.0, 1.0) * (2.0 / sqrt(2.0));
        let anchor = touch + at(1.0, -1.0) * (3.0 / sqrt(2.0));
        let tangents = |points: &[SnapPoint]| of_kind(points, |k| matches!(k, SnapKind::Tangent { .. }));
        let on_circle =
            snap_points(&[circle(2, Vec3::ZERO, 2.0)], &[], Some(anchor), Turns::None, 0..=0).expect("nothing to fail");
        assert_eq!(tangents(&on_circle).len(), 2);
        let on_arc = snap_points(&[quarter_arc(1)], &[], Some(anchor), Turns::None, 0..=0).expect("nothing to fail");
        assert_eq!(tangents(&on_arc).len(), 1);
        assert_near(tangents(&on_arc)[0], touch);
        // From (-5, -5), they lie on the far side of the circle, which the arc does not reach.
        let far =
            snap_points(&[quarter_arc(1)], &[], Some(at(-5.0, -5.0)), Turns::None, 0..=0).expect("nothing to fail");
        assert!(tangents(&far).is_empty());
    }

    #[test]
    fn the_foot_on_a_line_lies_within_it_and_off_the_anchor() {
        let base = line(1, at(0.0, 0.0), at(10.0, 0.0));
        let foot = |anchor: Vec3| {
            let points = snap_points(std::slice::from_ref(&base), &[], Some(anchor), Turns::None, 0..=0)
                .expect("nothing to fail");
            of_kind(&points, |k| matches!(k, SnapKind::Foot { round: false, .. }))
        };
        assert_eq!(foot(at(4.0, 3.0)), vec![at(4.0, 0.0)]);
        assert!(foot(at(12.0, 3.0)).is_empty(), "beyond the end of the line");
        assert!(foot(at(4.0, 0.0)).is_empty(), "the anchor lies on the line");
    }

    #[test]
    fn the_feet_on_a_circle_lie_on_the_line_through_its_centre() {
        let points = snap_points(
            &[circle(1, Vec3::ZERO, 3.0)],
            &[],
            Some(at(5.0, 0.0)),
            Turns::None,
            0..=0,
        )
        .expect("nothing to fail");
        assert_eq!(
            of_kind(&points, |k| matches!(k, SnapKind::Foot { round: true, .. })),
            vec![at(3.0, 0.0), at(-3.0, 0.0)]
        );
    }

    #[test]
    fn an_anchor_at_the_centre_of_a_circle_has_no_feet() {
        let points = snap_points(&[circle(1, Vec3::ZERO, 3.0)], &[], Some(Vec3::ZERO), Turns::None, 0..=0)
            .expect("nothing to fail");
        assert!(of_kind(&points, |k| matches!(k, SnapKind::Foot { .. })).is_empty());
    }

    #[test]
    fn without_an_anchor_there_are_no_tangent_points_and_no_feet() {
        let points =
            snap_points(&[circle(1, Vec3::ZERO, 3.0)], &[], None, Turns::None, 0..=0).expect("nothing to fail");
        assert!(
            of_kind(&points, |k| matches!(
                k,
                SnapKind::Tangent { .. } | SnapKind::Foot { .. }
            ))
            .is_empty()
        );
    }

    #[test]
    fn curves_outside_the_sketch_offer_their_middles_and_centres() {
        let outside = [
            line(1, at(0.0, 0.0), at(4.0, 2.0)),
            circle(2, at(7.0, 7.0), 1.0),
            quarter_arc(3),
        ];
        let points = snap_points(&[], &outside, None, Turns::None, 0..=0).expect("nothing to intersect");
        assert_eq!(
            of_kind(&points, |k| matches!(k, SnapKind::Midpoint { .. })),
            vec![at(2.0, 1.0)]
        );
        assert_eq!(
            of_kind(&points, |k| matches!(k, SnapKind::Center { .. })),
            vec![at(7.0, 7.0), Vec3::ZERO]
        );
        assert_eq!(of_kind(&points, |k| matches!(k, SnapKind::ArcMiddle { .. })).len(), 1);
    }

    #[test]
    fn a_curve_in_the_plane_offers_every_point_where_it_lies() {
        let outside = [line(1, at(0.0, 0.0), at(4.0, 2.0)), quarter_arc(2)];
        let points = snap_points(
            &[line(3, at(0.0, 1.0), at(4.0, 1.0))],
            &outside,
            Some(at(5.0, 5.0)),
            Turns::None,
            0..=0,
        )
        .expect("lines and an arc intersect");
        assert!(!points.is_empty());
        assert!(points.iter().all(|p| p.seen == p.position), "{points:?}");
    }

    #[test]
    fn the_middle_and_the_centre_of_a_curve_off_the_plane_are_seen_where_it_has_them() {
        let lifted = |x: f64, y: f64| Vec3::new(x, y, 3.0);
        let mut raised_line = line(1, at(0.0, 0.0), at(4.0, 2.0));
        raised_line.source = Some(SourcePoints {
            middle: lifted(2.0, 1.0),
            center: None,
        });
        let mut raised_arc = quarter_arc(2);
        let mid = match &raised_arc.geometry {
            EntityGeometry::Arc(arc) => arc.mid,
            _ => unreachable!("a quarter arc is an arc"),
        };
        raised_arc.source = Some(SourcePoints {
            middle: lifted(mid.x, mid.y),
            center: Some(lifted(0.0, 0.0)),
        });
        let points =
            snap_points(&[], &[raised_line, raised_arc], None, Turns::None, 0..=0).expect("nothing to intersect");
        let middle = points
            .iter()
            .find(|p| matches!(p.kind, SnapKind::Midpoint { .. }))
            .expect("the middle of the line");
        // The point snapped to is the image in the plane; the pointer finds it where the curve has its middle.
        assert_eq!(middle.position, at(2.0, 1.0));
        assert_eq!(middle.seen, lifted(2.0, 1.0));
        let centre = points
            .iter()
            .find(|p| matches!(p.kind, SnapKind::Center { .. }))
            .expect("the centre of the arc");
        assert_eq!((centre.position, centre.seen), (Vec3::ZERO, lifted(0.0, 0.0)));
        let arc_middle = points
            .iter()
            .find(|p| matches!(p.kind, SnapKind::ArcMiddle { .. }))
            .expect("the middle of the arc");
        assert_eq!((arc_middle.position, arc_middle.seen), (mid, lifted(mid.x, mid.y)));
        // The quadrants lie on the image: seen where they snap.
        assert!(
            points
                .iter()
                .filter(|p| matches!(p.kind, SnapKind::Quadrant { .. }))
                .all(|p| p.seen == p.position)
        );
    }

    #[test]
    fn curves_of_the_sketch_do_not_offer_middles_and_centres() {
        let inside = [line(1, at(0.0, 0.0), at(4.0, 2.0)), circle(2, at(7.0, 7.0), 1.0)];
        let points = snap_points(&inside, &[], None, Turns::None, 0..=0).expect("nothing to intersect");
        assert!(
            of_kind(&points, |k| matches!(
                k,
                SnapKind::Midpoint { .. } | SnapKind::Center { .. }
            ))
            .is_empty()
        );
    }

    #[test]
    fn a_degenerate_curve_offers_nothing() {
        let points = snap_points(
            &[circle(1, Vec3::ZERO, 0.0)],
            &[],
            Some(at(1.0, 0.0)),
            Turns::None,
            0..=0,
        )
        .expect("nothing to fail");
        assert!(points.is_empty());
    }

    #[test]
    fn the_sketch_places_its_curves_without_its_point_entities() {
        use crate::test_support::{empty, entity, point};
        let mut sketch = empty();
        let (a, b) = (point(&mut sketch, 0.0, 0.0), point(&mut sketch, 3.0, 4.0));
        entity(&mut sketch, EntityGeometry::Line(LineEntity { start: a, end: b }));
        entity(&mut sketch, EntityGeometry::Point(PointEntity { point: a }));
        let curves = sketch.snap_curves();
        assert_eq!(curves.len(), 1);
        assert_eq!(
            curves[0].geometry,
            EntityGeometry::Line(LineEntity {
                start: at(0.0, 0.0),
                end: at(3.0, 4.0),
            })
        );
    }

    /// The points of `points` on the turn `turn`, by kind and position, the positions rounded to the linear resolution
    /// so that two lists found in different ways compare.
    fn on(points: &[SnapPoint], turn: i32) -> Vec<(SnapKind, [i64; 3])> {
        let mut found: Vec<_> = points
            .iter()
            .filter(|p| p.turn == turn)
            .map(|p| {
                let rounded = |v: f64| (v / LINEAR_RESOLUTION).round() as i64;
                (p.kind.clone(), [p.position.x, p.position.y, p.position.z].map(rounded))
            })
            .collect();
        found.sort_by_key(|a| a.1);
        found
    }

    #[test]
    fn every_turn_shown_offers_the_points_of_the_copies_of_the_curves_there() {
        let turns = Turns::Beside(Motion2::translation(Vec2::new(20.0, 0.0)));
        let anchor = at(25.0, 1.0);
        let curves = [circle(1, Vec3::ZERO, 3.0), line(2, at(-4.0, -4.0), at(4.0, -4.0))];
        let points = snap_points(&curves, &[], Some(anchor), turns, -1..=1).expect("nothing to fail");
        for k in -1..=1 {
            // The same curves moved by k turns, in a sketch that does not go around.
            let shift = Vec3::new(20.0 * f64::from(k), 0.0, 0.0);
            let copies = [
                circle(1, shift, 3.0),
                line(2, at(-4.0, -4.0) + shift, at(4.0, -4.0) + shift),
            ];
            let expected = snap_points(&copies, &[], Some(anchor), Turns::None, 0..=0).expect("nothing to fail");
            assert!(!expected.is_empty());
            assert_eq!(on(&points, k), on(&expected, 0), "turn {k}");
        }
        assert!(on(&points, 2).is_empty());
    }

    #[test]
    fn on_turns_about_a_point_the_quadrants_lie_along_the_axes_of_the_flat() {
        // A quarter turn about (−20, 0), off the origin of the sketch, which lies in the middle of the main turn.
        let center = Vec2::new(-20.0, 0.0);
        let turns = Turns::About {
            motion: Motion2::rotation_about(center, std::f64::consts::FRAC_PI_2),
            center,
            angle: std::f64::consts::FRAC_PI_2,
            middle: 0.0,
        };
        let points = snap_points(&[circle(1, at(10.0, 0.0), 2.0)], &[], None, turns, 0..=1).expect("nothing to fail");
        // The copy one turn on lies about (−20, 30); its quadrants are its outermost points along x and y, not the
        // quadrants of the main turn turned with it. A circle turned by a quarter has its quadrants at the same four
        // places, but each on the other axis, so the test names the axes.
        let copy =
            snap_points(&[circle(1, at(-20.0, 30.0), 2.0)], &[], None, Turns::None, 0..=0).expect("nothing to fail");
        assert_eq!(on(&points, 1), on(&copy, 0));
        let rounded = |x: f64, y: f64| [x, y, 0.0].map(|v| (v / LINEAR_RESOLUTION).round() as i64);
        let on_turn: Vec<(SnapKind, [i64; 3])> = on(&points, 1);
        let axis_at = |x: f64, y: f64| {
            on_turn
                .iter()
                .find(|(_, p)| *p == rounded(x, y))
                .map(|(kind, _)| kind.clone())
        };
        // The quadrant to the right of the copy has the y of its centre: it lies on the horizontal through it.
        assert_eq!(
            axis_at(-18.0, 30.0),
            Some(SnapKind::Quadrant {
                curve: name(Token::Circle, 1),
                axis: SnapAxis::Horizontal,
            })
        );
        assert_eq!(
            axis_at(-20.0, 32.0),
            Some(SnapKind::Quadrant {
                curve: name(Token::Circle, 1),
                axis: SnapAxis::Vertical,
            })
        );
    }

    #[test]
    fn a_crossing_moves_with_its_curves_to_every_turn() {
        let turns = Turns::Beside(Motion2::translation(Vec2::new(20.0, 0.0)));
        let curves = [
            line(1, at(-1.0, 0.0), at(1.0, 0.0)),
            line(2, at(0.0, -1.0), at(0.0, 1.0)),
        ];
        let points = snap_points(&curves, &[], None, turns, -1..=1).expect("lines intersect");
        for k in -1..=1 {
            let crossing: Vec<_> = points.iter().filter(|p| p.turn == k).collect();
            assert_eq!(crossing.len(), 1);
            assert!(
                crossing[0]
                    .position
                    .coincides(at(20.0 * f64::from(k), 0.0), LINEAR_RESOLUTION)
            );
            assert!(matches!(crossing[0].kind, SnapKind::Intersection { turn: 0, .. }));
        }
    }

    #[test]
    fn without_turns_only_the_main_turn_offers_points() {
        let points =
            snap_points(&[circle(1, Vec3::ZERO, 3.0)], &[], None, Turns::None, 0..=0).expect("nothing to fail");
        assert!(points.iter().all(|p| p.turn == 0));
        assert_eq!(points.len(), 4);
    }
}
