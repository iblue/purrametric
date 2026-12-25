//! Shapes: what one gesture of a drawing tool creates at once, from the points it was given and the positions of its
//! last clicks: an arc through three points, an arc around a centre, an arc leaving along a tangent, a straight slot, a
//! rectangle, a regular polygon, a circle, an ellipse, a conic, a text.
//!
//! The construction belongs to the sketch and not to the tool: the sketch decides by its tolerances whether the clicks
//! determine a shape ([`SketchError::NoShape`] if not), and the preview of a batch and the batch itself are one
//! computation. What a click snapped to stays with the tool: it gives existing or new points as references and adds the
//! relations a snap implied as constraints of the same batch.
//!
//! New points are created at constructed positions, which decide the direction of a shape (e.g. the side of an arc);
//! the solve only keeps them.
//!
//! Every shape is constructed in a plane: that of the sketch, and in a spatial sketch the one its clicks lie in
//! ([`Sketch::plane_of_shape`]). There only the arcs have one; the others are measured along the axes of a planar
//! sketch or have no entity in space.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::Frame;
use pm_naming::Name;
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, sin_cos};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{ArcEntity, CircleEntity, ConicEntity, EllipseEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};
use crate::text::{TextContent, TextEntity};

/// Names a [`Shape::ArcThrough`] or a [`Shape::TangentArc`] creates: the arc, its centre and the point in its middle.
const ARC_THROUGH_NAMES: usize = 3;

/// Names a [`Shape::CenterArc`] creates at least: the arc and the point in its middle; a new end is one more.
const CENTER_ARC_NAMES: usize = 2;

/// Names a [`Shape::Slot`] creates: its two lines and two arcs, the four ends of the lines, the two points in the middle
/// of the arcs, four `Tangent` and one `EqualRadius`.
const SLOT_NAMES: usize = 15;

/// Names a [`Shape::Rectangle`] creates: its four sides, the two corners not given and a constraint per side.
const RECTANGLE_NAMES: usize = 10;

/// Names a [`Shape::CenterRectangle`] creates: those of a rectangle, its two diagonals, the corner opposite to the given
/// one and the `Midpoint` of the centre.
const CENTER_RECTANGLE_NAMES: usize = 14;

/// Names a [`Shape::Ellipse`] creates: the ellipse and the end of its second semi-axis.
const ELLIPSE_NAMES: usize = 2;

/// The fewest sides of a [`Shape::Polygon`]: those of a triangle.
pub const MIN_POLYGON_SIDES: u32 = 3;

/// The most sides of a [`Shape::Polygon`]: far more than a polygon is drawn with where its sides matter, beyond it a
/// circle is meant; few enough that the preview of a polygon is solved at every move of the pointer.
pub const MAX_POLYGON_SIDES: u32 = 100;

/// Names a [`Shape::Text`] creates: the text and the point above its start.
const TEXT_NAMES: usize = 2;

/// What one gesture draws, on references `R` to points of the sketch and with the content `T` of a text. Positions are
/// in the sketch's coordinates; in a planar sketch their z is discarded. Every shape creates names in this order: its
/// entities, then its new points, then its constraints, then the legs of a conic that were not there yet.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape<R, T = Arc<TextContent>> {
    /// The circular arc from `start` to `end` that runs through the position `through`, with a new centre and a new
    /// point in its middle.
    ArcThrough {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// A position on the arc, which sets its bulge.
        through: Vec3,
    },
    /// The circular arc around `center` from `start` in the given direction up to the direction of `towards`, with a
    /// new point in its middle. In a spatial sketch it lies in the plane through `center` and `start` that is turned
    /// least from the one across `normal`.
    CenterArc {
        /// Centre point.
        center: R,
        /// Start point; the radius is its distance from the centre.
        start: R,
        /// A position in the direction of the end, seen from the centre.
        towards: Vec3,
        /// The end point, which the solve pulls onto the circle; if empty, a new point on the circle.
        end: Option<R>,
        /// Whether the arc runs counterclockwise from `start`, else clockwise, seen from where `normal` points to.
        counterclockwise: bool,
        /// The direction across the plane the arc is drawn in, of any length but 0. A planar sketch has its own plane
        /// and does not ask.
        normal: Vec3,
    },
    /// The circular arc from `start` to `end` that leaves `start` in the direction `tangent`, with a new centre and a new
    /// point in its middle. Fills a gap: the arc a user continues from a curve. What it is tangent to is a relation the
    /// tool adds, as for every snap; `tangent` only decides where the arc lies, as the positions of the other shapes do.
    TangentArc {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// The direction the arc leaves its start in; its length does not matter.
        tangent: Vec3,
    },
    /// A straight slot around the centres of its ends: two lines and two half circles on four new points, the lines
    /// `Tangent` to both arcs (which makes them parallel) and the arcs `EqualRadius`. In order around the slot: the line
    /// left of the axis from `first` to `second`, the arc around `second`, the other line, the arc around `first`.
    Slot {
        /// The centre of the arc at the start of the axis.
        first: R,
        /// The centre of the arc at the end of the axis.
        second: R,
        /// A position whose distance from the axis is the radius.
        width: Vec3,
    },
    /// A rectangle along the axes from two opposite corners: four lines in order around it from `first` along x, those
    /// along x with `HorizontalLine`, those along y with `VerticalLine`, on the two corners and two new ones.
    Rectangle {
        /// A corner.
        first: R,
        /// The corner opposite to it.
        opposite: R,
    },
    /// A rectangle along the axes from its centre and a corner: the [`Shape::Rectangle`] from a new corner opposite to
    /// `corner` to `corner`, then its two diagonals, always as construction geometry, with the centre as `Midpoint` of
    /// the first. The second diagonal runs through the centre because the diagonals of a rectangle halve each other; a
    /// `Midpoint` on it too would be redundant.
    CenterRectangle {
        /// Centre point.
        center: R,
        /// A corner.
        corner: R,
    },
    /// A regular polygon around `center` with a corner at `corner`: its sides in counterclockwise order from that
    /// corner, then the circle through its corners, always as construction geometry, on the other corners in the same
    /// order. Every corner lies on the circle by `PointOnCurve` and every side after the first is `EqualLength` with
    /// the one before it, which leaves the polygon its centre, its radius and its angle.
    Polygon {
        /// Centre point.
        center: R,
        /// A corner.
        corner: R,
        /// The number of sides, from [`MIN_POLYGON_SIDES`] to [`MAX_POLYGON_SIDES`].
        sides: u32,
    },
    /// A text that stands upright from `origin` on: its top is a new point above `origin` by `height`, which nothing
    /// holds there, so that the text can be turned and scaled by it.
    Text {
        /// The start of the baseline of the first line.
        origin: R,
        /// The height of the text.
        height: f64,
        /// What the text shows.
        content: T,
    },
    /// A circle around `center` through the position `on`.
    Circle {
        /// Centre point.
        center: R,
        /// A position on the circle, which sets its radius.
        on: Vec3,
    },
    /// An ellipse around `center` with a semi-axis to `major`, its second semi-axis ending in a new point across the
    /// first, on the side of `width` and as far from the centre as `width` lies from the line of the first. Which of
    /// the two is the longer one does not matter.
    Ellipse {
        /// Centre point.
        center: R,
        /// The end of one semi-axis.
        major: R,
        /// A position whose distance from the line of that semi-axis is the length of the other.
        width: Vec3,
    },
    /// The conic from `start` to `end` whose tangents there meet in `apex`, with its shoulder at a new point: the foot
    /// of the position `shoulder` on the way from the middle of the chord to the apex, which sets how full the conic
    /// is. It gets a leg from each end to the apex, always as construction geometry, where no construction line joins
    /// them yet.
    Conic {
        /// Start point.
        start: R,
        /// End point.
        end: R,
        /// Where the end tangents meet.
        apex: R,
        /// A position beside the shoulder.
        shoulder: Vec3,
    },
}

impl<R, T> Shape<R, T> {
    /// How many names the shape creates; none for a conic, which takes the legs that are there.
    ///
    /// # Cost
    /// O(1).
    pub fn created(&self) -> Option<usize> {
        Some(match self {
            Shape::ArcThrough { .. } | Shape::TangentArc { .. } => ARC_THROUGH_NAMES,
            Shape::CenterArc { end: Some(_), .. } => CENTER_ARC_NAMES,
            Shape::CenterArc { end: None, .. } => CENTER_ARC_NAMES + 1,
            Shape::Slot { .. } => SLOT_NAMES,
            Shape::Rectangle { .. } => RECTANGLE_NAMES,
            Shape::CenterRectangle { .. } => CENTER_RECTANGLE_NAMES,
            // The sides and the circle, the corners but the given one, a constraint per corner and per side but one.
            Shape::Polygon { sides, .. } => {
                let sides = *sides as usize;
                let others = sides.saturating_sub(1);
                [sides, 1, others, sides, others]
                    .into_iter()
                    .fold(0, usize::saturating_add)
            }
            Shape::Text { .. } => TEXT_NAMES,
            Shape::Circle { .. } => 1,
            Shape::Ellipse { .. } => ELLIPSE_NAMES,
            Shape::Conic { .. } => return None,
        })
    }

    /// The same shape with every point reference translated by `f`, or the first error of `f`.
    pub fn try_map<Q, X>(&self, mut f: impl FnMut(&R) -> Result<Q, X>) -> Result<Shape<Q, T>, X>
    where
        T: Clone,
    {
        Ok(match self {
            Shape::ArcThrough { start, end, through } => Shape::ArcThrough {
                start: f(start)?,
                end: f(end)?,
                through: *through,
            },
            Shape::TangentArc { start, end, tangent } => Shape::TangentArc {
                start: f(start)?,
                end: f(end)?,
                tangent: *tangent,
            },
            Shape::CenterArc {
                center,
                start,
                towards,
                end,
                counterclockwise,
                normal,
            } => Shape::CenterArc {
                center: f(center)?,
                start: f(start)?,
                towards: *towards,
                end: end.as_ref().map(&mut f).transpose()?,
                counterclockwise: *counterclockwise,
                normal: *normal,
            },
            Shape::Slot { first, second, width } => Shape::Slot {
                first: f(first)?,
                second: f(second)?,
                width: *width,
            },
            Shape::Rectangle { first, opposite } => Shape::Rectangle {
                first: f(first)?,
                opposite: f(opposite)?,
            },
            Shape::CenterRectangle { center, corner } => Shape::CenterRectangle {
                center: f(center)?,
                corner: f(corner)?,
            },
            Shape::Polygon { center, corner, sides } => Shape::Polygon {
                center: f(center)?,
                corner: f(corner)?,
                sides: *sides,
            },
            Shape::Text {
                origin,
                height,
                content,
            } => Shape::Text {
                origin: f(origin)?,
                height: *height,
                content: content.clone(),
            },
            Shape::Circle { center, on } => Shape::Circle {
                center: f(center)?,
                on: *on,
            },
            Shape::Ellipse { center, major, width } => Shape::Ellipse {
                center: f(center)?,
                major: f(major)?,
                width: *width,
            },
            Shape::Conic {
                start,
                end,
                apex,
                shoulder,
            } => Shape::Conic {
                start: f(start)?,
                end: f(end)?,
                apex: f(apex)?,
                shoulder: *shoulder,
            },
        })
    }
}

/// The unit direction from `from` to `to` and their distance.
///
/// # Errors
/// [`SketchError::NoShape`] if they coincide within the linear resolution.
fn span(from: Vec2, to: Vec2) -> Result<(Vec2, f64), SketchError> {
    let distance = (to - from).length();
    match classify(distance, LINEAR_RESOLUTION) {
        Comparison::Within => Err(SketchError::NoShape),
        Comparison::Less | Comparison::Greater => (to - from)
            .normalized()
            .map(|direction| (direction, distance))
            .ok_or(SketchError::NoShape),
    }
}

/// The unit normal of the line from `start` to `end` to the side of `point`, and the distance of `point` from the line.
///
/// # Errors
/// [`SketchError::NoShape`] if `start` and `end` coincide or `point` lies on their line, each within the linear
/// resolution.
fn beside_line(start: Vec2, end: Vec2, point: Vec2) -> Result<(Vec2, f64), SketchError> {
    let (axis, size) = span(start, end)?;
    let cross = (end - start).cross(point - start);
    let side = match classify(cross, LINEAR_RESOLUTION * size) {
        Comparison::Within => return Err(SketchError::NoShape),
        Comparison::Less => -axis.perpendicular(),
        Comparison::Greater => axis.perpendicular(),
    };
    Ok((side, cross.abs() / size))
}

/// The objects of a shape as they are added to a working copy of the sketch, kept apart for the order of the names.
struct ShapeBuilder<'a> {
    sketch: &'a mut Sketch,
    /// The plane the shape is constructed in, with its coordinates.
    plane: Frame,
    construction: bool,
    entities: Vec<Name>,
    points: Vec<Name>,
    constraints: Vec<Name>,
    legs: Vec<Name>,
}

impl ShapeBuilder<'_> {
    /// Where a point lies in the plane of the shape.
    fn at(&self, point: SketchPointId) -> Vec2 {
        self.flat(self.sketch.point(point).position)
    }

    /// Where a position lies in the plane of the shape.
    fn flat(&self, position: Vec3) -> Vec2 {
        self.plane.local(position).xy()
    }

    /// A new point at a position of the plane.
    fn point(&mut self, at: Vec2) -> SketchPointId {
        let (point, name) = self.sketch.insert_point(self.plane.global(at.with_z(0.0)));
        self.points.push(name);
        point
    }

    /// A new entity.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] if the entity is degenerate.
    fn entity(&mut self, geometry: EntityGeometry<SketchPointId>, construction: bool) -> Result<EntityId, SketchError> {
        let name = self.sketch.new_entity_name(geometry.token());
        self.entities.push(name.clone());
        self.sketch.insert_checked_entity(name, geometry, construction)
    }

    /// A new line, construction geometry if `construction`.
    fn line(&mut self, start: SketchPointId, end: SketchPointId, construction: bool) -> Result<EntityId, SketchError> {
        self.entity(EntityGeometry::Line(LineEntity { start, end }), construction)
    }

    /// A new arc of the shape.
    fn arc(&mut self, geometry: ArcEntity<SketchPointId>) -> Result<EntityId, SketchError> {
        self.entity(EntityGeometry::Arc(geometry), self.construction)
    }

    /// A new geometric constraint, which holds by construction.
    fn constrain(&mut self, constraint: G<SketchPointId, EntityId>) {
        let (_, name) = self.sketch.insert_constraint(Constraint::Geometric(constraint));
        self.constraints.push(name);
    }

    /// See [`Shape::ArcThrough`].
    fn arc_through(&mut self, start: SketchPointId, end: SketchPointId, through: Vec2) -> Result<(), SketchError> {
        let (a, b) = (self.at(start), self.at(end));
        let (bulge, _) = beside_line(a, b, through)?;
        let at = Vec2::circumcentre(a, b, through).ok_or(SketchError::NoShape)?;
        let center = self.point(at);
        // The middle lies on the bisector of the chord, on the side of the third point, also beyond a half circle.
        let mid = self.point(at + bulge * (a - at).length());
        let geometry = ArcEntity {
            center,
            start,
            mid,
            end,
        };
        self.arc(geometry).map(drop)
    }

    /// See [`Shape::TangentArc`]. The circle touching the tangent at the start through the end has its centre on the
    /// normal at the start, equally far from both: r = |c|² / (2 c · n) for the chord c and the unit normal n.
    fn tangent_arc(&mut self, start: SketchPointId, end: SketchPointId, tangent: Vec2) -> Result<(), SketchError> {
        let (from, to) = (self.at(start), self.at(end));
        let (leaving, _) = span(Vec2::ZERO, tangent)?;
        let (chord, length) = span(from, to)?;
        let left = leaving.perpendicular();
        let height = (to - from).dot(left);
        // An end on the tangent itself has no circle: its height says how far it lies off a straight line.
        let counterclockwise = match classify(height, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => return Err(SketchError::NoShape),
        };
        let signed_radius = length * length / (2.0 * height);
        let at = from + left * signed_radius;
        let center = self.point(at);
        // An arc running counterclockwise lies right of its chord, whichever part of a turn it covers.
        let side = chord.perpendicular();
        let radius = (from - at).length();
        let mid = self.point(at + if counterclockwise { -side } else { side } * radius);
        let geometry = ArcEntity {
            center,
            start,
            mid,
            end,
        };
        self.arc(geometry).map(drop)
    }

    /// See [`Shape::CenterArc`].
    fn center_arc(
        &mut self,
        center: SketchPointId,
        start: SketchPointId,
        towards: Vec2,
        end: Option<SketchPointId>,
        counterclockwise: bool,
    ) -> Result<(), SketchError> {
        let (at, from) = (self.at(center), self.at(start));
        let (_, radius) = span(at, from)?;
        let (direction, _) = span(at, towards)?;
        let to = at + direction * radius;
        // An arc running counterclockwise lies right of its chord, whichever part of a turn it covers.
        let (chord, _) = span(from, to)?;
        let left = chord.perpendicular();
        let mid = self.point(at + if counterclockwise { -left } else { left } * radius);
        let end = match end {
            Some(end) => end,
            None => self.point(to),
        };
        let geometry = ArcEntity {
            center,
            start,
            mid,
            end,
        };
        self.arc(geometry).map(drop)
    }

    /// See [`Shape::Slot`].
    fn slot(&mut self, first: SketchPointId, second: SketchPointId, width: Vec2) -> Result<(), SketchError> {
        let (from, to) = (self.at(first), self.at(second));
        let (_, radius) = beside_line(from, to, width)?;
        let (axis, _) = span(from, to)?;
        let across = axis.perpendicular() * radius;
        let along = axis * radius;
        let [a, b, c, d] = [from + across, to + across, to - across, from - across].map(|at| self.point(at));
        let (second_mid, first_mid) = (self.point(to + along), self.point(from - along));
        let left = self.line(a, b, self.construction)?;
        let second_arc = self.arc(ArcEntity {
            center: second,
            start: b,
            mid: second_mid,
            end: c,
        })?;
        let right = self.line(c, d, self.construction)?;
        let first_arc = self.arc(ArcEntity {
            center: first,
            start: d,
            mid: first_mid,
            end: a,
        })?;
        let tangent = [
            (left, second_arc),
            (second_arc, right),
            (right, first_arc),
            (first_arc, left),
        ];
        for (curve_a, curve_b) in tangent {
            self.constrain(G::Tangent { curve_a, curve_b });
        }
        self.constrain(G::EqualRadius {
            a: first_arc,
            b: second_arc,
        });
        Ok(())
    }

    /// See [`Shape::Rectangle`]; returns the new corners, the one along x from `first` and the one along y from it.
    fn rectangle(
        &mut self,
        first: SketchPointId,
        opposite: SketchPointId,
    ) -> Result<(SketchPointId, SketchPointId), SketchError> {
        let (a, c) = (self.at(first), self.at(opposite));
        let (along_x, along_y) = (Vec2::new(c.x, a.y), Vec2::new(a.x, c.y));
        span(a, along_x)?;
        span(a, along_y)?;
        let (b, d) = (self.point(along_x), self.point(along_y));
        let sides = [
            (first, b, true),
            (b, opposite, false),
            (opposite, d, true),
            (d, first, false),
        ];
        for (start, end, horizontal) in sides {
            let line = self.line(start, end, self.construction)?;
            self.constrain(if horizontal {
                G::HorizontalLine { line }
            } else {
                G::VerticalLine { line }
            });
        }
        Ok((b, d))
    }

    /// See [`Shape::CenterRectangle`].
    fn center_rectangle(&mut self, center: SketchPointId, corner: SketchPointId) -> Result<(), SketchError> {
        let first = self.point(self.at(center) * 2.0 - self.at(corner));
        let (b, d) = self.rectangle(first, corner)?;
        let line = self.line(first, corner, true)?;
        self.line(b, d, true)?;
        self.constrain(G::Midpoint {
            point: center,
            curve: line,
        });
        Ok(())
    }

    /// See [`Shape::Polygon`].
    fn polygon(&mut self, center: SketchPointId, corner: SketchPointId, sides: u32) -> Result<(), SketchError> {
        if !(MIN_POLYGON_SIDES..=MAX_POLYGON_SIDES).contains(&sides) {
            return Err(SketchError::PolygonSides { sides });
        }
        let at = self.at(center);
        let arm = self.at(corner) - at;
        let (_, radius) = span(Vec2::ZERO, arm)?;
        let mut corners = vec![corner];
        for k in 1..sides {
            let (sin, cos) = sin_cos(TAU * f64::from(k) / f64::from(sides));
            corners.push(self.point(at + arm * cos + arm.perpendicular() * sin));
        }
        let mut lines = Vec::with_capacity(corners.len());
        for (k, &start) in corners.iter().enumerate() {
            let end = corners[(k + 1) % corners.len()];
            span(self.at(start), self.at(end))?;
            lines.push(self.line(start, end, self.construction)?);
        }
        let circle = self.entity(EntityGeometry::Circle(CircleEntity { center, radius }), true)?;
        for point in corners {
            self.constrain(G::PointOnCurve { point, curve: circle });
        }
        for pair in lines.windows(2) {
            self.constrain(G::EqualLength {
                line_a: pair[0],
                line_b: pair[1],
            });
        }
        Ok(())
    }

    /// See [`Shape::Text`].
    fn text(&mut self, origin: SketchPointId, height: f64, content: Arc<TextContent>) -> Result<(), SketchError> {
        match classify(height, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return Err(SketchError::NoShape),
            Comparison::Greater => {}
        }
        let top = self.point(self.at(origin) + Vec2::Y * height);
        let geometry = EntityGeometry::Text(TextEntity { origin, top, content });
        self.entity(geometry, self.construction).map(drop)
    }

    /// See [`Shape::Circle`].
    fn circle(&mut self, center: SketchPointId, on: Vec2) -> Result<(), SketchError> {
        let (_, radius) = span(self.at(center), on)?;
        self.entity(
            EntityGeometry::Circle(CircleEntity { center, radius }),
            self.construction,
        )
        .map(drop)
    }

    /// See [`Shape::Ellipse`].
    fn ellipse(&mut self, center: SketchPointId, major: SketchPointId, width: Vec2) -> Result<(), SketchError> {
        let at = self.at(center);
        let (side, length) = beside_line(at, self.at(major), width)?;
        let minor = self.point(at + side * length);
        let geometry = EntityGeometry::Ellipse(EllipseEntity { center, major, minor });
        self.entity(geometry, self.construction).map(drop)
    }

    /// See [`Shape::Conic`].
    fn conic(
        &mut self,
        start: SketchPointId,
        end: SketchPointId,
        apex: SketchPointId,
        shoulder: Vec2,
    ) -> Result<(), SketchError> {
        beside_line(self.at(start), self.at(end), self.at(apex))?;
        let at = |p: SketchPointId| self.at(p).with_z(0.0);
        let aimed = ConicEntity {
            start: at(start),
            end: at(end),
            apex: at(apex),
            shoulder: shoulder.with_z(0.0),
        };
        if !aimed.has_shoulder_between() {
            return Err(SketchError::NoShape);
        }
        let shoulder = self.point(aimed.at_fullness(aimed.fullness()).xy());
        let geometry = EntityGeometry::Conic(ConicEntity {
            start,
            end,
            apex,
            shoulder,
        });
        let conic = self.entity(geometry, self.construction)?;
        self.legs = self.sketch.add_legs(conic);
        Ok(())
    }
}

impl Sketch {
    /// Adds a shape in one solve and returns the names it created: its entities, then its new points, then its
    /// constraints (see [`Shape`]).
    ///
    /// # Errors
    /// [`SketchError::NoShape`] if the clicks determine no shape: positions that must differ coincide, or a third
    /// position lies on the line through two, within the linear resolution, the shoulder of a conic does not lie
    /// between its chord and its apex, or a text has no height above it. [`SketchError::PolygonSides`] for a polygon of
    /// too few or too many sides. [`SketchError::PlanarOnly`] for a shape a spatial sketch does not have.
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no
    /// point; those of the solve.
    ///
    /// # Cost
    /// See [`Sketch::edit`].
    pub fn add_shape(&self, shape: Shape<SketchRef>, construction: bool) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, mut created) = self.edit(&[SketchEdit::AddShape { shape, construction }])?;
        Ok((sketch, created.remove(0)))
    }

    /// The plane a shape is constructed in, the points of its clicks in it: that of the planar sketch; in a spatial one
    /// the plane through the ends and the third position of an arc, through its ends along its tangent, or through its
    /// centre and its start as [`Shape::CenterArc`] says.
    ///
    /// # Errors
    /// [`SketchError::NoShape`] where the clicks of an arc in space lie on one straight line, or the start of one
    /// around a centre lies along `normal` from it, so that they give no plane. [`SketchError::PlanarOnly`] for every
    /// other shape in a spatial sketch.
    ///
    /// # Cost
    /// O(1).
    fn plane_of_shape(&self, shape: &Shape<SketchPointId>) -> Result<Frame, SketchError> {
        if self.space() == SketchSpace::Planar {
            return Ok(Frame::WORLD);
        }
        let at = |point: SketchPointId| self.point(point).position;
        // The plane through `from` in the direction `x`, across `normal` as far as that is across `x`.
        let across = |from: Vec3, x: Vec3, normal: Vec3| {
            let along = x.normalized().ok_or(SketchError::NoShape)?;
            let upright = normal.perpendicular_to(along);
            match classify(upright.length(), ANGULAR_RESOLUTION * normal.length()) {
                Comparison::Greater => Frame::new(from, upright, along).ok_or(SketchError::NoShape),
                Comparison::Less | Comparison::Within => Err(SketchError::NoShape),
            }
        };
        match *shape {
            Shape::ArcThrough { start, end, through } => {
                let (from, chord) = (at(start), at(end) - at(start));
                across(from, chord, chord.cross(through - from))
            }
            Shape::TangentArc { start, end, tangent } => {
                let (from, chord) = (at(start), at(end) - at(start));
                across(from, tangent, tangent.cross(chord))
            }
            Shape::CenterArc {
                center, start, normal, ..
            } => across(at(center), at(start) - at(center), normal),
            Shape::Slot { .. }
            | Shape::Rectangle { .. }
            | Shape::CenterRectangle { .. }
            | Shape::Polygon { .. }
            | Shape::Text { .. }
            | Shape::Circle { .. }
            | Shape::Ellipse { .. }
            | Shape::Conic { .. } => Err(SketchError::PlanarOnly(None)),
        }
    }

    /// Adds a shape to this working copy and returns the names it created.
    ///
    /// # Errors
    /// [`SketchError::NoShape`], [`SketchError::PolygonSides`], [`SketchError::PlanarOnly`] and
    /// [`SketchError::Degenerate`] (see [`Sketch::add_shape`]).
    pub(crate) fn insert_shape(
        &mut self,
        shape: &Shape<SketchPointId>,
        construction: bool,
    ) -> Result<Vec<Name>, SketchError> {
        let plane = self.plane_of_shape(shape)?;
        let mut builder = ShapeBuilder {
            sketch: self,
            plane,
            construction,
            entities: Vec::new(),
            points: Vec::new(),
            constraints: Vec::new(),
            legs: Vec::new(),
        };
        match shape.clone() {
            Shape::ArcThrough { start, end, through } => builder.arc_through(start, end, builder.flat(through))?,
            Shape::TangentArc { start, end, tangent } => {
                builder.tangent_arc(start, end, plane.local_vector(tangent).xy())?;
            }
            Shape::CenterArc {
                center,
                start,
                towards,
                end,
                counterclockwise,
                normal: _,
            } => builder.center_arc(center, start, builder.flat(towards), end, counterclockwise)?,
            Shape::Slot { first, second, width } => builder.slot(first, second, width.xy())?,
            Shape::Rectangle { first, opposite } => builder.rectangle(first, opposite).map(drop)?,
            Shape::CenterRectangle { center, corner } => builder.center_rectangle(center, corner)?,
            Shape::Polygon { center, corner, sides } => builder.polygon(center, corner, sides)?,
            Shape::Text {
                origin,
                height,
                content,
            } => builder.text(origin, height, content)?,
            Shape::Circle { center, on } => builder.circle(center, on.xy())?,
            Shape::Ellipse { center, major, width } => builder.ellipse(center, major, width.xy())?,
            Shape::Conic {
                start,
                end,
                apex,
                shoulder,
            } => builder.conic(start, end, apex, shoulder.xy())?,
        }
        let mut names = builder.entities;
        names.extend(builder.points);
        names.extend(builder.constraints);
        names.extend(builder.legs);
        Ok(names)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};

    use pm_geometry::CurveEval;
    use pm_naming::Name;
    use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

    use super::Shape;
    use crate::constraint::{Constraint, GeometricConstraint as G};
    use crate::edit::SketchRef;
    use crate::entity::{ArcEntity, EntityGeometry, LineEntity};
    use crate::error::SketchError;
    use crate::id::EntityId;
    use crate::sketch::Sketch;
    use crate::test_support::{empty, named};

    /// Agreement of constructed positions: rounding of a few operations.
    const CLOSE: f64 = 1e-9;

    /// Agreement of positions after a solve.
    const SOLVED: f64 = 1e-7;

    fn at(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    /// A sketch with points at these positions, and references to them.
    fn with_points(positions: &[(f64, f64)]) -> (Sketch, Vec<SketchRef>) {
        let mut sketch = empty();
        let mut references = Vec::new();
        for &(x, y) in positions {
            let (next, name) = sketch.add_point(at(x, y)).expect("a free point");
            sketch = next;
            references.push(named(&name));
        }
        (sketch, references)
    }

    /// The position of the point `index` of the names.
    fn position(sketch: &Sketch, names: &[Name], index: usize) -> Vec2 {
        let id = sketch.point_id(&names[index]).expect("a point");
        sketch.point(id).position.xy()
    }

    /// The geometry of the entity `index` of the names.
    fn geometry(sketch: &Sketch, names: &[Name], index: usize) -> EntityGeometry<crate::id::SketchPointId> {
        sketch.entity(entity(sketch, names, index)).geometry.clone()
    }

    fn entity(sketch: &Sketch, names: &[Name], index: usize) -> EntityId {
        sketch.entity_id(&names[index]).expect("an entity")
    }

    fn assert_near(actual: Vec2, x: f64, y: f64) {
        assert!(
            (actual - Vec2::new(x, y)).length() < SOLVED,
            "{actual:?} is not at ({x}, {y})"
        );
    }

    /// The arc between two points through a third position.
    fn arc_through(start: (f64, f64), end: (f64, f64), through: Vec3) -> (Sketch, Vec<Name>) {
        let (sketch, points) = with_points(&[start, end]);
        let shape = Shape::ArcThrough {
            start: points[0].clone(),
            end: points[1].clone(),
            through,
        };
        sketch.add_shape(shape, false).expect("an arc")
    }

    fn tangent_arc(end: (f64, f64), tangent: Vec3) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, points) = with_points(&[(0.0, 0.0), end]);
        let shape = Shape::TangentArc {
            start: points[0].clone(),
            end: points[1].clone(),
            tangent,
        };
        sketch.add_shape(shape, false)
    }

    /// The signed sweep of an arc: positive counterclockwise, from its curve at the start and at its middle.
    fn sweep_of(sketch: &Sketch, names: &[Name]) -> f64 {
        let id = entity(sketch, names, 0);
        let curve = sketch.entity_curve(id).expect("valid").expect("a curve");
        let EntityGeometry::Arc(arc) = &sketch.entity(id).geometry else {
            panic!("an arc");
        };
        let center = sketch.point(arc.center).position.xy();
        let start = curve.curve.eval(curve.t0).xy() - center;
        let mid = sketch.point(arc.mid).position.xy() - center;
        let sweep = curve.t1 - curve.t0;
        if start.cross(mid) > 0.0 { sweep } else { -sweep }
    }

    #[test]
    fn an_arc_through_three_points_has_their_circle() {
        let (sketch, names) = arc_through((1.0, 0.0), (-1.0, 0.0), at(0.0, 1.0));
        assert_near(position(&sketch, &names, 1), 0.0, 0.0);
        assert_near(position(&sketch, &names, 2), 0.0, 1.0);
        let (sketch, names) = arc_through((12.0, 5.0), (2.0, 5.0), at(7.0, 10.0));
        assert_near(position(&sketch, &names, 1), 7.0, 5.0);
        assert_near(position(&sketch, &names, 2), 7.0, 10.0);
    }

    #[test]
    fn an_arc_through_three_points_runs_the_way_through_the_third() {
        let up = arc_through((1.0, 0.0), (-1.0, 0.0), at(0.0, 1.0));
        assert!((sweep_of(&up.0, &up.1) - PI).abs() < SOLVED);
        let down = arc_through((1.0, 0.0), (-1.0, 0.0), at(0.0, -1.0));
        assert!((sweep_of(&down.0, &down.1) + PI).abs() < SOLVED);
        let long = arc_through((1.0, 0.0), (0.0, 1.0), at(0.0, -1.0));
        assert!((sweep_of(&long.0, &long.1) + 1.5 * PI).abs() < SOLVED);
        assert_near(position(&long.0, &long.1, 2), -FRAC_1_SQRT_2, -FRAC_1_SQRT_2);
    }

    #[test]
    fn an_arc_through_three_points_equals_the_arc_built_entity_by_entity() {
        let (sketch, names) = arc_through((10.0, 0.0), (-10.0, 0.0), at(3.0, 5.0));
        let center = position(&sketch, &names, 1).with_z(0.0);
        let mid = position(&sketch, &names, 2).with_z(0.0);
        let (general, points) = with_points(&[(10.0, 0.0), (-10.0, 0.0)]);
        let (general, center) = general.add_point(center).expect("a free point");
        let (general, mid) = general.add_point(mid).expect("a free point");
        let [start, end] = [points[0].clone(), points[1].clone()].map(|p| match p {
            SketchRef::Name(name) => name,
            SketchRef::Created { .. } | SketchRef::OnTurn { .. } => panic!("a name"),
        });
        let (general, arc) = general
            .add_entity(
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end,
                }),
                false,
            )
            .expect("an arc");
        let shape = sketch
            .entity_curve(entity(&sketch, &names, 0))
            .expect("valid")
            .expect("a curve");
        let built = general
            .entity_curve(general.entity_id(&arc).expect("an entity"))
            .expect("valid")
            .expect("a curve");
        assert!((shape.t0 - built.t0).abs() < CLOSE && (shape.t1 - built.t1).abs() < CLOSE);
        for t in [shape.t0, (shape.t0 + shape.t1) / 2.0, shape.t1] {
            assert!(shape.curve.eval(t).dist(built.curve.eval(t)) < CLOSE);
        }
    }

    #[test]
    fn three_points_on_a_line_or_coinciding_determine_no_arc() {
        let no_shape = |start, end, through| {
            let (sketch, points) = with_points(&[start, end]);
            let shape = Shape::ArcThrough {
                start: points[0].clone(),
                end: points[1].clone(),
                through,
            };
            sketch.add_shape(shape, false).map(|_| ())
        };
        assert_eq!(
            no_shape((0.0, 0.0), (2.0, 2.0), at(1.0, 1.0)),
            Err(SketchError::NoShape)
        );
        assert_eq!(
            no_shape((0.0, 0.0), (0.0, 0.0), at(1.0, 1.0)),
            Err(SketchError::NoShape)
        );
        // Nearly on the line: within the linear resolution of it, not only exactly.
        let within = LINEAR_RESOLUTION / 2.0;
        assert_eq!(
            no_shape((0.0, 0.0), (10.0, 0.0), at(5.0, within)),
            Err(SketchError::NoShape)
        );
        assert!(no_shape((0.0, 0.0), (10.0, 0.0), at(5.0, 2.0 * LINEAR_RESOLUTION)).is_ok());
    }

    /// The arc around (0, 0) from (10, 0) towards a position.
    fn center_arc(towards: Vec3, counterclockwise: bool) -> (Sketch, Vec<Name>) {
        let (sketch, points) = with_points(&[(0.0, 0.0), (10.0, 0.0)]);
        let shape = Shape::CenterArc {
            center: points[0].clone(),
            start: points[1].clone(),
            towards,
            end: None,
            counterclockwise,
            normal: Vec3::Z,
        };
        sketch.add_shape(shape, false).expect("an arc")
    }

    #[test]
    fn a_tangent_arc_leaves_along_its_tangent_on_the_side_of_its_end() {
        // A quarter to the left of the x axis, and the same to the right: centres on the normal at the start.
        let (left, names) = tangent_arc((5.0, 5.0), at(1.0, 0.0)).expect("an arc");
        assert_near(position(&left, &names, 1), 0.0, 5.0);
        assert!((sweep_of(&left, &names) - FRAC_PI_2).abs() < 1e-9);
        let (right, names) = tangent_arc((5.0, -5.0), at(1.0, 0.0)).expect("an arc");
        assert_near(position(&right, &names, 1), 0.0, -5.0);
        assert!((sweep_of(&right, &names) + FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn a_tangent_arc_to_behind_its_start_runs_beyond_a_half_circle() {
        let (sketch, names) = tangent_arc((-5.0, 5.0), at(1.0, 0.0)).expect("an arc");
        assert_near(position(&sketch, &names, 1), 0.0, 5.0);
        assert!((sweep_of(&sketch, &names) - 3.0 * FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn a_tangent_arc_does_not_depend_on_the_length_of_its_tangent() {
        let (a, names) = tangent_arc((3.0, 7.0), at(1.0, 2.0)).expect("an arc");
        let (b, _) = tangent_arc((3.0, 7.0), at(10.0, 20.0)).expect("an arc");
        for index in 1..3 {
            let (p, q) = (position(&a, &names, index), position(&b, &names, index));
            assert_near(p, q.x, q.y);
        }
    }

    #[test]
    fn a_tangent_arc_is_the_arc_through_its_middle() {
        let (tangent, names) = tangent_arc((5.0, 5.0), at(1.0, 0.0)).expect("an arc");
        let middle = position(&tangent, &names, 2);
        let (through, others) = arc_through((0.0, 0.0), (5.0, 5.0), middle.with_z(0.0));
        for index in 1..3 {
            let q = position(&through, &others, index);
            assert_near(position(&tangent, &names, index), q.x, q.y);
        }
    }

    #[test]
    fn a_tangent_arc_needs_an_end_off_its_tangent_and_off_its_start() {
        for (end, tangent) in [
            ((5.0, 0.0), at(1.0, 0.0)),
            ((-5.0, 0.0), at(1.0, 0.0)),
            ((0.0, 0.0), at(1.0, 0.0)),
            ((5.0, 5.0), at(0.0, 0.0)),
        ] {
            assert_eq!(tangent_arc(end, tangent).err(), Some(SketchError::NoShape));
        }
    }

    #[test]
    fn an_arc_around_a_centre_runs_in_the_given_direction() {
        let (sketch, names) = center_arc(at(0.0, 5.0), true);
        assert_near(position(&sketch, &names, 1), 10.0 * FRAC_1_SQRT_2, 10.0 * FRAC_1_SQRT_2);
        assert_near(position(&sketch, &names, 2), 0.0, 10.0);
        assert!((sweep_of(&sketch, &names) - PI / 2.0).abs() < SOLVED);
        let (sketch, names) = center_arc(at(0.0, 5.0), false);
        assert_near(
            position(&sketch, &names, 1),
            -10.0 * FRAC_1_SQRT_2,
            -10.0 * FRAC_1_SQRT_2,
        );
        assert!((sweep_of(&sketch, &names) + 1.5 * PI).abs() < SOLVED);
    }

    #[test]
    fn an_arc_around_a_centre_ends_on_a_given_point() {
        let (sketch, points) = with_points(&[(0.0, 0.0), (10.0, 0.0), (0.0, 12.0)]);
        let shape = Shape::CenterArc {
            center: points[0].clone(),
            start: points[1].clone(),
            towards: at(0.0, 12.0),
            end: Some(points[2].clone()),
            counterclockwise: true,
            normal: Vec3::Z,
        };
        let (sketch, names) = sketch.add_shape(shape, false).expect("an arc");
        assert_eq!(names.len(), 2);
        let EntityGeometry::Arc(arc) = geometry(&sketch, &names, 0) else {
            panic!("an arc");
        };
        let SketchRef::Name(end) = &points[2] else {
            panic!("a name");
        };
        assert_eq!(arc.end, sketch.point_id(end).expect("a point"));
    }

    #[test]
    fn an_arc_around_a_centre_needs_a_radius_and_an_end_apart_from_its_start() {
        let no_shape = |center: (f64, f64), towards| {
            let (sketch, points) = with_points(&[center, (10.0, 0.0)]);
            let shape = Shape::CenterArc {
                center: points[0].clone(),
                start: points[1].clone(),
                towards,
                end: None,
                counterclockwise: true,
                normal: Vec3::Z,
            };
            sketch.add_shape(shape, false).map(|_| ())
        };
        assert_eq!(no_shape((10.0, 0.0), at(0.0, 5.0)), Err(SketchError::NoShape));
        assert_eq!(no_shape((0.0, 0.0), at(0.0, 0.0)), Err(SketchError::NoShape));
        assert_eq!(no_shape((0.0, 0.0), at(3.0, 0.0)), Err(SketchError::NoShape));
    }

    /// The slot around two centres.
    fn slot(first: (f64, f64), second: (f64, f64), width: Vec3) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, points) = with_points(&[first, second]);
        let shape = Shape::Slot {
            first: points[0].clone(),
            second: points[1].clone(),
            width,
        };
        sketch.add_shape(shape, false)
    }

    #[test]
    fn a_slot_puts_its_sides_at_the_distance_of_the_width_point_tangent_to_its_arcs() {
        let (sketch, names) = slot((0.0, 0.0), (3.0, 4.0), at(-4.0, 3.0)).expect("a slot");
        assert_near(position(&sketch, &names, 4), -4.0, 3.0);
        assert_near(position(&sketch, &names, 5), -1.0, 7.0);
        assert_near(position(&sketch, &names, 6), 7.0, 1.0);
        assert_near(position(&sketch, &names, 7), 4.0, -3.0);
        assert_near(position(&sketch, &names, 8), 6.0, 8.0);
        assert_near(position(&sketch, &names, 9), -3.0, -4.0);
    }

    #[test]
    fn a_slot_measures_its_width_across_the_axis_not_from_a_centre() {
        let (sketch, names) = slot((0.0, 0.0), (10.0, 0.0), at(25.0, -2.0)).expect("a slot");
        assert_near(position(&sketch, &names, 4), 0.0, 2.0);
        assert_near(position(&sketch, &names, 7), 0.0, -2.0);
    }

    /// The ellipse around a centre with a semi-axis to a point.
    fn ellipse(center: (f64, f64), major: (f64, f64), width: Vec3) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, points) = with_points(&[center, major]);
        let shape = Shape::Ellipse {
            center: points[0].clone(),
            major: points[1].clone(),
            width,
        };
        sketch.add_shape(shape, false)
    }

    #[test]
    fn an_ellipse_takes_its_second_semi_axis_across_the_first_from_the_distance_of_the_width_point() {
        // The width point lies 2 left of the axis along (3, 4), and beyond its end: only the distance counts.
        let (sketch, names) =
            ellipse((1.0, 1.0), (4.0, 5.0), at(1.0 + 6.0 - 1.6, 1.0 + 8.0 + 1.2)).expect("an ellipse");
        assert_near(position(&sketch, &names, 1), 1.0 - 1.6, 1.0 + 1.2);
        let EntityGeometry::Ellipse(e) = geometry(&sketch, &names, 0) else {
            panic!("an ellipse");
        };
        assert_eq!(e.minor, sketch.point_id(&names[1]).expect("a point"));
        let curve = sketch
            .entity_curve(entity(&sketch, &names, 0))
            .expect("valid")
            .expect("a curve");
        let pm_geometry::Curve::Ellipse(curve) = &curve.curve else {
            panic!("an ellipse");
        };
        assert!((curve.major() - 5.0).abs() < CLOSE && (curve.minor() - 2.0).abs() < CLOSE);
    }

    #[test]
    fn an_ellipse_may_be_wider_than_long_or_round() {
        // The second semi-axis the longer one, and both equal: a circle as an ellipse.
        for width in [8.0, 5.0] {
            let (sketch, names) = ellipse((0.0, 0.0), (5.0, 0.0), at(0.0, -width)).expect("an ellipse");
            assert_near(position(&sketch, &names, 1), 0.0, -width);
            let curve = sketch
                .entity_curve(entity(&sketch, &names, 0))
                .expect("valid")
                .expect("a curve");
            let pm_geometry::Curve::Ellipse(curve) = &curve.curve else {
                panic!("an ellipse");
            };
            assert!((curve.major() - width).abs() < CLOSE && (curve.minor() - 5.0).abs() < CLOSE);
            assert_eq!(sketch.regions().expect("regions").len(), 1);
        }
    }

    #[test]
    fn an_ellipse_needs_two_semi_axes() {
        // The end of the first semi-axis on the centre; the width point on the line of the first semi-axis.
        assert_eq!(
            ellipse((0.0, 0.0), (0.0, 0.0), at(0.0, 5.0)).err(),
            Some(SketchError::NoShape)
        );
        for width in [at(3.0, 0.0), at(9.0, LINEAR_RESOLUTION / 2.0)] {
            assert_eq!(ellipse((0.0, 0.0), (5.0, 0.0), width).err(), Some(SketchError::NoShape));
        }
    }

    #[test]
    fn a_slot_joins_its_lines_and_arcs_by_tangents_and_equal_radii() {
        let (sketch, names) = slot((0.0, 0.0), (10.0, 0.0), at(3.0, 2.0)).expect("a slot");
        let [left, second_arc, right, first_arc] = [0, 1, 2, 3].map(|i| entity(&sketch, &names, i));
        let constraint = |i: usize| {
            let id = sketch.constraint_id(&names[i]).expect("a constraint");
            sketch.constraint(id).constraint.clone()
        };
        let tangent = |curve_a, curve_b| Constraint::Geometric(G::Tangent { curve_a, curve_b });
        assert_eq!(constraint(10), tangent(left, second_arc));
        assert_eq!(constraint(11), tangent(second_arc, right));
        assert_eq!(constraint(12), tangent(right, first_arc));
        assert_eq!(constraint(13), tangent(first_arc, left));
        assert_eq!(
            constraint(14),
            Constraint::Geometric(G::EqualRadius {
                a: first_arc,
                b: second_arc
            })
        );
    }

    #[test]
    fn a_slot_needs_two_centres_and_a_width() {
        assert_eq!(
            slot((1.0, 1.0), (1.0, 1.0), at(3.0, 3.0)).map(|_| ()),
            Err(SketchError::NoShape)
        );
        assert_eq!(
            slot((0.0, 0.0), (10.0, 0.0), at(4.0, 0.0)).map(|_| ()),
            Err(SketchError::NoShape)
        );
    }

    /// The line among the entities of a shape.
    fn line(sketch: &Sketch, names: &[Name], index: usize) -> LineEntity<crate::id::SketchPointId> {
        match geometry(sketch, names, index) {
            EntityGeometry::Line(line) => line,
            other => panic!("a line, got {other:?}"),
        }
    }

    #[test]
    fn a_rectangle_has_four_sides_with_their_constraints_on_two_new_corners() {
        let (sketch, points) = with_points(&[(0.0, 0.0), (4.0, 3.0)]);
        let shape = Shape::Rectangle {
            first: points[0].clone(),
            opposite: points[1].clone(),
        };
        let (sketch, names) = sketch.add_shape(shape, true).expect("a rectangle");
        assert_near(position(&sketch, &names, 4), 4.0, 0.0);
        assert_near(position(&sketch, &names, 5), 0.0, 3.0);
        for i in 0..4 {
            let id = entity(&sketch, &names, i);
            assert!(sketch.entity(id).construction, "the sides follow the flag");
            let constraint = sketch.constraint_id(&names[6 + i]).expect("a constraint");
            let expected = if i % 2 == 0 {
                G::HorizontalLine { line: id }
            } else {
                G::VerticalLine { line: id }
            };
            assert_eq!(
                sketch.constraint(constraint).constraint,
                Constraint::Geometric(expected)
            );
        }
        assert_eq!(line(&sketch, &names, 0).end, line(&sketch, &names, 1).start);
        assert_eq!(line(&sketch, &names, 3).end, line(&sketch, &names, 0).start);
    }

    #[test]
    fn a_rectangle_needs_corners_apart_along_both_axes() {
        let no_shape = |opposite| {
            let (sketch, points) = with_points(&[(0.0, 0.0), opposite]);
            let shape = Shape::Rectangle {
                first: points[0].clone(),
                opposite: points[1].clone(),
            };
            sketch.add_shape(shape, false).map(|_| ())
        };
        assert_eq!(no_shape((4.0, 0.0)), Err(SketchError::NoShape));
        assert_eq!(no_shape((0.0, 3.0)), Err(SketchError::NoShape));
    }

    #[test]
    fn a_centred_rectangle_is_the_rectangle_through_the_corner_and_its_opposite() {
        let (sketch, points) = with_points(&[(1.0, 1.0), (5.0, 4.0)]);
        let shape = Shape::CenterRectangle {
            center: points[0].clone(),
            corner: points[1].clone(),
        };
        let (centred, names) = sketch.add_shape(shape, false).expect("a rectangle");
        assert_near(position(&centred, &names, 6), -3.0, -2.0);
        assert_near(position(&centred, &names, 7), 5.0, -2.0);
        assert_near(position(&centred, &names, 8), -3.0, 4.0);
    }

    #[test]
    fn a_centred_rectangle_has_its_diagonals_as_construction_and_its_centre_as_a_midpoint() {
        let (sketch, points) = with_points(&[(0.0, 0.0), (4.0, 3.0)]);
        let shape = Shape::CenterRectangle {
            center: points[0].clone(),
            corner: points[1].clone(),
        };
        let (sketch, names) = sketch.add_shape(shape, false).expect("a rectangle");
        let flags = [0, 1, 2, 3, 4, 5].map(|i| sketch.entity(entity(&sketch, &names, i)).construction);
        assert_eq!(flags, [false, false, false, false, true, true]);
        let last = sketch.constraint_id(&names[13]).expect("a constraint");
        let SketchRef::Name(center) = &points[0] else {
            panic!("a name");
        };
        assert_eq!(
            sketch.constraint(last).constraint,
            Constraint::Geometric(G::Midpoint {
                point: sketch.point_id(center).expect("a point"),
                curve: entity(&sketch, &names, 4)
            })
        );
        assert_near(
            sketch.point(sketch.point_id(center).expect("a point")).position.xy(),
            0.0,
            0.0,
        );
    }

    #[test]
    fn a_circle_has_the_radius_to_its_second_click() {
        let (sketch, points) = with_points(&[(1.0, 1.0)]);
        let shape = Shape::Circle {
            center: points[0].clone(),
            on: at(4.0, 5.0),
        };
        let (sketch, names) = sketch.add_shape(shape, false).expect("a circle");
        let EntityGeometry::Circle(circle) = geometry(&sketch, &names, 0) else {
            panic!("a circle");
        };
        assert!((circle.radius - 5.0).abs() < SOLVED);
    }

    #[test]
    fn a_circle_needs_a_radius() {
        let (sketch, points) = with_points(&[(1.0, 1.0)]);
        let shape = Shape::Circle {
            center: points[0].clone(),
            on: at(1.0, 1.0),
        };
        assert_eq!(sketch.add_shape(shape, false).map(|_| ()), Err(SketchError::NoShape));
    }

    #[test]
    fn a_shape_creates_as_many_names_as_it_says() {
        let (sketch, p) = with_points(&[(0.0, 0.0), (10.0, 0.0), (0.0, 7.0)]);
        let r = |i: usize| p[i].clone();
        let shapes = [
            Shape::ArcThrough {
                start: r(1),
                end: r(2),
                through: at(9.0, 9.0),
            },
            Shape::CenterArc {
                center: r(0),
                start: r(1),
                towards: at(0.0, 5.0),
                end: None,
                counterclockwise: true,
                normal: Vec3::Z,
            },
            Shape::CenterArc {
                center: r(0),
                start: r(1),
                towards: at(0.0, 7.0),
                end: Some(r(2)),
                counterclockwise: true,
                normal: Vec3::Z,
            },
            Shape::Slot {
                first: r(0),
                second: r(1),
                width: at(3.0, 2.0),
            },
            Shape::Rectangle {
                first: r(1),
                opposite: r(2),
            },
            Shape::CenterRectangle {
                center: r(1),
                corner: r(2),
            },
            Shape::Circle {
                center: r(0),
                on: at(3.0, 0.0),
            },
            Shape::Polygon {
                center: r(0),
                corner: r(1),
                sides: 5,
            },
            Shape::Text {
                origin: r(0),
                height: 3.0,
                content: crate::test_support::sample_text("A"),
            },
            Shape::Ellipse {
                center: r(0),
                major: r(1),
                width: at(3.0, 2.0),
            },
        ];
        for shape in shapes {
            let expected = shape.created().expect("a shape of as many names as its kind says");
            let (_, names) = sketch.add_shape(shape, false).expect("a shape");
            assert_eq!(names.len(), expected);
        }
    }

    #[test]
    fn a_text_stands_upright_from_its_origin_with_a_free_point_above_it_by_its_height() {
        let (sketch, points) = with_points(&[(1.0, 2.0)]);
        let text = |height: f64| Shape::Text {
            origin: points[0].clone(),
            height,
            content: crate::test_support::sample_text("AO"),
        };
        let (drawn, names) = sketch.add_shape(text(7.2), false).expect("a text");
        let EntityGeometry::Text(entity) = geometry(&drawn, &names, 0) else {
            panic!("a text");
        };
        assert_eq!(drawn.point(entity.origin).position, at(1.0, 2.0));
        assert_near(position(&drawn, &names, 1), 1.0, 9.2);
        assert_eq!(drawn.constraints().count(), 0);
        for height in [0.0, -7.2] {
            assert_eq!(sketch.add_shape(text(height), false).err(), Some(SketchError::NoShape));
        }
    }

    /// A polygon of `sides` around (1, 2) with a corner at (4, 6), a radius of 5.
    fn polygon(sides: u32) -> Result<(Sketch, Vec<Name>), SketchError> {
        let (sketch, points) = with_points(&[(1.0, 2.0), (4.0, 6.0)]);
        let shape = Shape::Polygon {
            center: points[0].clone(),
            corner: points[1].clone(),
            sides,
        };
        sketch.add_shape(shape, false)
    }

    #[test]
    fn a_polygon_has_equal_sides_on_a_construction_circle_counterclockwise_from_its_corner() {
        for sides in [super::MIN_POLYGON_SIDES, 4, 6, 7, super::MAX_POLYGON_SIDES] {
            let (sketch, names) = polygon(sides).expect("a polygon");
            let n = sides as usize;
            let corners: Vec<Vec2> = (0..n)
                .map(|k| {
                    let EntityGeometry::Line(line) = geometry(&sketch, &names, k) else {
                        panic!("a side");
                    };
                    let EntityGeometry::Line(next) = geometry(&sketch, &names, (k + 1) % n) else {
                        panic!("a side");
                    };
                    assert_eq!(line.end, next.start, "the sides close");
                    sketch.point(line.start).position.xy()
                })
                .collect();
            assert!((corners[0] - Vec2::new(4.0, 6.0)).length() < LINEAR_RESOLUTION);
            let length = 10.0 * pm_numerics::sin(PI / f64::from(sides));
            for k in 0..n {
                let (a, b) = (corners[k], corners[(k + 1) % n]);
                assert!(((a - Vec2::new(1.0, 2.0)).length() - 5.0).abs() < LINEAR_RESOLUTION);
                assert!(((b - a).length() - length).abs() < LINEAR_RESOLUTION);
                assert!((a - Vec2::new(1.0, 2.0)).cross(b - Vec2::new(1.0, 2.0)) > 0.0);
            }
            assert!(matches!(geometry(&sketch, &names, n), EntityGeometry::Circle(_)));
            let circle = sketch.entity(sketch.entity_id(&names[n]).expect("a circle"));
            assert!(circle.construction);
            let side = sketch.entity(sketch.entity_id(&names[0]).expect("a side"));
            assert!(!side.construction);
        }
    }

    #[test]
    fn a_polygon_stays_regular_when_its_centre_and_its_side_are_fixed() {
        let (sketch, names) = polygon(6).expect("a hexagon");
        let EntityGeometry::Line(first) = geometry(&sketch, &names, 0).clone() else {
            panic!("a side");
        };
        let name = |p| sketch.point(p).name.clone();
        let dimension = Constraint::Value(crate::constraint::ValueConstraint::PointPointDistance {
            a: name(first.start),
            b: name(first.end),
            value: 8.0,
        });
        let (sketch, _) = sketch.add_constraint(dimension).expect("a dimension");
        for k in 0..6 {
            let EntityGeometry::Line(line) = geometry(&sketch, &names, k) else {
                panic!("a side");
            };
            let (a, b) = (sketch.point(line.start).position, sketch.point(line.end).position);
            assert!((a.dist(b) - 8.0).abs() < 1e-6, "side {k}: {}", a.dist(b));
        }
    }

    #[test]
    fn a_polygon_of_too_few_or_too_many_sides_or_no_size_is_refused() {
        for sides in [0, 1, 2, super::MAX_POLYGON_SIDES + 1, u32::MAX] {
            assert_eq!(polygon(sides).err(), Some(SketchError::PolygonSides { sides }));
        }
        let (sketch, points) = with_points(&[(1.0, 2.0), (1.0, 2.0)]);
        let shape = Shape::Polygon {
            center: points[0].clone(),
            corner: points[1].clone(),
            sides: 6,
        };
        assert_eq!(sketch.add_shape(shape, false).err(), Some(SketchError::NoShape));
    }

    #[test]
    fn a_shape_can_start_on_a_point_its_batch_creates() {
        let edits = [
            crate::edit::SketchEdit::AddPoint { position: at(1.0, 0.0) },
            crate::edit::SketchEdit::AddPoint {
                position: at(-1.0, 0.0),
            },
            crate::edit::SketchEdit::AddShape {
                shape: Shape::ArcThrough {
                    start: crate::test_support::created(0, 0),
                    end: crate::test_support::created(1, 0),
                    through: at(0.0, 1.0),
                },
                construction: false,
            },
        ];
        let (sketch, created) = empty().edit(&edits).expect("an arc");
        let EntityGeometry::Arc(arc) = geometry(&sketch, &created[2], 0) else {
            panic!("an arc");
        };
        assert_eq!(arc.start, sketch.point_id(&created[0][0]).expect("a point"));
    }
}
