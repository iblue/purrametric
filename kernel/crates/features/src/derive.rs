//! What a derivation of a sketch yields from objects of a state: the points and entities in the plane of the sketch,
//! keyed by their sources, which the sketch names and holds (see [`pm_sketch::Derived`]).
//!
//! **Projection** (`Convert`): every curve, an edge of the model or an entity of another sketch, is projected along
//! the normal of the sketch ([`GeometricAlgorithmsCurve::flatten`]) and becomes the entity of its image: a line, a
//! circle or an arc of one, an ellipse or an arc of one (a circle in a tilted plane, an ellipse), or a line for a conic
//! or a B-spline seen edge-on; a curve whose image is none of them (a B-spline) becomes a fixed curve of its image, as
//! Convert in space takes such a curve (below), or, where the image of a B-spline folds (its tangent lies along the
//! normal) without being a line, a fixed curve per arc of the image between the folds, the arcs that cover one another
//! once ([`Yield::arcs`]). An intersection curve, a curve on a surface, is the B-spline fitted to it in space
//! ([`CurveSource::fitted`]) and has the image of that one. A curve laid into the flat of a Surface Sketch is not
//! projected, and a B-spline among them stays a fixed curve (below). A face stands for all its edges, loop by loop, and
//! for the curves in which its surface meets the plane of a sketch in a plane within the face ([`State::cut_sources`]).
//! Its points are the images of the points of the source: the vertices at the ends of an edge, the points of an entity,
//! so that two edges that meet at a vertex share the point there; a point without a source point (the centre and the
//! middle of an arc of an edge, the ends of the semi-axes of an ellipse, the outermost points of a conic or a B-spline
//! seen edge-on) is keyed by its role and the curve. A vertex or a point of another sketch becomes a point. A curve
//! seen end on keeps the points of its ends and its own name on a point entity at their image. A curve seen edge-on has
//! the images of the points at its ends, and of the centre and the middle of a conic, next to its line, so that they
//! are there however the plane is tilted.
//!
//! A region of another sketch stands, as a face does, for its edges: the pieces of the entities on its loops, loop by
//! loop, each projected as the piece it is (an arc of a circle, a line between the nodes of the regions). A piece is
//! keyed by its entity, ranked by its place along it where the regions of the sketch have several pieces of one
//! entity; the point at a node of the regions by the entities whose pieces end there (`Corner`), so that regions
//! projected together share their common edges and corners.
//!
//! **In space** (Convert of a spatial sketch): every source stays where it is, in the coordinates of the sketch, and
//! becomes the entity of its curve where the sketch has one built from points: a vertex or a point a point, a
//! straight edge or a line a line on the points of its ends, an edge on a circle that is not closed an arc on its
//! centre, its ends and its middle (moved to fit its ends as in the plane). Every other curve (a closed circle, an
//! ellipse, a NURBS curve, a curve on a surface) becomes a fixed curve of itself, with the points of its ends where it
//! is not closed (an edge with one vertex ends there on both sides, with a corner or without), and beside it the centre
//! of a circle or an ellipse; a curve on a surface is fitted, within the accuracy of the fits, by a NURBS curve of the
//! same parameter. Offset, Intersection and Silhouette are projections onto the plane, which a spatial sketch has not.
//!
//! **In a Surface Sketch** (Convert, Offset): what lies on the Faces of the sketch comes into its flat through its
//! curve in the parameter plane of its Face, laid by the map of the Face onto the main turn
//! ([`pm_geometric_algorithms::Flattening::image_of`]): an Edge through a lane on one of the Faces, at its middle as
//! the boundary lays its lanes, a Vertex at the end of such a lane, an entity of another Surface Sketch through the
//! pieces of its image on Faces of both sketches, the first where it starts, a point of one through its place. A piece
//! goes on where the piece before it ends, on the turn whose copy of it starts there. What the sketch has already lies
//! on the turn nearest to where the sketch has it ([`Sketch::turned_sources`], [`Flat`]), so that it does not jump by
//! a turn where its middle comes to lie beyond an end of the main turn. Whatever does not lie on the
//! Faces (an object of other Faces, a sketch in a plane or in space, a region, a construction curve) is refused with
//! `NotOnFaces`; an entity of another Surface Sketch whose image leaves its Faces with `LeavesFaces`. A point of a
//! source lies once on every turn its curves are laid on, so one source point can lie at several places of the flat:
//! each place gets a point of its own, ranked in the order the sources meet them ([`ranked_by_place`]). A curve laid
//! into the flat that becomes a fixed curve keeps the Curve on the Faces it was laid from ([`CurveOnFaces`],
//! [`laid_from`]): an Edge, the curve of its lane and its Face; a piece of the image of a curve of another Surface
//! Sketch, its Curve, its curve in the parameter plane, its Face and the Edges it lies on and ends on
//! ([`SurfacePlacement::converted_from`]). That Curve is the image of the fixed curve on the Faces. A curve that
//! becomes an entity built from points (a line, an arc, an ellipse, laid exactly where its Face unrolls) keeps none,
//! and its image is that of the flat. The boundary of the Faces keeps its Edges likewise ([`boundary_derived`]). An
//! offset is the offset of what Convert yields, in the flat, and keeps nothing. Intersection and Silhouette need a
//! plane in space and are refused with `PlanarOnly`.
//!
//! **Offset**: the offset of what `Convert` yields ([`Derived::offset`]). It moves an open chain away from the faces
//! and regions it was taken by, so the yield comes with the direction into each of them along its curves
//! ([`State::areas_beside`]).
//!
//! **Pieces.** A curve that comes as several pieces (the image of a curve of a Surface Sketch across the Edges of its
//! Faces, in space or in another flat) is one source per piece ([`chain_sources`]): keyed `Projected` by the curve and
//! ranked along it, the point where two pieces meet keyed `Corner` by the curve and ranked by the piece that ends
//! there.
//!
//! **Wholes.** A curve the sketch uses that is in several pieces now is also offered as the whole it was
//! ([`wholes::wholes`], [`pm_sketch::Derived::wholes`]).
//!
//! **Silhouette**: the outline of a curved face seen along the normal of the sketch, where the face turns away from
//! the eye. Of a cylinder, the generators where its normal is perpendicular to the normal of the sketch, each from the
//! first place where the face lies on it to the last, across a gap between them, e.g. a notch (two lines, or one, of a
//! part of a cylinder), keyed `Side` by the face; of a cylinder whose axis runs along the normal, its circle (or the
//! arc the face covers). A plane has no outline of its own (its edges are its outline, which `Convert` takes). The
//! silhouettes of the other surfaces are not supported.

mod wholes;

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CUT_TOLERANCE, FlatImage, FlatPiece, Flattened, Flattening, Turns};
use pm_geometry::{
    Circle, Curve, CurveEval, FIT_SAMPLES_PER_SPAN, Frame, Line, Line2, Nurbs, NurbsCurve, PCurve, PCurveEval, Plane,
    Surface, SurfaceEval, Wave, representative_from,
};
use pm_naming::{FIRST_NUMBER, NO_RANK, Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, LINEAR_RESOLUTION, Placement, Range, Transform, Vec2, Vec3, atan2,
    classify, compare_exact, compare_with_tolerance, larger_exact, part_bounds, same_parameter, smaller_exact,
    total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{
    ArcEntity, AreaBeside, CircleEntity, CurveOnFaces, DerivationId, DerivationKind, Derived, DerivedAlias, DerivedKey,
    EllipseEntity, EllipticalArcEntity, EntityGeometry, EntityId, EntityPiece, FixedCurveEntity, FixedPlaneEntity,
    LineEntity, OffsetSides, PointEntity, Region, SegmentEnd, Sketch, SketchError, SketchPointId, SketchSegment,
    SketchSpace, SnapCurve, SnapKind, SnapPoint, SourceInUse, Wholes,
};
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, VertexId, VertexRef};

use crate::error::{FeatureError, ParameterError};
use crate::plane_choice::ChosenPlane;
use crate::reference::Located;
use crate::state::{RangedCurve, State, sketch_index};
use crate::surface_placement::SurfacePlacement;

use wholes::Whole;

/// A curve to project with the names of what lies on it.
struct CurveSource {
    /// The edge or the entity, which names the entity of the image.
    name: Name,
    /// The key of the entity of the image, `Projected` from `name`, ranked where a region has several pieces of one
    /// entity; the further objects of the image without a source point (the ends of a conic seen edge-on, the axes of
    /// an ellipse) are keyed by its sources and rank in their own role ([`CurveSource::keyed`]).
    key: DerivedKey,
    /// The curve in world coordinates.
    curve: Curve,
    /// The range of the piece.
    t0: f64,
    t1: f64,
    /// The tolerance of the decisions of the projection.
    tol: f64,
    /// The points at the ends, by key and place in the world, one point twice where the curve ends where it starts;
    /// empty for a closed curve, which runs on over its start.
    ends: Option<[(DerivedKey, Vec3); 2]>,
    /// The key of the centre of the image of a circle or an arc.
    center: DerivedKey,
    /// The key of the point in the middle of the image of an arc.
    mid: DerivedKey,
    /// In the flat of a Surface Sketch, the Curve on its Faces the curve was laid from, kept for the curve over its
    /// range; none for every other curve.
    on_faces: Option<CurveOnFaces>,
    /// Where the curve is an edge between two faces, the Surface of each and its curve in the parameter plane, in the
    /// parameter of the curve: how steeply the faces cross along it decides how far across them its place is known
    /// ([`CurveSource::crossing_sine`]). Empty for every other curve.
    faces: Vec<(Surface, PCurve)>,
}

impl CurveSource {
    /// The source whose image is keyed `Projected` by `name` alone: an edge, an entity or a stroke, with the points
    /// at its ends keyed by their names.
    #[allow(
        clippy::too_many_arguments,
        reason = "the fields of a source, each of its own meaning"
    )]
    fn named(
        name: Name,
        curve: Curve,
        t0: f64,
        t1: f64,
        tol: f64,
        ends: Option<[(Name, Vec3); 2]>,
        center: DerivedKey,
        mid: DerivedKey,
    ) -> CurveSource {
        CurveSource {
            key: projected(&name),
            ends: ends.map(|ends| ends.map(|(n, at)| (projected(&n), at))),
            name,
            curve,
            t0,
            t1,
            tol,
            center,
            mid,
            on_faces: None,
            faces: Vec::new(),
        }
    }

    /// What the curve becomes in the plane of `frame` where that is a point, a segment, a circle or an ellipse
    /// ([`GeometricAlgorithmsCurve::flatten`]). None for a NURBS curve laid into the flat of a Surface Sketch: it lies
    /// in the plane already and is not projected, so no image is decided from it, and it stays the fixed curve that
    /// stands for its Curve on the Faces however straight it lies.
    fn image(&self, frame: &Frame) -> Option<Flattened> {
        match (&self.curve, &self.on_faces) {
            (Curve::Nurbs(_), Some(_)) => None,
            _ => self.curve.flatten(self.t0, self.t1, frame, self.tol),
        }
    }

    /// The source with a curve whose image can be decided from its points: a curve on a surface, which has no hull, as
    /// the NURBS curve fitted to it in space, of the same parameter and within the accuracy of the fits, periodic where
    /// the source runs on over its start (`ends`); every other curve as it is.
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve on a surface that cannot be fitted.
    ///
    /// # Cost
    /// A fit for a curve on a surface, nothing otherwise.
    fn fitted(mut self) -> Result<CurveSource, ParameterError> {
        if matches!(self.curve, Curve::Surface(_)) {
            let breaks = self.curve.spans(self.t0, self.t1);
            let exact = |t: f64| Ok(self.curve.eval(t));
            let deviation = |_: f64, fitted: Vec3, exact: Vec3| fitted.dist(exact);
            let (fitted, _) = match self.ends.is_some() {
                true => NurbsCurve::fit(breaks, exact, deviation),
                false => NurbsCurve::fit_closed(breaks, Vec3::ZERO, exact, deviation),
            }
            .map_err(|_| ParameterError::ProjectionUnsupported {
                edge: self.name.clone(),
            })?;
            self.curve = Curve::Nurbs(std::sync::Arc::new(fitted));
        }
        Ok(self)
    }

    /// Whether the image of the part [a, b] of the curve lies on `arc`, an arc of the image of another part, within the
    /// tolerance of the curve: at the ends of the part, where it reaches farthest beyond a shorter arc, and at
    /// [`COVER_PLACES`] places between them, the distance of its image from `arc` times the sine at which the faces
    /// cross there ([`CurveSource::crossing_sine`]) is at most twice the tolerance (the sum of the tolerances of the
    /// two parts, which are one edge).
    ///
    /// # Parameters
    /// - `local`: the curve in the coordinates of the frame.
    /// - `arc`: an arc of the image over its own arc length from 0.
    /// - `part`: the part of the range of the curve whose image is compared.
    fn is_covered_by(&self, local: &NurbsCurve, arc: &std::sync::Arc<NurbsCurve>, (a, b): (f64, f64)) -> bool {
        let (_, length) = arc.knots().range();
        let arc = Curve::Nurbs(std::sync::Arc::clone(arc));
        part_bounds(a, b, COVER_PLACES + 1).all(|t| {
            let image = local.eval(t).xy().with_z(0.0);
            let (_, apart) = arc.project(image, 0.0, length);
            match classify(apart * self.crossing_sine(t), 2.0 * self.tol) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            }
        })
    }

    /// The sine of the angle at which the faces of the edge cross at its parameter `t`, |n₁ × n₂| of their unit
    /// normals there; 1 for a curve that is no edge between two faces. Where it is small the faces nearly touch along
    /// the edge, and a place of the edge is known across them only to a tolerance over it: the faces fix the edge
    /// within the tolerance across each of them.
    ///
    /// # Preconditions
    /// `t` lies in the range of the curve.
    fn crossing_sine(&self, t: f64) -> f64 {
        match self.faces.as_slice() {
            [(first, first_pcurve), (second, second_pcurve)] => {
                let normal = |surface: &Surface, pcurve: &PCurve| {
                    let uv = pcurve.eval(t);
                    surface.normal(uv.x, uv.y)
                };
                normal(first, first_pcurve)
                    .cross(normal(second, second_pcurve))
                    .length()
            }
            _ => 1.0,
        }
    }

    /// Whether the curve only touches the plane z = 0 of `frame` where it meets it at `t`: it runs along the plane
    /// there as far as its size tells.
    fn touches(&self, frame: &Frame, t: f64) -> bool {
        let size = self.curve.bounding_box(self.t0, self.t1).diagonal();
        let along = self.curve.derivative(t).normalized();
        along.is_some_and(|along| along.is_perpendicular_within(frame.z(), size, self.tol))
    }

    /// The key of an object of the image in role `role` that has no source point: the sources and the rank of the
    /// image's key.
    fn keyed(&self, role: Token) -> DerivedKey {
        self.key.in_role(role)
    }

    /// Where the curve has its middle and its centre in the coordinates of `frame`, off its plane z = 0 by its height
    /// above it: the middle of its range, and the centre of a circle or an ellipse.
    fn source_points(&self, frame: &Frame) -> SourcePoints {
        let center = match &self.curve {
            Curve::Circle(circle) => Some(circle.frame().origin()),
            Curve::Ellipse(ellipse) => Some(ellipse.frame().origin()),
            Curve::Line(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
        };
        SourcePoints {
            middle: frame.local(self.curve.eval((self.t0 + self.t1) / 2.0)),
            center: center.map(|c| frame.local(c)),
        }
    }
}

/// Where a curve has its middle and its centre, in the coordinates of a frame: off its plane z = 0 by the height of the
/// curve above it. A pointer finds the two where the curve is drawn.
#[derive(Clone, Copy)]
struct SourcePoints {
    /// The point in the middle of the range of the curve.
    middle: Vec3,
    /// The centre of a circle, an ellipse or an arc of either.
    center: Option<Vec3>,
}

/// Where the part [t0, t1] of a curve that is seen edge-on along the normal of `frame` has the outermost points of its
/// image, `start` and `end` in the coordinates of `frame`: of a circle or an ellipse its places over them, off the
/// plane by their height above it; the images themselves for another curve, whose places over them are not computed.
///
/// # Preconditions
/// `start` and `end` are the ends of the segment the part covers.
///
/// # Cost
/// O(1).
fn outermost_places(curve: &Curve, (t0, t1): (f64, f64), frame: &Frame, [start, end]: [Vec3; 2]) -> [Vec3; 2] {
    let (axes, major, minor) = match curve {
        Curve::Circle(circle) => (circle.frame(), circle.radius(), circle.radius()),
        Curve::Ellipse(ellipse) => (ellipse.frame(), ellipse.major(), ellipse.minor()),
        Curve::Line(_) | Curve::Nurbs(_) | Curve::Surface(_) => return [start, end],
    };
    let Some(along) = (end - start).normalized() else {
        return [start, end];
    };
    // How far the image of the conic o + a·cos t·x + b·sin t·y lies from that of o along the segment.
    let reach = |semi_axis: Vec3| frame.local_vector(semi_axis).dot(along);
    let wave = Wave::new(0.0, reach(axes.x() * major), reach(axes.y() * minor));
    wave.outermost(t0, t1).map(|t| frame.local(curve.eval(t)))
}

/// What a derivation yields while it is built: points without duplicate keys, entities in the order of their sources.
struct Yield<'a> {
    frame: &'a Frame,
    derived: Derived,
}

impl Yield<'_> {
    /// The index of the point with this key, added at the image of `world` if it is new.
    fn point(&mut self, key: DerivedKey, world: Vec3) -> usize {
        self.derived.point(key, self.frame.local(world))
    }

    /// The index of the point with this key, added at `at` in the plane if it is new.
    fn point_at(&mut self, key: DerivedKey, at: Vec2) -> usize {
        self.derived.point(key, at.with_z(0.0))
    }

    /// Adds an entity, once per key.
    fn entity(&mut self, key: DerivedKey, geometry: EntityGeometry<usize>) {
        self.derived.entity(key, geometry);
    }

    /// Projects a curve: the entity of its image with its points, a fixed curve of the image where it is none of the
    /// entities built from points (see the module).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve that cannot be fitted ([`CurveSource::fitted`]) and for
    /// one whose image is no entity built from points and has no fixed curve either ([`Yield::fixed`]).
    fn curve(&mut self, source: CurveSource) -> Result<(), ParameterError> {
        let source = source.fitted()?;
        let Some(image) = source.image(self.frame) else {
            return self.fixed(&source);
        };
        let key = source.key.clone();
        match (image, &source.ends) {
            (Flattened::Point(at), ends) => {
                let point = match ends {
                    Some([a, b]) => {
                        let first = self.point(a.0.clone(), a.1);
                        self.point(b.0.clone(), b.1);
                        first
                    }
                    None => self.point_at(source.center.clone(), at),
                };
                self.entity(key, EntityGeometry::Point(PointEntity { point }));
            }
            // A line between the points at its ends; a conic seen edge-on between its outermost points.
            (Flattened::Segment(..), Some([a, b])) if matches!(source.curve, Curve::Line(_)) => {
                let start = self.point(a.0.clone(), a.1);
                let end = self.point(b.0.clone(), b.1);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
            }
            (Flattened::Segment(a, b), ends) => {
                let start = self.point_at(source.keyed(Token::Start), a);
                let end = self.point_at(source.keyed(Token::End), b);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
                // The points of the curve have their images whatever becomes of the curve.
                let points = source.source_points(self.frame);
                if let Some(center) = points.center {
                    self.point_at(source.center.clone(), center.xy());
                }
                if let Some([a, b]) = ends {
                    self.point(a.0.clone(), a.1);
                    self.point(b.0.clone(), b.1);
                    if points.center.is_some() {
                        self.point_at(source.mid.clone(), points.middle.xy());
                    }
                }
            }
            (
                Flattened::Circle {
                    center: at_center,
                    radius,
                },
                ends,
            ) => match ends {
                Some([a, b]) if a.0 != b.0 => {
                    let middle = source.curve.eval((source.t0 + source.t1) / 2.0);
                    let (first, last) = (self.frame.local(a.1).xy(), self.frame.local(b.1).xy());
                    let moved = Vec2::arc_through_ends(at_center, self.frame.local(middle).xy(), first, last);
                    let center = self.point_at(source.center.clone(), moved.map_or(at_center, |m| m.0));
                    let start = self.point(a.0.clone(), a.1);
                    let end = self.point(b.0.clone(), b.1);
                    let mid = match moved {
                        Some((_, through)) => self.point_at(source.mid.clone(), through),
                        None => self.point(source.mid.clone(), middle),
                    };
                    self.entity(
                        key,
                        EntityGeometry::Arc(ArcEntity {
                            center,
                            start,
                            mid,
                            end,
                        }),
                    );
                }
                _ => {
                    let center = self.point_at(source.center.clone(), at_center);
                    self.entity(key, EntityGeometry::Circle(CircleEntity { center, radius }));
                }
            },
            (Flattened::Ellipse(ellipse), ends) => {
                let frame = ellipse.frame();
                let center = self.point_at(source.center.clone(), frame.origin());
                let major = self.point_at(source.keyed(Token::Major), frame.origin() + frame.x() * ellipse.major());
                let minor = self.point_at(source.keyed(Token::Minor), frame.origin() + frame.y() * ellipse.minor());
                match ends {
                    Some([a, b]) if a.0 != b.0 => {
                        let start = self.point(a.0.clone(), a.1);
                        let end = self.point(b.0.clone(), b.1);
                        let middle = source.curve.eval((source.t0 + source.t1) / 2.0);
                        let mid = self.point(source.mid.clone(), middle);
                        self.entity(
                            key,
                            EntityGeometry::EllipticalArc(EllipticalArcEntity {
                                center,
                                major,
                                minor,
                                start,
                                mid,
                                end,
                            }),
                        );
                    }
                    _ => self.entity(key, EntityGeometry::Ellipse(EllipseEntity { center, major, minor })),
                }
            }
        }
        Ok(())
    }
}

impl Yield<'_> {
    /// Takes a curve as it is into a spatial sketch: a line, an arc or a fixed curve with its points (see the
    /// module), and beside a fixed curve on a circle or an ellipse its centre.
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve that cannot be fitted ([`CurveSource::fitted`]).
    fn curve_in_space(&mut self, source: CurveSource) -> Result<(), ParameterError> {
        let source = source.fitted()?;
        let key = source.key.clone();
        let open = source.ends.as_ref().filter(|[a, b]| a.0 != b.0);
        match (&source.curve, open) {
            (Curve::Line(_), Some([a, b])) => {
                let start = self.point(a.0.clone(), a.1);
                let end = self.point(b.0.clone(), b.1);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
            }
            (Curve::Circle(circle), Some([a, b])) => {
                let middle = self.frame.local(source.curve.eval((source.t0 + source.t1) / 2.0));
                let at_center = self.frame.local(circle.frame().origin());
                let (first, last) = (self.frame.local(a.1), self.frame.local(b.1));
                let (at_center, middle) =
                    Vec3::arc_through_ends(at_center, middle, first, last).unwrap_or((at_center, middle));
                let center = self.derived.point(source.center.clone(), at_center);
                let start = self.point(a.0.clone(), a.1);
                let end = self.point(b.0.clone(), b.1);
                let mid = self.derived.point(source.mid.clone(), middle);
                self.entity(
                    key,
                    EntityGeometry::Arc(ArcEntity {
                        center,
                        start,
                        mid,
                        end,
                    }),
                );
            }
            _ => {
                self.fixed(&source)?;
                // A fixed curve is built on its ends alone: the centre of a conic stands beside it.
                if let Some(center) = source.source_points(self.frame).center {
                    self.derived.point(source.center.clone(), center);
                }
            }
        }
        Ok(())
    }

    /// Adds the fixed curve of a source with the points of its ends (none where it is closed; one point twice where it
    /// ends where it starts, as an Edge with one Vertex does, with a corner there or not), and with the Curve on the
    /// Faces of a Surface Sketch it was laid from, kept for it in its own parameter; the fixed curves of its arcs where
    /// its image folds ([`Yield::arcs`]).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] as for [`Yield::local_curve`] and [`Yield::arcs`].
    fn fixed(&mut self, source: &CurveSource) -> Result<(), ParameterError> {
        let open = source.ends.as_ref();
        let (curve, scale, shift) = match self.local_curve(source)? {
            LocalCurve::Whole(curve, scale, shift) => (curve, scale, shift),
            LocalCurve::Folded(curve) => return self.arcs(source, &curve, open),
        };
        let ends = open.map(|[a, b]| [self.point(a.0.clone(), a.1), self.point(b.0.clone(), b.1)]);
        // The parameter of the source at the parameter t of the fixed curve: (t − shift) / scale.
        let on_faces = source
            .on_faces
            .as_ref()
            .map(|kept| std::sync::Arc::new(kept.reparametrized(1.0 / scale, -shift / scale)));
        self.entity(
            source.key.clone(),
            EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: std::sync::Arc::new(curve),
                t0: scale * source.t0 + shift,
                t1: scale * source.t1 + shift,
                ends,
                on_faces,
            }),
        );
        Ok(())
    }

    /// The curve of a source in the coordinates of the frame, with (scale, shift), its parameter at the parameter t of
    /// the source being scale · t + shift: in a spatial yield the curve itself, in a planar one its projection along
    /// the normal into z = 0. It is moved (and projected, an affine map of its parameter: [`Curve::projected_along`])
    /// exactly.
    ///
    /// # Returns
    /// The curve with its map, or the NURBS curve in the coordinates of the frame where its image is not provably
    /// regular over its whole range of knots (it folds where its tangent lies along the normal, possibly outside the
    /// range of the source), whose arcs the caller takes ([`Yield::arcs`]).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve without a projection: a curve on a surface that was not
    /// fitted ([`CurveSource::fitted`]).
    fn local_curve(&self, source: &CurveSource) -> Result<LocalCurve, ParameterError> {
        let local = source.curve.transformed(&self.frame.to_world().inverse());
        if self.derived.space != SketchSpace::Planar {
            return Ok(LocalCurve::Whole(local, 1.0, 0.0));
        }
        let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of a frame"));
        match (local.projected_along(Vec3::Z, &plane), local) {
            (Some((image, scale, shift)), _) => Ok(LocalCurve::Whole(image, scale, shift)),
            (None, Curve::Nurbs(nurbs)) => Ok(LocalCurve::Folded(nurbs)),
            (None, _) => Err(ParameterError::ProjectionUnsupported {
                edge: source.name.clone(),
            }),
        }
    }

    /// The fixed curves of a B-spline whose image folds, one per arc of the image the sketch has not got yet: the
    /// curve is cut at the folds of its image over the range of the source ([`Nurbs::image_folds`]), each part is an
    /// arc, fitted by its arc length ([`Nurbs::image_arc`]), and an arc that another covers within the tolerance
    /// ([`CurveSource::is_covered_by`]) is that arc again and gives nothing: the part of an arc that the start of the
    /// curve cut off, and the second of two arcs that cover one another. The arcs that stay are the entities of the key
    /// of the source, ranked along the curve where there are several; the folds are points keyed `Corner` by the
    /// curve and ranked along it, the ends of a curve without points at its ends (a ring) `Start` and `End` where an
    /// arc that stays begins or ends there; both ranked under each name of the key ([`DerivedKey::part`]). The points
    /// at the ends of a source that has them are made whether their arc stays or not, for the edges that end there.
    ///
    /// # Parameters
    /// - `local`: the curve of the source in the coordinates of the frame.
    /// - `open`: the points at the ends of the source; none for a closed curve.
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a source ranked under any of its names
    /// ([`DerivedKey::is_ranked`]) with several arcs staying, and where an arc cannot be fitted.
    ///
    /// # Cost
    /// The folds of the pieces of the range, a fit per arc, and per pair of arcs a projection of one onto the other at
    /// [`COVER_PLACES`] places.
    fn arcs(
        &mut self,
        source: &CurveSource,
        local: &NurbsCurve,
        open: Option<&[(DerivedKey, Vec3); 2]>,
    ) -> Result<(), ParameterError> {
        let unsupported = || ParameterError::ProjectionUnsupported {
            edge: source.name.clone(),
        };
        let flat = |p: Vec3| p.xy().with_z(0.0);
        let mut cuts = vec![source.t0];
        cuts.extend(local.image_folds(source.t0, source.t1, flat, flat));
        cuts.push(source.t1);
        let arcs = cuts
            .windows(2)
            .map(|w| local.image_arc(w[0], w[1], flat, flat).map(std::sync::Arc::new))
            .collect::<Result<Vec<std::sync::Arc<NurbsCurve>>, _>>()
            .map_err(|_| unsupported())?;
        // `covers[i][j]`: the arc j lies on the arc i. An arc goes where another covers it and it does not cover that
        // one in turn (it is a part of it: the stretch of an arc cut off by the start of the curve), or where both
        // cover one another (the halves of a curve symmetric about a fold) and the other comes first along the curve.
        let parts: Vec<(f64, f64)> = cuts.windows(2).map(|w| (w[0], w[1])).collect();
        let covers: Vec<Vec<bool>> = (0..arcs.len())
            .map(|i| {
                (0..arcs.len())
                    .map(|j| i != j && source.is_covered_by(local, &arcs[i], parts[j]))
                    .collect()
            })
            .collect();
        let mut kept: Vec<usize> = (0..arcs.len())
            .filter(|&j| !(0..arcs.len()).any(|i| covers[i][j] && (!covers[j][i] || i < j)))
            .collect();
        kept.sort_unstable();
        if kept.len() > 1 && source.key.is_ranked() {
            return Err(unsupported());
        }
        let last = cuts.len() - 1;
        let mut ids: Vec<Option<usize>> = vec![None; cuts.len()];
        if let Some([a, b]) = open {
            ids[0] = Some(self.point(a.0.clone(), a.1));
            ids[last] = Some(self.point(b.0.clone(), b.1));
        }
        for &j in &kept {
            for k in [j, j + 1] {
                if ids[k].is_none() {
                    let key = match k {
                        0 => role(Token::Start, &source.name),
                        _ if k == last => role(Token::End, &source.name),
                        _ => {
                            let rank =
                                FIRST_NUMBER + u32::try_from(k - 1).expect("a curve has fewer folds than u32 counts");
                            source.key.part(Token::Corner, rank)
                        }
                    };
                    ids[k] = Some(self.point_at(key, flat(local.eval(cuts[k])).xy()));
                }
            }
        }
        for (n, &j) in kept.iter().enumerate() {
            let key = match kept.len() {
                1 => source.key.clone(),
                _ => {
                    let rank = FIRST_NUMBER + u32::try_from(n).expect("a curve has fewer arcs than u32 counts");
                    source.key.part(source.key.role, rank)
                }
            };
            let (t0, t1) = arcs[j].knots().range();
            self.entity(
                key,
                EntityGeometry::FixedCurve(FixedCurveEntity {
                    curve: std::sync::Arc::new(Curve::Nurbs(std::sync::Arc::clone(&arcs[j]))),
                    t0,
                    t1,
                    ends: ids[j].zip(ids[j + 1]).map(|(first, second)| [first, second]),
                    on_faces: None,
                }),
            );
        }
        Ok(())
    }
}

/// What the curve of a source becomes in the coordinates of the frame of the sketch ([`Yield::local_curve`]).
enum LocalCurve {
    /// The curve over its whole range with the map (scale, shift) of its parameter.
    Whole(Curve, f64, f64),
    /// A B-spline whose image is not provably regular, as it is in the coordinates of the frame.
    Folded(std::sync::Arc<NurbsCurve>),
}

/// How many places of an arc [`CurveSource::is_covered_by`] compares with another: those of a measurement of a fit per
/// span, 2 · [`FIT_SAMPLES_PER_SPAN`], spread over the arc between its ends.
const COVER_PLACES: usize = 2 * FIT_SAMPLES_PER_SPAN;

/// The key of what is projected from the object named `source`.
fn projected(source: &Name) -> DerivedKey {
    role(Token::Projected, source)
}

/// The key of a point in role `role` on the curve named `curve`.
fn role(role: Token, curve: &Name) -> DerivedKey {
    DerivedKey::new(role, vec![curve.clone()])
}

/// What the boundary derivation of a Surface Sketch yields from its Faces laid flat in `flattening`, whose patches are
/// the Faces `faces` of `state`: every curve of the boundary of the flat within the reach
/// ([`Flattening::boundary_in_reach`]) as its Edge laid into the flat, keeping the Edge on its Face as its image
/// ([`laid_from`]), the parts of one lane one chain ([`State::edge_sources`]), the points of its ends named after their
/// Vertices; a Vertex, and an Edge that bounds the flat on both its sides, ranked where it lies at several places
/// ([`ranked_by_place`]). An Edge among `turned` lies that many turns farther along ([`turned_in_reach`]). With the
/// wholes of the Edges `in_use` that are in pieces now ([`State::imaged`]).
///
/// # Errors
/// [`ParameterError::FlatteningFails`] naming the Face of a curve of the boundary no kind of Curve holds and whose fit
/// fails; [`FeatureError::Parameter`] with the error of the projection, which no curve of the flat has.
///
/// # Cost
/// Per curve of the boundary its analytic curve (a fit where it has none) and its projection; O(points) per point of
/// an end to rank it.
pub(crate) fn boundary_derived(
    state: &State,
    faces: &[FaceRef<'_>],
    flattening: &Flattening,
    turned: &[(Name, i32)],
    in_use: &[SourceInUse],
) -> Result<Derived, FeatureError> {
    let mut sources: Vec<Source> = Vec::new();
    let boundary = flattening.boundary_in_reach();
    for parts in boundary.chunk_by(|a, b| a.lane == b.lane) {
        let (f, l, i) = parts[0].lane;
        let lane = faces[f].loop_at(l).lanes().nth(i).expect("a lane of its loop");
        let edge = lane.edge();
        let pcurve = &flattening.patches()[f].loops[l][i].pcurve;
        let failed = || {
            FeatureError::Parameter(ParameterError::FlatteningFails {
                face: faces[f].name().clone(),
            })
        };
        let laid = match turn_of(turned, &state.name_of(Located::Edge(edge.id()))) {
            0 => parts
                .iter()
                .map(|part| in_sketch(&part.curve, (part.scale, part.shift), part.range))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(failed)?,
            turn => {
                let range = (edge.t0(), edge.t1());
                let middle = (range.0 + range.1) / 2.0;
                let image = flattening
                    .image_of(f, pcurve, range, middle, edge.is_ring())
                    .map_err(|_| failed())?;
                turned_in_reach(flattening.turns(), turn, &image, range, middle, failed)?
            }
        };
        sources.extend(state.edge_sources(edge, laid_from(&state.curve_on_face(lane, pcurve), laid)));
    }
    state.imaged_in_flat(sources, in_use)
}

/// The curve `curve` of a flat, whose parameter is scale · u + shift for the parameter u of the curve of a patch it is
/// the image of, from u0 to u1 (u0 > u1 where it runs against u), as a curve of the sketch in z = 0 from the point at
/// u0 to the point at u1: the Curve of the plane it is (a line, a circle, an ellipse or a NURBS curve), reversed where
/// its parameter runs against that way. A curve no kind of Curve holds, the sinusoid of an ellipse on a cylinder, comes
/// in as the cubic B-spline fitted to it within [`pm_numerics::FIT_ACCURACY`] over the range, its parameter kept; its
/// image on the Faces is the curve of the patch it was laid from, which it keeps ([`laid_from`]).
///
/// # Returns
/// The curve of the sketch with its range, and the map (α, β) of the parameter: the point of the curve of the sketch
/// at α · u + β is the image of the point of the curve of the patch at u; none where the fit fails.
///
/// # Preconditions
/// u0 ≠ u1; scale ≠ 0.
///
/// # Cost
/// O(1) besides a clone of the curve; a fit over the spans of the range for a curve no kind of Curve holds.
fn in_sketch(curve: &PCurve, (scale, shift): (f64, f64), (u0, u1): (f64, f64)) -> Option<MappedCurve> {
    let plane = Surface::Plane(Plane::new(Frame::WORLD));
    let (analytic, factor, offset) = match curve.analytic_on(&plane) {
        Some(found) => found,
        None => {
            let (s0, s1) = (scale * u0 + shift, scale * u1 + shift);
            let (lo, hi) = match compare_exact(s0, s1, "the ends of a range under a map whose factor is not zero") {
                Ordering::Less | Ordering::Equal => (s0, s1),
                Ordering::Greater => (s1, s0),
            };
            let (fit, _) = Nurbs::fit(curve.spans(lo, hi), |s| Ok(curve.eval(s)), |_, p, q| (p - q).length()).ok()?;
            PCurve::Nurbs2(std::sync::Arc::new(fit))
                .analytic_on(&plane)
                .expect("a NURBS curve of the plane is a Curve of the plane")
        }
    };
    // The parameter of the analytic curve at u: α · u + β.
    let (alpha, beta) = (factor * scale, factor * shift + offset);
    let (a, b) = (alpha * u0 + beta, alpha * u1 + beta);
    Some(
        match compare_exact(
            a,
            b,
            "the parameters of two distinct ends of a curve under a map whose factors are not zero",
        ) {
            Ordering::Less | Ordering::Equal => ((analytic, a, b), (alpha, beta)),
            Ordering::Greater => ((analytic.reversed(), -a, -b), (-alpha, -beta)),
        },
    )
}

/// The curves `laid` of a flat, each with the map (α, β) of the parameter u of the curve of a patch it was laid from
/// ([`in_sketch`]), each keeping that curve of the patch, `kept` in the parameter u, as the Curve on the Faces it was
/// laid from: in its own parameter t, u = (t − β) / α, over its range ([`CurveOnFaces::reparametrized`],
/// [`CurveOnFaces::within`]).
///
/// # Preconditions
/// Every α is not zero; every curve lies under `kept` over its range.
///
/// # Cost
/// Per curve a clone of the Curve on the Faces.
fn laid_from(kept: &CurveOnFaces, laid: Vec<MappedCurve>) -> Vec<LaidCurve> {
    laid.into_iter()
        .map(|((curve, t0, t1), (alpha, beta))| {
            let on_faces = kept.reparametrized(1.0 / alpha, -beta / alpha).within(t0, t1);
            ((curve, t0, t1), Some(on_faces))
        })
        .collect()
}

/// A curve laid into the flat of a Surface Sketch with its range, and the Curve on the Faces it was laid from, kept
/// for it over its range; none for a curve taken into a plane or into space.
type LaidCurve = (RangedCurve, Option<CurveOnFaces>);

/// A curve laid into the flat with its range, and the map (α, β) of the parameter u of the curve of a patch it is the
/// image of onto its own: its point at α · u + β is the image of the point of the curve of the patch at u.
type MappedCurve = (RangedCurve, (f64, f64));

/// The image `image` in the flat of a curve of a patch over its parameters from u0 to u1 (u0 > u1 where the curve of
/// the sketch runs against it), as curves of the sketch within the reach of `turns`, followed from its point at the
/// parameter `from`, which lies within the reach ([`FlatImage::in_reach`]): in the order from u0 to u1, each the Curve
/// of the plane it is ([`in_sketch`]), a part beyond the cut laid back by the turns that bring it within the reach,
/// where it lies on the Faces. One curve without a cut of the reach.
///
/// # Returns
/// The curves with their ranges, each with the map of the parameter of the curve of the patch onto its own
/// ([`in_sketch`]).
///
/// # Errors
/// `failed()` where the cut cannot be found, or a part laid back by a rotation or a curve no kind of Curve holds cannot
/// be fitted.
///
/// # Preconditions
/// u0 ≠ u1; `from` lies between them.
///
/// # Cost
/// That of [`FlatImage::in_reach`] and per part its analytic curve.
fn laid_in_reach(
    turns: Turns,
    image: &FlatImage,
    (u0, u1): (f64, f64),
    from: f64,
    failed: impl Fn() -> FeatureError,
) -> Result<Vec<MappedCurve>, FeatureError> {
    let along = compare_exact(u0, u1, "the ends of a range of a curve, distinct") == Ordering::Less;
    let range = if along { (u0, u1) } else { (u1, u0) };
    let mut parts = image.in_reach(&turns, range, from).ok_or_else(&failed)?;
    if !along {
        parts.reverse();
    }
    parts
        .into_iter()
        .map(|(((a, b), _), part)| {
            let ends = if along { (a, b) } else { (b, a) };
            in_sketch(&part.curve, (part.scale, part.shift), ends).ok_or_else(&failed)
        })
        .collect()
}

/// The turn on which `turned` has the source named `source`: 0, the main turn, for one that is not in it.
fn turn_of(turned: &[(Name, i32)], source: &Name) -> i32 {
    turned
        .iter()
        .find(|(name, _)| name == source)
        .map_or(0, |&(_, turn)| turn)
}

/// The image `image` of a curve of a patch, laid on the main turn at its parameter `from`, `turn` turns farther along
/// and within the reach, as [`laid_in_reach`] lays it.
///
/// # Errors
/// Those of [`laid_in_reach`], and `failed()` where the image moved by a rotation cannot be fitted.
///
/// # Preconditions
/// Those of [`laid_in_reach`]; the point at `from` lies within the reach that many turns on as well.
///
/// # Cost
/// That of [`laid_in_reach`], and off the main turn that of [`FlatImage::moved`].
fn turned_in_reach(
    turns: Turns,
    turn: i32,
    image: &FlatImage,
    (u0, u1): (f64, f64),
    from: f64,
    failed: impl Fn() -> FeatureError,
) -> Result<Vec<MappedCurve>, FeatureError> {
    if turn == 0 {
        return laid_in_reach(turns, image, (u0, u1), from, failed);
    }
    let along = compare_exact(u0, u1, "the ends of a range of a curve, distinct") == Ordering::Less;
    let range = if along { (u0, u1) } else { (u1, u0) };
    let moved = image.moved(&turns.power(turn), range).ok_or_else(&failed)?;
    laid_in_reach(turns, &moved, (u0, u1), from, failed)
}

/// Gives every point and every curve of `sources` that lies at several places one at each: in the flat of a Surface
/// Sketch a Vertex or a point of another sketch lies once on every turn the curves through it are laid on, and an Edge
/// that bounds the flat on both its sides (a sharp Edge between two of its Faces) lies there twice. A point or a
/// curve keyed `Projected` by its source alone and met at several places (apart by more than the linear resolution;
/// a curve by the point in the middle of its range) is ranked from [`FIRST_NUMBER`] by its place, in the order the
/// sources meet its places, the centre and the middle of a curve with it; one at a single place keeps its key.
///
/// # Cost
/// O(keys · distinct keys) to find the places, no allocation per key beyond the lists of places.
fn ranked_by_place(sources: &mut [Source]) {
    let curves = sources.iter_mut().filter_map(|source| match source {
        Source::Curve(curve) => {
            let middle = curve.curve.eval((curve.t0 + curve.t1) / 2.0);
            Some((vec![&mut curve.key, &mut curve.center, &mut curve.mid], middle))
        }
        Source::Point(..) => None,
    });
    ranked_slots(curves.collect());
    ranked_slots(
        point_slots(sources)
            .into_iter()
            .map(|(key, at)| (vec![key], at))
            .collect(),
    );
}

/// Ranks the keys of `slots` by place ([`ranked_by_place`]): each slot is the keys of one object, the first its own
/// (`Projected` by its source alone where it is ranked), with the point that tells its place.
fn ranked_slots(slots: Vec<(Vec<&mut DerivedKey>, Vec3)>) {
    let unranked = |key: &DerivedKey| key.role == Token::Projected && key.rank == NO_RANK;
    let mut places: Vec<(DerivedKey, Vec<Vec3>)> = Vec::new();
    let mut met = Vec::with_capacity(slots.len());
    for (keys, at) in &slots {
        if !unranked(keys[0]) {
            met.push(None);
            continue;
        }
        let k = match places.iter().position(|(seen, _)| seen == keys[0]) {
            Some(k) => k,
            None => {
                places.push((keys[0].clone(), Vec::new()));
                places.len() - 1
            }
        };
        let at_places = &mut places[k].1;
        let place = match at_places.iter().position(|p| p.coincides(*at, LINEAR_RESOLUTION)) {
            Some(place) => place,
            None => {
                at_places.push(*at);
                at_places.len() - 1
            }
        };
        met.push(Some((k, place)));
    }
    for ((keys, _), met) in slots.into_iter().zip(met) {
        let Some((k, place)) = met else { continue };
        if places[k].1.len() > 1 {
            let rank = FIRST_NUMBER + u32::try_from(place).expect("a key lies at fewer places than u32 counts");
            for key in keys {
                key.rank = rank;
            }
        }
    }
}

/// The points of `sources` in their order, by key and place: the ends of every curve, then every point.
fn point_slots(sources: &mut [Source]) -> Vec<(&mut DerivedKey, Vec3)> {
    let mut slots = Vec::new();
    for source in sources {
        match source {
            Source::Curve(curve) => {
                if let Some(ends) = &mut curve.ends {
                    slots.extend(ends.iter_mut().map(|(key, at)| (key, *at)));
                }
            }
            Source::Point(key, at) => slots.push((key, *at)),
        }
    }
    slots
}

/// What an object of a state offers a derivation: curves (an edge, the edges of a face, an entity of a sketch) or a
/// point (a vertex, a point of a sketch or a point entity), by key and place in the world (in the flat of a Surface
/// Sketch, by key and place there). A curve is boxed: it is several times the size of a point.
enum Source {
    Curve(Box<CurveSource>),
    Point(DerivedKey, Vec3),
}

/// How far short of the true one a distance from the plane of a sketch may fall that is shown to the user
/// ([`State::beside_plane`]): a tenth of the linear resolution, below which two places are one for the kernel.
const BESIDE_ACCURACY: f64 = LINEAR_RESOLUTION / 10.0;

/// The nearest and the farthest distance from 0 of what reaches from the height `lo` to the height `hi`, continuously.
fn distances(lo: f64, hi: f64) -> [f64; 2] {
    // How far 0 lies below the range, and above it.
    let above = larger_exact(
        lo,
        0.0,
        "the lower end of a range against 0, where a tie changes nothing",
    );
    let below = larger_exact(
        -hi,
        0.0,
        "the upper end of a range against 0, where a tie changes nothing",
    );
    [
        larger_exact(
            above,
            below,
            "the distances of 0 below and above a range, of which one is 0",
        ),
        larger_exact(
            lo.abs(),
            hi.abs(),
            "the distances of both ends of a range, where a tie changes nothing",
        ),
    ]
}

/// The curves among `sources`, in their order.
fn curves_among(sources: &[Source]) -> impl Iterator<Item = &CurveSource> {
    sources.iter().filter_map(|source| match source {
        Source::Curve(curve) => Some(&**curve),
        Source::Point(..) => None,
    })
}

/// Where a derivation lays the objects it takes: into space (and from there into the plane of its sketch), or into the
/// flat of a Surface Sketch (see the module).
#[derive(Clone, Copy)]
enum Target<'a> {
    Space,
    Flat(Flat<'a>),
}

impl<'a> Target<'a> {
    /// The flat of the Faces `faces` with the sources among `turned` on their turns ([`Flat`]); space without Faces.
    fn on(faces: Option<&'a SurfacePlacement>, turned: &'a [(Name, i32)]) -> Target<'a> {
        faces.map_or(Target::Space, |faces| Target::Flat(Flat { faces, turned }))
    }
}

/// The flat of a Surface Sketch with the turns on which the sketch has what a derivation takes.
#[derive(Clone, Copy)]
struct Flat<'a> {
    /// The Faces of the sketch.
    faces: &'a SurfacePlacement,
    /// The sources that lie on another turn than the main one, each with its turn ([`Sketch::turned_sources`]).
    turned: &'a [(Name, i32)],
}

impl Flat<'_> {
    /// The point `at` of the main turn, taken from the object named `source`, on the turn of that object.
    fn point(&self, source: &Name, at: Vec3) -> Vec3 {
        match turn_of(self.turned, source) {
            0 => at,
            turn => {
                let turns = self.faces.flattening().turns();
                turns.power(turn).apply(at.xy()).with_z(at.z)
            }
        }
    }

    /// The image `image` of a curve of patch `f` taken from the object named `source`, laid on the main turn at its
    /// parameter `from`, on the turn of that object and within the reach ([`turned_in_reach`]).
    fn image(
        &self,
        source: &Name,
        f: usize,
        image: &FlatImage,
        ends: (f64, f64),
        from: f64,
    ) -> Result<Vec<MappedCurve>, FeatureError> {
        let (turns, turn) = (self.faces.flattening().turns(), turn_of(self.turned, source));
        turned_in_reach(turns, turn, image, ends, from, || self.faces.flattening_fails(f))
    }
}

/// The key of the centre, the middle or an end of the image (`role`) of an entity of a sketch: the image of the centre
/// or the middle the entity is built on, else that role of the entity. Into a flat a point of a sketch could lie at
/// another place for every turn its curves are laid on, so there its curve tells it apart.
fn entity_point_key(sketch: &Sketch, e: EntityId, role: Token, target: Target<'_>) -> DerivedKey {
    let entity = sketch.entity(e);
    let built_on = match role {
        Token::Center => entity.geometry.center(),
        Token::Mid => entity.geometry.mid(),
        Token::Start | Token::End => None,
        _ => panic!("a curve has a centre, a middle and ends, no point in the role {role:?}"),
    };
    match (target, built_on) {
        (Target::Space, Some(&point)) => projected(&sketch.point(point).name),
        (Target::Space, None) | (Target::Flat(_), _) => DerivedKey::new(role, vec![entity.name.clone()]),
    }
}

impl State {
    /// What a derivation of kind `kind` yields from the objects `hits` of this state for a sketch of `space` in
    /// `frame` (the frame of the sketch): in a planar sketch in its plane z = 0, see the module for `Convert` and
    /// `Silhouette`, [`Derived::offset`] for `Offset` (of
    /// the projection), and for `Intersection` the points where the curves cross the plane, keyed `Pierce` by their
    /// curve and ranked in the order along it where one curve crosses more than once. The order of the result follows
    /// the order of `hits` and, for a face or a region, of its loops and lanes; points and entities each occur once.
    /// The objects of a sketch are taken where their sketch puts them into space, those of a Surface Sketch as their
    /// images on its Faces, a curve across Edges as a chain of pieces ([`chain_sources`]). For a Surface Sketch on the
    /// Faces `faces` everything is laid into its flat instead (see the module): Convert as it is laid there, Offset
    /// the offset of that.
    ///
    /// # Preconditions
    /// The objects live in this state and are of kinds the derivation accepts ([`DerivationKind::accepts`]); the kind
    /// is not the boundary, which takes nothing from objects ([`boundary_derived`] yields it); a sketch on `faces` is
    /// planar, in their frame.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with [`SketchError::LeavesFaces`] for an object of a Surface Sketch whose image leaves
    /// its Faces, and the error of its image ([`crate::SketchPlace::whole_image`]), and with
    /// [`SketchError::WrongEntityKind`] for a region of a Surface Sketch, whose loops lie on its Faces and in no
    /// plane that would carry them; for a Surface Sketch,
    /// [`SketchError::NotOnFaces`] for the first object that does not lie on its Faces, [`SketchError::PlanarOnly`]
    /// for Intersection and Silhouette and [`SketchError::SpatialOnly`] for Plane, and
    /// [`ParameterError::FlatteningFails`] where a piece cannot be laid into the flat;
    /// [`FeatureError::Sketch`] with the error of an offset that degenerates; [`FeatureError::Parameter`] with
    /// [`ParameterError::ProjectionUnsupported`] (`Convert`, `Offset`) for the first curve, of a face among them, on a
    /// surface whose image cannot be fitted (the image of any other curve is an entity, a fixed curve where it is no
    /// line or conic),
    /// [`ParameterError::PierceFailed`] (`Intersection`) for the first curve whose crossings with the plane cannot be
    /// found, [`ParameterError::SilhouetteUnsupported`] for a face whose surface has no supported silhouette and
    /// [`ParameterError::SectionFailed`] where that or a cut with the plane cannot be found. In a
    /// spatial sketch: [`ParameterError::ProjectionUnsupported`] for a curve on a surface that cannot be fitted, and
    /// [`FeatureError::Sketch`] with [`SketchError::PlanarOnly`] for every kind but `Convert`.
    ///
    /// # Cost
    /// O(1) per curve, point and face: a projection, the crossings with the plane or the generators of a silhouette,
    /// and a few lookups among the points yielded so far, O(points) each; for an offset that of [`Derived::offset`].
    pub fn derived(
        &self,
        kind: DerivationKind,
        hits: &[Located],
        frame: &Frame,
        space: SketchSpace,
        faces: Option<&SurfacePlacement>,
    ) -> Result<Derived, FeatureError> {
        self.derived_into(kind, hits, frame, space, Target::on(faces, &[]), &[])
    }

    /// What a derivation yields for the sketch `sketch` from the objects `hits` now, as [`State::derived`]: for one the
    /// sketch has already with the wholes of the curves the sketch uses that are in several pieces now
    /// ([`Derived::wholes`]), and in a Surface Sketch with what the sketch has of the objects on the turn nearest to
    /// where the sketch has it ([`Sketch::turned_sources`]). An offset, which is made of the pieces as they meet, has
    /// no wholes.
    ///
    /// # Parameters
    /// - `kind`, `hits`: as for [`State::derived`].
    /// - `sketch`: the sketch as it was solved last.
    /// - `frame`, `faces`: the frame of the sketch and its Faces laid flat, as they are now.
    /// - `derivation`: the derivation; none for one the sketch has not yet.
    ///
    /// # Returns
    /// The yield with its wholes.
    ///
    /// # Preconditions
    /// Those of [`State::derived`]; the derivation exists in the sketch.
    ///
    /// # Errors
    /// Those of [`State::derived`]; a whole that has no image is left out.
    ///
    /// # Cost
    /// That of [`State::derived`], twice where something of a Surface Sketch lies on another turn than the main one;
    /// per object the sketch uses something of ([`Sketch::sources_in_use`]) that is in pieces its relations to the
    /// objects of today and the image of the whole.
    pub fn derived_for(
        &self,
        kind: DerivationKind,
        hits: &[Located],
        sketch: &Sketch,
        frame: &Frame,
        faces: Option<&SurfacePlacement>,
        derivation: Option<DerivationId>,
    ) -> Result<Derived, FeatureError> {
        let in_use = derivation.map_or(Vec::new(), |id| sketch.sources_in_use(id));
        let derived = |turned: &[(Name, i32)]| {
            let target = Target::on(faces, turned);
            self.derived_into(kind, hits, frame, sketch.space(), target, &in_use)
        };
        let on_main_turn = derived(&[])?;
        let Some(faces) = faces else {
            return Ok(on_main_turn);
        };
        let turned = sketch.turned_sources(derivation, &on_main_turn, &faces.flattening().turns(), self);
        match turned.is_empty() {
            true => Ok(on_main_turn),
            false => derived(&turned),
        }
    }

    /// What a derivation yields from the objects `hits` of this state for a sketch that knows them by other names than
    /// this state does, e.g. a sketch of another part of an assembly, as [`State::derived_for`] for a sketch on no
    /// Faces: the caller says by the names of this state what the sketch uses.
    ///
    /// # Parameters
    /// - `kind`, `hits`, `space`: as for [`State::derived`].
    /// - `frame`: the frame of the sketch in the coordinates of this state.
    /// - `in_use`: what the sketch uses of the derivation ([`Sketch::sources_in_use`]), by the names in this state and
    ///   sorted; empty for a derivation the sketch has not yet.
    ///
    /// # Returns
    /// The yield with its wholes, under the names of this state.
    ///
    /// # Preconditions
    /// Those of [`State::derived`].
    ///
    /// # Errors
    /// Those of [`State::derived`]; a whole that has no image is left out.
    ///
    /// # Cost
    /// That of [`State::derived_for`].
    pub fn derived_using(
        &self,
        kind: DerivationKind,
        hits: &[Located],
        frame: &Frame,
        space: SketchSpace,
        in_use: &[SourceInUse],
    ) -> Result<Derived, FeatureError> {
        self.derived_into(kind, hits, frame, space, Target::on(None, &[]), in_use)
    }

    /// How far the objects `hits` lie beside the plane z = 0 of `frame`, into which `Convert` projects them: the nearest
    /// and the farthest distance of their points and curves, a curve over the range of its piece only. The nearest is 0
    /// where a curve crosses the plane.
    ///
    /// # Returns
    /// [nearest, farthest], each reached by the objects within [`BESIDE_ACCURACY`]; none where everything lies in the
    /// plane within the linear resolution, and for no objects.
    ///
    /// # Errors
    /// Those of [`State::derived`] for an entity of a Surface Sketch that has no image in space.
    ///
    /// # Cost
    /// Per curve that of [`Curve::extent_along_tightly`].
    pub fn beside_plane(&self, hits: &[Located], frame: &Frame) -> Result<Option<[f64; 2]>, FeatureError> {
        let level = frame.origin().dot(frame.z());
        let mut beside: Option<[f64; 2]> = None;
        for &hit in hits {
            for source in self.sources_of(hit, Target::Space)? {
                let (lo, hi) = match source {
                    Source::Point(_, at) => (at.dot(frame.z()), at.dot(frame.z())),
                    Source::Curve(c) => c.curve.extent_along_tightly(c.t0, c.t1, frame.z(), BESIDE_ACCURACY),
                };
                let [near, far] = distances(lo - level, hi - level);
                beside = Some(match beside {
                    None => [near, far],
                    Some([nearest, farthest]) => [
                        smaller_exact(
                            nearest,
                            near,
                            "distances shown to the user, where a tie changes nothing",
                        ),
                        larger_exact(
                            farthest,
                            far,
                            "distances shown to the user, where a tie changes nothing",
                        ),
                    ],
                });
            }
        }
        Ok(
            beside.filter(|&[_, farthest]| match classify(farthest, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => false,
                Comparison::Greater => true,
            }),
        )
    }

    /// What a derivation yields laid into `target` ([`State::derived`]), with the wholes of the objects `in_use`, by
    /// the names the sketch knows them by and sorted ([`State::derived_for`]).
    fn derived_into(
        &self,
        kind: DerivationKind,
        hits: &[Located],
        frame: &Frame,
        space: SketchSpace,
        target: Target<'_>,
        in_use: &[SourceInUse],
    ) -> Result<Derived, FeatureError> {
        // What the objects offer; with `cuts`, a face also the curves in which it meets the plane of the sketch.
        let sources_with = |cuts: bool| -> Result<Vec<Source>, FeatureError> {
            let mut sources = Vec::new();
            for &hit in hits {
                sources.extend(self.sources_of(hit, target)?);
                if let (true, Located::Face(face)) = (cuts, hit) {
                    sources.extend(self.cut_sources(face, frame).map_err(FeatureError::Parameter)?);
                }
            }
            Ok(sources)
        };
        let sources = || sources_with(false);
        // The offset of what `Convert` yields, with the areas beside its curves where they decide its sides.
        let offset = |yielded: Derived, distance: f64, sides: OffsetSides| -> Result<Derived, FeatureError> {
            let beside = match sides {
                OffsetSides::AwayFromAreas => self.areas_beside(hits, frame, target)?,
                OffsetSides::LeftOfOrder => Vec::new(),
            };
            yielded.offset(distance, &beside).map_err(FeatureError::Sketch)
        };
        if matches!(target, Target::Flat(_)) {
            return match kind {
                DerivationKind::Convert => self.imaged_in_flat(sources()?, in_use),
                DerivationKind::Offset { distance, sides } => {
                    offset(self.imaged_in_flat(sources()?, &[])?, distance, sides)
                }
                DerivationKind::Intersection | DerivationKind::Silhouette => {
                    Err(FeatureError::Sketch(SketchError::PlanarOnly(None)))
                }
                DerivationKind::Plane => Err(FeatureError::Sketch(SketchError::SpatialOnly(self.name_of(hits[0])))),
                DerivationKind::Boundary => panic!("the boundary is yielded by the Faces of a Surface Sketch"),
            };
        }
        if space == SketchSpace::Spatial {
            return match kind {
                DerivationKind::Convert => self.imaged(sources()?, in_use, frame, in_space),
                DerivationKind::Plane => self.fixed_planes(hits, frame),
                DerivationKind::Boundary => panic!("the boundary is yielded by the Faces of a Surface Sketch"),
                DerivationKind::Offset { .. } | DerivationKind::Intersection | DerivationKind::Silhouette => {
                    Err(FeatureError::Sketch(SketchError::PlanarOnly(None)))
                }
            };
        }
        match kind {
            DerivationKind::Convert => self.imaged(sources_with(true)?, in_use, frame, projection),
            DerivationKind::Offset { distance, sides } => {
                let yielded = projection(sources_with(true)?, frame).map_err(FeatureError::Parameter)?;
                offset(yielded, distance, sides)
            }
            DerivationKind::Intersection => crossings(&sources()?, frame).map_err(FeatureError::Parameter),
            DerivationKind::Silhouette => {
                let sources = self.silhouettes(hits, frame).map_err(FeatureError::Parameter)?;
                self.imaged(sources, in_use, frame, projection)
            }
            DerivationKind::Plane => Err(FeatureError::Sketch(SketchError::SpatialOnly(self.name_of(hits[0])))),
            DerivationKind::Boundary => panic!("the boundary is yielded by the Faces of a Surface Sketch"),
        }
    }

    /// What `image` makes of the sources in the frame `frame` of a sketch, with what it makes of the wholes of the
    /// objects `in_use` that are in several pieces among them ([`wholes::wholes`], [`Derived::wholes`]).
    ///
    /// # Errors
    /// Those of `image` for the sources; a whole that has no image is left out.
    ///
    /// # Cost
    /// That of `image`, and of [`wholes::wholes`].
    fn imaged(
        &self,
        sources: Vec<Source>,
        in_use: &[SourceInUse],
        frame: &Frame,
        image: fn(Vec<Source>, &Frame) -> Result<Derived, ParameterError>,
    ) -> Result<Derived, FeatureError> {
        let wholes = wholes::wholes(&sources, in_use, |had, now| had.relate(now, self).relation);
        let mut derived = image(sources, frame).map_err(FeatureError::Parameter)?;
        derived.wholes = offered(wholes, derived.space, |whole| image(vec![whole], frame));
        Ok(derived)
    }

    /// What the sources laid into the flat of a Surface Sketch yield there, those of one key ranked by their places
    /// ([`ranked_by_place`]), with the wholes of the objects `in_use` that are in several pieces among them
    /// ([`State::imaged`]). The images of the pieces of one Edge lie on one curve of the flat where a line or a circle
    /// is the image of the whole; those fitted each for itself have no whole.
    ///
    /// # Errors
    /// Those of [`projection`].
    fn imaged_in_flat(&self, mut sources: Vec<Source>, in_use: &[SourceInUse]) -> Result<Derived, FeatureError> {
        ranked_by_place(&mut sources);
        self.imaged(sources, in_use, &Frame::WORLD, projection)
    }

    /// The faces and regions among `hits` along the curves that `Convert` takes from them for a sketch in `frame`, in
    /// the plane of the sketch, numbered by their places in `hits` ([`Derived::offset`]): per curve of a region, and
    /// per lane of a face along an Edge (two where the face lies on both sides of it, as at a seam), the middle of the
    /// curve, the direction into the area there, and in space how far the ends and the middles of the curves around the
    /// area lie from the tangent there at most. An Edge, an entity and a construction curve among `hits` bound no area.
    ///
    /// # Errors
    /// Those of [`State::sources_of`].
    ///
    /// # Cost
    /// That of [`State::sources_of`], and per lane a normal, a lookup of its Edge by its name and a distance per curve
    /// around its area.
    fn areas_beside(
        &self,
        hits: &[Located],
        frame: &Frame,
        target: Target<'_>,
    ) -> Result<Vec<AreaBeside>, FeatureError> {
        let mut beside = Vec::new();
        let middle = |curve: &CurveSource| (curve.t0 + curve.t1) / 2.0;
        // The direction to the left of a curve at its middle, seen against `normal`.
        let left = |curve: &CurveSource, normal: Vec3| {
            let along = curve.curve.derivative(middle(curve)).normalized();
            along.map_or(Vec3::ZERO, |along| normal.cross(along))
        };
        // The ends and the middles of the curves around an area.
        let around = |sources: &[Source]| -> Vec<Vec3> {
            let places = |curve: &CurveSource| [curve.t0, middle(curve), curve.t1].map(|t| curve.curve.eval(t));
            curves_among(sources).flat_map(places).collect()
        };
        // How far these lie from the tangent of a curve at its middle at most.
        let reach = |curve: &CurveSource, around: &[Vec3]| {
            let at = curve.curve.eval(middle(curve));
            let along = curve.curve.derivative(middle(curve)).normalized();
            let across = |p: &Vec3| along.map_or(0.0, |along| (*p - at).perpendicular_to(along).length());
            let farther = |a, b| larger_exact(a, b, "an upper bound of distances, which a tie does not change");
            around.iter().map(across).fold(0.0, farther)
        };
        let mut push = |area: usize, curve: &CurveSource, into: Vec3, around: &[Vec3]| {
            let at = curve.curve.eval(middle(curve));
            let (at, into, reach) = match target {
                Target::Space => (frame.local(at), frame.local_vector(into), reach(curve, around)),
                // Every area lies in the flat: the direction into it is known from its lane.
                Target::Flat(_) => (at, into, f64::INFINITY),
            };
            beside.push(AreaBeside {
                area,
                key: curve.key.clone(),
                at: at.xy().with_z(0.0),
                into: into.xy().with_z(0.0),
                reach,
            });
        };
        for (area, &hit) in hits.iter().enumerate() {
            match hit {
                Located::Face(face) => {
                    let face = self.world().face(face);
                    let mut lanes: BTreeMap<Name, Vec<LaneRef<'_>>> = BTreeMap::new();
                    for lane in face.loops().flat_map(|lp| lp.lanes()) {
                        let edge = self.name_of(Located::Edge(lane.edge().id()));
                        lanes.entry(edge).or_default().push(lane);
                    }
                    let sources = self.sources_of(hit, target)?;
                    let around = around(&sources);
                    for curve in curves_among(&sources) {
                        for lane in lanes.get(&curve.name).into_iter().flatten() {
                            // The flat looks at a Face against its normal, where the Face lies left of its lanes.
                            let into = match (target, lane.direction()) {
                                (Target::Space, _) => lane.inward(middle(curve)),
                                (Target::Flat(_), Direction::Along) => left(curve, Vec3::Z),
                                (Target::Flat(_), Direction::Against) => -left(curve, Vec3::Z),
                            };
                            push(area, curve, into, &around);
                        }
                    }
                }
                Located::Region(s, r) => {
                    // A region lies left of its loops.
                    let entry = self.sketch_at(s);
                    let region = &entry.regions[r as usize];
                    let normal = entry.region_to_world(region).apply_direction(Vec3::Z);
                    let sources = self.sources_of(hit, target)?;
                    let pieces = region_pieces(region);
                    let around = around(&sources);
                    for (curve, piece) in curves_among(&sources).zip(pieces) {
                        let left = left(curve, normal);
                        push(area, curve, if piece.segment.reversed { -left } else { left }, &around);
                    }
                }
                _ => {}
            }
        }
        Ok(beside)
    }

    /// The planes of construction planes and planar faces among `hits` as fixed planes of a spatial sketch in `frame`
    /// (`Plane`), each keyed `Plane` by its source, as [`ChosenPlane::of_located`] takes the plane of each.
    ///
    /// # Errors
    /// [`ParameterError::NotPlanarFace`] for the first face whose surface is no plane.
    ///
    /// # Cost
    /// O(1) per construction plane, a box per face.
    fn fixed_planes(&self, hits: &[Located], frame: &Frame) -> Result<Derived, FeatureError> {
        let mut yielded = Yield {
            frame,
            derived: Derived::in_space(SketchSpace::Spatial),
        };
        for &hit in hits {
            let plane = ChosenPlane::of_located(self, hit)?;
            yielded.entity(
                DerivedKey::new(Token::Plane, vec![self.name_of(hit)]),
                EntityGeometry::FixedPlane(FixedPlaneEntity {
                    origin: frame.local(plane.origin),
                    normal: frame.local_vector(plane.normal),
                }),
            );
        }
        Ok(yielded.derived)
    }

    /// The edges of this state and the curves of its shown sketches as curves a pointer in a sketch snaps to: each as
    /// `Convert` takes it into the sketch, projected into the plane z = 0 of `frame` for a planar one and as it is for
    /// a spatial one, named by the edge or the entity, with the points of it an operation names by that object: the
    /// middle of a straight image, in space also that of a fixed curve with two ends, and the centre and the middle of
    /// the curve where `Convert` yields them ([`State::point_in_role`]), and in a plane the places where the curve
    /// pierces it, as `Intersection` yields them. So what is offered is what an operation that names it gets. An object that cannot be taken, or is seen as a point, offers nothing.
    ///
    /// An operation takes the first curve for an object whose image is in several pieces, so that one is offered.
    ///
    /// Of a sketch, the entities the model view draws: those that are no construction geometry and no point entity, of
    /// the sketches that are not hidden.
    ///
    /// # Parameters
    /// - `frame`, `space`: the frame and the kind of the sketch.
    /// - `hidden`: the names of the hidden features; a sketch among them offers nothing.
    ///
    /// # Returns
    /// The curves: first those of the edges, ascending by the ID of the edge, then those of the sketches in the order
    /// of their features, each ascending by the ID of the entity.
    ///
    /// # Cost
    /// One projection and the crossings with the plane
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsCurve::plane_crossings`]) per edge of the world and per curve of a
    /// shown sketch, in space instead a few lengths of each
    /// that is a fixed curve; O(sketches · hidden) to leave out the hidden sketches; the list is allocated.
    pub fn snap_curves(&self, frame: &Frame, space: SketchSpace, hidden: &[&Name]) -> Vec<SnapCurve> {
        let edges = self.world().edges().iter().map(|(id, _)| Located::Edge(id));
        let entities = self
            .sketches()
            .enumerate()
            .filter(|(_, entry)| !hidden.contains(&&entry.name))
            .flat_map(|(s, entry)| {
                let drawn = entry.sketch.entities();
                let drawn = drawn.filter(|(_, e)| !e.construction && !matches!(e.geometry, EntityGeometry::Point(_)));
                drawn.map(move |(e, _)| Located::SketchEntity(sketch_index(s), e))
            });
        edges
            .chain(entities)
            .filter_map(|object| self.snap_curve(object, frame, space))
            .collect()
    }

    /// The first curve `Convert` takes from `object` with the points an operation can name by it (see
    /// [`State::snap_curves`]); none for an object without an image or with a point as its image.
    ///
    /// # Preconditions
    /// `object` is an edge or an entity of a sketch with a curve.
    fn snap_curve(&self, object: Located, frame: &Frame, space: SketchSpace) -> Option<SnapCurve> {
        let sources = self.sources_of(object, Target::Space).ok()?;
        let Source::Curve(curve) = sources.first()? else {
            return None;
        };
        let source = curve.source_points(frame);
        let is_straight = matches!(curve.curve, Curve::Line(_));
        let (in_world, range) = (curve.curve.clone(), (curve.t0, curve.t1));
        // A curve whose crossings cannot be found offers none, as an operation that takes one is refused.
        let pierced = match space {
            SketchSpace::Planar => crossings(&sources, frame).unwrap_or_default(),
            SketchSpace::Spatial => Derived::default(),
        };
        let taken = match space {
            SketchSpace::Planar => projection,
            SketchSpace::Spatial => in_space,
        };
        let derived = taken(sources, frame).ok()?;
        let at = |&point: &usize| derived.points[point].position;
        let geometry = derived.entities.first()?.geometry.map(at);
        let name = self.name_of(object);
        let offered = |position: Vec3, seen: Vec3, kind: SnapKind| SnapPoint {
            position,
            seen,
            kind,
            turn: 0,
        };
        let mut points = Vec::new();
        match &geometry {
            EntityGeometry::Point(_) => return None,
            EntityGeometry::Line(line) => {
                // The middle of a line between the outermost points of a curve seen edge on is that of no curve.
                let position = (line.start + line.end) * 0.5;
                let seen = if is_straight { source.middle } else { position };
                points.push(offered(position, seen, SnapKind::Midpoint { curve: name.clone() }));
                if !is_straight {
                    let ends = [(line.start, SegmentEnd::Start), (line.end, SegmentEnd::End)];
                    let places = outermost_places(&in_world, range, frame, [line.start, line.end]);
                    points.extend(ends.into_iter().zip(places).map(|((position, end), seen)| {
                        let curve = name.clone();
                        offered(position, seen, SnapKind::Outermost { curve, end })
                    }));
                }
            }
            // In a plane the middle of the image is that of no place of the curve a pointer could look for.
            EntityGeometry::FixedCurve(fixed) if space == SketchSpace::Spatial && fixed.ends.is_some() => {
                if let Ok(middle) = fixed.middle() {
                    let position = fixed.curve.eval(middle);
                    points.push(offered(position, position, SnapKind::Midpoint { curve: name.clone() }));
                }
            }
            _ => {}
        }
        let in_role = |role: Token| self.point_in_role(object, role, None, &derived).as_ref().map(at);
        if let Some(position) = in_role(Token::Mid) {
            let kind = SnapKind::ArcMiddle { curve: name.clone() };
            points.push(offered(position, source.middle, kind));
        }
        if let Some(position) = in_role(Token::Center) {
            let kind = SnapKind::Center { curve: name.clone() };
            points.push(offered(position, source.center.unwrap_or(position), kind));
        }
        points.extend(pierced.points.iter().map(|p| {
            let kind = SnapKind::Pierce { curve: name.clone() };
            offered(p.position, p.position, kind)
        }));
        Some(SnapCurve { name, geometry, points })
    }

    /// The silhouettes of the faces among `hits` seen along the normal of `frame` (see the module), as sources keyed
    /// `Side` by the face, ranked by their angle where there are two, their ends keyed `Start` and `End` and the centre
    /// and the middle of one seen along the axis `Center` and `Mid` the same way.
    ///
    /// # Errors
    /// [`ParameterError::SilhouetteUnsupported`] for a face whose surface has no supported silhouette;
    /// [`ParameterError::SectionFailed`] where the places at which a generator meets the boundary of the face cannot be
    /// found.
    ///
    /// # Cost
    /// Per face a box of it, and per generator its crossings with the edges of the face.
    fn silhouettes(&self, hits: &[Located], frame: &Frame) -> Result<Vec<Source>, ParameterError> {
        let mut sources = Vec::new();
        for &hit in hits {
            let Located::Face(f) = hit else {
                panic!("a silhouette takes faces");
            };
            let face = self.world().face(f);
            let name = face.name().clone();
            let cylinder = match face.surface() {
                Surface::Plane(_) => continue,
                Surface::Cylinder(cylinder) => cylinder,
                Surface::Cone(_)
                | Surface::Sphere(_)
                | Surface::Torus(_)
                | Surface::Nurbs(_)
                | Surface::Subd(_)
                | Surface::Extrusion(_)
                | Surface::Blend(_)
                | Surface::Sweep(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Offset(_) => {
                    return Err(ParameterError::SilhouetteUnsupported { face: name });
                }
            };
            let uv = face.uv_box();
            let (u0, u1, v0, v1) = (uv.min.x, uv.max.x, uv.min.y, uv.max.y);
            let axis = cylinder.frame();
            let n = frame.z();
            let at = |u: f64, v: f64| cylinder.eval(u, v);
            let side = |curve: Curve, (t0, t1): (f64, f64), closed: bool, rank: u32| {
                let in_role = |role: Token| DerivedKey::of_rank(role, vec![name.clone()], rank);
                let ends = [(Token::Start, curve.eval(t0)), (Token::End, curve.eval(t1))];
                Source::Curve(Box::new(CurveSource {
                    name: name.clone(),
                    key: in_role(Token::Side),
                    curve,
                    t0,
                    t1,
                    tol: LINEAR_RESOLUTION,
                    ends: (!closed).then(|| ends.map(|(role, at)| (in_role(role), at))),
                    center: in_role(Token::Center),
                    mid: in_role(Token::Mid),
                    on_faces: None,
                    faces: Vec::new(),
                }))
            };
            let size = face.bounding_box(&Transform::IDENTITY).diagonal();
            if axis.z().is_parallel_within(n, size, LINEAR_RESOLUTION) {
                // Seen along the axis: the circle of the cylinder, or the arc the face covers. A face whose angle
                // reaches a full turn within the angular resolution covers the whole circle; a box wider than a turn
                // covers it as well.
                let full = match compare_with_tolerance(u1 - u0, TAU, ANGULAR_RESOLUTION) {
                    Comparison::Less => false,
                    Comparison::Within | Comparison::Greater => true,
                };
                let around = Frame::from_axes(axis.origin() + axis.z() * v0, axis.x(), axis.y(), axis.z());
                let circle = Curve::Circle(Circle::new(around, cylinder.radius()));
                sources.push(side(circle, (u0, if full { u0 + TAU } else { u1 }), full, NO_RANK));
                continue;
            }
            // The generators where r(u) · n = 0: cos u (x · n) + sin u (y · n) = 0, half a period apart.
            let first = atan2(-axis.x().dot(n), axis.y().dot(n));
            let mut generators: Vec<f64> = [first, first + PI]
                .into_iter()
                .map(|u| representative_from(u, u0, TAU))
                // The representative lies at or after u0, so a generator is never before the range of the face; one
                // at its end within the parameter resolution lies on the boundary of the face and is its outline.
                .filter(|&u| match Range::new(u0, u1).holds(u) {
                    Placement::Before | Placement::Beyond => false,
                    Placement::Within => true,
                })
                .collect();
            generators.sort_by(|a, b| {
                compare_exact(
                    *a,
                    *b,
                    "the order of the generators, which ranks their names; an order with a tolerance would not be \
                     transitive, and the two lie half a turn apart",
                )
            });
            let ranked = generators.len() > 1;
            for (rank, u) in (FIRST_NUMBER..).zip(generators) {
                let along = Curve::Line(Line::new(at(u, 0.0), axis.z()));
                let on_surface = PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
                let on_face = face
                    .stretches(&along, &on_surface, v0, v1, LINEAR_RESOLUTION)
                    .map_err(|e| ParameterError::SectionFailed {
                        face: name.clone(),
                        near: e.near(),
                    })?;
                // One line across the gaps between them.
                let (Some(first), Some(last)) = (on_face.first(), on_face.last()) else {
                    continue;
                };
                let (a, b) = (at(u, first.t0), at(u, last.t1));
                // One as short as a point is no outline.
                let seen = |p: Vec3| frame.local(p).xy();
                if let (false, Some((line, length))) =
                    (seen(a).coincides(seen(b), LINEAR_RESOLUTION), Line::from_to(a, b))
                {
                    let rank = if ranked { rank } else { NO_RANK };
                    sources.push(side(Curve::Line(line), (0.0, length), false, rank));
                }
            }
        }
        Ok(sources)
    }

    /// The curves in which the surface of the face meets the plane z = 0 of `frame`, within the face, as sources
    /// keyed `Section` by the face, ranked by their place where there are several; the points at the ends of one that
    /// is not closed keyed `Start` and `End` the same way. None for a face that lies in the plane or that the plane
    /// does not reach ([`FaceAlgorithmsFaceRef::section`]).
    ///
    /// # Errors
    /// [`ParameterError::SectionFailed`] where the intersection of the face with the plane fails.
    ///
    /// # Cost
    /// One intersection of the surface of the face with the plane and an intersection of every edge with it.
    fn cut_sources(&self, face: FaceId, frame: &Frame) -> Result<Vec<Source>, ParameterError> {
        let face = self.world().face(face);
        let name = face.name().clone();
        let mut pieces = face
            .section(&Plane::new(*frame))
            .map_err(|e| ParameterError::SectionFailed {
                face: name.clone(),
                near: e.near(),
            })?;
        // In the order of their places, so that a cut keeps its rank while the model changes elsewhere.
        pieces.sort_by_key(|piece| node_key(piece.curve.eval((piece.t0 + piece.t1) / 2.0)));
        let single = pieces.len() == 1;
        Ok(pieces
            .into_iter()
            .enumerate()
            .map(|(i, piece)| {
                let rank = match single {
                    true => NO_RANK,
                    false => FIRST_NUMBER + u32::try_from(i).expect("a face has fewer cuts than u32 counts"),
                };
                let in_role = |role: Token| DerivedKey::of_rank(role, vec![name.clone()], rank);
                let ends = (!piece.closed).then(|| {
                    [
                        (in_role(Token::Start), piece.curve.eval(piece.t0)),
                        (in_role(Token::End), piece.curve.eval(piece.t1)),
                    ]
                });
                Source::Curve(Box::new(CurveSource {
                    name: name.clone(),
                    key: in_role(Token::Section),
                    curve: piece.curve.clone(),
                    t0: piece.t0,
                    t1: piece.t1,
                    tol: piece.tolerance(),
                    ends,
                    center: in_role(Token::Center),
                    mid: in_role(Token::Mid),
                    on_faces: None,
                    faces: Vec::new(),
                }))
            })
            .collect())
    }

    /// Those of `hits`, the objects one source of a derivation is now, that a sketch takes: in a plane and in space
    /// all, on Faces the ones that lie on them. An Edge that was cut in pieces together with its Face so goes on in the
    /// pieces at the Faces the sketch has. Where none lies on the Faces it is all of them, for the derivation to name
    /// what lies elsewhere ([`State::derived`]).
    ///
    /// # Parameters
    /// - `hits`: what the source resolves to.
    /// - `faces`: the Faces of a Surface Sketch laid flat; none for a sketch in a plane or in space.
    ///
    /// # Returns
    /// The objects in their order.
    ///
    /// # Cost
    /// For several hits on Faces a name lookup per Face at an Edge or a Vertex.
    pub fn taken_of(&self, hits: Vec<Located>, faces: Option<&SurfacePlacement>) -> Vec<Located> {
        let Some(faces) = faces.filter(|_| hits.len() > 1) else {
            return hits;
        };
        let world = self.world();
        let has = |face: FaceRef<'_>| faces.patch_of(face.name(), face.surface()).is_some();
        let bounds = |edge: EdgeRef<'_>| edge.lanes().any(|lane| has(lane.face()));
        let lies_on_them = |hit: &Located| match *hit {
            Located::Face(face) => has(world.face(face)),
            Located::Edge(edge) => bounds(world.edge(edge)),
            Located::Vertex(vertex) => world.vertex(vertex).edges().any(bounds),
            // What a sketch or a curve is made of is told from its image.
            _ => true,
        };
        let on_them: Vec<Located> = hits.iter().copied().filter(lies_on_them).collect();
        if on_them.is_empty() { hits } else { on_them }
    }

    /// What an object offers a derivation laid into `target`: in space the objects of a sketch where it puts them
    /// ([`SketchPlace`]); in the flat of a Surface Sketch what lies on its Faces (see the module).
    ///
    /// # Errors
    /// For an entity or a point of a Surface Sketch, those of its image ([`SketchPlace::whole_image`],
    /// [`State::point_of`]), with [`SketchError::LeavesFaces`] where it leaves the Faces. Into a flat,
    /// [`SketchError::NotOnFaces`] naming the object where it (or an Edge of a Face) does not lie on the Faces, and
    /// [`ParameterError::FlatteningFails`] where a piece cannot be laid there.
    fn sources_of(&self, hit: Located, target: Target<'_>) -> Result<Vec<Source>, FeatureError> {
        let not_on_faces = || FeatureError::Sketch(SketchError::NotOnFaces(self.name_of(hit)));
        Ok(match (hit, target) {
            (Located::Face(f), Target::Space) => self
                .face_edges(f)
                .into_iter()
                .map(|e| Source::Curve(Box::new(self.edge_source(e))))
                .collect(),
            (Located::Face(f), Target::Flat(flat)) => {
                let mut sources = Vec::new();
                for e in self.face_edges(f) {
                    sources.extend(self.edge_in_flat(e, flat)?.ok_or_else(not_on_faces)?);
                }
                sources
            }
            (Located::Edge(e), Target::Space) => vec![Source::Curve(Box::new(self.edge_source(e)))],
            (Located::Edge(e), Target::Flat(flat)) => self.edge_in_flat(e, flat)?.ok_or_else(not_on_faces)?,
            (Located::Vertex(v), Target::Space) => {
                vec![Source::Point(
                    projected(&self.name_of(hit)),
                    self.world().vertex(v).point(),
                )]
            }
            (Located::Vertex(v), Target::Flat(flat)) => {
                let at = self.vertex_in_flat(v, flat.faces).ok_or_else(not_on_faces)?;
                let name = self.name_of(hit);
                vec![Source::Point(projected(&name), flat.point(&name, at))]
            }
            (Located::SketchEntity(s, e), _) => self.entity_sources(s, e, target)?,
            (Located::SketchPoint(s, p), _) => vec![Source::Point(
                projected(&self.name_of(hit)),
                self.sketch_point(s, p, target)?,
            )],
            (Located::Region(..), Target::Space) if self.on_faces(hit) => {
                return Err(FeatureError::Sketch(SketchError::WrongEntityKind(self.name_of(hit))));
            }
            (Located::Region(s, r), Target::Space) => self.region_sources(s, r),
            (Located::Curve(c), _) => self.construction_curve_sources(c, target)?,
            (Located::CurvePoint(c, p), Target::Space) => {
                vec![Source::Point(
                    self.curve_point_key(c, p as usize),
                    self.curve_point(c, p),
                )]
            }
            (Located::Region(..) | Located::CurvePoint(..), Target::Flat(_)) => return Err(not_on_faces()),
            (
                Located::Body(_)
                | Located::Sketch(_)
                | Located::Plane(_)
                | Located::Point(_)
                | Located::SketchPiece(..)
                | Located::EdgePiece(..),
                _,
            ) => {
                panic!(
                    "a derivation takes faces, edges, vertices, regions, the entities and points of sketches and \
                     construction curves and their points"
                )
            }
        })
    }

    /// The point `p` of the sketch at `s` laid into `target`: in space where its sketch puts it
    /// ([`State::point_of`]); into a flat at its place on the Faces of its own Surface Sketch
    /// ([`SurfacePlacement::laid_point`]), on its turn ([`Flat::point`]).
    ///
    /// # Errors
    /// [`SketchError::LeavesFaces`] for a point of a Surface Sketch beyond its Faces; into a flat
    /// [`SketchError::NotOnFaces`] for a point of a sketch that is no Surface Sketch or lies on another Face.
    fn sketch_point(&self, s: u32, p: SketchPointId, target: Target<'_>) -> Result<Vec3, FeatureError> {
        let located = Located::SketchPoint(s, p);
        let Target::Flat(flat) = target else {
            return Ok(self.point_of(located)?.expect("a point of a sketch has a place"));
        };
        let entry = self.sketch_at(s);
        let point = entry.sketch.point(p);
        let not_on_faces = || FeatureError::Sketch(SketchError::NotOnFaces(point.name.clone()));
        let theirs = entry.faces().ok_or_else(not_on_faces)?;
        let (_, place) = theirs
            .point(point.position.xy())
            .ok_or_else(|| FeatureError::Sketch(SketchError::LeavesFaces(point.name.clone())))?;
        let at = flat
            .faces
            .laid_point(theirs, place.patch, place.uv)
            .ok_or_else(not_on_faces)?;
        Ok(flat.point(&point.name, at))
    }

    /// The Edge `edge` laid into `flat` through its first lane on one of the Faces, over the range of the Edge from its
    /// start, as the boundary lays its lanes ([`boundary_derived`]): on the main turn at its middle, or on its own turn
    /// ([`Flat::image`]), and within the reach from there ([`State::edge_sources`]), keeping the Edge on that Face as
    /// its image ([`laid_from`]); none where no lane of it lies on the Faces.
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] naming the Face where its image cannot be fitted.
    fn edge_in_flat(&self, edge: EdgeId, flat: Flat<'_>) -> Result<Option<Vec<Source>>, FeatureError> {
        let faces = flat.faces;
        let name = self.name_of(Located::Edge(edge));
        let edge = self.world().edge(edge);
        for lane in edge.lanes() {
            let face = lane.face();
            let Some(f) = faces.patch_of(face.name(), face.surface()) else {
                continue;
            };
            let range = (edge.t0(), edge.t1());
            let middle = (range.0 + range.1) / 2.0;
            let pcurve = faces.lane_curve(f, lane);
            let image = faces.laid_image(f, pcurve, range, middle, edge.is_ring())?;
            let laid = flat.image(&name, f, &image, range, middle)?;
            return Ok(Some(
                self.edge_sources(edge, laid_from(&self.curve_on_face(lane, pcurve), laid)),
            ));
        }
        Ok(None)
    }

    /// The Edge of the lane `lane` on its Face as a Curve on the Faces of a Surface Sketch, kept for a curve of the
    /// parameter of the Edge over its range: the Curve of the Edge and the curve of the lane, both in that parameter,
    /// lying on the Edge.
    ///
    /// # Cost
    /// Clones of the Curve, the curve of the lane, the Surface and the names.
    fn curve_on_face(&self, lane: LaneRef<'_>, pcurve: &PCurve) -> CurveOnFaces {
        let (face, edge) = (lane.face(), lane.edge());
        CurveOnFaces {
            face: face.name().clone(),
            surface: face.surface().clone(),
            curve: edge.curve().clone(),
            curve_map: (1.0, 0.0),
            pcurve: pcurve.clone(),
            pcurve_map: (1.0, 0.0),
            range: (edge.t0(), edge.t1()),
            edge: Some(self.name_of(Located::Edge(edge.id()))),
            ends: [None, None],
        }
    }

    /// The Vertex `vertex` in the flat of the Surface Sketch on `faces`, on the main turn: the end at it of the first
    /// lane on one of the Faces of an Edge that ends at it; none where no such lane lies on the Faces.
    fn vertex_in_flat(&self, vertex: VertexId, faces: &SurfacePlacement) -> Option<Vec3> {
        let v = self.world().vertex(vertex);
        v.edges().find_map(|edge| {
            let t = match edge.start().is_some_and(|start| start.id() == vertex) {
                true => edge.t0(),
                false => edge.t1(),
            };
            edge.lanes().find_map(|lane| {
                let face = lane.face();
                let f = faces.patch_of(face.name(), face.surface())?;
                Some(faces.point_on_main_turn(f, faces.lane_curve(f, lane).eval(t)))
            })
        })
    }

    /// The Edge `edge` laid into the flat as the chain `pieces` from its start to its end ([`chain_sources`]), named
    /// after the Edge: the points at its ends keyed by its Vertices; a ring, which has no Vertices, closed, with its
    /// ends keyed `Start` and `End` by the Edge where they lie apart in the flat and none where it closes there.
    ///
    /// # Preconditions
    /// At least one piece, in the order along the Edge.
    ///
    /// # Cost
    /// A few keys per piece.
    fn edge_sources(&self, edge: EdgeRef<'_>, pieces: Vec<LaidCurve>) -> Vec<Source> {
        let name = self.name_of(Located::Edge(edge.id()));
        let vertex = |v: VertexRef<'_>| self.name_of(Located::Vertex(v.id()));
        let (ends, ring) = match (edge.start(), edge.end()) {
            (Some(a), Some(b)) => (Some([projected(&vertex(a)), projected(&vertex(b))]), false),
            _ => (None, true),
        };
        let (center, mid) = (role(Token::Center, &name), role(Token::Mid, &name));
        chain_sources(&name, pieces, ends, ring, center, mid)
    }

    /// A region of a sketch as curves: the pieces of its loops, loop by loop in the direction of travel, each carried
    /// into the world in the direction of the entity of its curve and named after it ([`RegionKeys`] keys them, by
    /// every entity a piece lies on).
    fn region_sources(&self, s: u32, r: u32) -> Vec<Source> {
        let entry = self.sketch_at(s);
        let region = &entry.regions[r as usize];
        let to_world = entry.region_to_world(region);
        let keys = RegionKeys::of(&entry.regions);
        let in_sketch = region.plane.to_world();
        region_pieces(region)
            .map(|piece| {
                let key = keys.piece(piece.segment);
                let ends = piece
                    .ends
                    .map(|ends| ends.map(|node| (keys.node(in_sketch.apply_point(node)), to_world.apply_point(node))));
                let (center, mid) = (key.in_role(Token::Center), key.in_role(Token::Mid));
                Source::Curve(Box::new(CurveSource {
                    name: piece.segment.entity.clone(),
                    key,
                    curve: piece.segment.curve.transformed(&to_world),
                    t0: piece.segment.t0,
                    t1: piece.segment.t1,
                    tol: LINEAR_RESOLUTION,
                    ends,
                    center,
                    mid,
                    on_faces: None,
                    faces: Vec::new(),
                }))
            })
            .collect()
    }

    /// The edges of a face, each once, in the order of their names: at which edge a loop starts can change with every
    /// regeneration, and what is made of the edges in their order, e.g. the side to which an open chain of them is
    /// offset, does not change with it.
    fn face_edges(&self, face: FaceId) -> Vec<EdgeId> {
        let mut edges = self.world().edges_and_vertices(&[face]).0;
        edges.sort_by_cached_key(|&edge| self.name_of(Located::Edge(edge)));
        edges
    }

    /// A construction curve as curves, taken as a chain of Edges is: one source per piece, named and keyed `Projected`
    /// by its piece, its centre and middle keyed by their roles on the piece, its ends at the points of the curve, so
    /// that the pieces share their joints as Edges share Vertices ([`State::curve_point_key`]). A curve of one piece is
    /// its only piece, named as the curve. In space every piece is taken; into the flat of a Surface Sketch a piece
    /// that its feature made on one of the Faces of the sketch, on the Surface it lies on there
    /// ([`crate::CurveEntry::on`]), is laid through its curve in the parameter plane of that Face as an Edge is
    /// through its lane, keeping the piece on that Face as its image.
    ///
    /// # Errors
    /// Into a flat, [`SketchError::NotOnFaces`] naming the curve where a piece does not lie on the Faces, and
    /// [`ParameterError::FlatteningFails`] where its image cannot be laid there.
    ///
    /// # Cost
    /// A clone of every curve; into a flat the image of every piece ([`SurfacePlacement::laid_image`]).
    fn construction_curve_sources(&self, c: u32, target: Target<'_>) -> Result<Vec<Source>, FeatureError> {
        let entry = self.curve_at(c);
        let mut sources = Vec::with_capacity(entry.piece_names().len());
        for (k, (piece, name)) in entry.chain().pieces().iter().zip(entry.piece_names()).enumerate() {
            let (a, b) = entry.ends_of(k);
            let (center, mid) = (role(Token::Center, name), role(Token::Mid, name));
            let ends = [self.curve_point_key(c, a), self.curve_point_key(c, b)];
            let Target::Flat(flat) = target else {
                sources.push(Source::Curve(Box::new(CurveSource {
                    key: projected(name),
                    ends: Some([(ends[0].clone(), piece.start()), (ends[1].clone(), piece.end())]),
                    curve: piece.curve.clone(),
                    t0: piece.t0,
                    t1: piece.t1,
                    tol: entry.piece_tolerance(k),
                    center,
                    mid,
                    name: name.clone(),
                    on_faces: None,
                    faces: Vec::new(),
                })));
                continue;
            };
            let not_on_faces = || FeatureError::Sketch(SketchError::NotOnFaces(entry.name().clone()));
            let on = entry.on(k).ok_or_else(not_on_faces)?;
            let f = flat.faces.patch_of(&on.face, &on.surface).ok_or_else(not_on_faces)?;
            let range = (piece.t0, piece.t1);
            let middle = (range.0 + range.1) / 2.0;
            // A piece of a curve ends at points of the curve, also where it closes.
            let image = flat.faces.laid_image(f, &on.pcurve, range, middle, false)?;
            let laid = flat.image(name, f, &image, range, middle)?;
            let kept = CurveOnFaces {
                face: on.face.clone(),
                surface: on.surface.clone(),
                curve: piece.curve.clone(),
                curve_map: (1.0, 0.0),
                pcurve: on.pcurve.clone(),
                pcurve_map: (1.0, 0.0),
                range,
                edge: None,
                ends: [None, None],
            };
            sources.extend(chain_sources(
                name,
                laid_from(&kept, laid),
                Some(ends),
                false,
                center,
                mid,
            ));
        }
        Ok(sources)
    }

    /// The key of the point `index` of the construction curve `c` in a derivation: its start and the end of an open
    /// curve by their roles on the curve, every other joint `Projected` by its name.
    fn curve_point_key(&self, c: u32, index: usize) -> DerivedKey {
        let entry = self.curve_at(c);
        match (
            index,
            index + 1 == entry.point_names().len() && entry.joint(index).is_none(),
        ) {
            (0, _) => role(Token::Start, entry.name()),
            (_, true) => role(Token::End, entry.name()),
            (_, false) => projected(&entry.point_names()[index]),
        }
    }

    /// The key of the centre, the middle or an end of the image of the curve of `object` as every derivation of a sketch
    /// takes it: of the centre and the middle that of the image of the point of a sketch where the curve is an entity
    /// built on one, else the role of the point by its curve. An end has a key of its curve only where it is no point of
    /// the source, e.g. where a circle is seen edge-on; else no object has the key.
    ///
    /// # Parameters
    /// - `object`: an object of this state with a curve.
    /// - `role`: [`Token::Center`], [`Token::Mid`], [`Token::Start`] or [`Token::End`].
    /// - `faces`: the Faces of the Surface Sketch that takes the curve, if one does.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_features::{Located, State};
    /// use pm_naming::Token;
    /// use pm_sketch::DerivedKey;
    ///
    /// /// The name of the centre a sketch takes of a curve of the model.
    /// fn center_key(state: &State, edge: Located) -> DerivedKey {
    ///     state.point_key_in_role(edge, Token::Center, None)
    /// }
    /// ```
    pub fn point_key_in_role(&self, object: Located, role: Token, faces: Option<&SurfacePlacement>) -> DerivedKey {
        let target = Target::on(faces, &[]);
        match object {
            Located::SketchEntity(s, e) => entity_point_key(&self.sketch_at(s).sketch, e, role, target),
            _ => DerivedKey::new(role, vec![self.name_of(object)]),
        }
    }

    /// The centre, the middle or an end of the image of the curve of `object` among what a derivation of it alone yields,
    /// by its position: the centre or the middle its first entity is built on, or, where the image is a curve without it
    /// (a circle seen edge on is a line), and for an end, the point yielded under [`State::point_key_in_role`]. This is
    /// the one rule for the points of a curve outside a sketch: what is offered of it, and what an operation takes that
    /// names it.
    ///
    /// # Parameters
    /// - `object`, `role`, `faces`: as for [`State::point_key_in_role`].
    /// - `derived`: what the derivation of `object` yields.
    ///
    /// # Returns
    /// None for a curve that has no such point, and for an end that is a point of the source.
    ///
    /// # Cost
    /// O(points) of `derived`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FeatureError, Located, State};
    /// use pm_geometry::Frame;
    /// use pm_naming::Token;
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{DerivationKind, SketchSpace};
    ///
    /// /// Where a sketch in `frame` has the centre of an edge.
    /// fn center(state: &State, edge: Located, frame: &Frame) -> Result<Option<Vec3>, FeatureError> {
    ///     let derived = state.derived(DerivationKind::Convert, &[edge], frame, SketchSpace::Planar, None)?;
    ///     let center = state.point_in_role(edge, Token::Center, None, &derived);
    ///     Ok(center.map(|point| derived.points[point].position))
    /// }
    /// ```
    pub fn point_in_role(
        &self,
        object: Located,
        role: Token,
        faces: Option<&SurfacePlacement>,
        derived: &Derived,
    ) -> Option<usize> {
        let first = &derived.entities.first()?.geometry;
        let built_on = match role {
            Token::Center => first.center(),
            Token::Mid => first.mid(),
            Token::Start | Token::End => None,
            _ => panic!("a curve has a centre, a middle and ends, no point in the role {role:?}"),
        };
        built_on.copied().or_else(|| {
            let key = self.point_key_in_role(object, role, faces);
            derived.points.iter().position(|p| p.key == key)
        })
    }

    /// An edge as a curve: its vertices at the ends, its centre and middle keyed by the edge.
    fn edge_source(&self, edge: EdgeId) -> CurveSource {
        let e = self.world().edge(edge);
        let name = self.name_of(Located::Edge(edge));
        let vertex = |v: VertexRef<'_>| (self.name_of(Located::Vertex(v.id())), v.point());
        let ends = match (e.start(), e.end()) {
            (Some(a), Some(b)) => Some([vertex(a), vertex(b)]),
            _ => None,
        };
        let mut source = CurveSource::named(
            name.clone(),
            e.curve().clone(),
            e.t0(),
            e.t1(),
            e.tolerance(),
            ends,
            role(Token::Center, &name),
            role(Token::Mid, &name),
        );
        source.faces = e
            .lanes()
            .map(|lane| (lane.face().surface().clone(), lane.pcurve().clone()))
            .collect();
        source
    }

    /// An entity of a sketch laid into `target`: its curve with its points by their names, the point of a point
    /// entity, or the strokes of a text, each a curve of its own named after its stroke; nothing for an entity that is
    /// degenerate where it was solved (a solved sketch of a state has none). In space the curve is its image taken
    /// whole ([`crate::SketchPlace::whole_image`]); in the flat of a Surface Sketch the image on the Faces of its own
    /// Surface Sketch laid into that flat ([`laid_into`]). Either comes in pieces ([`chain_sources`]).
    ///
    /// # Errors
    /// Those of the image ([`crate::SketchPlace::whole_image`], [`laid_into`]); for a point entity those of
    /// [`State::sketch_point`]; into a flat [`SketchError::NotOnFaces`] for an entity of a sketch that is no Surface
    /// Sketch.
    fn entity_sources(&self, s: u32, e: EntityId, target: Target<'_>) -> Result<Vec<Source>, FeatureError> {
        let entry = self.sketch_at(s);
        let sketch = &entry.sketch;
        let entity = sketch.entity(e);
        let named = |p: SketchPointId| sketch.point(p).name.clone();
        let on_faces = entity.geometry.curve_on_faces();
        let pieces = |name: &Name, curve: &Curve, t0: f64, t1: f64| -> Result<Vec<LaidCurve>, FeatureError> {
            match target {
                Target::Space => Ok(entry
                    .place()
                    .whole_image(curve, on_faces, t0, t1, name)?
                    .into_iter()
                    .map(|image| (image, None))
                    .collect()),
                Target::Flat(flat) => match entry.faces() {
                    Some(theirs) => laid_into(flat, theirs, (curve, on_faces, t0, t1), name),
                    None => Err(FeatureError::Sketch(SketchError::NotOnFaces(entity.name.clone()))),
                },
            }
        };
        match &entity.geometry {
            // A plane has no curve and no point to take.
            EntityGeometry::FixedPlane(_) => return Ok(Vec::new()),
            EntityGeometry::Point(p) => {
                return Ok(vec![Source::Point(
                    projected(&named(p.point)),
                    self.sketch_point(s, p.point, target)?,
                )]);
            }
            EntityGeometry::Text(_) => {
                let mut sources = Vec::new();
                for stroke in sketch.entity_curves(e).unwrap_or_default() {
                    let (center, mid) = (role(Token::Center, &stroke.name), role(Token::Mid, &stroke.name));
                    let c = &stroke.curve;
                    let laid = pieces(&stroke.name, &c.curve, c.t0, c.t1)?;
                    sources.extend(chain_sources(&stroke.name, laid, None, false, center, mid));
                }
                return Ok(sources);
            }
            EntityGeometry::Line(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_) => {}
        }
        let [center, mid] = [Token::Center, Token::Mid].map(|role| entity_point_key(sketch, e, role, target));
        let Some(c) = sketch.entity_curve(e).ok().flatten() else {
            return Ok(Vec::new());
        };
        let ends = match (c.start, c.end) {
            (Some(a), Some(b)) => Some([projected(&named(a)), projected(&named(b))]),
            _ => None,
        };
        let laid = pieces(&entity.name, &c.curve, c.t0, c.t1)?;
        let closed = ends.is_none();
        Ok(chain_sources(&entity.name, laid, ends, closed, center, mid))
    }
}

/// The curve `curve` over [t0, t1] of the Surface Sketch on the Faces `theirs`, named `name`, with the Curve on their
/// Faces `on_faces` it was converted from, laid into the flat `flat` of another Surface Sketch: the pieces of
/// its image on their Faces ([`SurfacePlacement::pieces`]), each laid through its curve in the parameter plane of its
/// Face into our flat ([`SurfacePlacement::laid_image`]) keeping the piece of the image as its own
/// ([`SurfacePlacement::converted_from`], [`laid_from`]), in the order along the curve and each running along it.
/// The first lies on the main turn where it starts, or on the turn of the curve ([`Flat::image`]); every further one
/// goes on where the one before it ends, on the turn whose copy of it starts there
/// ([`pm_geometric_algorithms::Turns::turn_onto`] within [`CUT_TOLERANCE`]), and on the main turn where none does; each
/// within the reach from its start ([`laid_in_reach`]).
///
/// # Errors
/// Those of [`SurfacePlacement::pieces`] and [`SurfacePlacement::laid_image`]; [`SketchError::LeavesFaces`] with
/// `name` where the pieces do not cover the whole curve; [`SketchError::NotOnFaces`] with `name` where a piece lies on
/// a Face that is not one of ours.
///
/// # Cost
/// That of the pieces, and per piece its image in our flat, a few motions and the piece of the image it keeps.
fn laid_into(
    flat: Flat<'_>,
    theirs: &SurfacePlacement,
    (curve, on_faces, t0, t1): (&Curve, Option<&CurveOnFaces>, f64, f64),
    name: &Name,
) -> Result<Vec<LaidCurve>, FeatureError> {
    let pieces = theirs.pieces(curve, on_faces, t0, t1)?;
    if !Range::new(t0, t1).covered_by(pieces.iter().map(|p| p.flat.range)) {
        return Err(FeatureError::Sketch(SketchError::LeavesFaces(name.clone())));
    }
    // A closed curve that lies on one Face without a cut closes on it.
    let closes = pieces.len() == 1 && curve.period().is_some_and(|period| same_parameter(period, t1 - t0));
    let ours = flat.faces;
    let turns = ours.flattening().turns();
    let mut laid: Vec<LaidCurve> = Vec::new();
    let mut last_end: Option<Vec2> = None;
    for piece in pieces {
        // The piece of their image in the parameter u = scale · s + shift of its curve in the parameter plane.
        let kept = theirs
            .converted_from(&piece)
            .reparametrized(1.0 / piece.flat.scale, -piece.flat.shift / piece.flat.scale);
        let FlatPiece {
            patch,
            pcurve,
            scale,
            shift,
            range: (s0, s1),
            ..
        } = piece.flat;
        let f = ours
            .patch_of_theirs(theirs, patch)
            .ok_or_else(|| FeatureError::Sketch(SketchError::NotOnFaces(name.clone())))?;
        // The parameters of the curve of the Face from where the piece starts along the curve to where it ends.
        let (u0, u1) = (scale * s0 + shift, scale * s1 + shift);
        let range = match compare_exact(u0, u1, "the ends of a piece under a map whose factor is not zero") {
            Ordering::Less | Ordering::Equal => (u0, u1),
            Ordering::Greater => (u1, u0),
        };
        let mut image = ours.laid_image(f, &pcurve, range, u0, closes)?;
        if let Some(k) = last_end.and_then(|end| turns.turn_onto(image.point(u0), end, CUT_TOLERANCE)) {
            image = image
                .moved(&turns.power(k), range)
                .ok_or_else(|| ours.flattening_fails(f))?;
        }
        let parts = match last_end {
            None => flat.image(name, f, &image, (u0, u1), u0)?,
            Some(_) => laid_in_reach(turns, &image, (u0, u1), u0, || ours.flattening_fails(f))?,
        };
        if let Some(((curve, _, t1), _)) = parts.last() {
            last_end = Some(curve.eval(*t1).xy());
        }
        laid.extend(laid_from(&kept, parts));
    }
    Ok(laid)
}

/// A curve named `name` laid into the space of a yield as the chain of `pieces`, in the order along it and each
/// running along it, as sources, each with the Curve on the Faces it was laid from. One piece is one source keyed
/// `Projected` by `name`, with the keys `center` and `mid`; several are one source each, keyed `Projected` by `name`
/// and ranked along the curve, with the centre and the middle of each in their roles by its key.
///
/// Where a piece starts at the end of the one before it (within [`CUT_TOLERANCE`]), they share the point there, keyed
/// `Corner` by `name` and ranked by the piece that ends there; where it does not (the flat of a Surface Sketch tears
/// there, at a sharp Edge between two of its Faces), the end is keyed `End` and the start `Start` in the roles of their
/// pieces. The ends of a curve with the points `ends` are those points, by their keys. A `closed` curve closes
/// where its last piece meets its first, with no point there for one piece; where it does not close as it is laid (a
/// ring laid into a band), and at the ends of a curve without points (a stroke of a text), the start of the first
/// piece is keyed `Start` and the end of the last `End` in their roles, except for a stroke of one piece, which has no
/// points of its own.
///
/// # Preconditions
/// At least one piece; `ends` only for a curve that is not closed.
///
/// # Cost
/// The pieces moved into the sources, and a few keys per piece.
fn chain_sources(
    name: &Name,
    pieces: Vec<LaidCurve>,
    ends: Option<[DerivedKey; 2]>,
    closed: bool,
    center: DerivedKey,
    mid: DerivedKey,
) -> Vec<Source> {
    assert!(!pieces.is_empty(), "a curve has a piece");
    assert!(!(closed && ends.is_some()), "a closed curve has no points at its ends");
    let count = pieces.len();
    let last = count - 1;
    let starts: Vec<Vec3> = pieces.iter().map(|((c, t0, _), _)| c.eval(*t0)).collect();
    let finishes: Vec<Vec3> = pieces.iter().map(|((c, _, t1), _)| c.eval(*t1)).collect();
    // Whether piece i starts where the one before it ends (the first: where the last ends, a closed curve).
    let meets = |i: usize| (i > 0 || closed) && starts[i].coincides(finishes[(i + last) % count], CUT_TOLERANCE);
    if count == 1 {
        let ((curve, t0, t1), on_faces) = pieces.into_iter().next().expect("one piece");
        let ends = match (ends, closed) {
            (Some([a, b]), _) => Some([(a, starts[0]), (b, finishes[0])]),
            (None, true) if !meets(0) => Some([
                (role(Token::Start, name), starts[0]),
                (role(Token::End, name), finishes[0]),
            ]),
            (None, _) => None,
        };
        return vec![Source::Curve(Box::new(CurveSource {
            key: projected(name),
            name: name.clone(),
            curve,
            t0,
            t1,
            tol: LINEAR_RESOLUTION,
            ends,
            center,
            mid,
            on_faces,
            faces: Vec::new(),
        }))];
    }
    let rank = |i: usize| FIRST_NUMBER + u32::try_from(i).expect("a curve has fewer pieces than u32 counts");
    let in_role = |role: Token, i: usize| DerivedKey::ranked(role, vec![name.clone()], rank(i));
    pieces
        .into_iter()
        .enumerate()
        .map(|(i, ((curve, t0, t1), on_faces))| {
            let start = match (i, &ends) {
                (0, Some([start, _])) => start.clone(),
                _ if meets(i) => in_role(Token::Corner, (i + last) % count),
                _ => in_role(Token::Start, i),
            };
            let end = match (i == last, &ends) {
                (true, Some([_, end])) => end.clone(),
                _ if meets((i + 1) % count) => in_role(Token::Corner, i),
                _ => in_role(Token::End, i),
            };
            Source::Curve(Box::new(CurveSource {
                name: name.clone(),
                key: in_role(Token::Projected, i),
                center: in_role(Token::Center, i),
                mid: in_role(Token::Mid, i),
                curve,
                t0,
                t1,
                tol: LINEAR_RESOLUTION,
                ends: Some([(start, starts[i]), (end, finishes[i])]),
                on_faces,
                faces: Vec::new(),
            }))
        })
        .collect()
}

/// A piece of an edge of a region: its segment, and the nodes at `t0` and `t1` of it, empty for a closed curve that is
/// a loop of its own.
struct RegionPiece<'a> {
    segment: &'a SketchSegment,
    ends: Option<[Vec3; 2]>,
}

/// The edges of `region` as pieces: the segments of its loops in their order, each with the corners of its loop at its
/// ends.
fn region_pieces(region: &Region) -> impl Iterator<Item = RegionPiece<'_>> {
    region.loops.iter().flat_map(|lane| {
        lane.segments.iter().enumerate().map(move |(i, segment)| {
            let ends = lane.corners.get(i).map(|&first| {
                let second = lane.corners[(i + 1) % lane.corners.len()];
                if segment.reversed {
                    [second, first]
                } else {
                    [first, second]
                }
            });
            RegionPiece { segment, ends }
        })
    })
}

/// The keys of what a projection yields from the edges of the regions of one sketch, the same for every region, so
/// that the regions of one projection share the image of an edge they share and the point at a node where their edges
/// meet. An edge on a stretch several entities share is a piece of each ([`SketchSegment::pieces`]):
///
/// - a piece: `Projected` from the entity of its curve, ranked by its place along the entity among the pieces of that
///   entity that are edges of regions of the sketch, where there are several; also `Projected` from each other entity
///   it lies on, ranked the same way among the pieces of that entity, by which an image stored under that name is
///   found ([`DerivedKey::also`]);
/// - a node: `Corner` from the entities whose pieces end there, sorted, ranked by its parameter along the first of
///   them among the nodes of the same entities, where there are several.
///
/// The regions of one plane carry the same numbers for a node they share and for the range of a piece, along each entity
/// it lies on. Of a spatial sketch, whose regions lie in several planes, each plane has its own roundings: nodes are one
/// where they meet within the linear resolution, which nodes of one plane never do, and starts and ends of pieces along
/// an entity where they are the same parameter. An edge two planes share is then one piece; where one plane divides it
/// and the other does not, the whole and its parts are pieces of their own.
///
/// # Cost
/// O(p log p) for the p pieces of entities on the edges of all regions of the sketch; a sorted list of the pieces and
/// of their ends, a map of the nodes and a box tree over them.
struct RegionKeys {
    /// The starts and ends of the pieces along their entities ([`total_order_key`]), sorted, each with the first of
    /// those that are the same parameter.
    places: Vec<((Name, i64), i64)>,
    /// Every piece by its entity and the first of the places of its start and its end along it, sorted, each once.
    pieces: Vec<(Name, i64, i64)>,
    /// Per node, by the [`total_order_key`] of its coordinates in the sketch, its key.
    nodes: BTreeMap<[i64; 3], DerivedKey>,
}

impl RegionKeys {
    /// The keys of the edges of `regions`, the regions of one sketch.
    fn of(regions: &[Region]) -> RegionKeys {
        // The pieces with the nodes at their ends in the coordinates of the sketch, which all planes share.
        let placed: Vec<(&SketchSegment, Option<[Vec3; 2]>)> = regions
            .iter()
            .flat_map(|region| {
                let in_sketch = region.plane.to_world();
                region_pieces(region).map(move |piece| {
                    let ends = piece.ends.map(|ends| ends.map(|node| in_sketch.apply_point(node)));
                    (piece.segment, ends)
                })
            })
            .collect();
        let mut starts_and_ends: Vec<(Name, f64)> = placed
            .iter()
            .flat_map(|(segment, _)| segment.pieces())
            .flat_map(|on| [(on.entity.clone(), on.t0), (on.entity, on.t1)])
            .collect();
        starts_and_ends.sort_by(|a, b| a.0.cmp(&b.0).then(total_order_key(a.1).cmp(&total_order_key(b.1))));
        let mut places: Vec<((Name, i64), i64)> = Vec::new();
        let mut before: Option<(&Name, f64, i64)> = None;
        for (entity, t) in &starts_and_ends {
            let first = match before {
                Some((of, last, first)) if of == entity && same_parameter(last, *t) => first,
                _ => total_order_key(*t),
            };
            before = Some((entity, *t, first));
            places.push(((entity.clone(), total_order_key(*t)), first));
        }
        places.dedup();
        let mut keys = RegionKeys {
            places,
            pieces: Vec::new(),
            nodes: BTreeMap::new(),
        };
        let ends: Vec<Vec3> = placed.iter().filter_map(|(_, ends)| *ends).flatten().collect();
        let mut one = DisjointSets::new(ends.len());
        one.unite_touching(|i| (ends[i], LINEAR_RESOLUTION / 2.0));
        // Every corner by its numbers, with the smallest of the corners of its node.
        let mut node_of: BTreeMap<[i64; 3], [i64; 3]> = BTreeMap::new();
        for group in one.groups() {
            let smallest = group
                .iter()
                .map(|&i| node_key(ends[i]))
                .min()
                .expect("a group has a member");
            node_of.extend(group.into_iter().map(|i| (node_key(ends[i]), smallest)));
        }
        // Per node the entities ending there, each with the parameter of the node along it.
        let mut at_nodes: BTreeMap<[i64; 3], Vec<(Name, i64)>> = BTreeMap::new();
        for (segment, ends) in placed {
            for on in segment.pieces() {
                let piece = keys.place(&on);
                keys.pieces.push(piece);
                // The ends of the piece along its entity in the order of the ends of the segment along its own.
                let along = if on.reversed == segment.reversed {
                    [on.t0, on.t1]
                } else {
                    [on.t1, on.t0]
                };
                for (node, t) in ends.into_iter().flat_map(|ends| ends.into_iter().zip(along)) {
                    at_nodes
                        .entry(node_of[&node_key(node)])
                        .or_default()
                        .push((on.entity.clone(), total_order_key(t)));
                }
            }
        }
        keys.pieces.sort_unstable();
        keys.pieces.dedup();
        // Every node by the entities ending there and its parameter along the first of them, sorted: the nodes of the
        // same entities follow each other in the order of their rank.
        let mut by_entities: Vec<(Vec<Name>, i64, [i64; 3])> = at_nodes
            .into_iter()
            .map(|(node, mut ending)| {
                ending.sort();
                ending.dedup_by(|a, b| a.0 == b.0);
                let along = ending[0].1;
                (ending.into_iter().map(|(entity, _)| entity).collect(), along, node)
            })
            .collect();
        by_entities.sort_unstable();
        let mut of_nodes: BTreeMap<[i64; 3], DerivedKey> = BTreeMap::new();
        for same in by_entities.chunk_by(|a, b| a.0 == b.0) {
            let ranked = same.len() > 1;
            for (rank, (entities, _, node)) in (FIRST_NUMBER..).zip(same) {
                let key = if ranked {
                    DerivedKey::ranked(Token::Corner, entities.clone(), rank)
                } else {
                    DerivedKey::new(Token::Corner, entities.clone())
                };
                of_nodes.insert(*node, key);
            }
        }
        keys.nodes = node_of
            .into_iter()
            .map(|(corner, node)| (corner, of_nodes[&node].clone()))
            .collect();
        keys
    }

    /// The piece `on` of an entity as the list of the pieces holds it: by the first of the places of its ends.
    ///
    /// # Preconditions
    /// `on` is a piece of an edge of the regions these keys were made of.
    ///
    /// # Cost
    /// O(log p) for the p pieces.
    fn place(&self, on: &EntityPiece) -> (Name, i64, i64) {
        let first = |t: f64| {
            let at = (&on.entity, total_order_key(t));
            let found = self.places.binary_search_by(|((entity, t), _)| (entity, *t).cmp(&at));
            self.places[found.expect("every end of a piece is a place along its entity")].1
        };
        (on.entity.clone(), first(on.t0), first(on.t1))
    }

    /// The key of the image of the piece `segment` of an edge of the regions: by the entity of its curve, also by every
    /// other entity it lies on.
    ///
    /// # Preconditions
    /// `segment` is a piece of an edge of the regions these keys were made of.
    fn piece(&self, segment: &SketchSegment) -> DerivedKey {
        let mut on = segment.pieces();
        let own = on.next().expect("a segment is a piece of the entity of its curve");
        let key = match self.rank(&own) {
            NO_RANK => projected(&own.entity),
            rank => DerivedKey::ranked(Token::Projected, vec![own.entity], rank),
        };
        let also = on.map(|other| DerivedAlias {
            rank: self.rank(&other),
            sources: vec![other.entity],
        });
        key.with_also(also.collect())
    }

    /// The rank of the piece `on` of an entity along it among the pieces of that entity on the edges of the regions,
    /// from [`FIRST_NUMBER`] on; [`NO_RANK`] for the only one.
    ///
    /// # Preconditions
    /// `on` is a piece of an edge of the regions these keys were made of.
    ///
    /// # Cost
    /// O(log p) for the p pieces.
    fn rank(&self, on: &EntityPiece) -> u32 {
        let first = self.pieces.partition_point(|(entity, _, _)| *entity < on.entity);
        let count = self.pieces[first..].partition_point(|(entity, _, _)| *entity == on.entity);
        let at = self.pieces[first..first + count]
            .binary_search(&self.place(on))
            .expect("every piece of the regions is listed");
        if count > 1 {
            FIRST_NUMBER + u32::try_from(at).expect("an entity has fewer pieces than u32 counts")
        } else {
            NO_RANK
        }
    }

    /// The key of the point at `node`, a node of the regions these keys were made of, in the coordinates of the sketch.
    ///
    /// # Preconditions
    /// `node` is the end of a piece of an edge of these regions.
    fn node(&self, node: Vec3) -> DerivedKey {
        self.nodes
            .get(&node_key(node))
            .cloned()
            .expect("every end of a piece of the regions is a node of them")
    }
}

/// A corner of the regions as the key of an ordered map: its coordinates by [`total_order_key`], exact, since it is
/// looked up by the numbers it was entered with.
fn node_key(node: Vec3) -> [i64; 3] {
    [
        total_order_key(node.x),
        total_order_key(node.y),
        total_order_key(node.z),
    ]
}

/// The images of `wholes` as `image` makes them, for a sketch of `space` ([`Derived::wholes`]); one that has none, or
/// that falls apart where it folds, is left out. None without one.
fn offered(
    wholes: Vec<Whole>,
    space: SketchSpace,
    image: impl Fn(Source) -> Result<Derived, ParameterError>,
) -> Option<Box<Wholes>> {
    let mut all = Wholes {
        derived: Derived::in_space(space),
        pieces: Vec::new(),
    };
    for Whole { source, pieces } in wholes {
        let Ok(derived) = image(Source::Curve(Box::new(source))) else {
            continue;
        };
        if let [entity] = &derived.entities[..] {
            let points: Vec<usize> = derived
                .points
                .into_iter()
                .map(|p| all.derived.point(p.key, p.position))
                .collect();
            all.derived
                .entity(entity.key.clone(), entity.geometry.map(|&i| points[i]));
            all.pieces.push(pieces);
        }
    }
    (!all.pieces.is_empty()).then(|| Box::new(all))
}

/// The projection of the sources into the plane z = 0 of `frame` (`Convert`).
///
/// # Errors
/// [`ParameterError::ProjectionUnsupported`] for the first curve on a surface whose image cannot be fitted.
fn projection(sources: Vec<Source>, frame: &Frame) -> Result<Derived, ParameterError> {
    let mut yielded = Yield {
        frame,
        derived: Derived::default(),
    };
    for source in sources {
        match source {
            Source::Curve(curve) => yielded.curve(*curve)?,
            Source::Point(key, at) => {
                yielded.point(key, at);
            }
        }
    }
    Ok(yielded.derived)
}

/// The sources as they are in the coordinates of `frame`, for a spatial sketch (`Convert` there, see the module).
///
/// # Errors
/// [`ParameterError::ProjectionUnsupported`] for the first curve on a surface that cannot be fitted.
fn in_space(sources: Vec<Source>, frame: &Frame) -> Result<Derived, ParameterError> {
    let mut yielded = Yield {
        frame,
        derived: Derived::in_space(SketchSpace::Spatial),
    };
    for source in sources {
        match source {
            Source::Curve(curve) => yielded.curve_in_space(*curve)?,
            Source::Point(key, at) => {
                yielded.point(key, at);
            }
        }
    }
    Ok(yielded.derived)
}

/// The points where the curves among the sources cross the plane z = 0 of `frame` (`Intersection`).
///
/// # Errors
/// [`ParameterError::PierceFailed`] for the first curve whose crossings cannot be found.
fn crossings(sources: &[Source], frame: &Frame) -> Result<Derived, ParameterError> {
    let mut derived = Derived::default();
    for source in sources {
        let Source::Curve(c) = source else {
            continue;
        };
        let crossings =
            c.curve
                .plane_crossings(c.t0, c.t1, frame, c.tol)
                .map_err(|e| ParameterError::PierceFailed {
                    edge: c.name.clone(),
                    near: e.near(),
                })?;
        let ranked = crossings.len() > 1;
        for (rank, &t) in (FIRST_NUMBER..).zip(&crossings) {
            let rank = if ranked { rank } else { NO_RANK };
            let key = DerivedKey::of_rank(Token::Pierce, vec![c.name.clone()], rank);
            let point = derived.point(key, frame.local(c.curve.eval(t)));
            if c.touches(frame, t) {
                derived.double.push(point);
            }
        }
    }
    Ok(derived)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Cylinder, KnotVector, Line, Line2, NurbsCurve2, SurfaceCurve};
    use pm_numerics::{binomial, cos};

    use super::*;

    /// A quadratic B-spline along the x axis from 0 to 2 in the plane z = 0, whose image in it is the segment it
    /// covers.
    fn straight_spline() -> Curve {
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve"),
        ))
    }

    /// The Curve on the Faces a laid curve is kept for: a generator of a cylinder.
    fn kept() -> CurveOnFaces {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        CurveOnFaces {
            face: Name::numbered(None, Token::Face, 1),
            surface: Surface::Cylinder(Cylinder::new(axis, 1.0)),
            curve: Curve::Line(Line::new(Vec3::X, Vec3::Z)),
            curve_map: (1.0, 0.0),
            pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
            pcurve_map: (1.0, 0.0),
            range: (0.0, 1.0),
            edge: None,
            ends: [None, None],
        }
    }

    /// The source of `curve` over [0, 1], laid into a flat if `laid`.
    fn source(curve: Curve, laid: bool) -> CurveSource {
        let name = Name::numbered(None, Token::SideEdge, 1);
        let mut source = CurveSource::named(
            name.clone(),
            curve,
            0.0,
            1.0,
            LINEAR_RESOLUTION,
            None,
            role(Token::Center, &name),
            role(Token::Mid, &name),
        );
        source.on_faces = laid.then(kept);
        source
    }

    #[test]
    fn a_b_spline_laid_into_a_flat_is_no_image_to_decide_where_one_projected_that_lies_straight_is_a_segment() {
        let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let projected = source(straight_spline(), false);
        assert!(
            matches!(projected.image(&ground), Some(Flattened::Segment(..))),
            "{:?}",
            projected.image(&ground)
        );
        assert_eq!(source(straight_spline(), true).image(&ground), None);
        // A line laid into the flat keeps its kind, as it does where it is projected.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(
            source(line.clone(), true).image(&ground),
            source(line, false).image(&ground)
        );
        assert!(matches!(
            source(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), true).image(&ground),
            Some(Flattened::Segment(..))
        ));
    }

    /// The Bézier curve of degree 5 over [−1, 1] of the polynomial (x(t), y(t), t) with `x` and `y` given by their
    /// coefficients in u = (t + 1) / 2 on [0, 1]: its image on the plane z = 0 is (x, y), and the curve itself is
    /// regular, its z running from −1 to 1.
    fn bezier_over_z(x: [f64; 6], y: [f64; 6]) -> Curve {
        let z = [-1.0, 2.0, 0.0, 0.0, 0.0, 0.0];
        // The Bernstein coefficient i of degree 5: the sum over j ≤ i of C(i, j) / C(5, j) times the power
        // coefficient j.
        let bernstein = |a: &[f64; 6], i: usize| (0..=i).map(|j| binomial(i, j) / binomial(5, j) * a[j]).sum::<f64>();
        let points = (0..6)
            .map(|i| Vec3::new(bernstein(&x, i), bernstein(&y, i), bernstein(&z, i)))
            .collect();
        let knots = Arc::new(KnotVector::new(5, [[-1.0; 6], [1.0; 6]].concat(), false).expect("valid knots"));
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve"),
        ))
    }

    /// What `curve` over [−1, 1] yields on the plane z = 0 as a source with the points at its ends keyed by vertices.
    fn yield_of(curve: Curve) -> Derived {
        yield_between(curve, [2, 3])
    }

    /// The same with the points at its ends keyed by the vertices of these numbers.
    fn yield_between(curve: Curve, vertices: [u32; 2]) -> Derived {
        let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let name = Name::numbered(None, Token::SideEdge, 1);
        let end = |n: u32| projected(&Name::numbered(None, Token::SideEdge, n));
        let ends = [
            (end(vertices[0]), curve.eval(-1.0)),
            (end(vertices[1]), curve.eval(1.0)),
        ];
        let mut source = CurveSource::named(
            name.clone(),
            curve,
            -1.0,
            1.0,
            LINEAR_RESOLUTION,
            None,
            role(Token::Center, &name),
            role(Token::Mid, &name),
        );
        source.ends = Some(ends);
        let mut yielded = Yield {
            frame: &ground,
            derived: Derived::in_space(SketchSpace::Planar),
        };
        yielded.curve(source).expect("the image has arcs");
        yielded.derived
    }

    #[test]
    fn the_arcs_of_an_image_that_cover_one_another_are_one_fixed_curve() {
        // (t², t⁴ / 10): out along the parabola y = x² / 10 to (1, 0.1) and back along it.
        let derived = yield_of(bezier_over_z(
            [1.0, -4.0, 4.0, 0.0, 0.0, 0.0],
            [0.1, -0.8, 2.4, -3.2, 1.6, 0.0],
        ));
        let [entity] = &derived.entities[..] else {
            panic!("one arc: {:?}", derived.entities)
        };
        assert_eq!(entity.key.rank, NO_RANK);
        let EntityGeometry::FixedCurve(arc) = &entity.geometry else {
            panic!("a fixed curve");
        };
        let [start, end] = arc.ends.expect("its points");
        // From the vertex at the start, (1, 0.1), to the fold, the origin.
        assert!(derived.points[start].position.dist(Vec3::new(1.0, 0.1, 0.0)) < 1e-9);
        assert!(derived.points[end].position.dist(Vec3::ZERO) < 1e-4);
        assert_eq!(derived.points.len(), 3, "the two vertices and the fold");
    }

    /// A curve over [−1, 1] on the cylinder of radius 1 around the axis along `along` through the origin: at the
    /// parameter t at the angle t from the direction `from`, at the height of the parabola with the Bernstein
    /// coefficients `v`.
    fn on_a_cylinder(along: Vec3, from: Vec3, v: [f64; 3]) -> Curve {
        let around = Frame::new(Vec3::ZERO, along, from).expect("a frame");
        let knots = Arc::new(KnotVector::new(2, [[-1.0; 3], [1.0; 3]].concat(), false).expect("valid knots"));
        let points = [-1.0, 0.0, 1.0].iter().zip(v).map(|(&t, v)| Vec2::new(t, v)).collect();
        let on_it = NurbsCurve2::new(knots, points, Vec::new()).expect("a regular curve");
        Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(around, 1.0)),
            PCurve::Nurbs2(Arc::new(on_it)),
        )))
    }

    #[test]
    fn a_curve_on_a_surface_seen_end_on_is_a_point_with_the_points_of_its_ends() {
        // A generator of the cylinder along the normal of the plane.
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let derived = yield_of(Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(axis, 1.0)),
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
        ))));
        let [entity] = &derived.entities[..] else {
            panic!("one entity: {:?}", derived.entities)
        };
        assert!(matches!(entity.geometry, EntityGeometry::Point(_)), "{entity:?}");
        assert_eq!(derived.points.len(), 2, "the two vertices");
        assert!(derived.points.iter().all(|p| p.position.dist(Vec3::X) < 1e-9));
    }

    #[test]
    fn a_curve_on_a_surface_seen_edge_on_is_the_line_it_covers() {
        // (cos t, 0, sin t): out from cos 1 to 1 and back along the x axis.
        let derived = yield_of(on_a_cylinder(Vec3::Y, Vec3::X, [0.0; 3]));
        let [entity] = &derived.entities[..] else {
            panic!("one entity: {:?}", derived.entities)
        };
        let EntityGeometry::Line(line) = &entity.geometry else {
            panic!("a line: {entity:?}");
        };
        let mut reach = [line.start, line.end].map(|p| derived.points[p].position);
        reach.sort_by_key(|p| total_order_key(p.x));
        for (is, wanted) in reach.into_iter().zip([cos(1.0), 1.0]) {
            assert!(is.dist(Vec3::X * wanted) <= LINEAR_RESOLUTION, "{is:?} at {wanted}");
        }
    }

    #[test]
    fn a_curve_on_a_surface_whose_image_folds_is_one_fixed_curve_where_its_arcs_cover_one_another() {
        // (cos t, t² / 10, ∓sin t): out from (cos 1, 0.1) to (1, 0) and back along the same arc.
        let derived = yield_of(on_a_cylinder(Vec3::Y, Vec3::X, [0.1, -0.1, 0.1]));
        let [entity] = &derived.entities[..] else {
            panic!("one arc: {:?}", derived.entities)
        };
        let EntityGeometry::FixedCurve(arc) = &entity.geometry else {
            panic!("a fixed curve: {entity:?}");
        };
        let [start, end] = arc.ends.expect("its points").map(|p| derived.points[p].position);
        assert!(start.dist(Vec3::new(cos(1.0), 0.1, 0.0)) < 1e-9, "{start:?}");
        assert!(end.dist(Vec3::X) < 1e-4, "{end:?}");
        assert_eq!(derived.points.len(), 3, "the two vertices and the fold");
    }

    #[test]
    fn a_curve_on_a_surface_that_ends_where_it_starts_keeps_its_corner_there() {
        // A drop with its tip at the angle 1.5 from the x axis, on the half of a cylinder about the y axis that the
        // plane sees without a fold.
        let around = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a frame");
        let knots = Arc::new(KnotVector::new(3, [[-1.0; 4], [1.0; 4]].concat(), false).expect("valid knots"));
        let drop = [(1.5, 0.0), (0.5, 1.0), (2.5, 1.0), (1.5, 0.0)].map(|(u, v)| Vec2::new(u, v));
        let on_it = NurbsCurve2::new(knots, drop.to_vec(), Vec::new()).expect("a regular curve");
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(around, 1.0)),
            PCurve::Nurbs2(Arc::new(on_it)),
        )));
        let derived = yield_between(curve.clone(), [2, 2]);
        let [entity] = &derived.entities[..] else {
            panic!("one entity: {:?}", derived.entities)
        };
        let EntityGeometry::FixedCurve(image) = &entity.geometry else {
            panic!("a fixed curve: {entity:?}");
        };
        assert_eq!(image.ends, Some([0, 0]), "the one vertex at both ends");
        assert_eq!(derived.points.len(), 1);
        for (t, at) in [(image.t0, -1.0), ((image.t0 + image.t1) / 2.0, 0.0), (image.t1, 1.0)] {
            let exact = curve.derivative(at).xy().with_z(0.0).normalized().expect("regular");
            let fitted = image.curve.derivative(t).normalized().expect("regular");
            assert!(fitted.dist(exact) < 1e-3, "{fitted:?} against {exact:?} at {at}");
            let place = curve.eval(at).xy().with_z(0.0);
            assert!(image.curve.eval(t).dist(place) <= LINEAR_RESOLUTION, "at {at}");
        }
    }

    #[test]
    fn of_two_arcs_the_one_that_reaches_farther_stays_wherever_it_lies_along_the_curve() {
        // The parabola y = x² / 10 again, with x = (t + 1 − e)²: the fold lies off the middle, so that one arc ends at
        // x = 1.01² and the other at 0.99², beyond every place between the ends of the longer one.
        let far = 1.01 * 1.01;
        for e in [0.99, 1.01] {
            let square = e * e;
            let derived = yield_of(bezier_over_z(
                [square, -4.0 * e, 4.0, 0.0, 0.0, 0.0],
                [
                    square * square / 10.0,
                    -0.8 * square * e,
                    2.4 * square,
                    -3.2 * e,
                    1.6,
                    0.0,
                ],
            ));
            let [entity] = &derived.entities[..] else {
                panic!("one arc: {:?}", derived.entities)
            };
            let EntityGeometry::FixedCurve(arc) = &entity.geometry else {
                panic!("a fixed curve");
            };
            let ends = arc.ends.expect("its points").map(|p| derived.points[p].position);
            let reaches = |p: Vec3| p.dist(Vec3::new(far, far * far / 10.0, 0.0)) < 1e-9;
            assert!(ends.into_iter().any(reaches), "the whole image at {e}: {ends:?}");
            assert!(
                ends.into_iter().any(|p| p.dist(Vec3::ZERO) < 1e-4),
                "from the fold at {e}: {ends:?}"
            );
        }
    }

    #[test]
    fn the_arcs_of_an_image_that_cover_nothing_of_one_another_stay_both() {
        // (t², t³): a cusp at the origin, the arcs y = ∓x^1.5 leaving it to the two vertices.
        let derived = yield_of(bezier_over_z(
            [1.0, -4.0, 4.0, 0.0, 0.0, 0.0],
            [-1.0, 6.0, -12.0, 8.0, 0.0, 0.0],
        ));
        let ranks: Vec<u32> = derived.entities.iter().map(|e| e.key.rank).collect();
        assert_eq!(
            ranks,
            [FIRST_NUMBER, FIRST_NUMBER + 1],
            "two arcs ranked along the curve"
        );
        let ends: Vec<[Vec3; 2]> = derived
            .entities
            .iter()
            .map(|e| match &e.geometry {
                EntityGeometry::FixedCurve(f) => f.ends.expect("its points").map(|p| derived.points[p].position),
                other => panic!("a fixed curve, got {other:?}"),
            })
            .collect();
        // The first arc from the vertex at t = −1, (1, −1), to the cusp, the second from the cusp to (1, 1).
        assert!(ends[0][0].dist(Vec3::new(1.0, -1.0, 0.0)) < 1e-9 && ends[0][1].dist(Vec3::ZERO) < 1e-4);
        assert!(ends[1][0].dist(Vec3::ZERO) < 1e-4 && ends[1][1].dist(Vec3::new(1.0, 1.0, 0.0)) < 1e-9);
        assert_eq!(ends[0][1], ends[1][0], "the arcs meet at one point");
    }
}
