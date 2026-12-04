//! What a derivation of a sketch yields from objects of a state: the points and entities in the plane of the sketch,
//! keyed by their sources, which the sketch names and holds (see [`pm_sketch::Derived`]).
//!
//! **Projection** (`Convert`): every curve, an edge of the model or an entity of another sketch, is projected along
//! the normal of the sketch ([`GeometricAlgorithmsCurve::flatten`]) and becomes the entity of its image: a line, a
//! circle or an arc of one, an ellipse or an arc of one (a circle in a tilted plane, an ellipse), or a line for a conic
//! seen edge-on; a curve whose image is none of them (a B-spline, an intersection curve) becomes a fixed curve of its
//! image, as Convert in space takes such a curve (below). A face stands for all its edges, loop by loop. Its points are the images of the points of the source:
//! the vertices at the ends of an edge, the points of an entity, so that two edges that meet at a vertex share the
//! point there; a point without a source point (the centre and the middle of an arc of an edge, the ends of the
//! semi-axes of an ellipse, the outermost points of a conic seen edge-on) is keyed by its role and the curve. A vertex
//! or a point of another sketch becomes a point. A line along the normal becomes the points of its ends, nothing more.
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
//! is not closed; a curve on a surface is fitted, within the accuracy of the fits, by a NURBS curve of the same
//! parameter. Offset, Intersection and Silhouette are projections onto the plane, which a spatial sketch has not.
//!
//! **Silhouette**: the outline of a curved face seen along the normal of the sketch, where the face turns away from
//! the eye. Of a cylinder, the generators where its normal is perpendicular to the normal of the sketch, as far as the
//! face reaches (two lines, or one, of a part of a cylinder), keyed `Side` by the face; of a cylinder whose axis runs
//! along the normal, its circle (or the arc the face covers). A plane has no outline of its own (its edges are its
//! outline, which `Convert` takes). The silhouettes of the other surfaces are not supported.

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use pm_geometric_algorithms::Flattened;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, NurbsCurve, Plane, Surface, SurfaceEval, representative_from};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Placement, Range, Transform, Vec2, Vec3, atan2, compare_exact,
    compare_with_tolerance, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{
    ArcEntity, CircleEntity, DerivationKind, Derived, DerivedKey, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    EntityId, FixedCurveEntity, FixedPlaneEntity, LineEntity, Region, SketchError, SketchPointId, SketchSegment,
    SketchSpace, SnapCurve, SourcePoints,
};
use pm_topology::{EdgeId, FaceId, VertexRef};

use crate::error::{FeatureError, ParameterError};
use crate::plane_choice::ChosenPlane;
use crate::reference::Located;
use crate::state::{State, sketch_index};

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
    /// The points at the ends, by key and place in the world; empty for a closed curve.
    ends: Option<[(DerivedKey, Vec3); 2]>,
    /// The key of the centre of the image of a circle or an arc.
    center: DerivedKey,
    /// The key of the point in the middle of the image of an arc.
    mid: DerivedKey,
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
        }
    }

    /// The key of an object of the image in role `role` that has no source point: the sources and the rank of the
    /// image's key.
    fn keyed(&self, role: Token) -> DerivedKey {
        DerivedKey {
            role,
            sources: self.key.sources.clone(),
            rank: self.key.rank,
        }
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

    /// The point projected from the object named `source` at `world`.
    fn projected_point(&mut self, source: &Name, world: Vec3) -> usize {
        self.point(projected(source), world)
    }

    /// Adds an entity, once per key.
    fn entity(&mut self, key: DerivedKey, geometry: EntityGeometry<usize>) {
        self.derived.entity(key, geometry);
    }

    /// Projects a curve: the entity of its image with its points, a fixed curve of the image where it is none of the
    /// entities built from points (see the module).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve on a surface whose image cannot be fitted.
    fn curve(&mut self, source: CurveSource) -> Result<(), ParameterError> {
        let Some(image) = source.curve.flatten(source.t0, source.t1, self.frame, source.tol) else {
            let open = source.ends.clone().filter(|[a, b]| a.0 != b.0);
            return self.fixed(&source, open.as_ref());
        };
        let key = source.key.clone();
        match (image, &source.ends) {
            (Flattened::Point(_), Some([a, b])) => {
                self.point(a.0.clone(), a.1);
                self.point(b.0.clone(), b.1);
            }
            (Flattened::Point(at), None) => {
                self.point_at(source.center.clone(), at);
            }
            // A line between the points at its ends; a conic seen edge-on between its outermost points.
            (Flattened::Segment(..), Some([a, b])) if matches!(source.curve, Curve::Line(_)) => {
                let start = self.point(a.0.clone(), a.1);
                let end = self.point(b.0.clone(), b.1);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
            }
            (Flattened::Segment(a, b), _) => {
                let start = self.point_at(source.keyed(Token::Start), a);
                let end = self.point_at(source.keyed(Token::End), b);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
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
    /// module).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve on a surface that cannot be fitted.
    fn curve_in_space(&mut self, source: CurveSource) -> Result<(), ParameterError> {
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
            (_, open) => self.fixed(&source, open)?,
        }
        Ok(())
    }

    /// Adds the fixed curve of a source with the points of its ends where it is `open` (none where it is closed).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve on a surface that cannot be fitted.
    fn fixed(&mut self, source: &CurveSource, open: Option<&[(DerivedKey, Vec3); 2]>) -> Result<(), ParameterError> {
        let (curve, t0, t1) = self.local_curve(source, open.is_none())?;
        let ends = open.map(|[a, b]| [self.point(a.0.clone(), a.1), self.point(b.0.clone(), b.1)]);
        self.entity(
            source.key.clone(),
            EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: std::sync::Arc::new(curve),
                t0,
                t1,
                ends,
            }),
        );
        Ok(())
    }

    /// The curve of a source in the coordinates of the frame with its range: in a spatial yield the curve itself, in
    /// a planar one its projection along the normal into z = 0. A line, a conic or a NURBS curve is moved (and
    /// projected, an affine map of its parameter: [`Curve::projected_along`]) exactly; a curve on a surface is fitted
    /// with the same parameter, periodic if it is `closed` (see the module).
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve on a surface that cannot be fitted.
    fn local_curve(&self, source: &CurveSource, closed: bool) -> Result<(Curve, f64, f64), ParameterError> {
        let planar = self.derived.space == SketchSpace::Planar;
        let flat = |p: Vec3| match planar {
            true => p.xy().with_z(0.0),
            false => p,
        };
        if !matches!(source.curve, Curve::Surface(_)) {
            let local = source.curve.transformed(&self.frame.to_world().inverse());
            if !planar {
                return Ok((local, source.t0, source.t1));
            }
            let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of a frame"));
            let (image, scale, shift) = local
                .projected_along(Vec3::Z, &plane)
                .expect("only a curve on a surface has no exact image");
            return Ok((image, scale * source.t0 + shift, scale * source.t1 + shift));
        }
        let unsupported = |_| ParameterError::ProjectionUnsupported {
            edge: source.name.clone(),
        };
        let breaks = source.curve.spans(source.t0, source.t1);
        let exact = |t: f64| Ok(flat(self.frame.local(source.curve.eval(t))));
        let deviation = |_: f64, fitted: Vec3, exact: Vec3| fitted.dist(exact);
        let (fitted, _) = match closed {
            true => NurbsCurve::fit_closed(breaks, Vec3::ZERO, exact, deviation),
            false => NurbsCurve::fit(breaks, exact, deviation),
        }
        .map_err(unsupported)?;
        Ok((Curve::Nurbs(std::sync::Arc::new(fitted)), source.t0, source.t1))
    }
}

/// The key of what is projected from the object named `source`.
fn projected(source: &Name) -> DerivedKey {
    role(Token::Projected, source)
}

/// The key of a point in role `role` on the curve named `curve`.
fn role(role: Token, curve: &Name) -> DerivedKey {
    DerivedKey::new(role, vec![curve.clone()])
}

/// A curve of the flat of a Surface Sketch for the boundary derivation: the image of an Edge in the plane z = 0 of
/// the sketch's coordinates, with the keys of the points at its ends.
pub(crate) struct FlatSource {
    /// The Edge, which names the entity.
    pub name: Name,
    /// The curve in the plane z = 0: a line, a circle, an ellipse or a NURBS curve.
    pub curve: Curve,
    /// The range of the image, ascending.
    pub t0: f64,
    /// The end of the range.
    pub t1: f64,
    /// The points at the ends by key and place; none for a closed image.
    pub ends: Option<[(DerivedKey, Vec3); 2]>,
}

/// What curves of the flat of a Surface Sketch yield: each the entity of its curve as a projection takes it (a line,
/// an arc or a circle, an ellipse or an arc of one, otherwise a fixed curve), keyed `Projected` by its name, with the
/// points of its ends by their keys, so that curves that end at one key share the point there.
///
/// # Errors
/// None for the curves of the flat, which are no curves on a surface; the error of the projection otherwise.
///
/// # Cost
/// That of a projection per curve: O(1) besides the lookups among the points yielded so far.
pub(crate) fn flat_yield(sources: Vec<FlatSource>) -> Result<Derived, ParameterError> {
    let mut yielded = Yield {
        frame: &Frame::WORLD,
        derived: Derived::default(),
    };
    for source in sources {
        yielded.curve(CurveSource {
            key: projected(&source.name),
            center: role(Token::Center, &source.name),
            mid: role(Token::Mid, &source.name),
            name: source.name,
            curve: source.curve,
            t0: source.t0,
            t1: source.t1,
            tol: LINEAR_RESOLUTION,
            ends: source.ends,
        })?;
    }
    Ok(yielded.derived)
}

/// What an object of a state offers a derivation: curves (an edge, the edges of a face, an entity of a sketch) or a
/// point (a vertex, a point of a sketch or a point entity), by name and place in the world. A curve is boxed: it is
/// several times the size of a point.
enum Source {
    Curve(Box<CurveSource>),
    Point(Name, Vec3),
}

impl State {
    /// What a derivation of kind `kind` yields from the objects `hits` of this state for a sketch of `space` in
    /// `frame` (the frame of the sketch): in a planar sketch in its plane z = 0, see the module for `Convert` and
    /// `Silhouette`, [`Derived::offset`] for `Offset` (of
    /// the projection), and for `Intersection` the points where the curves cross the plane, keyed `Pierce` by their
    /// curve and ranked in the order along it where one curve crosses more than once. The order of the result follows
    /// the order of `hits` and, for a face or a region, of its loops and lanes; points and entities each occur once.
    /// The objects of a sketch are taken where their sketch puts them into space, those of a Surface Sketch as their
    /// images on its Faces, a curve across Edges as a chain of pieces ([`curve_sources`]).
    ///
    /// # Preconditions
    /// The objects live in this state and are of kinds the derivation accepts ([`DerivationKind::accepts`]); the kind
    /// is not the boundary, which takes nothing from objects ([`flat_yield`] yields it).
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with [`SketchError::LeavesFaces`] for an object of a Surface Sketch whose image leaves
    /// its Faces, and the error of its image ([`crate::SketchPlace::whole_image`]);
    /// [`FeatureError::Sketch`] with the error of an offset that degenerates; [`FeatureError::Parameter`] with
    /// [`ParameterError::ProjectionUnsupported`] (`Convert`, `Offset`) for the first curve, of a face among them, on a
    /// surface whose image cannot be fitted (the image of any other curve is an entity, a fixed curve where it is no
    /// line or conic; an offset refuses a fixed curve with `NotOffsettable`),
    /// [`ParameterError::PierceFailed`] (`Intersection`) for the first curve whose crossings with the plane cannot be
    /// found, [`ParameterError::SilhouetteUnsupported`] for a face whose surface has no supported silhouette. In a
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
    ) -> Result<Derived, FeatureError> {
        let sources = || -> Result<Vec<Source>, FeatureError> {
            let mut sources = Vec::new();
            for &hit in hits {
                sources.extend(self.sources_of(hit)?);
            }
            Ok(sources)
        };
        if space == SketchSpace::Spatial {
            return match kind {
                DerivationKind::Convert => in_space(sources()?, frame).map_err(FeatureError::Parameter),
                DerivationKind::Plane => self.fixed_planes(hits, frame),
                DerivationKind::Boundary => panic!("the boundary is yielded by the Faces of a Surface Sketch"),
                DerivationKind::Offset { .. } | DerivationKind::Intersection | DerivationKind::Silhouette => {
                    Err(FeatureError::Sketch(SketchError::PlanarOnly(None)))
                }
            };
        }
        match kind {
            DerivationKind::Convert => projection(sources()?, frame).map_err(FeatureError::Parameter),
            DerivationKind::Offset { distance } => projection(sources()?, frame)
                .map_err(FeatureError::Parameter)?
                .offset(distance)
                .map_err(FeatureError::Sketch),
            DerivationKind::Intersection => crossings(&sources()?, frame).map_err(FeatureError::Parameter),
            DerivationKind::Silhouette => self.silhouette(hits, frame).map_err(FeatureError::Parameter),
            DerivationKind::Plane => Err(FeatureError::Sketch(SketchError::SpatialOnly(self.name_of(hits[0])))),
            DerivationKind::Boundary => panic!("the boundary is yielded by the Faces of a Surface Sketch"),
        }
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

    /// The edges of this state and the curves of its shown sketches as curves a pointer in a sketch snaps to: each
    /// projected into the plane z = 0 of `frame` as `Convert` projects it, named by the edge or the entity. A curve whose
    /// image no entity of a sketch can hold offers nothing, and neither does one seen as a point: a pointer has no
    /// reference to take from it.
    ///
    /// Of a sketch, the entities the model view draws: those that are no construction geometry and no point entity, of
    /// the sketches that are not hidden.
    ///
    /// # Parameters
    /// - `frame`: the frame of the sketch.
    /// - `hidden`: the names of the hidden features; a sketch among them offers nothing.
    ///
    /// # Returns
    /// The curves: first those of the edges, ascending by the ID of the edge, then those of the sketches in the order
    /// of their features, each ascending by the ID of the entity.
    ///
    /// # Cost
    /// One projection per edge of the world and per curve of a shown sketch, O(sketches · hidden) to leave out the
    /// hidden sketches; the list is allocated.
    pub fn snap_curves(&self, frame: &Frame, hidden: &[&Name]) -> Vec<SnapCurve> {
        let edges = self
            .world()
            .edges()
            .iter()
            .map(|(id, _)| Source::Curve(Box::new(self.edge_source(id))));
        let entities = self
            .sketches()
            .enumerate()
            .filter(|(_, entry)| !hidden.contains(&&entry.name))
            .flat_map(|(s, entry)| {
                let s = sketch_index(s);
                entry
                    .sketch
                    .entities()
                    .filter(|(_, e)| !e.construction && !matches!(e.geometry, EntityGeometry::Point(_)))
                    // An entity of a Surface Sketch whose image is not whole offers nothing to snap to.
                    .flat_map(move |(e, _)| self.entity_sources(s, e).unwrap_or_default())
            });
        let mut curves = Vec::new();
        for source in edges.chain(entities) {
            let Source::Curve(curve) = &source else {
                panic!("an edge or an entity with a curve is a curve");
            };
            let name = curve.name.clone();
            let points = curve.source_points(frame);
            let Ok(derived) = projection(vec![source], frame) else {
                continue;
            };
            curves.extend(derived.entities.iter().map(|entity| SnapCurve {
                name: name.clone(),
                geometry: entity.geometry.map(|&point| derived.points[point].position),
                source: Some(points),
            }));
        }
        curves
    }

    /// The silhouettes of the faces among `hits` in the plane z = 0 of `frame` (see the module).
    fn silhouette(&self, hits: &[Located], frame: &Frame) -> Result<Derived, ParameterError> {
        let mut derived = Derived::default();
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
                | Surface::Extrusion(_)
                | Surface::Blend(_)
                | Surface::Sweep(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Offset(_)
                | Surface::Straight(_) => {
                    return Err(ParameterError::SilhouetteUnsupported { face: name });
                }
            };
            let uv = face.uv_box();
            let (u0, u1, v0, v1) = (uv.min.x, uv.max.x, uv.min.y, uv.max.y);
            let axis = cylinder.frame();
            let n = frame.z();
            let at = |u: f64, v: f64| cylinder.eval(u, v);
            let size = face.bounding_box(&Transform::IDENTITY).diagonal();
            if axis.z().is_parallel_within(n, size, LINEAR_RESOLUTION) {
                // Seen along the axis: the circle of the cylinder, or the arc the face covers.
                let center = derived.point(role(Token::Center, &name), frame.local(axis.origin()));
                let key = role(Token::Side, &name);
                // A face whose angle reaches a full turn within the angular resolution covers the whole circle; a box
                // wider than a turn covers it as well.
                let full = match compare_with_tolerance(u1 - u0, TAU, ANGULAR_RESOLUTION) {
                    Comparison::Less => false,
                    Comparison::Within | Comparison::Greater => true,
                };
                if full {
                    derived.entity(
                        key,
                        EntityGeometry::Circle(CircleEntity {
                            center,
                            radius: cylinder.radius(),
                        }),
                    );
                } else {
                    let start = derived.point(role(Token::Start, &name), frame.local(at(u0, v0)));
                    let mid = derived.point(role(Token::Mid, &name), frame.local(at((u0 + u1) / 2.0, v0)));
                    let end = derived.point(role(Token::End, &name), frame.local(at(u1, v0)));
                    derived.entity(
                        key,
                        EntityGeometry::Arc(ArcEntity {
                            center,
                            start,
                            mid,
                            end,
                        }),
                    );
                }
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
                let key = |token| {
                    if ranked {
                        DerivedKey::ranked(token, vec![name.clone()], rank)
                    } else {
                        role(token, &name)
                    }
                };
                let (a, b) = (frame.local(at(u, v0)), frame.local(at(u, v1)));
                if a.xy().coincides(b.xy(), LINEAR_RESOLUTION) {
                    continue;
                }
                let start = derived.point(key(Token::Start), a);
                let end = derived.point(key(Token::End), b);
                derived.entity(key(Token::Side), EntityGeometry::Line(LineEntity { start, end }));
            }
        }
        Ok(derived)
    }

    /// What an object offers a derivation: the objects of a sketch where it puts them into space ([`SketchPlace`]).
    ///
    /// # Errors
    /// For an entity or a point of a Surface Sketch, those of its image ([`SketchPlace::whole_image`],
    /// [`State::point_of`]), with [`SketchError::LeavesFaces`] where it leaves the Faces.
    fn sources_of(&self, hit: Located) -> Result<Vec<Source>, FeatureError> {
        Ok(match hit {
            Located::Face(f) => self
                .face_edges(f)
                .into_iter()
                .map(|e| Source::Curve(Box::new(self.edge_source(e))))
                .collect(),
            Located::Edge(e) => vec![Source::Curve(Box::new(self.edge_source(e)))],
            Located::Vertex(v) => vec![Source::Point(self.name_of(hit), self.world().vertex(v).point())],
            Located::SketchEntity(s, e) => self.entity_sources(s, e)?,
            Located::SketchPoint(..) => vec![Source::Point(
                self.name_of(hit),
                self.point_of(hit)?.expect("a point of a sketch has a place"),
            )],
            Located::Region(s, r) => self.region_sources(s, r),
            Located::Curve(c) => vec![Source::Curve(Box::new(self.construction_curve_source(c)))],
            Located::Body(_)
            | Located::Sketch(_)
            | Located::Plane(_)
            | Located::Point(_)
            | Located::SketchPiece(..)
            | Located::EdgePiece(..) => {
                panic!(
                    "a derivation takes faces, edges, vertices, regions, the entities and points of sketches and \
                     construction curves"
                )
            }
        })
    }

    /// A region of a sketch as curves: the pieces of its loops, loop by loop in the direction of travel, each carried
    /// into the world in the direction of its entity ([`RegionKeys`] keys them).
    fn region_sources(&self, s: u32, r: u32) -> Vec<Source> {
        let entry = self.sketch_at(s);
        let to_world = entry.sketch.frame().to_world();
        let keys = RegionKeys::of(&entry.regions);
        region_pieces(&entry.regions[r as usize])
            .map(|piece| {
                let key = keys.piece(piece.segment);
                let ends = piece
                    .ends
                    .map(|ends| ends.map(|node| (keys.node(node), to_world.apply_point(node))));
                let in_role = |role: Token| DerivedKey {
                    role,
                    sources: key.sources.clone(),
                    rank: key.rank,
                };
                let (center, mid) = (in_role(Token::Center), in_role(Token::Mid));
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
                }))
            })
            .collect()
    }

    /// The edges of a face, loop by loop in the direction of travel, each once.
    fn face_edges(&self, face: FaceId) -> Vec<EdgeId> {
        self.world().edges_and_vertices(&[face]).0
    }

    /// A construction curve as a curve, taken as an edge is: it is open and has no vertices, so its ends, its centre and
    /// its middle are keyed by their roles on the curve.
    fn construction_curve_source(&self, c: u32) -> CurveSource {
        let entry = self.curve_at(c);
        let name = entry.name.clone();
        let (start, end) = (entry.curve.eval(entry.t0), entry.curve.eval(entry.t1));
        CurveSource {
            key: projected(&name),
            ends: Some([(role(Token::Start, &name), start), (role(Token::End, &name), end)]),
            curve: entry.curve.clone(),
            t0: entry.t0,
            t1: entry.t1,
            tol: LINEAR_RESOLUTION,
            center: role(Token::Center, &name),
            mid: role(Token::Mid, &name),
            name,
        }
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
        CurveSource::named(
            name.clone(),
            e.curve().clone(),
            e.t0(),
            e.t1(),
            e.tolerance(),
            ends,
            role(Token::Center, &name),
            role(Token::Mid, &name),
        )
    }

    /// An entity of a sketch where its sketch puts it into space ([`crate::SketchPlace`]): its curve with its points by
    /// their names, the point of a point entity, or the strokes of a text, each a curve of its own named after its
    /// stroke ([`curve_sources`]); nothing for an entity that is degenerate where it was solved (a solved sketch of a
    /// state has none).
    ///
    /// # Errors
    /// Those of [`curve_sources`]; [`SketchError::LeavesFaces`] for a point of a Surface Sketch beyond its Faces.
    fn entity_sources(&self, s: u32, e: EntityId) -> Result<Vec<Source>, FeatureError> {
        let entry = self.sketch_at(s);
        let (sketch, place) = (&entry.sketch, entry.place());
        let entity = sketch.entity(e);
        let named = |p: SketchPointId| sketch.point(p).name.clone();
        let point = |p: SketchPointId| -> Result<(Name, Vec3), FeatureError> {
            let at = self.point_of(Located::SketchPoint(s, p))?;
            Ok((named(p), at.expect("a point of a sketch has a place")))
        };
        let (center, mid) = match &entity.geometry {
            // A plane has no curve and no point to take.
            EntityGeometry::FixedPlane(_) => return Ok(Vec::new()),
            EntityGeometry::Point(p) => {
                let (name, at) = point(p.point)?;
                return Ok(vec![Source::Point(name, at)]);
            }
            EntityGeometry::Text(_) => {
                let mut sources = Vec::new();
                for stroke in sketch.entity_curves(e).unwrap_or_default() {
                    let (center, mid) = (role(Token::Center, &stroke.name), role(Token::Mid, &stroke.name));
                    let curve = &stroke.curve;
                    sources.extend(curve_sources(
                        place,
                        &stroke.name,
                        (&curve.curve, curve.t0, curve.t1),
                        (None, &point),
                        center,
                        mid,
                    )?);
                }
                return Ok(sources);
            }
            EntityGeometry::Line(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::FixedCurve(_) => (role(Token::Center, &entity.name), role(Token::Mid, &entity.name)),
            EntityGeometry::Circle(c) => (projected(&named(c.center)), role(Token::Mid, &entity.name)),
            EntityGeometry::Arc(a) => (projected(&named(a.center)), projected(&named(a.mid))),
            EntityGeometry::Ellipse(el) => (projected(&named(el.center)), role(Token::Mid, &entity.name)),
            EntityGeometry::EllipticalArc(el) => (projected(&named(el.center)), projected(&named(el.mid))),
        };
        let Some(c) = sketch.entity_curve(e).ok().flatten() else {
            return Ok(Vec::new());
        };
        let ends = match (c.start, c.end) {
            (Some(a), Some(b)) => Some([a, b]),
            _ => None,
        };
        curve_sources(place, &entity.name, (&c.curve, c.t0, c.t1), (ends, &point), center, mid)
    }
}

/// The curve of a sketch at `place`, over its range, named `name`, as sources: its image in space taken whole
/// ([`crate::SketchPlace::whole_image`]). An image of one piece is one source keyed `Projected` by `name`, with the
/// points at its ends (none for a closed curve; each named and placed by `point`, once the image is whole) and the keys
/// `center` and `mid`. An image of several pieces (a curve of a Surface Sketch across the Edges of its Faces) is one
/// source per piece, keyed `Projected` by `name` and ranked along the curve, with the centre and the middle of each in
/// their roles by its key; the point where piece i ends and the next begins is keyed `Corner` by `name` and ranked by
/// i, and where a closed curve closes by its last piece; the ends of an open curve are its points.
///
/// # Errors
/// Those of [`crate::SketchPlace::whole_image`], which name the curve; then those of `point`.
///
/// # Cost
/// That of the image, and the curve and a few keys per piece.
fn curve_sources<P: Copy>(
    place: crate::SketchPlace<'_>,
    name: &Name,
    (curve, t0, t1): (&Curve, f64, f64),
    (ends, point): (Option<[P; 2]>, impl Fn(P) -> Result<(Name, Vec3), FeatureError>),
    center: DerivedKey,
    mid: DerivedKey,
) -> Result<Vec<Source>, FeatureError> {
    let mut image = place.whole_image(curve, t0, t1, name)?;
    let ends = match ends {
        Some([a, b]) => Some([point(a)?, point(b)?]),
        None => None,
    };
    if image.len() == 1 {
        let (curve, t0, t1) = image.pop().expect("one piece");
        return Ok(vec![Source::Curve(Box::new(CurveSource::named(
            name.clone(),
            curve,
            t0,
            t1,
            LINEAR_RESOLUTION,
            ends,
            center,
            mid,
        )))]);
    }
    let last = image.len() - 1;
    let rank = |i: usize| FIRST_NUMBER + u32::try_from(i).expect("an image has fewer pieces than u32 counts");
    let corner = |i: usize| DerivedKey::ranked(Token::Corner, vec![name.clone()], rank(i));
    Ok(image
        .into_iter()
        .enumerate()
        .map(|(i, (curve, t0, t1))| {
            let start = match (i, &ends) {
                (0, Some([(start, at), _])) => (projected(start), *at),
                (0, None) => (corner(last), curve.eval(t0)),
                _ => (corner(i - 1), curve.eval(t0)),
            };
            let end = match (i == last, &ends) {
                (true, Some([_, (end, at)])) => (projected(end), *at),
                (true, None) | (false, _) => (corner(i), curve.eval(t1)),
            };
            let key = DerivedKey::ranked(Token::Projected, vec![name.clone()], rank(i));
            let in_role = |role: Token| DerivedKey {
                role,
                sources: key.sources.clone(),
                rank: key.rank,
            };
            Source::Curve(Box::new(CurveSource {
                name: name.clone(),
                center: in_role(Token::Center),
                mid: in_role(Token::Mid),
                key,
                curve,
                t0,
                t1,
                tol: LINEAR_RESOLUTION,
                ends: Some([start, end]),
            }))
        })
        .collect())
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
/// meet:
///
/// - a piece: `Projected` from its entity, ranked by its place along the entity among the pieces of that entity that
///   are edges of regions of the sketch, where there are several;
/// - a node: `Corner` from the entities whose pieces end there, sorted, ranked by its parameter along the first of
///   them among the nodes of the same entities, where there are several.
///
/// The corners of the loops at a node are the same numbers in every region, the node of the regions, and so are the
/// ranges of a piece in both regions beside it: nodes and pieces are told apart exactly.
///
/// # Cost
/// O(p log p) for the p pieces of the edges of all regions of the sketch; a sorted list of the pieces and a map of the
/// nodes.
struct RegionKeys {
    /// Every piece by its entity and its start along it ([`total_order_key`]), sorted, each once.
    pieces: Vec<(Name, i64)>,
    /// Per node, by the [`total_order_key`] of its coordinates, its key.
    nodes: BTreeMap<[i64; 3], DerivedKey>,
}

impl RegionKeys {
    /// The keys of the edges of `regions`, the regions of one sketch.
    fn of(regions: &[Region]) -> RegionKeys {
        let mut pieces: Vec<(Name, i64)> = Vec::new();
        // Per node the entities ending there, each with the parameter of the node along it.
        let mut at_nodes: BTreeMap<[i64; 3], Vec<(Name, i64)>> = BTreeMap::new();
        for piece in regions.iter().flat_map(region_pieces) {
            let segment = piece.segment;
            pieces.push((segment.entity.clone(), total_order_key(segment.t0)));
            for (node, t) in piece
                .ends
                .into_iter()
                .flat_map(|ends| ends.into_iter().zip([segment.t0, segment.t1]))
            {
                at_nodes
                    .entry(node_key(node))
                    .or_default()
                    .push((segment.entity.clone(), total_order_key(t)));
            }
        }
        pieces.sort_unstable();
        pieces.dedup();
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
        let mut nodes = BTreeMap::new();
        for same in by_entities.chunk_by(|a, b| a.0 == b.0) {
            let ranked = same.len() > 1;
            for (rank, (entities, _, node)) in (FIRST_NUMBER..).zip(same) {
                let key = if ranked {
                    DerivedKey::ranked(Token::Corner, entities.clone(), rank)
                } else {
                    DerivedKey::new(Token::Corner, entities.clone())
                };
                nodes.insert(*node, key);
            }
        }
        RegionKeys { pieces, nodes }
    }

    /// The key of the image of the piece `segment` of an edge of the regions.
    ///
    /// # Preconditions
    /// `segment` is a piece of an edge of the regions these keys were made of.
    fn piece(&self, segment: &SketchSegment) -> DerivedKey {
        let first = self.pieces.partition_point(|(entity, _)| *entity < segment.entity);
        let count = self.pieces[first..].partition_point(|(entity, _)| *entity == segment.entity);
        let at = self.pieces[first..first + count]
            .binary_search_by_key(&total_order_key(segment.t0), |&(_, start)| start)
            .expect("every piece of the regions starts at one of the starts of its entity");
        if count > 1 {
            let rank = FIRST_NUMBER + u32::try_from(at).expect("an entity has fewer pieces than u32 counts");
            DerivedKey::ranked(Token::Projected, vec![segment.entity.clone()], rank)
        } else {
            projected(&segment.entity)
        }
    }

    /// The key of the point at `node`, a node of the regions these keys were made of.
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

/// A node of the regions as the key of an ordered map: its coordinates by [`total_order_key`], exact, since every
/// region carries the same numbers for it.
fn node_key(node: Vec3) -> [i64; 3] {
    [
        total_order_key(node.x),
        total_order_key(node.y),
        total_order_key(node.z),
    ]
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
            Source::Point(name, at) => {
                yielded.projected_point(&name, at);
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
            Source::Point(name, at) => {
                yielded.projected_point(&name, at);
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
            let key = if ranked {
                DerivedKey::ranked(Token::Pierce, vec![c.name.clone()], rank)
            } else {
                role(Token::Pierce, &c.name)
            };
            derived.point(key, frame.local(c.curve.eval(t)));
        }
    }
    Ok(derived)
}
