//! What a derivation of a sketch yields from objects of a state: the points and entities in the plane of the sketch,
//! keyed by their sources, which the sketch names and holds (see [`pm_sketch::Derived`]).
//!
//! **Projection** (`Convert`): every curve, an edge of the model or an entity of another sketch, is projected along
//! the normal of the sketch ([`GeometricAlgorithmsCurve::flatten`]) and becomes the entity of its image: a line, a
//! circle or an arc of one, an ellipse or an arc of one (a circle in a tilted plane, an ellipse), or a line for a conic
//! seen edge-on. A face stands for all its edges, loop by loop. Its points are the images of the points of the source:
//! the vertices at the ends of an edge, the points of an entity, so that two edges that meet at a vertex share the
//! point there; a point without a source point (the centre and the middle of an arc of an edge, the ends of the
//! semi-axes of an ellipse, the outermost points of a conic seen edge-on) is keyed by its role and the curve. A vertex
//! or a point of another sketch becomes a point. A line along the normal becomes the points of its ends, nothing more.
//!
//! **Silhouette**: the outline of a curved face seen along the normal of the sketch, where the face turns away from
//! the eye. Of a cylinder, the generators where its normal is perpendicular to the normal of the sketch, as far as the
//! face reaches (two lines, or one, of a part of a cylinder), keyed `Side` by the face; of a cylinder whose axis runs
//! along the normal, its circle (or the arc the face covers). A plane has no outline of its own (its edges are its
//! outline, which `Convert` takes). The silhouettes of the other surfaces are not supported.

use std::f64::consts::{PI, TAU};

use pm_analysis::prelude::*;
use pm_geometric_algorithms::Flattened;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, Surface, SurfaceEval, representative_from};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Placement, Range, Transform, Vec2, Vec3, atan2, compare_exact,
    compare_with_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{
    ArcEntity, CircleEntity, DerivationKind, Derived, DerivedKey, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    EntityId, LineEntity, SketchPointId, SnapCurve, SourcePoints,
};
use pm_topology::{EdgeId, FaceId, VertexRef};

use crate::error::{FeatureError, ParameterError};
use crate::reference::Located;
use crate::state::{State, sketch_index};

/// A curve to project with the names of what lies on it.
struct CurveSource {
    /// The edge or the entity, which names the entity of the image.
    name: Name,
    /// The curve in world coordinates.
    curve: Curve,
    /// The range of the piece.
    t0: f64,
    t1: f64,
    /// The tolerance of the decisions of the projection.
    tol: f64,
    /// The points at the ends, by name and place in the world; empty for a closed curve.
    ends: Option<[(Name, Vec3); 2]>,
    /// The key of the centre of the image of a circle or an arc.
    center: DerivedKey,
    /// The key of the point in the middle of the image of an arc.
    mid: DerivedKey,
}

impl CurveSource {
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

    /// Projects a curve: the entity of its image with its points.
    ///
    /// # Errors
    /// [`ParameterError::ProjectionUnsupported`] for a curve whose image no entity of a sketch can hold.
    fn curve(&mut self, source: CurveSource) -> Result<(), ParameterError> {
        let Some(image) = source.curve.flatten(source.t0, source.t1, self.frame, source.tol) else {
            return Err(ParameterError::ProjectionUnsupported { edge: source.name });
        };
        let key = projected(&source.name);
        match (image, &source.ends) {
            (Flattened::Point(_), Some([a, b])) => {
                self.projected_point(&a.0, a.1);
                self.projected_point(&b.0, b.1);
            }
            (Flattened::Point(at), None) => {
                self.point_at(source.center, at);
            }
            // A line between the points at its ends; a conic seen edge-on between its outermost points.
            (Flattened::Segment(..), Some([a, b])) if matches!(source.curve, Curve::Line(_)) => {
                let start = self.projected_point(&a.0, a.1);
                let end = self.projected_point(&b.0, b.1);
                self.entity(key, EntityGeometry::Line(LineEntity { start, end }));
            }
            (Flattened::Segment(a, b), _) => {
                let start = self.point_at(role(Token::Start, &source.name), a);
                let end = self.point_at(role(Token::End, &source.name), b);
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
                    let center = self.point_at(source.center, moved.map_or(at_center, |m| m.0));
                    let start = self.projected_point(&a.0, a.1);
                    let end = self.projected_point(&b.0, b.1);
                    let mid = match moved {
                        Some((_, through)) => self.point_at(source.mid, through),
                        None => self.point(source.mid, middle),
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
                    let center = self.point_at(source.center, at_center);
                    self.entity(key, EntityGeometry::Circle(CircleEntity { center, radius }));
                }
            },
            (Flattened::Ellipse(ellipse), ends) => {
                let frame = ellipse.frame();
                let center = self.point_at(source.center, frame.origin());
                let major = self.point_at(
                    role(Token::Major, &source.name),
                    frame.origin() + frame.x() * ellipse.major(),
                );
                let minor = self.point_at(
                    role(Token::Minor, &source.name),
                    frame.origin() + frame.y() * ellipse.minor(),
                );
                match ends {
                    Some([a, b]) if a.0 != b.0 => {
                        let start = self.projected_point(&a.0, a.1);
                        let end = self.projected_point(&b.0, b.1);
                        let middle = source.curve.eval((source.t0 + source.t1) / 2.0);
                        let mid = self.point(source.mid, middle);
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

/// The key of what is projected from the object named `source`.
fn projected(source: &Name) -> DerivedKey {
    role(Token::Projected, source)
}

/// The key of a point in role `role` on the curve named `curve`.
fn role(role: Token, curve: &Name) -> DerivedKey {
    DerivedKey::new(role, vec![curve.clone()])
}

/// What an object of a state offers a derivation: curves (an edge, the edges of a face, an entity of a sketch) or a
/// point (a vertex, a point of a sketch or a point entity), by name and place in the world. A curve is boxed: it is
/// several times the size of a point.
enum Source {
    Curve(Box<CurveSource>),
    Point(Name, Vec3),
}

impl State {
    /// What a derivation of kind `kind` yields from the objects `hits` of this state in the plane z = 0 of `frame`
    /// (the frame of the sketch): see the module for `Convert` and `Silhouette`, [`Derived::offset`] for `Offset` (of
    /// the projection), and for `Intersection` the points where the curves cross the plane, keyed `Pierce` by their
    /// curve and ranked in the order along it where one curve crosses more than once. The order of the result follows
    /// the order of `hits` and, for a face, of its loops and lanes; points and entities each occur once.
    ///
    /// # Preconditions
    /// The objects live in this state and are of kinds the derivation accepts ([`DerivationKind::accepts`]).
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with the error of an offset that degenerates; [`FeatureError::Parameter`] with
    /// [`ParameterError::ProjectionUnsupported`] (`Convert`, `Offset`) for the first curve, of a face among them,
    /// whose image no entity of a sketch can hold (an intersection curve, e.g. the hyperbola where a plane parallel
    /// to the axis of a cone cuts it: a sketch has neither hyperbolas nor splines),
    /// [`ParameterError::PierceFailed`] (`Intersection`) for the first curve whose crossings with the plane cannot be
    /// found, [`ParameterError::SilhouetteUnsupported`] for a face whose surface has no supported silhouette.
    ///
    /// # Cost
    /// O(1) per curve, point and face: a projection, the crossings with the plane or the generators of a silhouette,
    /// and a few lookups among the points yielded so far, O(points) each; for an offset that of [`Derived::offset`].
    pub fn derived(&self, kind: DerivationKind, hits: &[Located], frame: &Frame) -> Result<Derived, FeatureError> {
        let sources = || -> Vec<Source> { hits.iter().flat_map(|&hit| self.sources_of(hit)).collect() };
        match kind {
            DerivationKind::Convert => projection(sources(), frame).map_err(FeatureError::Parameter),
            DerivationKind::Offset { distance } => projection(sources(), frame)
                .map_err(FeatureError::Parameter)?
                .offset(distance)
                .map_err(FeatureError::Sketch),
            DerivationKind::Intersection => crossings(&sources(), frame).map_err(FeatureError::Parameter),
            DerivationKind::Silhouette => self.silhouette(hits, frame).map_err(FeatureError::Parameter),
        }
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
                    .flat_map(move |(e, _)| self.entity_sources(s, e))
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
                | Surface::GuidedLoft(_) => {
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

    /// What an object offers a derivation.
    fn sources_of(&self, hit: Located) -> Vec<Source> {
        match hit {
            Located::Face(f) => self
                .face_edges(f)
                .into_iter()
                .map(|e| Source::Curve(Box::new(self.edge_source(e))))
                .collect(),
            Located::Edge(e) => vec![Source::Curve(Box::new(self.edge_source(e)))],
            Located::Vertex(v) => vec![Source::Point(self.name_of(hit), self.world().vertex(v).point())],
            Located::SketchEntity(s, e) => self.entity_sources(s, e),
            Located::SketchPoint(s, p) => {
                let entry = self.sketch_at(s);
                let point = entry.sketch.point(p);
                vec![Source::Point(
                    point.name.clone(),
                    entry.sketch.frame().global(point.position),
                )]
            }
            Located::Body(_) | Located::Sketch(_) | Located::Region(..) | Located::Plane(_) => {
                panic!("a derivation takes faces, edges, vertices and the entities and points of sketches")
            }
        }
    }

    /// The edges of a face, loop by loop in the direction of travel, each once.
    fn face_edges(&self, face: FaceId) -> Vec<EdgeId> {
        self.world().edges_and_vertices(&[face]).0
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
        CurveSource {
            center: role(Token::Center, &name),
            mid: role(Token::Mid, &name),
            curve: e.curve().clone(),
            t0: e.t0(),
            t1: e.t1(),
            tol: e.tolerance(),
            ends,
            name,
        }
    }

    /// An entity of a sketch: its curve carried into the world with its points by their names, the point of a point
    /// entity, or the strokes of a text, each a curve of its own named after its stroke; nothing for an entity that is
    /// degenerate where it was solved (a solved sketch of a state has none).
    fn entity_sources(&self, s: u32, e: EntityId) -> Vec<Source> {
        let entry = self.sketch_at(s);
        let sketch = &entry.sketch;
        let to_world = sketch.frame().to_world();
        let entity = sketch.entity(e);
        let point = |p: SketchPointId| {
            let point = sketch.point(p);
            (point.name.clone(), to_world.apply_point(point.position))
        };
        let (center, mid) = match &entity.geometry {
            EntityGeometry::Point(p) => {
                let (name, at) = point(p.point);
                return vec![Source::Point(name, at)];
            }
            EntityGeometry::Text(_) => {
                let strokes = sketch.entity_curves(e).unwrap_or_default();
                return strokes
                    .into_iter()
                    .map(|stroke| {
                        Source::Curve(Box::new(CurveSource {
                            center: role(Token::Center, &stroke.name),
                            mid: role(Token::Mid, &stroke.name),
                            curve: stroke.curve.curve.transformed(&to_world),
                            t0: stroke.curve.t0,
                            t1: stroke.curve.t1,
                            tol: LINEAR_RESOLUTION,
                            ends: None,
                            name: stroke.name,
                        }))
                    })
                    .collect();
            }
            EntityGeometry::Line(_) | EntityGeometry::InterpolatingSpline(_) => {
                (role(Token::Center, &entity.name), role(Token::Mid, &entity.name))
            }
            EntityGeometry::Circle(c) => (projected(&point(c.center).0), role(Token::Mid, &entity.name)),
            EntityGeometry::Arc(a) => (projected(&point(a.center).0), projected(&point(a.mid).0)),
            EntityGeometry::Ellipse(el) => (projected(&point(el.center).0), role(Token::Mid, &entity.name)),
            EntityGeometry::EllipticalArc(el) => (projected(&point(el.center).0), projected(&point(el.mid).0)),
        };
        let Some(c) = sketch.entity_curve(e).ok().flatten() else {
            return Vec::new();
        };
        let ends = match (c.start, c.end) {
            (Some(a), Some(b)) => Some([point(a), point(b)]),
            _ => None,
        };
        vec![Source::Curve(Box::new(CurveSource {
            name: entity.name.clone(),
            curve: c.curve.transformed(&to_world),
            t0: c.t0,
            t1: c.t1,
            tol: LINEAR_RESOLUTION,
            ends,
            center,
            mid,
        }))]
    }
}

/// The projection of the sources into the plane z = 0 of `frame` (`Convert`).
///
/// # Errors
/// [`ParameterError::ProjectionUnsupported`] for the first curve whose image no entity of a sketch can hold.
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
