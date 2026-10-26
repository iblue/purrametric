//! What a derivation of a sketch yields from objects of a state: the points and entities in the plane of the sketch,
//! keyed by their sources, which the sketch names and holds (see [`pm_sketch::Derived`]).
//!
//! **Projection** (`Convert`): every curve, an edge of the model or an entity of another sketch, is projected along
//! the normal of the sketch ([`GeometricAlgorithmsCurve::flatten`]) and becomes the entity of its image: a line, a
//! circle, an arc, or a line for a conic seen edge-on. A face stands for all its edges, loop by loop. Its points are
//! the images of the points of the source: the vertices at the ends of an edge, the points of an entity, so that two
//! edges that meet at a vertex share the point there; a point without a source point (the centre and the middle of an
//! arc of an edge, the outermost points of a conic seen edge-on) is keyed by its role and the curve. A vertex or a
//! point of another sketch becomes a point. A line along the normal becomes the points of its ends, nothing more.

use pm_geometric_algorithms::Flattened;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_sketch::{
    ArcEntity, CircleEntity, DerivationKind, Derived, DerivedKey, EntityGeometry, EntityId, LineEntity, SketchPointId,
};
use pm_topology::{EdgeId, FaceId, VertexRef};

use crate::error::{FeatureError, ParameterError};
use crate::reference::Located;
use crate::state::State;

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
    fn curve(&mut self, source: CurveSource) -> Result<(), ParameterError> {
        let image = source.curve.flatten(source.t0, source.t1, self.frame, source.tol);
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
            (Flattened::Circle { center, radius }, ends) => {
                let center = self.point_at(source.center, center);
                match ends {
                    Some([a, b]) if a.0 != b.0 => {
                        let start = self.projected_point(&a.0, a.1);
                        let end = self.projected_point(&b.0, b.1);
                        let middle = source.curve.eval((source.t0 + source.t1) / 2.0);
                        let mid = self.point(source.mid, middle);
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
                    _ => self.entity(key, EntityGeometry::Circle(CircleEntity { center, radius })),
                }
            }
            (Flattened::Ellipse(_), _) => {
                return Err(ParameterError::NotProjectable { object: source.name });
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
    /// (the frame of the sketch): see the module for `Convert`, [`Derived::offset`] for `Offset` (of the projection),
    /// and for `Intersection` the points where the curves cross the plane, keyed `Pierce` by their curve and ranked in
    /// the order along it where one curve crosses more than once. The order of the result follows the order of `hits`
    /// and, for a face, of its loops and lanes; points and entities each occur once.
    ///
    /// # Preconditions
    /// The objects live in this state and are of kinds the derivation accepts ([`DerivationKind::accepts`]).
    ///
    /// # Errors
    /// [`FeatureError::Parameter`] with [`ParameterError::NotProjectable`] for a curve whose image is an ellipse;
    /// [`FeatureError::Sketch`] with the error of an offset that degenerates.
    ///
    /// # Cost
    /// O(1) per curve and point: a projection or the crossings with the plane, and a few lookups among the points
    /// yielded so far, O(points) each; for an offset that of [`Derived::offset`].
    pub fn derived(&self, kind: DerivationKind, hits: &[Located], frame: &Frame) -> Result<Derived, FeatureError> {
        let sources: Vec<Source> = hits.iter().flat_map(|&hit| self.sources_of(hit)).collect();
        match kind {
            DerivationKind::Convert => projection(sources, frame).map_err(FeatureError::Parameter),
            DerivationKind::Offset { distance } => projection(sources, frame)
                .map_err(FeatureError::Parameter)?
                .offset(distance)
                .map_err(FeatureError::Sketch),
            DerivationKind::Intersection => Ok(crossings(&sources, frame)),
        }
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
            Located::SketchEntity(s, e) => self.entity_source(s, e).into_iter().collect(),
            Located::SketchPoint(s, p) => {
                let entry = self.sketch_at(s);
                let point = entry.sketch.point(p);
                vec![Source::Point(
                    point.name.clone(),
                    entry.sketch.frame().global(point.position),
                )]
            }
            Located::Body(_) | Located::Sketch(_) | Located::Region(..) => {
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

    /// An entity of a sketch: its curve carried into the world with its points by their names, or the point of a point
    /// entity; nothing for an entity that is degenerate where it was solved (a solved sketch of a state has none).
    fn entity_source(&self, s: u32, e: EntityId) -> Option<Source> {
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
                return Some(Source::Point(name, at));
            }
            EntityGeometry::Line(_) => (role(Token::Center, &entity.name), role(Token::Mid, &entity.name)),
            EntityGeometry::Circle(c) => (projected(&point(c.center).0), role(Token::Mid, &entity.name)),
            EntityGeometry::Arc(a) => (projected(&point(a.center).0), projected(&point(a.mid).0)),
        };
        let c = sketch.entity_curve(e).ok()??;
        let ends = match (c.start, c.end) {
            (Some(a), Some(b)) => Some([point(a), point(b)]),
            _ => None,
        };
        Some(Source::Curve(Box::new(CurveSource {
            name: entity.name.clone(),
            curve: c.curve.transformed(&to_world),
            t0: c.t0,
            t1: c.t1,
            tol: LINEAR_RESOLUTION,
            ends,
            center,
            mid,
        })))
    }
}

/// The projection of the sources into the plane z = 0 of `frame` (`Convert`).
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
fn crossings(sources: &[Source], frame: &Frame) -> Derived {
    let mut derived = Derived::default();
    for source in sources {
        let Source::Curve(c) = source else {
            continue;
        };
        let crossings = c.curve.plane_crossings(c.t0, c.t1, frame, c.tol);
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
    derived
}
