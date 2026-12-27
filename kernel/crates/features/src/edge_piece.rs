//! Pieces of edges: an edge of a Body cut at what lies on it, so that a field that takes pieces (the boundary of a
//! fill) can take the edge between two such places. The edge stays one edge of its Body: no feature changes the world
//! for it, and every reference to the edge gets the whole edge.
//!
//! **Rule.** An edge is cut ([`CutCurve`]) at
//!
//! 1. every point that a sketch of the state puts on it ([`pm_sketch::Sketch::points_on_sources`]: a point yielded from
//!    the edge alone, as where it pierces the plane of a sketch, or held on a curve converted from it), which lies in
//!    space within the linear resolution to which a sketch is solved,
//! 2. every Vertex of another Body, which lies in space within its own tolerance.
//!
//! | On the edge | Cuts |
//! |---|---|
//! | a point its sketch put on the edge, and on it in space | the edge, at the point |
//! | a point its sketch put on the edge, but off it in space (on the projection of the edge into a plane the edge does not lie in) | nothing |
//! | a point of a sketch that only lies near the edge, not put on it by its sketch | nothing |
//! | a Vertex of another Body that lies on the edge in space | the edge, at the Vertex |
//! | a Vertex of the Body of the edge that is no end of it | nothing |
//! | any of these at a Vertex of the edge, within the sum of their tolerances | nothing: the edge already ends there |
//! | any of these where something cuts that cuts before it, within the tolerance | nothing more |
//!
//! A piece is the edge over the range between two neighbouring cuts, or between a cut and a place where the curve of
//! the edge does not continue: an end of an open edge, or of a ring edge whose curve has no period. A ring edge on a
//! periodic curve cut at k ≥ 1 places has k pieces, one of them across the start of its range. An edge without a cut
//! has no pieces: it is its own only piece.
//!
//! **Names.** Those of [`crate::cutting`]: a link `Piece` in every feature that cuts, in the order of the features,
//! with the evidence of what bounds the piece at its two ends: the points of sketches and the Vertices of other Bodies
//! at a cut, the Vertex at an end of the edge. A point of a sketch cuts in the name of the sketch, a Vertex in that of
//! the last feature that occurs in its name.
//!
//! **Cost.** The pieces of all edges of a state are formed together when the first is asked for, and kept until the
//! state changes. With s sketches and p points put on sources: the resolution of every source of those points as an
//! edge. A state of one Body adds nothing to it. With several Bodies, v Vertices and e edges: a pass over the Vertices
//! for the box of those of each Body, a query of these boxes per edge, and only for the Bodies whose Vertices come
//! near an edge of another a [`BoxTree`] of their Vertices and a query of it per such edge; for 40 Bodies of 500 Faces
//! each some ten milliseconds. Per edge that something comes near the cost of [`CutCurve::cut`], some 30 µs per cut,
//! most of it for the names.

use std::collections::BTreeMap;

use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Box3, BoxTree, LINEAR_RESOLUTION};
use pm_topology::{BodyId, EdgeId, EdgeRef, VertexId, VertexRef};

use crate::cutting::{CutCurve, Cutter, Stage, cut_from, lies_within};
use crate::reference::{FeaturesReference, Located, Need};
use crate::state::{State, sketch_index};

/// A piece of an edge: the edge over the range between two neighbouring cuts, or a cut and a place where its curve does
/// not continue (see the module).
///
/// Invariant: t0 < t1; the range lies in that of the edge, for a ring edge on a periodic curve possibly across the start
/// of its range (t1 beyond the end of the range by less than a period); `name` is the name of the edge with one link
/// `Piece` per feature that cut it. Established by [`State::edge_pieces`].
///
/// # Cost
/// A name, an ID and two numbers, about 32 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgePiece {
    /// `Edge(…) ‹Sketch 2: Piece, Around(Sketch 2 / SketchPoint 3, Vertex(…))›`.
    pub name: Name,
    /// The edge it is a piece of.
    pub edge: EdgeId,
    /// The start of the range of the piece on the curve of the edge, in the direction of the edge.
    pub t0: f64,
    /// The end of the range of the piece.
    pub t1: f64,
}

/// An edge that something cuts.
///
/// Invariant: `pieces` are the pieces of the edge along it, at least one, as `cutters`, in the order in which they cut,
/// cut them. Established by [`State::formed_edge_pieces`].
#[derive(Clone, Debug)]
pub(crate) struct CutEdge {
    pieces: Vec<EdgePiece>,
    /// What may cut the edge.
    cutters: Vec<Cutter>,
    /// The period of the curve of a ring edge that ends nowhere.
    period: Option<f64>,
}

/// Every edge of a state that something cuts.
pub(crate) type CutEdges = BTreeMap<EdgeId, CutEdge>;

/// The Vertices of one Body, to find those near an edge of another.
struct BodyVertices {
    body: BodyId,
    vertices: Vec<VertexId>,
    /// The boxes of the Vertices, each grown by the tolerance of its Vertex.
    boxes: Vec<Box3>,
}

impl State {
    /// The pieces of the edge `edge`, along it (see the module); empty for an edge without a cut, which is its own only
    /// piece.
    ///
    /// # Preconditions
    /// The edge lives in this state.
    ///
    /// # Cost
    /// On the first call for a state that of all its pieces (see the module), afterwards a lookup.
    pub fn edge_pieces(&self, edge: EdgeId) -> &[EdgePiece] {
        self.cuts_of_edges().get(&edge).map_or(&[], |cut| cut.pieces.as_slice())
    }

    /// Every edge of the state that something cuts (see the module), each once, in the order of their IDs.
    ///
    /// # Cost
    /// As [`State::edge_pieces`], and a list of the edges.
    pub fn cut_edges(&self) -> Vec<EdgeId> {
        self.cuts_of_edges().keys().copied().collect()
    }

    /// The piece `index` of [`State::edge_pieces`] of `edge`.
    ///
    /// # Preconditions
    /// The edge has more than `index` pieces: the index comes from this state (a [`Located::EdgePiece`] of it).
    pub(crate) fn edge_piece(&self, edge: EdgeId, index: u32) -> &EdgePiece {
        self.edge_pieces(edge)
            .get(index as usize)
            .expect("a located piece of an edge is one of the pieces of its edge in its state")
    }

    /// The piece of an edge named `name`, if the name has the form of one: links `Piece` with the evidence `Around` on
    /// the name of an edge of the state. An edge that a feature split has such links of its own; the edge is the one
    /// with the longest name that has a piece `name`.
    ///
    /// # Cost
    /// A lookup in the index per link of the name, and [`State::edge_pieces`] where one finds an edge.
    pub(crate) fn locate_edge_piece(&self, name: &Name) -> Option<Located> {
        let mut base = name;
        while let Some((whole, _)) = cut_from(base) {
            base = whole;
            if let Some(Located::Edge(edge)) = self.locate_indexed(base)
                && let Some(index) = self.edge_pieces(edge).iter().position(|p| p.name == *name)
            {
                return Some(Located::EdgePiece(edge, sketch_index(index)));
            }
        }
        None
    }

    /// The pieces of an edge that lie in the piece named `name` ([`State::pieces_within`]).
    ///
    /// # Cost
    /// A lookup in the index per link of the name, [`State::edge_pieces`] and [`CutCurve::cut`] where one finds an
    /// edge.
    pub(crate) fn edge_pieces_within(&self, name: &Name) -> Option<Vec<Located>> {
        let mut base = name;
        let mut by = Vec::new();
        while let Some((whole, feature)) = cut_from(base) {
            base = whole;
            by.push(feature);
            if let Some(Located::Edge(edge)) = self.locate_indexed(base)
                && let Some(cut) = self.cuts_of_edges().get(&edge)
            {
                let of_name = |_: &CutCurve<'_>| cut.cutters.iter().filter(|c| by.contains(&&c.by)).cloned().collect();
                let then = self.cut_edge(self.world().edge(edge), of_name)?;
                if let Some(whole) = then.pieces.iter().find(|p| p.name == *name) {
                    return Some(
                        (0..)
                            .zip(&cut.pieces)
                            .filter(|(_, p)| lies_within((p.t0, p.t1), (whole.t0, whole.t1), cut.period))
                            .map(|(index, _)| Located::EdgePiece(edge, index))
                            .collect(),
                    );
                }
            }
        }
        None
    }

    /// The pieces of all edges of this state (see the module).
    ///
    /// # Cost
    /// See the module.
    pub(crate) fn formed_edge_pieces(&self) -> CutEdges {
        let mut near: BTreeMap<EdgeId, (Vec<Cutter>, Vec<VertexId>)> = BTreeMap::new();
        for (edge, cutter) in self.points_put_on_edges() {
            near.entry(edge).or_default().0.push(cutter);
        }
        for (edge, vertices) in self.vertices_near_edges() {
            near.entry(edge).or_default().1.extend(vertices);
        }
        near.into_iter()
            .filter_map(|(edge, (points, vertices))| {
                let cutters = |cut: &CutCurve<'_>| self.in_cutting_order(cut, points, &vertices);
                Some((edge, self.cut_edge(self.world().edge(edge), cutters)?))
            })
            .collect()
    }

    /// The edge `e` cut by those of `cutters` that lie on it, given for its curve in the order in which they cut; none
    /// if nothing cuts it, or while a running feature has not named it.
    ///
    /// # Cost
    /// That of `cutters` and of [`CutCurve::cut`].
    fn cut_edge(&self, e: EdgeRef<'_>, cutters: impl FnOnce(&CutCurve<'_>) -> Vec<Cutter>) -> Option<CutEdge> {
        let name = e.name()?;
        let curve = e.curve();
        // A ring edge on a periodic curve has no place where it ends; every other edge ends where its range does.
        let period = match (e.start(), e.end()) {
            (None, None) => curve.period(),
            _ => None,
        };
        let end = |vertex: Option<VertexRef<'_>>, t: f64| match vertex {
            Some(v) => (v.point(), v.tolerance()),
            None => (curve.eval(t), e.tolerance()),
        };
        let named = |vertex: Option<VertexRef<'_>>| vertex.and_then(|v| v.name().cloned()).into_iter().collect();
        let (ends, names) = match period {
            Some(_) => (Vec::new(), None),
            None => (
                vec![end(e.start(), e.t0()), end(e.end(), e.t1())],
                Some([named(e.start()), named(e.end())]),
            ),
        };
        let whole = Stage {
            name: name.clone(),
            t0: e.t0(),
            t1: e.t1(),
            ends: names,
        };
        let cut = CutCurve {
            curve,
            range: (e.t0(), e.t1()),
            tol: e.tolerance(),
            ends,
            period,
            frame: self.frame_of(name),
        };
        let cutters = cutters(&cut);
        let pieces: Vec<EdgePiece> = cut
            .cut(vec![whole], &cutters)
            .into_iter()
            .filter(|stage| stage.name != *name)
            .map(|stage| EdgePiece {
                name: stage.name,
                edge: e.id(),
                t0: stage.t0,
                t1: stage.t1,
            })
            .collect();
        (!pieces.is_empty()).then_some(CutEdge {
            pieces,
            cutters,
            period,
        })
    }

    /// The points the sketches of the state put on edges ([`pm_sketch::Sketch::points_on_sources`]), each source
    /// resolved as an edge in this state, before it is decided whether they lie on them in space: in the order of the
    /// sketches and of their points, each where it lies in space ([`crate::SketchPlace::point_in_space`]); a point on a
    /// source that resolves to several edges once per edge, and none on a source that resolves to no edge or not
    /// reliably, nor a point of a Surface Sketch beyond its Faces.
    ///
    /// # Cost
    /// A resolution per source of a point put on one, per sketch.
    fn points_put_on_edges(&self) -> Vec<(EdgeId, Cutter)> {
        let mut put = Vec::new();
        for entry in self.sketches() {
            let sketch = &entry.sketch;
            let mut resolved: Vec<(Name, Vec<EdgeId>)> = Vec::new();
            for on in sketch.points_on_sources() {
                let edges = match resolved.iter().find(|(source, _)| *source == on.source) {
                    Some((_, edges)) => edges.clone(),
                    None => {
                        let edges = self.edges_of_source(&on.source);
                        resolved.push((on.source.clone(), edges.clone()));
                        edges
                    }
                };
                let point = sketch.point(on.point);
                // A point of a Surface Sketch beyond its Faces lies on no Edge in space.
                let Some(at) = entry.place().point_in_space(point.position) else {
                    continue;
                };
                for edge in edges {
                    let cutter = Cutter {
                        by: entry.name.clone(),
                        name: point.name.clone(),
                        at,
                        tol: LINEAR_RESOLUTION,
                    };
                    put.push((edge, cutter));
                }
            }
        }
        put
    }

    /// The edges of this state that the name `source` resolves to as an edge; empty where it resolves to none or not
    /// reliably.
    ///
    /// # Cost
    /// One resolution.
    fn edges_of_source(&self, source: &Name) -> Vec<EdgeId> {
        let reference = Reference::restore(EntityKind::Edge, source.clone());
        reference.resolve(self, Need::Many).map_or_else(
            |_| Vec::new(),
            |resolution| {
                resolution
                    .hits
                    .iter()
                    .filter_map(|&hit| match hit {
                        Located::Edge(edge) => Some(edge),
                        _ => None,
                    })
                    .collect()
            },
        )
    }

    /// The Vertices of other Bodies whose box touches that of an edge, each grown by its tolerance, in the order of the
    /// Bodies and of the IDs of their Vertices: before it is decided whether they lie on the edge. None in a state of
    /// fewer than two Bodies.
    ///
    /// # Cost
    /// See the module.
    fn vertices_near_edges(&self) -> Vec<(EdgeId, Vec<VertexId>)> {
        let mut near = Vec::new();
        let of_bodies = self.vertices_of_bodies();
        // One Body with Vertices is enough: the edges of another may be rings without any.
        if of_bodies.is_empty() {
            return near;
        }
        let world = self.world();
        let hulls = of_bodies
            .iter()
            .map(|b| b.boxes.iter().fold(Box3::empty(), |hull, b| hull.union(b)))
            .collect();
        let hulls = BoxTree::new(hulls);
        // The Vertices of a Body that no edge of another comes near need no tree.
        let mut trees: Vec<Option<BoxTree>> = vec![None; of_bodies.len()];
        let (mut bodies, mut vertices) = (Vec::new(), Vec::new());
        for (edge, _) in world.edges().iter() {
            let e = world.edge(edge);
            let own = body_of(e);
            let region = e.space_box().expanded(e.tolerance());
            hulls.query_into(&region, &mut bodies);
            for &b in &bodies {
                let other = &of_bodies[b];
                if own == Some(other.body) {
                    continue;
                }
                trees[b]
                    .get_or_insert_with(|| BoxTree::new(other.boxes.clone()))
                    .query_into(&region, &mut vertices);
                if !vertices.is_empty() {
                    near.push((edge, vertices.iter().map(|&v| other.vertices[v]).collect()));
                }
            }
        }
        near
    }

    /// The Vertices of every Body of the state that has some, in the order of the IDs of the Bodies; none in a state of
    /// fewer than two Bodies, where no Vertex is one of another Body.
    ///
    /// # Cost
    /// O(Vertices of the world).
    fn vertices_of_bodies(&self) -> Vec<BodyVertices> {
        if self.bodies().len() < 2 {
            return Vec::new();
        }
        let world = self.world();
        let mut of_bodies: BTreeMap<BodyId, BodyVertices> = BTreeMap::new();
        for (id, _) in world.vertices().iter() {
            let v = world.vertex(id);
            let Some(body) = v.edges().next().and_then(body_of) else {
                continue;
            };
            let of_body = of_bodies.entry(body).or_insert_with(|| BodyVertices {
                body,
                vertices: Vec::new(),
                boxes: Vec::new(),
            });
            of_body.vertices.push(id);
            of_body.boxes.push(Box3::from_point(v.point()).expanded(v.tolerance()));
        }
        of_bodies.into_values().collect()
    }
}

/// The Body of the edge; none for an edge that bounds no Face, e.g. while a feature builds.
///
/// # Cost
/// O(1).
fn body_of(e: EdgeRef<'_>) -> Option<BodyId> {
    e.faces().next().map(|f| f.body().id())
}
