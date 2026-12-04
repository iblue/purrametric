//! Pieces of edges: an edge of a body cut at the points that the sketches of a state put on it, so that a field that
//! takes pieces (the boundary of a fill) can take the edge between two such points. The edge stays one edge of its
//! body: no feature changes the world for it, and every reference to the edge gets the whole edge.
//!
//! **Rule.** An edge is cut at every point that a sketch of the state puts on it ([`Sketch::points_on_sources`]: a
//! point yielded from the edge alone, as where it pierces the plane of a sketch, or held on a curve converted from
//! it) where the point lies on the edge within the sum of their tolerances, that of the edge and the linear
//! resolution within which a solved sketch lies.
//!
//! | Point of a sketch | Cuts |
//! |---|---|
//! | put on the edge, and on it in space | the edge, at the point |
//! | put on the edge, but off it in space (on the projection of the edge into a plane the edge does not lie in) | nothing |
//! | at a vertex of the edge, within the sum of their tolerances | nothing: the edge already ends there |
//! | at the place of a cut of the same sketch or of an earlier one, within the tolerance | nothing more |
//! | only near the edge, not put on it by its sketch | nothing |
//!
//! A piece is the edge over the range between two neighbouring cuts, or between a cut and a place where the curve of
//! the edge does not continue: an end of an open edge, or of a ring edge whose curve has no period. A ring edge on a
//! periodic curve cut at k ≥ 1 places has k pieces, one of them across the start of its range. An edge without a cut
//! has no pieces: it is its own only piece.
//!
//! **Names.** Each sketch that cuts the edge cuts the pieces the sketches before it left, in the order of the
//! sketches in the state, as features split faces one after the other: a piece is named after the piece it was cut
//! from (at first the edge) with a link `Piece` in that sketch whose key is `Evidence::Around` of what bounds it at
//! its two ends: the points of the sketches at a cut, the vertex at an end of the edge. The pieces cut from one piece
//! share one split group and are ranked by their boxes where their evidence is equal. A reference to a piece that a
//! later sketch cut relates to the pieces cut from it as their whole.
//!
//! **Cost** for an edge, with s sketches and p points put on sources: the resolution of every source of those points as
//! an edge, a projection onto the edge per point put on it, and per sketch that cuts it a box per new piece and a split
//! group. The pieces are formed when they are asked for and not kept, as the state changes in place while a feature
//! runs.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Evidence, Link, LinkKind, Name, NameBody, Reference, SplitGroup};
use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec3, compare_exact};
use pm_topology::EdgeId;

use crate::reference::{FeaturesReference, Located, Need};
use crate::state::{State, sketch_index};

/// A piece of an edge: the edge over the range between two neighbouring cuts, or a cut and a place where its curve does
/// not continue (see the module).
///
/// Invariant: t0 < t1; the range lies in that of the edge, for a ring edge on a periodic curve possibly across the start
/// of its range (t1 beyond the end of the range by less than a period); `name` is the name of the edge with one link
/// `Piece` per sketch that cut it. Established by [`State::edge_pieces`].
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

/// A point of a sketch on an edge before it is decided whether it lies on it in space: the index of the sketch in the
/// state, the edge, the name of the point and where it lies in the world.
type PutOn = (usize, EdgeId, Name, Vec3);

/// A place where a sketch cuts an edge: the parameter on the edge, the point of the edge there and the names of the
/// points of the sketch there.
struct Cut {
    t: f64,
    at: Vec3,
    names: Vec<Name>,
}

/// What bounds a piece at one end while the sketches cut it: the names of the points of the sketches or the vertex
/// there (none where a ring edge on a curve without a period ends), the point of the edge there and the tolerance
/// within which a cut lies at that end.
#[derive(Clone)]
struct Bound {
    names: Vec<Name>,
    at: Vec3,
    tol: f64,
}

/// A piece while the sketches cut it: its name, its range and what bounds it at its start and its end; none for the
/// whole of a ring edge on a periodic curve, which no place bounds.
struct Stage {
    name: Name,
    t0: f64,
    t1: f64,
    ends: Option<[Bound; 2]>,
}

impl State {
    /// The pieces of the edge `edge`, along it (see the module); empty for an edge without a cut, which is its own only
    /// piece.
    ///
    /// # Preconditions
    /// The edge lives in this state and has its name.
    ///
    /// # Cost
    /// See the module.
    pub fn edge_pieces(&self, edge: EdgeId) -> Vec<EdgePiece> {
        let cuts = self.cuts_of(edge, &self.points_put_on_edges());
        if cuts.is_empty() {
            return Vec::new();
        }
        let e = self.world().edge(edge);
        let curve = e.curve();
        let name = self.name_of(Located::Edge(edge));
        let frame = self.frame_of(&name);
        let place = |vertex: Option<pm_topology::VertexRef<'_>>, t: f64| match vertex {
            Some(v) => Bound {
                names: vec![self.name_of(Located::Vertex(v.id()))],
                at: v.point(),
                tol: v.tolerance() + LINEAR_RESOLUTION,
            },
            None => Bound {
                names: Vec::new(),
                at: curve.eval(t),
                tol: e.tolerance() + LINEAR_RESOLUTION,
            },
        };
        // A ring edge on a periodic curve has no place where it ends; every other edge ends where its range does.
        let period = match (e.start(), e.end()) {
            (None, None) => curve.period(),
            _ => None,
        };
        let ends = period
            .is_none()
            .then(|| [place(e.start(), e.t0()), place(e.end(), e.t1())]);
        let mut stages = vec![Stage {
            name,
            t0: e.t0(),
            t1: e.t1(),
            ends,
        }];
        let tol = e.tolerance() + LINEAR_RESOLUTION;
        for (s, places) in cuts {
            let sketch = &self.sketch_at(sketch_index(s)).name;
            let mut next = Vec::with_capacity(stages.len() + places.len());
            for stage in stages {
                next.extend(cut_stage(stage, &places, period, sketch, &frame, curve, tol));
            }
            stages = next;
        }
        stages
            .into_iter()
            .map(|s| EdgePiece {
                name: s.name,
                edge,
                t0: s.t0,
                t1: s.t1,
            })
            .collect()
    }

    /// Every edge of the state that a sketch cuts (see the module), each once, in the order of their IDs.
    ///
    /// # Cost
    /// That of [`State::edge_pieces`] for the edges sketches put points on.
    pub fn cut_edges(&self) -> Vec<EdgeId> {
        let put = self.points_put_on_edges();
        let mut edges: Vec<EdgeId> = put.iter().map(|&(_, e, _, _)| e).collect();
        edges.sort();
        edges.dedup();
        edges.retain(|&e| !self.cuts_of(e, &put).is_empty());
        edges
    }

    /// The piece `index` of [`State::edge_pieces`] of `edge`.
    ///
    /// # Preconditions
    /// The edge has more than `index` pieces: the index comes from this state (a [`Located::EdgePiece`] of it).
    pub(crate) fn edge_piece(&self, edge: EdgeId, index: u32) -> EdgePiece {
        self.edge_pieces(edge)
            .into_iter()
            .nth(index as usize)
            .expect("a located piece of an edge is one of the pieces of its edge in its state")
    }

    /// The piece of an edge named `name`, if the name has the form of one: links `Piece` of sketches of the state with
    /// the evidence `Around` on the name of an edge of the state.
    ///
    /// # Cost
    /// O(links of the name), a lookup of the edge and [`State::edge_pieces`] of it.
    pub(crate) fn locate_edge_piece(&self, name: &Name) -> Option<Located> {
        let mut base = name;
        while let NameBody::Linked { base: inner, link } = base.body()
            && link.kind() == LinkKind::Piece
            && matches!(link.key().evidence, Evidence::Around(_))
            && self.sketch(link.feature()).is_some()
        {
            base = inner;
        }
        if base == name {
            return None;
        }
        let Some(Located::Edge(edge)) = self.locate(base) else {
            return None;
        };
        let index = self.edge_pieces(edge).iter().position(|p| p.name == *name)?;
        Some(Located::EdgePiece(edge, sketch_index(index)))
    }

    /// The points the sketches of the state put on edges ([`Sketch::points_on_sources`]), each source resolved as an edge
    /// in this state, before it is decided whether they lie on them in space: in the order of the sketches and of their
    /// points, each where it lies in space ([`crate::SketchPlace::point_in_space`]); a point on a source that resolves
    /// to several edges once per edge, and none on a source that resolves to no edge or not reliably, nor a point of a
    /// Surface Sketch beyond its Faces.
    ///
    /// # Cost
    /// A resolution per source of a point put on one, per sketch.
    fn points_put_on_edges(&self) -> Vec<PutOn> {
        let mut put = Vec::new();
        for (s, entry) in self.sketches().enumerate() {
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
                    put.push((s, edge, point.name.clone(), at));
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

    /// The places where the sketches cut `edge`, of the points `put` on edges: per sketch that cuts it, in the order of
    /// the sketches, its places along the edge, points at one place within the tolerance of the edge merged into one.
    /// On a ring edge on a periodic curve the parameter of a place lies in [t0, t1): the end of its range is its
    /// start.
    ///
    /// # Cost
    /// O(points put on edges), and a projection onto the edge per point put on it.
    fn cuts_of(&self, edge: EdgeId, put: &[PutOn]) -> Vec<(usize, Vec<Cut>)> {
        let e = self.world().edge(edge);
        let tol = e.tolerance() + LINEAR_RESOLUTION;
        let at_vertex = |p: Vec3| {
            e.vertices()
                .any(|v| p.coincides(v.point(), v.tolerance() + LINEAR_RESOLUTION))
        };
        let periodic = e.start().is_none() && e.curve().period().is_some();
        let mut cuts: Vec<(usize, Vec<Cut>)> = Vec::new();
        for (s, _, name, p) in put.iter().filter(|&&(_, on, _, _)| on == edge) {
            if at_vertex(*p) {
                continue;
            }
            let (t, _) = e.project(*p);
            let at = e.curve().eval(t);
            // The projection holds its parameter in the closed range of the edge; on a periodic ring its end is its
            // start, at the same point.
            let t = if periodic
                && compare_exact(
                    t,
                    e.t1(),
                    "a parameter held in a range, at its end exactly where it was held there",
                ) == Ordering::Equal
            {
                e.t0()
            } else {
                t
            };
            if !p.coincides(at, tol) {
                continue;
            }
            let cut = Cut {
                t,
                at,
                names: vec![name.clone()],
            };
            match cuts.last_mut() {
                Some((last, places)) if last == s => places.push(cut),
                _ => cuts.push((*s, vec![cut])),
            }
        }
        for (_, places) in &mut cuts {
            places.sort_by(|a, b| {
                compare_exact(
                    a.t,
                    b.t,
                    "parameters of projections onto one curve, sorted; places within the tolerance are merged after",
                )
            });
            let mut merged: Vec<Cut> = Vec::with_capacity(places.len());
            for cut in places.drain(..) {
                match merged.last_mut() {
                    Some(last) if last.at.coincides(cut.at, tol) => last.names.extend(cut.names),
                    _ => merged.push(cut),
                }
            }
            // A ring edge: the first and the last place may be one across the start of its range.
            if merged.len() > 1 && e.start().is_none() && merged[0].at.coincides(merged[merged.len() - 1].at, tol) {
                let last = merged.pop().expect("more than one place");
                merged[0].names.extend(last.names);
            }
            *places = merged;
        }
        cuts
    }
}

/// The pieces `stage` is cut into at the places `places` of the sketch `sketch` that lie inside it, along it; `stage`
/// itself if none does. `period` is that of the curve of a ring edge on a periodic curve, whose whole has no ends;
/// `frame` the frame of the boxes that rank pieces of equal evidence; `tol` the tolerance within which a place lies at
/// an end of the stage or at another place.
///
/// # Cost
/// O(places), a box per new piece and a split group.
fn cut_stage(
    stage: Stage,
    places: &[Cut],
    period: Option<f64>,
    sketch: &Name,
    frame: &pm_numerics::Transform,
    curve: &pm_geometry::Curve,
    tol: f64,
) -> Vec<Stage> {
    // The places inside the stage, with their parameters in its range: beyond the start of the range of a ring edge one
    // period on.
    let inside: Vec<(f64, &Cut)> = places
        .iter()
        .filter_map(|cut| match &stage.ends {
            None => Some((cut.t, cut)),
            Some([start, end]) => {
                if cut.at.coincides(start.at, start.tol) || cut.at.coincides(end.at, end.tol) {
                    return None;
                }
                let t = [Some(cut.t), period.map(|p| cut.t + p)]
                    .into_iter()
                    .flatten()
                    .find(|&t| {
                        compare_exact(
                            t,
                            stage.t0,
                            "a parameter against the end of a range, off it by the tolerance",
                        ) == Ordering::Greater
                            && compare_exact(
                                t,
                                stage.t1,
                                "a parameter against the end of a range, off it by the tolerance",
                            ) == Ordering::Less
                    })?;
                Some((t, cut))
            }
        })
        .collect();
    if inside.is_empty() {
        return vec![stage];
    }
    let bound = |cut: &Cut| Bound {
        names: cut.names.clone(),
        at: cut.at,
        tol,
    };
    // The ranges and bounds of the new pieces along the stage.
    let mut pieces: Vec<(f64, f64, Bound, Bound)> = Vec::with_capacity(inside.len() + 1);
    match &stage.ends {
        Some([start, end]) => {
            let mut from = (stage.t0, start.clone());
            for &(t, cut) in &inside {
                pieces.push((from.0, t, from.1, bound(cut)));
                from = (t, bound(cut));
            }
            pieces.push((from.0, stage.t1, from.1, end.clone()));
        }
        None => {
            let period = period.expect("only the whole of a ring edge on a periodic curve has no ends");
            for (k, &(t, cut)) in inside.iter().enumerate() {
                let (next, after) = match inside.get(k + 1) {
                    Some(&(t, c)) => (t, c),
                    None => (inside[0].0 + period, inside[0].1),
                };
                pieces.push((t, next, bound(cut), bound(after)));
            }
        }
    }
    let evidence = pieces
        .iter()
        .map(|(_, _, a, b)| Evidence::around(a.names.iter().chain(&b.names).cloned().collect()))
        .collect();
    let in_frame = curve.transformed(frame);
    let boxes: Vec<Box3> = pieces
        .iter()
        .map(|&(t0, t1, _, _)| in_frame.bounding_box(t0, t1))
        .collect();
    let group = Arc::new(SplitGroup::ranked(evidence, boxes));
    pieces
        .into_iter()
        .zip(group.keys())
        .map(|((t0, t1, a, b), key)| Stage {
            name: Name::linked(
                stage.name.clone(),
                Link::new(LinkKind::Piece, sketch.clone(), key.clone(), Some(Arc::clone(&group))),
            ),
            t0,
            t1,
            ends: Some([a, b]),
        })
        .collect()
}
