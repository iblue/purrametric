//! The sheet of a blend as a body of its own while it is sewn (phase C): every region of a piece a face of a body of
//! kind sheet, with its own vertices and edges, beside the side of the body as the sewing finds its incidences there. Every edge
//! of the sheet has a counterpart, the edge of the same curve on the other side (an edge of the curves of the sheet
//! the sewing made among the edges of the body, the edge of a cut on the face it cuts, or the edge of a cut on the
//! other piece); after the choice the two are joined ([`crate::arrangement::join::join`]), as the boolean joins its
//! operands. An edge never holds more than two lanes, so a piece cannot share an edge with the faces of the body
//! before the choice: a contact curve imprinted into its support has both lanes there.
//!
//! Every vertex of the sheet is the twin of a vertex of the side of the body (a corner of the sheet, or a group of the
//! points of the sewing): made at its point with its tolerance, merged where the groups merge the vertices of the
//! body, split into edges where the groups split them. So an edge of the sheet and its counterpart run between twins,
//! and joining them meets the vertices exactly.
//!
//! Decision: twins, not the vertices of the body themselves. The vertices of the body carry the decisions of the
//! sewing about the faces at them (which faces a piece touches at a corner on a vertex of the body), and an edge of the
//! sheet with lanes there would be an edge of a face at that vertex. Rejected: the curves of the sheet as edges of the
//! sheet alone, which takes from the sewing the edges on which it finds its points and imprints the supports.

use std::collections::{BTreeMap, BTreeSet};

use pm_errors::{Bug, BugKind};
use pm_geometry::Curve;
use pm_naming::Name;
use pm_numerics::larger_tolerance;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, LoopSpec, ShellId, VertexId, World};
use pm_trace::Module;

use super::sheet::{Sheet, SheetCurveKind};
use super::stitch::pieces_of;
use crate::arrangement::stamp::{EdgePair, Stamped};
use crate::imprint::{EdgePieces, EdgeSplit, split_edges};

/// The sheet as a body of kind sheet, from C1 of the sewing to its assembly.
///
/// Invariants: every edge of the sheet has at most two lanes; every edge of the sheet has a key, the edge on the other
/// side of its pair, with the same curve over the same range in the same direction, between the vertices whose twins
/// its own vertices are (its key is itself for the first edge of a cut between two pieces, the other edge's key);
/// every twin lies at the point of its vertex with the tolerance that vertex had when the twin was made or merged.
/// Established by [`SheetBody::new`] (C1), [`SheetBody::merge_twins`] (C3), [`SheetBody::split`] (C4) and
/// [`SheetBody::add_cut`] (C6); [`SheetBody::add_region`] adds faces on these edges, [`SheetBody::discard`] removes an
/// edge with its key and pair.
pub(super) struct SheetBody {
    /// The body of kind sheet.
    body: BodyId,
    /// Its one shell.
    shell: ShellId,
    /// Per curve of the sheet its edge on the sheet as C1 made it, a copy of its edge on the side of the body (one copy
    /// for curves on one edge there); empty for a curve that bounds no piece (a continuation of an edge).
    edges: Vec<Option<EdgeId>>,
    /// Per vertex of the side of the body its twin on the sheet.
    twins: BTreeMap<VertexId, VertexId>,
    /// The splits of the edges of the sheet, in the order they happened ([`pieces_of`] follows them).
    splits: Vec<EdgePieces>,
    /// Per edge of the sheet its key.
    keys: BTreeMap<EdgeId, EdgeId>,
    /// The pairs of an edge and its counterpart: of a curve its piece among the edges of the body and on the sheet;
    /// of a cut its edge on the face (or on the other piece) and on its piece.
    pairs: Vec<EdgePair>,
}

impl SheetBody {
    /// C1 of the sheet: a body of kind sheet with an edge per curve of `sheet` that bounds a piece, a copy of
    /// `curve_edges[k]` (the edge the sewing made for curve k among the edges of `body`, over its range, with its
    /// tolerance), between the twins of its vertices. The faces follow once the pieces are split into regions
    /// ([`SheetBody::add_region`]).
    ///
    /// # Preconditions
    /// `curve_edges` has one edge per curve of the sheet, along the curve between the vertices of its corners, made by
    /// C1 on the side of the body.
    ///
    /// # Cost
    /// One body, one shell, an edge per curve with a use and a vertex per corner they end at.
    pub(super) fn new(world: &mut World, body: BodyId, sheet: &Sheet, curve_edges: &[EdgeId]) -> SheetBody {
        // The uses per edge of the side of the body: two curves may lie on one edge of the body (the contact curves
        // of two blends on one edge), and they are one edge on the sheet as well.
        let mut uses: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for u in sheet.pieces.iter().flat_map(|p| p.loops.iter().flatten()) {
            *uses.entry(curve_edges[u.curve]).or_default() += 1;
        }
        if let Some((&e, &n)) = uses.iter().find(|&(_, &n)| n > 2) {
            Bug::raise(
                BugKind::Check,
                Module::Operations,
                Vec::new(),
                format!("the curves of the sheet on {e:?} bound {n} uses of pieces; an edge holds two lanes at most"),
            );
        }
        let name = world.body(body).name().clone();
        let own = world.add_body(BodyKind::Sheet, name);
        let shell = world.add_shell(own);
        let mut sheet_body = SheetBody {
            body: own,
            shell,
            splits: Vec::new(),
            edges: vec![None; sheet.curves.len()],
            twins: BTreeMap::new(),
            keys: BTreeMap::new(),
            pairs: Vec::new(),
        };
        let mut copies: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
        for (k, &edge) in curve_edges.iter().enumerate() {
            if !uses.contains_key(&edge) {
                continue;
            }
            let copy = match copies.get(&edge) {
                Some(&copy) => copy,
                None => {
                    let e = world.edge(edge);
                    let (curve, t0, t1, tol) = (e.curve().clone(), e.t0(), e.t1(), e.tol());
                    let ends = [e.start(), e.end()].map(|v| v.map(|v| v.id()));
                    let [start, end] = ends.map(|v| v.map(|v| sheet_body.twin(world, v)));
                    let copy = world.add_edge(curve, t0, t1, start, end, tol, None);
                    copies.insert(edge, copy);
                    copy
                }
            };
            sheet_body.edges[k] = Some(copy);
        }
        sheet_body
    }

    /// The edge of the sheet of the curve `k` of the sheet as C1 made it, before the splits of C4; empty for a curve that
    /// bounds no piece.
    pub(super) fn curve_edge(&self, k: usize) -> Option<EdgeId> {
        self.edges[k]
    }

    /// The splits of the edges of the sheet so far, in the order they happened.
    pub(super) fn splits(&self) -> &[EdgePieces] {
        &self.splits
    }

    /// A region of a piece of `sheet` as a face of the sheet: the piece `piece`, named `name`, on the loops `loops`.
    ///
    /// # Preconditions
    /// `loops` run on edges of the sheet, chained by their vertices, with the region on their left; no edge gets a
    /// third lane.
    ///
    /// # Cost
    /// One face, a lane per lane of `loops`.
    pub(super) fn add_region(
        &mut self,
        world: &mut World,
        sheet: &Sheet,
        piece: usize,
        name: Name,
        loops: Vec<LoopSpec>,
    ) -> FaceId {
        let p = &sheet.pieces[piece];
        world.add_face(
            self.shell,
            p.surface.clone(),
            p.facing,
            name,
            Some(p.blend.clone()),
            loops,
        )
    }

    /// The twin of the vertex `v` of the side of the body, made at its point with its tolerance where it has none yet.
    ///
    /// # Cost
    /// A lookup; one vertex where it is made.
    pub(super) fn twin(&mut self, world: &mut World, v: VertexId) -> VertexId {
        if let Some(&twin) = self.twins.get(&v) {
            return twin;
        }
        let vertex = world.vertex(v);
        let twin = world.add_vertex(vertex.point(), vertex.tol(), None);
        self.twins.insert(v, twin);
        twin
    }

    /// C3 of the sheet, after the vertices `merged` of a group were merged into `keep` on the side of the body: their
    /// twins merged into the twin of `keep` (made where it has none and another has one), which takes the tolerance of
    /// `keep`.
    ///
    /// # Preconditions
    /// The merges of the side of the body are done; `merged` holds the vertices merged into `keep`, perhaps `keep`.
    ///
    /// # Cost
    /// A lookup per vertex; a merge per twin merged.
    pub(super) fn merge_twins(&mut self, world: &mut World, keep: VertexId, merged: &[VertexId]) {
        let others: Vec<VertexId> = merged
            .iter()
            .filter(|&&v| v != keep)
            .filter_map(|v| self.twins.remove(v))
            .collect();
        if others.is_empty() && !self.twins.contains_key(&keep) {
            return;
        }
        let twin = self.twin(world, keep);
        let tol = world.vertex(keep).tolerance();
        for other in others {
            if other != twin {
                world.merge_vertices(twin, other, tol);
            }
        }
        world.vertex_mut(twin).set_tol(tol);
    }

    /// C4 of the sheet: the edges of the curves split where `late_splits` split their counterparts (`late`, the pieces
    /// of those splits), at the twins of the same vertices, and every piece paired with the piece of its counterpart
    /// in the same place along the curve. A pair of a curve on an edge of the body (`OnEdge`) is tangential exactly
    /// where that edge is smooth: joined, the edge keeps its flag, as the sewing left it before the sheet was a body.
    ///
    /// # Preconditions
    /// `curve_edges` are those of [`SheetBody::new`]; `late_splits` are every split of the edges of the side of the body
    /// since then, `late` their pieces; called once.
    ///
    /// # Cost
    /// O(splits) to mirror them, one split per place, a pair per piece.
    pub(super) fn split(
        &mut self,
        world: &mut World,
        sheet: &Sheet,
        curve_edges: &[EdgeId],
        late_splits: &[EdgeSplit],
        late: &[EdgePieces],
    ) {
        // Per edge of the side of the body its copy on the sheet, and the curves on it.
        let mut copies: BTreeMap<EdgeId, (EdgeId, Vec<usize>)> = BTreeMap::new();
        for (k, &e) in curve_edges.iter().enumerate() {
            if let Some(copy) = self.edges[k] {
                copies.entry(e).or_insert((copy, Vec::new())).1.push(k);
            }
        }
        let mut mirrored = Vec::new();
        for s in late_splits {
            if let Some(&(edge, _)) = copies.get(&s.edge) {
                let vertex = self.twin(world, s.vertex);
                mirrored.push(EdgeSplit { edge, t: s.t, vertex });
            }
        }
        let own = split_edges(world, &mirrored);
        self.splits.extend(own.iter().cloned());
        for (&body_edge, (edge, curves)) in &copies {
            let theirs = pieces_of(late, body_edge);
            let mine = pieces_of(&own, *edge);
            assert!(
                theirs.len() == mine.len(),
                "the copy of {body_edge:?} on the sheet splits into {} pieces, the edge into {}",
                mine.len(),
                theirs.len()
            );
            let on_edge = curves
                .iter()
                .any(|&k| matches!(sheet.curves[k].kind, SheetCurveKind::OnEdge(_)));
            for (b, s) in theirs.into_iter().zip(mine) {
                let tangential = on_edge && world.edge(b).is_smooth();
                self.pair(b, s, tangential);
            }
        }
    }

    /// C6 of the sheet: an edge of a cut over [t0, t1] of `curve` with the tolerance `tol`, between the twins of
    /// `ends` (the vertices of its ends on the side of the body, none for a closed cut), paired with `key`, the edge of
    /// the cut on the other side; with none, the edge is the first of a cut between two pieces and its own key.
    ///
    /// # Cost
    /// One edge, at most two vertices.
    pub(super) fn add_cut(
        &mut self,
        world: &mut World,
        (curve, t0, t1): (&Curve, f64, f64),
        ends: [Option<VertexId>; 2],
        tol: f64,
        key: Option<EdgeId>,
    ) -> EdgeId {
        let [start, end] = ends.map(|v| v.map(|v| self.twin(world, v)));
        let edge = world.add_edge(curve.clone(), t0, t1, start, end, Some(tol), None);
        match key {
            Some(key) => self.pair(key, edge, false),
            None => {
                self.keys.insert(edge, edge);
            }
        }
        edge
    }

    /// Pairs the edge `edge` of the sheet with its counterpart `key`.
    fn pair(&mut self, key: EdgeId, edge: EdgeId, tangential: bool) {
        self.keys.insert(edge, key);
        self.pairs.push(EdgePair {
            edges: [key, edge],
            opposite: false,
            pcurves: Vec::new(),
            tangential,
            deviation: 0.0,
        });
    }

    /// The key of the edge `edge` of the sheet, the edge of its place as the choice counts it: its counterpart.
    ///
    /// # Preconditions
    /// `edge` is an edge of the sheet with a key.
    pub(super) fn key(&self, edge: EdgeId) -> EdgeId {
        *self
            .keys
            .get(&edge)
            .unwrap_or_else(|| panic!("{edge:?} is an edge of the sheet with a key"))
    }

    /// Removes the edge `edge` of the sheet, which no face takes (a cut that no region took), with its pair and its
    /// key.
    ///
    /// # Preconditions
    /// `edge` is an edge of the sheet without lanes.
    pub(super) fn discard(&mut self, world: &mut World, edge: EdgeId) {
        self.forget(edge);
        world.remove_edge(edge);
    }

    /// Takes the edge `edge` of the sheet out of the pairs and keys, before it is removed.
    fn forget(&mut self, edge: EdgeId) {
        self.keys.remove(&edge);
        self.pairs.retain(|p| !p.edges.contains(&edge));
    }

    /// What joining reads: the pairs, the root of every face of the participants (`root`: a support split by its
    /// imprint to the support, a region to itself, the faces it does not name to themselves), and per group the vertex
    /// of each side (`groups`, the vertices of the groups on the side of the body). The pairs carry no curves of their
    /// own, so joining reads the roots of no face.
    ///
    /// # Cost
    /// O(pairs + faces + groups), cloning the pairs.
    pub(super) fn stamped(&self, root: BTreeMap<FaceId, FaceId>, groups: &[VertexId]) -> Stamped {
        let body: BTreeMap<usize, VertexId> = groups.iter().copied().enumerate().collect();
        let sheet: BTreeMap<usize, VertexId> = groups
            .iter()
            .enumerate()
            .filter_map(|(g, v)| self.twins.get(v).map(|&t| (g, t)))
            .collect();
        Stamped {
            pairs: self.pairs.clone(),
            root,
            group_vertex: vec![body, sheet],
            lonely: BTreeSet::new(),
        }
    }

    /// The last step of C7, after the pairs are joined: every twin whose vertex is still there and apart from it
    /// merged into it (a place where no joined pair met them: the faces of both sides meet there all the same, as the
    /// groups say), then every face of the sheet moved into `shell` of the body and the sheet body removed.
    ///
    /// # Preconditions
    /// The regions the choice drops are removed and the pairs joined ([`crate::arrangement::join::join`]).
    ///
    /// # Cost
    /// O(twins) merges at most; O(faces of the world) to find the faces of the sheet.
    pub(super) fn dissolve(self, world: &mut World, shell: ShellId) {
        for (&v, &twin) in &self.twins {
            let alive = |x: VertexId| world.vertices().try_get(x).is_some();
            if v != twin && alive(v) && alive(twin) {
                let tol = larger_tolerance(world.vertex(v).tolerance(), world.vertex(twin).tolerance());
                world.merge_vertices(v, twin, tol);
            }
        }
        let faces: Vec<FaceId> = world.body(self.body).faces().map(|f| f.id()).collect();
        for f in faces {
            world.move_face(f, shell);
        }
        world.remove_body(self.body);
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Frame, Line, Line2, PCurve, Plane, Surface};
    use pm_numerics::{Vec2, Vec3};
    use pm_topology::{BlendKind, Direction, Facing, LaneSpec};

    use super::super::BlendCell;
    use super::super::sheet::{SheetCurve, SheetPiece, SheetUse};
    use super::*;
    use crate::boolean_tests::block;

    /// The corners of the unit square at z = 5, counterclockwise from the origin of x and y.
    const SQUARE: [(f64, f64); 4] = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];

    /// The corner k of the square at z = 5.
    fn corner(k: usize) -> Vec3 {
        Vec3::new(SQUARE[k % 4].0, SQUARE[k % 4].1, 5.0)
    }

    /// The side k of the square, from corner k to corner k + 1 over [0, 1].
    fn side(k: usize) -> Curve {
        Curve::Line(Line::new(corner(k), corner(k + 1) - corner(k)))
    }

    /// The side k of the square in the parameter plane of the plane at z = 5.
    fn pcurve(k: usize) -> PCurve {
        let (a, b) = (SQUARE[k], SQUARE[(k + 1) % 4]);
        PCurve::Line2(Line2::new(Vec2::new(a.0, a.1), Vec2::new(b.0 - a.0, b.1 - a.1)))
    }

    /// A block to name the sheet after, and the side of the body of a square sheet at z = 5: a vertex per corner and
    /// an edge per side without lanes, as C1 makes the curves of a sheet among the edges of the body.
    fn square(world: &mut World) -> (BodyId, [VertexId; 4], [EdgeId; 4]) {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let vertices = [0, 1, 2, 3].map(|k| world.add_vertex(corner(k), Some(2e-5), None));
        let edges = [0, 1, 2, 3].map(|k| {
            world.add_edge(
                side(k),
                0.0,
                1.0,
                Some(vertices[k]),
                Some(vertices[(k + 1) % 4]),
                None,
                None,
            )
        });
        (body, vertices, edges)
    }

    /// A sheet of `pieces` pieces, each the square at z = 5 on the curves 0 to 3, its sides, and a fifth curve, the
    /// first side again, that no piece uses.
    fn sheet(edge: EdgeId, pieces: usize) -> Sheet {
        let curve = |k: usize| SheetCurve {
            curve: side(k),
            t0: 0.0,
            t1: 1.0,
            start: None,
            end: None,
            tol: 1e-5,
            kind: SheetCurveKind::Cross,
            beyond_data: None,
        };
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let piece = SheetPiece {
            cell: BlendCell::Blend(edge),
            surface: plane,
            facing: Facing::Outward,
            blend: BlendKind::End,
            loops: vec![
                (0..4)
                    .map(|k| SheetUse {
                        curve: k,
                        direction: Direction::Along,
                        pcurve: pcurve(k),
                    })
                    .collect(),
            ],
        };
        Sheet {
            pieces: vec![piece; pieces],
            curves: (0..5).map(|k| curve(k % 4)).collect(),
            corners: Vec::new(),
            blended: vec![edge],
            supports: Vec::new(),
        }
    }

    /// The square on the edges `edges` of the sheet, one lane each along it.
    fn loop_on(edges: [EdgeId; 4]) -> Vec<LoopSpec> {
        vec![LoopSpec {
            lanes: (0..4)
                .map(|k| LaneSpec {
                    edge: edges[k],
                    direction: Direction::Along,
                    pcurve: pcurve(k),
                })
                .collect(),
        }]
    }

    /// The sheet body of the square; the fifth curve lies on the edge of the first.
    fn made(world: &mut World) -> (BodyId, [VertexId; 4], [EdgeId; 4], SheetBody) {
        let (body, vertices, edges) = square(world);
        let curve_edges = [edges[0], edges[1], edges[2], edges[3], edges[0]];
        let sheet_body = SheetBody::new(world, body, &sheet(edges[0], 1), &curve_edges);
        (body, vertices, edges, sheet_body)
    }

    #[test]
    fn a_sheet_body_copies_the_edge_of_each_curve_between_the_twins_of_its_vertices() {
        let mut world = World::new();
        let (_, vertices, edges, mut sheet_body) = made(&mut world);
        for k in 0..4 {
            let copy = sheet_body.curve_edge(k).expect("a curve with a use");
            assert_ne!(copy, edges[k]);
            let (e, c) = (world.edge(edges[k]), world.edge(copy));
            assert_eq!(
                (c.curve(), c.t0(), c.t1(), c.tol()),
                (e.curve(), e.t0(), e.t1(), e.tol())
            );
            assert_eq!(c.lanes().count(), 0, "the faces follow with the regions");
            let start = c.start().map(|v| v.id());
            assert_eq!(start, Some(sheet_body.twin(&mut world, vertices[k])));
        }
        assert_eq!(
            sheet_body.curve_edge(4),
            sheet_body.curve_edge(0),
            "two curves on one edge of the body are one edge of the sheet, though no piece uses the second"
        );
        for &v in &vertices {
            let twin = sheet_body.twin(&mut world, v);
            assert_ne!(twin, v);
            assert_eq!(world.vertex(twin).point(), world.vertex(v).point());
            assert_eq!(world.vertex(twin).tol(), world.vertex(v).tol());
            assert_eq!(sheet_body.twin(&mut world, v), twin, "one twin per vertex");
        }
    }

    #[test]
    fn curves_of_three_uses_on_one_edge_are_a_bug_of_the_sheet() {
        let mut world = World::new();
        let (body, _, edges) = square(&mut world);
        let curve_edges = [edges[0], edges[1], edges[2], edges[3], edges[0]];
        let payload =
            pm_errors::Bug::guard(|| SheetBody::new(&mut world, body, &sheet(edges[0], 3), &curve_edges).body)
                .expect_err("a bug of the sheet");
        assert_eq!(payload.kind, BugKind::Check);
        assert!(
            payload.detail.contains("an edge holds two lanes at most"),
            "{}",
            payload.detail
        );
    }

    #[test]
    fn the_twins_of_a_group_merge_into_the_twin_of_the_vertex_that_stays() {
        let mut world = World::new();
        let (_, vertices, _, mut sheet_body) = made(&mut world);
        let [a, b] = [vertices[0], vertices[1]].map(|v| sheet_body.twin(&mut world, v));
        world.merge_vertices(vertices[0], vertices[1], 3e-5);
        sheet_body.merge_twins(&mut world, vertices[0], &[vertices[0], vertices[1]]);
        assert!(
            world.vertices().try_get(b).is_none(),
            "the twin of the vertex merged away goes"
        );
        assert_eq!(sheet_body.twin(&mut world, vertices[0]), a);
        assert_eq!(world.vertex(a).tolerance(), world.vertex(vertices[0]).tolerance());
        // A group of vertices without twins makes none.
        let lonely = world.add_vertex(Vec3::new(9.0, 9.0, 9.0), None, None);
        let count = world.vertices().live();
        sheet_body.merge_twins(&mut world, lonely, &[lonely]);
        assert_eq!(world.vertices().live(), count);
    }

    #[test]
    fn a_group_whose_vertex_has_no_twin_gets_one_where_a_merged_vertex_has() {
        let mut world = World::new();
        let (_, vertices, _, mut sheet_body) = made(&mut world);
        let twin = sheet_body.twin(&mut world, vertices[1]);
        let keep = world.add_vertex(corner(1), Some(4e-5), None);
        world.merge_vertices(keep, vertices[1], 4e-5);
        sheet_body.merge_twins(&mut world, keep, &[vertices[1]]);
        let new = sheet_body.twin(&mut world, keep);
        assert!(world.vertices().try_get(twin).is_none());
        assert_eq!(world.vertex(new).point(), world.vertex(keep).point());
        assert_eq!(world.vertex(new).tolerance(), world.vertex(keep).tolerance());
    }

    #[test]
    fn a_split_of_an_edge_of_the_body_splits_its_copy_at_the_twin_and_pairs_the_pieces() {
        let mut world = World::new();
        let (_, _, edges, mut sheet_body) = made(&mut world);
        let middle = world.add_vertex(Vec3::new(0.5, 0.0, 5.0), None, None);
        let splits = [EdgeSplit {
            edge: edges[0],
            t: 0.5,
            vertex: middle,
        }];
        let late = split_edges(&mut world, &splits);
        let curve_edges = [edges[0], edges[1], edges[2], edges[3], edges[0]];
        sheet_body.split(&mut world, &sheet(edges[0], 1), &curve_edges, &splits, &late);
        let copy = sheet_body.curve_edge(0).expect("a curve with a use");
        let theirs = pieces_of(&late, edges[0]);
        let mine = pieces_of(sheet_body.splits(), copy);
        assert_eq!((theirs.len(), mine.len()), (2, 2));
        let twin = sheet_body.twin(&mut world, middle);
        assert_eq!(world.edge(mine[0]).end().map(|v| v.id()), Some(twin));
        for (b, s) in theirs.into_iter().zip(mine) {
            assert_eq!(sheet_body.key(s), b);
        }
        let stamped = sheet_body.stamped(BTreeMap::new(), &[middle]);
        assert_eq!(
            stamped.pairs.len(),
            5,
            "the two pieces of the split edge and the three others"
        );
        assert!(stamped.pairs.iter().all(|p| !p.opposite && !p.tangential));
        assert_eq!(
            stamped.group_vertex,
            vec![BTreeMap::from([(0, middle)]), BTreeMap::from([(0, twin)])]
        );
    }

    #[test]
    fn a_cut_between_two_pieces_is_keyed_by_its_first_edge_and_goes_with_its_pair() {
        let mut world = World::new();
        let (_, vertices, _, mut sheet_body) = made(&mut world);
        let diagonal = corner(2) - corner(0);
        let line = Curve::Line(Line::new(corner(0), diagonal.normalized().expect("not zero")));
        let ends = [Some(vertices[0]), Some(vertices[2])];
        let range = (&line, 0.0, diagonal.length());
        let first = sheet_body.add_cut(&mut world, range, ends, 3e-5, None);
        let second = sheet_body.add_cut(&mut world, range, ends, 3e-5, Some(first));
        assert_eq!((sheet_body.key(first), sheet_body.key(second)), (first, first));
        let twins = [0, 2].map(|k| Some(sheet_body.twin(&mut world, vertices[k])));
        let e = world.edge(second);
        assert_eq!([e.start().map(|v| v.id()), e.end().map(|v| v.id())], twins);
        assert_eq!(e.tol(), Some(3e-5), "the tolerance of the cut");
        let pairs = |b: &SheetBody| b.stamped(BTreeMap::new(), &[]).pairs;
        assert!(pairs(&sheet_body).iter().any(|p| p.edges == [first, second]));
        sheet_body.discard(&mut world, second);
        assert!(world.edges().try_get(second).is_none());
        assert!(!pairs(&sheet_body).iter().any(|p| p.edges.contains(&second)));
    }

    #[test]
    fn a_dissolved_sheet_gives_its_faces_to_the_body_on_the_vertices_of_the_body() {
        let mut world = World::new();
        let (body, vertices, edges, mut sheet_body) = made(&mut world);
        let copies = [0, 1, 2, 3].map(|k| sheet_body.curve_edge(k).expect("a curve with a use"));
        let name = world.body(body).name().clone();
        let face = sheet_body.add_region(&mut world, &sheet(edges[0], 1), 0, name, loop_on(copies));
        let own = world.face(face).body().id();
        assert_ne!(own, body);
        assert_eq!(world.body(own).kind(), BodyKind::Sheet);
        let shell = world.body(body).shells().next().expect("a shell").id();
        sheet_body.dissolve(&mut world, shell);
        assert_eq!(world.face(face).shell().id(), shell);
        assert!(world.bodies().try_get(own).is_none(), "the sheet body goes");
        let starts: Vec<Option<VertexId>> = copies.iter().map(|&e| world.edge(e).start().map(|v| v.id())).collect();
        assert_eq!(
            starts,
            vertices.map(Some).to_vec(),
            "the twins are the vertices of the body again"
        );
    }
}
