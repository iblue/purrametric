//! The full check: the topology, the full Euler–Poincaré formula, the minimum size of edges, the range of edges on
//! closed curves, the geometry within the tolerances and the loops of every face, which neither lie on each other nor
//! cross, and the places where a body touches or passes through itself, over whole bodies or repeated only for what
//! changed since an earlier version of the world; and apart from it, for the tests, faces that fold their surface.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_arena::ArenaChange;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, SelfContact, UV_CROSSING_TOL};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Contact, CurveOverlap, DistanceCheck, IntersectionError};
use pm_geometry::{CurveEval, PCurve, PCurveEval, ParameterAxis, Regularity, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec2, Vec3,
    classify, compare_exact, compare_parameters, exceeds_stored_tolerance, larger_exact, largest_exact, same_parameter,
    smaller_exact, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, CheckError, CheckScope, EdgeId, EdgeRef, FaceId, FaceRef, GenusError, LaneRef, LoopId, LoopRef, VertexId,
    VertexRef, World,
};
use pm_trace::Module;

use pm_trace::map_slots;

/// A violation the full check finds. The errors of the topology are wrapped as they are; like them, the variants
/// carry IDs, which the feature layer translates into names.
#[derive(Clone, Debug, PartialEq)]
pub enum DeepCheckError {
    /// A violation of the topology; from the full check also an `EulerPoincare` whose characteristic is the left side
    /// of the formula with the genus of every face.
    Topology(CheckError),
    /// An edge is shorter than its minimum size.
    EdgeTooShort {
        /// The edge.
        edge: EdgeId,
        /// Its length.
        length: f64,
    },
    /// The curve of a lane on its surface deviates from the curve of the edge at the same parameter by more than the
    /// tolerance of the edge.
    EdgeOffTolerance {
        /// The edge.
        edge: EdgeId,
        /// The largest deviation found over its lanes.
        deviation: f64,
        /// The tolerance of the edge.
        tol: f64,
    },
    /// An edge on a closed curve (one with a period, [`CurveEval::period`]) runs over more than one period of it: its
    /// range is longer than the period beyond the parameter resolution. It covers a part of its curve twice, so that
    /// the loops of its faces run over themselves along it, which the check of two lanes does not see (two lanes of
    /// one edge are one curve). A ring, or an edge that starts and ends at one vertex, runs over one period; any other
    /// edge over less.
    EdgeBeyondPeriod {
        /// The edge.
        edge: EdgeId,
        /// The length of its range, t1 − t0.
        span: f64,
        /// The period of its curve.
        period: f64,
    },
    /// The point of a vertex lies farther than its tolerance from an end of a curve of its edges or lanes.
    VertexOffTolerance {
        /// The vertex.
        vertex: VertexId,
        /// The largest distance found.
        deviation: f64,
        /// The tolerance of the vertex.
        tol: f64,
    },
    /// The curves of two consecutive lanes of a loop are not chained in the parameter plane
    /// ([`LoopRef::is_aligned`](pm_topology::LoopRef::is_aligned)): they lie periods apart.
    LoopNotChained {
        /// The loop.
        r#loop: LoopId,
    },
    /// The sign of the area a loop of winding (0, 0) on a surface periodic in both directions encloses is not
    /// certain (the loop is too thin, or a quadrature does not converge), so the genus of its face, and with it the
    /// full Euler–Poincaré formula of its shell, is not decided.
    LoopUndecided {
        /// The loop.
        r#loop: LoopId,
    },
    /// Two loops of a face run along each other: an edge of one lies on an edge of the other, so that the face has no
    /// width there. A face between two loops needs at least the minimum size; the mesh of such a face does not exist.
    /// Arises where a rim is consumed exactly, e.g. a round whose radius equals the width of the rim it runs on.
    LoopsCoincide {
        /// The face.
        face: FaceId,
        /// An edge of one loop that lies on an edge of another one, and that edge.
        edges: [EdgeId; 2],
    },
    /// Two lanes of a face cross: the curves of their edges cross at a point inside both, away from the meeting at a
    /// vertex of either, so that near it the face would lie on both sides of each; or the two edges run along each
    /// other over a stretch that ends at no vertex they share, so that the boundary of the face runs twice over one
    /// curve. The loops of such a face bound no region (two loops that cross, or one loop that crosses itself or runs
    /// back over itself); its mesh does not exist.
    LoopsCross {
        /// The face.
        face: FaceId,
        /// The two edges that cross, the first in the order of the search.
        edges: [EdgeId; 2],
    },
    /// An edge of a face crosses itself in it or runs back along itself, so that the loop of the edge bounds no region;
    /// the face has no mesh. Told of a face alone ([`crate::AnalysisFaceRef::loop_crossings`]); the check of a body
    /// tells it as [`DeepCheckError::MeetsItself`].
    EdgeCrossesItself {
        /// The face.
        face: FaceId,
        /// The edge.
        edge: EdgeId,
    },
    /// Whether two lanes of a face cross is not decided: the intersection of the curves of their edges failed, so
    /// whether the loops of the face bound a region is not known.
    CrossingUndecided {
        /// The face.
        face: FaceId,
        /// The two edges, one edge twice where it is asked against itself.
        edges: [EdgeId; 2],
    },
    /// The body touches or passes through itself at a place where its topology does not join it, or whether it does is
    /// not decided ([`FaceAlgorithmsBodyRef::self_contacts_of`]): it bounds no region of space there, or has a wall of
    /// no thickness.
    MeetsItself(SelfContact),
    /// The surface of a face folds over itself inside the face: S_u × S_v vanishes along a curve and turns over, so that
    /// the face covers a part of space twice with opposite normals, e.g. a blend whose ball runs along a path more
    /// tightly bent than its radius. For an offset surface also where it is turned over all over the face: its distance
    /// has reached a centre of curvature of its base there. Found by [`crate::AnalysisWorld::fold_check`], not by the
    /// full check.
    FaceFolds {
        /// The face.
        face: FaceId,
        /// A point of the face near the fold: the centre of the smallest cell of the search where the normals point
        /// apart, or a place at which an offset surface has reached a centre of curvature of its base.
        at: Vec3,
    },
}

/// See [`crate::AnalysisWorld::deep_check`].
pub(crate) fn deep_check(world: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
    let bodies = bodies_of(world, body);
    check_bodies(world, &bodies, || {
        let faces: Vec<FaceId> = bodies
            .iter()
            .flat_map(|&b| world.body(b).faces().map(|f| f.id()))
            .collect();
        CheckedObjects::of_faces(world, &faces)
    })
}

/// See [`crate::AnalysisWorld::deep_check_since`].
pub(crate) fn deep_check_since(world: &World, previous: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
    let bodies = bodies_of(world, body);
    check_bodies(world, &bodies, || {
        CheckedObjects::changed_since(world, previous, &bodies)
    })
}

/// `body` alone, or every body of the world if it is empty.
fn bodies_of(world: &World, body: Option<BodyId>) -> Vec<BodyId> {
    match body {
        Some(b) => vec![b],
        None => world.bodies().iter().map(|(b, _)| b).collect(),
    }
}

/// The full check of `bodies` with the geometric checks of the objects `objects` gives: first the topology of the
/// world, and only if it holds, the full Euler–Poincaré formula of every shell of the bodies, then the checks of the
/// objects ([`CheckedObjects::check`]), and only if these hold as well, where the bodies meet themselves at the faces
/// among the objects: an edge off its surface or a face without a region has no place that could be compared. `objects`
/// is called only after the topology holds, so that it may follow the relations of the world.
fn check_bodies(world: &World, bodies: &[BodyId], objects: impl FnOnce() -> CheckedObjects) -> Vec<DeepCheckError> {
    let topology = world.check_topology(CheckScope::Feature);
    if !topology.is_empty() {
        return topology.into_iter().map(DeepCheckError::Topology).collect();
    }
    let mut errors = Vec::new();
    for &b in bodies {
        for shell in world.body(b).shells() {
            match shell.genus() {
                Ok(_) => {}
                Err(GenusError::Characteristic(characteristic)) => {
                    let doubly_periodic = shell.faces().filter(|f| f.surface().is_doubly_periodic()).count();
                    errors.push(DeepCheckError::Topology(CheckError::EulerPoincare {
                        shell: shell.id(),
                        characteristic,
                        doubly_periodic,
                    }));
                }
                Err(GenusError::UndecidedLoop(r#loop)) => errors.push(DeepCheckError::LoopUndecided { r#loop }),
            }
        }
    }
    let objects = objects();
    errors.extend(objects.check(world));
    if errors.is_empty() {
        for &b in bodies {
            let body = world.body(b);
            let asked: Vec<FaceId> = body
                .faces()
                .map(|f| f.id())
                .filter(|f| objects.faces.contains(f))
                .collect();
            errors.extend(
                body.self_contacts_of(&asked)
                    .into_iter()
                    .map(DeepCheckError::MeetsItself),
            );
        }
    }
    errors
}

/// See [`crate::AnalysisWorld::check_faces`].
pub(crate) fn check_faces(world: &World, faces: &[FaceId]) -> Vec<DeepCheckError> {
    CheckedObjects::of_faces(world, faces).check(world)
}

/// The objects the geometric checks of the full check look at, one check per object: per edge its minimum size and
/// its deviation ([`check_edge`]), per vertex its deviation ([`check_vertex`]), per loop whether its curves are
/// chained in the parameter plane ([`LoopRef::is_aligned`]), per face whether a loop of it lies on another one
/// ([`coinciding_loops`]) and whether two of its lanes cross ([`crossing_lanes`]).
///
/// Each check reads these stored objects, and nothing else of the world:
///
/// | Check of | Reads |
/// |---|---|
/// | edge | the edge, its vertices, its lanes, their loops, the faces of those |
/// | vertex | the vertex, its edges, their lanes, their loops, the faces of those |
/// | loop | the loop, its face, its lanes, their edges, the vertices of those |
/// | face | the face, its loops, their lanes, their edges, the vertices of those |
///
/// Of those objects the check of an edge uses only some of what they hold ([`same_edge_check`]): the curve, the range
/// and the tolerance of the edge, the tolerances of its vertices, and of each lane its curve in the parameter plane
/// and the surface of its face. An edge whose objects changed in other things (a face renamed or given another loop)
/// reads the same as before.
///
/// Invariants: the sets hold objects living in the world they were made for. Established by the constructors.
#[derive(Debug, Default, PartialEq)]
pub(crate) struct CheckedObjects {
    /// The edges to check.
    pub(crate) edges: BTreeSet<EdgeId>,
    /// The vertices to check.
    pub(crate) vertices: BTreeSet<VertexId>,
    /// The loops to check.
    pub(crate) loops: BTreeSet<LoopId>,
    /// The faces to check.
    pub(crate) faces: BTreeSet<FaceId>,
}

impl CheckedObjects {
    /// Every object of `faces`: the faces, their loops, the edges of their lanes and the vertices of those edges.
    ///
    /// # Cost
    /// O(lanes of the faces · log).
    pub(crate) fn of_faces(world: &World, faces: &[FaceId]) -> CheckedObjects {
        let (edges, vertices) = world.edges_and_vertices(faces);
        CheckedObjects {
            edges: edges.into_iter().collect(),
            vertices: vertices.into_iter().collect(),
            loops: faces
                .iter()
                .flat_map(|&f| world.face(f).loops().map(|l| l.id()))
                .collect(),
            faces: faces.iter().copied().collect(),
        }
    }

    /// The objects of `bodies` whose check must be repeated in `world` after `previous`: a check of an object is
    /// repeated exactly if the object or a stored object that the check reads (see [`CheckedObjects`]) differs from
    /// `previous`, added or changed as the arenas tell ([`pm_arena::Arena::diff`]), and for an edge in what its check
    /// uses of them ([`same_edge_check`]); every other check reads what it read in `previous` and finds what it found
    /// there. So this is the closure of the changed faces, loops, lanes,
    /// edges and vertices under "is read by the check of", inverted along the relations that the world stores both
    /// ways, limited to the objects of `bodies` that [`CheckedObjects::of_faces`] gives for their faces. Shells and
    /// bodies are read by no check. A removed object is read by none either: whatever referred to it changed.
    ///
    /// A changed object is read by these checks:
    ///
    /// | Changed | Checks repeated |
    /// |---|---|
    /// | face | its loops' (as below), and its own |
    /// | loop | the edges of its lanes and their vertices, its own, its face's |
    /// | lane | its edge and the vertices of that, its loop's, its face's |
    /// | edge | its own, its vertices', the loops and the faces of its lanes |
    /// | vertex | its own, its edges', the loops and the faces of their lanes |
    ///
    /// A body new to the world consists of new objects, whose checks all run; objects it took over unchanged from
    /// another body, e.g. a lump split off, were checked there.
    ///
    /// # Preconditions
    /// `previous` belongs to the family of `world` (`world` is a later version of it), and the local invariants of
    /// `world` hold.
    ///
    /// # Cost
    /// The diff of five arenas, O(changed leaves · (`LEAF_WIDTH` + height)) each, independent of the size of the
    /// world; per changed object O(incident objects · log) for its readers, and per reader the walk to its body
    /// (O(lanes of the edges of a vertex) at most). Four sets of IDs, freed with the result.
    pub(crate) fn changed_since(world: &World, previous: &World, bodies: &[BodyId]) -> CheckedObjects {
        let mut objects = CheckedObjects::default();
        for change in world.faces().diff(previous.faces()) {
            if let ArenaChange::Added(f) | ArenaChange::Changed(f) = change {
                objects.read_by_face(world.face(f));
            }
        }
        for change in world.loops().diff(previous.loops()) {
            if let ArenaChange::Added(l) | ArenaChange::Changed(l) = change {
                objects.read_by_loop(world.r#loop(l));
            }
        }
        for change in world.lanes().diff(previous.lanes()) {
            if let ArenaChange::Added(l) | ArenaChange::Changed(l) = change {
                objects.read_by_lane(world.lane(l));
            }
        }
        for change in world.edges().diff(previous.edges()) {
            if let ArenaChange::Added(e) | ArenaChange::Changed(e) = change {
                let edge = world.edge(e);
                objects.edge_and_vertices(edge);
                for lane in edge.lanes() {
                    objects.loops.insert(lane.r#loop().id());
                    objects.faces.insert(lane.face().id());
                }
            }
        }
        for change in world.vertices().diff(previous.vertices()) {
            if let ArenaChange::Added(v) | ArenaChange::Changed(v) = change {
                let vertex = world.vertex(v);
                objects.vertices.insert(v);
                for edge in vertex.edges() {
                    objects.edges.insert(edge.id());
                    objects.loops.extend(edge.lanes().map(|l| l.r#loop().id()));
                    objects.faces.extend(edge.lanes().map(|l| l.face().id()));
                }
            }
        }
        objects.retain_of(world, bodies);
        objects.edges.retain(|&e| !same_edge_check(world, previous, e));
        objects
    }

    /// Notes the checks that read the changed face `face`: those that read its loops, and its own (which a face
    /// without loops, a whole sphere, has alone).
    fn read_by_face(&mut self, face: FaceRef<'_>) {
        self.faces.insert(face.id());
        for l in face.loops() {
            self.read_by_loop(l);
        }
    }

    /// Notes the checks that read the changed loop `l`: those of the lanes it lists, its own and its face's.
    fn read_by_loop(&mut self, l: LoopRef<'_>) {
        self.loops.insert(l.id());
        self.faces.insert(l.face().id());
        for lane in l.lanes() {
            self.read_by_lane(lane);
        }
    }

    /// Notes the checks that read the changed lane `lane`: its edge's and those of the vertices of the edge, its
    /// loop's and its face's.
    fn read_by_lane(&mut self, lane: LaneRef<'_>) {
        self.edge_and_vertices(lane.edge());
        self.loops.insert(lane.r#loop().id());
        self.faces.insert(lane.face().id());
    }

    /// Notes `edge` and its vertices.
    fn edge_and_vertices(&mut self, edge: EdgeRef<'_>) {
        self.edges.insert(edge.id());
        self.vertices.extend(edge.data().vertices());
    }

    /// Keeps the objects of `bodies` as [`CheckedObjects::of_faces`] gives them for their faces: a face of one of the
    /// bodies, a loop of such a face, an edge with a lane in such a face, a vertex of such an edge.
    ///
    /// # Cost
    /// Per object the walk to its body: O(1) per face and loop, O(lanes) per edge, O(lanes of its edges) per vertex.
    fn retain_of(&mut self, world: &World, bodies: &[BodyId]) {
        let face_in = |f: FaceRef<'_>| bodies.contains(&f.body().id());
        let edge_in = |e: EdgeRef<'_>| e.faces().any(face_in);
        self.faces.retain(|&f| face_in(world.face(f)));
        self.loops.retain(|&l| face_in(world.r#loop(l).face()));
        self.edges.retain(|&e| edge_in(world.edge(e)));
        self.vertices.retain(|&v| world.vertex(v).edges().any(edge_in));
    }

    /// The findings of the checks of the objects, in the order of the IDs per kind: edges, vertices, loops, faces.
    ///
    /// # Cost
    /// A few evaluations per span of every edge, for every edge, every vertex at the ends of its edges and every loop
    /// on a periodic surface; per face the sweep of [`near_lanes`], and of the pairs it finds the distance of the
    /// edges of two loops ([`coinciding_loops`]) and an intersection of two curves per pair ([`crossing_lanes`]). An
    /// edge against itself is asked once for the body, not per face ([`FaceAlgorithmsBodyRef::self_contacts_of`]).
    pub(crate) fn check(&self, world: &World) -> Vec<DeepCheckError> {
        let mut errors = Vec::new();
        for &e in &self.edges {
            check_edge(world, e, &mut errors);
        }
        for &v in &self.vertices {
            check_vertex(world, v, &mut errors);
        }
        for &l in &self.loops {
            if !world.r#loop(l).is_aligned() {
                errors.push(DeepCheckError::LoopNotChained { r#loop: l });
            }
        }
        for &f in &self.faces {
            errors.extend(lane_crossings(world.face(f)));
        }
        errors
    }
}

/// See [`crate::AnalysisFaceRef::loop_crossings`]: how the lanes of `face` cross each other ([`lane_crossings`]), and
/// the first edge that crosses itself or of which that is not decided ([`self_crossing_edge`]).
pub(crate) fn loop_crossings(face: FaceRef<'_>) -> Vec<DeepCheckError> {
    let mut errors = lane_crossings(face);
    errors.extend(self_crossing_edge(face));
    errors
}

/// Of the pairs of lanes of `face` whose boxes meet ([`near_lanes`]), the first of two loops that lie on each other
/// ([`coinciding_loops`]) and, of the others, the first that cross or whose crossing is not decided
/// ([`crossing_lanes`]).
///
/// # Cost
/// The sweep of [`near_lanes`], and of the pairs it finds the distance of the edges of two loops and an intersection of
/// two curves per pair.
fn lane_crossings(face: FaceRef<'_>) -> Vec<DeepCheckError> {
    let pairs = near_lanes(face);
    let on_each_other = coinciding_loops(&pairs);
    let coinciding = pairs
        .iter()
        .zip(&on_each_other)
        .find(|&(_, &on)| on)
        .map(|([a, b], _)| DeepCheckError::LoopsCoincide {
            face: face.id(),
            edges: [a.edge.id(), b.edge.id()],
        });
    coinciding
        .into_iter()
        .chain(crossing_lanes(face.id(), &pairs, &on_each_other))
        .collect()
}

/// The first edge of `face` whose curve crosses itself in the face or lies on itself over a stretch
/// ([`FaceAlgorithmsEdgeRef::self_crossings`]), as [`DeepCheckError::EdgeCrossesItself`], or of which that is not
/// decided, as [`DeepCheckError::CrossingUndecided`]; none where no edge does. As between two edges ([`crosses`]) a
/// touch is no crossing, nor is a point of space at which the edge lies at two places of the surface
/// ([`at_one_place`]).
///
/// # Cost
/// Per edge without a closed form [`FaceAlgorithmsEdgeRef::self_crossings`], and per crossing found an evaluation of
/// the surface.
fn self_crossing_edge(face: FaceRef<'_>) -> Option<DeepCheckError> {
    let id = face.id();
    face.lanes().map(|lane| lane.edge()).find_map(|edge| {
        let tol = 2.0 * edge.tolerance();
        let meets_at = |t: f64, s: f64| at_one_place((edge, t), (edge, s), id, tol);
        match edge.self_crossings() {
            Ok(met) => {
                let crosses = met.points.iter().any(|p| match p.contact {
                    Contact::Tangential => false,
                    Contact::Transversal => meets_at(p.t, p.s),
                });
                (crosses || met.overlaps.iter().any(|o| meets_at(o.t0, o.s0))).then_some(
                    DeepCheckError::EdgeCrossesItself {
                        face: id,
                        edge: edge.id(),
                    },
                )
            }
            Err(_) => Some(DeepCheckError::CrossingUndecided {
                face: id,
                edges: [edge.id(); 2],
            }),
        }
    })
}

/// A lane of a face in the sweep of [`near_lanes`]: its edge, the box of the curve of the edge over its range grown
/// by the tolerance of the edge, and the index of the loop of the lane among the loops of the face.
#[derive(Clone, Copy)]
struct SweptLane<'w> {
    /// The box of the edge, grown by its tolerance.
    bounds: Box3,
    /// The index of the loop of the lane in the face.
    r#loop: usize,
    /// The edge of the lane.
    edge: EdgeRef<'w>,
}

/// The pairs of lanes of `face` that the checks of its loops compare: two lanes of different edges whose boxes, grown
/// by the tolerances of the edges, meet, found by a sweep along x; each pair once, the lane earlier in the sweep first,
/// in the order of the sweep. Two edges whose grown boxes are apart neither lie on each other nor cross; two lanes of
/// one edge (a seam, or an edge with the face on both sides) are one curve.
///
/// # Cost
/// O(lanes · log lanes) for the sweep, O(1) per pair whose extents along x overlap; the pairs in one vector.
fn near_lanes(face: FaceRef<'_>) -> Vec<[SweptLane<'_>; 2]> {
    let mut lanes: Vec<SweptLane<'_>> = face
        .loops()
        .enumerate()
        .flat_map(|(k, l)| l.lanes().map(move |lane| (k, lane.edge())))
        .map(|(k, edge)| SweptLane {
            bounds: edge
                .curve()
                .bounding_box(edge.t0(), edge.t1())
                .expanded(edge.tolerance()),
            r#loop: k,
            edge,
        })
        .collect();
    lanes.sort_by_key(|lane| total_order_key(lane.bounds.min.x));
    let mut pairs = Vec::new();
    for (i, lane) in lanes.iter().enumerate() {
        let others = lanes[i + 1..].iter().take_while(|other| {
            compare_exact(
                other.bounds.min.x,
                lane.bounds.max.x,
                "the ends of two boxes grown by their tolerances: the growth is the margin of the sweep",
            ) != Ordering::Greater
        });
        for other in others {
            if lane.edge.id() != other.edge.id() && lane.bounds.intersects(&other.bounds) {
                pairs.push([*lane, *other]);
            }
        }
    }
    pairs
}

/// Per pair of `pairs`, the pairs of lanes of a face ([`near_lanes`]), whether it is one of different loops whose
/// edges lie on each other: the curve of one lies wholly on the other within the sum of their tolerances. Edges that
/// only touch at a point, as the loops at a vertex of the surface may, or cross, are not on each other. One edge with
/// a lane in each of two loops is not two edges on each other: the face lies on both of its sides, at two places, as
/// on a side edge of a twisted sweep that both rims of its side face run along.
///
/// # Cost
/// The projection of the first sample that lies off the other curve for each pair of lanes of different loops, usually
/// none; nothing on a face of one loop.
fn coinciding_loops(pairs: &[[SweptLane<'_>; 2]]) -> Vec<bool> {
    pairs
        .iter()
        .map(|[a, b]| a.r#loop != b.r#loop && lies_on(a.edge, b.edge))
        .collect()
}

/// Of the pairs `pairs` of lanes of the face `face` ([`near_lanes`]), the first whose edges cross ([`crosses`]), as
/// [`DeepCheckError::LoopsCross`], or whose crossing is not decided, as [`DeepCheckError::CrossingUndecided`]; none
/// where no two lanes cross. A pair of edges with several lanes in the face is intersected once; a pair of two loops
/// of which one edge lies wholly on the other (`on_each_other`, per pair, from [`coinciding_loops`]) is that finding
/// and no crossing.
///
/// # Cost
/// Per pair of different edges ([`crosses`]) at least the pairs of lanes that follow each other in a loop, whose boxes
/// meet at the vertex between them: two cones of the tangents the curves store where the pair shares a vertex, and
/// where they do not decide, an intersection of two curves. Lines, circles and their pairs have closed forms; any
/// other pair goes the general way over the spans of each curve that come within the tolerance of the other. A set of
/// the pairs of edges asked.
fn crossing_lanes(face: FaceId, pairs: &[[SweptLane<'_>; 2]], on_each_other: &[bool]) -> Option<DeepCheckError> {
    let mut asked: BTreeSet<[EdgeId; 2]> = BTreeSet::new();
    for ([a, b], _) in pairs.iter().zip(on_each_other).filter(|&(_, &on)| !on) {
        let (a, b) = (a.edge, b.edge);
        let key = if a.id() < b.id() {
            [a.id(), b.id()]
        } else {
            [b.id(), a.id()]
        };
        if !asked.insert(key) {
            continue;
        }
        let edges = [a.id(), b.id()];
        match crosses(a, b, face) {
            Ok(true) => return Some(DeepCheckError::LoopsCross { face, edges }),
            Ok(false) => {}
            Err(_) => return Some(DeepCheckError::CrossingUndecided { face, edges }),
        }
    }
    None
}

/// Whether the edges `a` and `b`, two different edges of the face `face`, cross in it: their curves, intersected
/// within the sum of their tolerances, meet in the interior of both ([`FaceAlgorithmsEdgeRef::intersect_edge`]: a
/// meeting within the tolerances of an end vertex of either, or one whose zone holds such a vertex lying on the other
/// edge, belongs to the vertex), cross there ([`Contact::Transversal`]), and the two are at one place of the face
/// ([`at_one_place`]). A touch is no crossing;
/// nor is a meeting at a vertex, which is where the loops follow each other or meet, nor a point of space where the
/// face lies twice, at two places of its surface. Two edges that run along each other over a stretch of the face
/// cross as well ([`runs_along`]): the boundary of the face runs twice over one curve there, and the face has no
/// side of it.
///
/// Two edges that leave the one vertex they share with cones of their tangents that keep every crossing in its zone
/// ([`FaceAlgorithmsEdgeRef::crosses_only_at_shared_vertex`]) do not cross, as the intersection would find: their
/// curves are not intersected.
///
/// # Errors
/// What the intersection of the curves fails with.
///
/// # Cost
/// Two cones of the tangents the curves store and their points at the vertex, for a pair that shares one; where these
/// do not decide, an intersection of the two curves over their ranges, which leaves the meetings at the vertices
/// unclassified, and per crossing an evaluation of the surface ([`at_one_place`]).
fn crosses(a: EdgeRef<'_>, b: EdgeRef<'_>, face: FaceId) -> Result<bool, IntersectionError> {
    if a.crosses_only_at_shared_vertex(b) {
        return Ok(false);
    }
    let tol = a.tolerance() + b.tolerance();
    let met = a.intersect_edge(b)?;
    let crossing = met.points.iter().any(|p| match p.contact {
        Contact::Tangential => false,
        Contact::Transversal => at_one_place((a, p.t), (b, p.s), face, tol),
    });
    Ok(crossing || met.overlaps.iter().any(|section| runs_along(a, b, section, face, tol)))
}

/// Whether the edges `a` and `b`, two different edges of the face `face`, run along each other in the face over the
/// section `section`, where their curves lie on each other within `tol`: the section ends at no vertex the two edges
/// share ([`FaceAlgorithmsEdgeRef::leaves_shared_vertex_along`]), and the two are at one place of the face at its start
/// ([`at_one_place`]). Any other stretch than one from a shared vertex is one the boundary of the face runs over twice
/// (an edge that runs back over the edge before the one it follows, past the vertex between them).
///
/// # Preconditions
/// `section` is a section of the intersection of the curve of `a` with that of `b`, in that order.
///
/// # Cost
/// Two points of the curve of `a`, and [`at_one_place`].
fn runs_along(a: EdgeRef<'_>, b: EdgeRef<'_>, section: &CurveOverlap, face: FaceId, tol: f64) -> bool {
    !a.leaves_shared_vertex_along(b, section) && at_one_place((a, section.t0), (b, section.s0), face, tol)
}

/// Whether the edges `a` at its parameter t and `b` at its parameter s, whose curves meet there in space within `tol`,
/// are at one place of the face `face`: for a lane of each in the face, the parameters of the two in the plane of the
/// surface, the second taken by whole periods nearest the first ([`SurfaceEval::unrolled`]), lie apart by a step that
/// the surface carries, to its first order at the first, no farther than twice `tol` in space, which is how far the two
/// may lie apart where the lanes deviate from their edges by up to their tolerances. A surface that folds over itself,
/// and a face that lies on both sides of an edge at two places, meet a point of space at two places, whose step is
/// that between them.
///
/// # Preconditions
/// Both edges have a lane in `face`; t and s are parameters of their ranges.
///
/// # Cost
/// Per pair of lanes (one, two for an edge with two lanes in the face) an evaluation of each curve in the parameter
/// plane and of the first derivatives of the surface.
fn at_one_place((a, t): (EdgeRef<'_>, f64), (b, s): (EdgeRef<'_>, f64), face: FaceId, tol: f64) -> bool {
    a.lanes().filter(|l| l.face().id() == face).any(|lane_a| {
        let surface = lane_a.face().surface();
        let p = lane_a.pcurve().eval(t);
        let derivatives = surface.derivatives(p.x, p.y, 1);
        b.lanes().filter(|l| l.face().id() == face).any(|lane_b| {
            let q = surface.unrolled(lane_b.pcurve().eval(s), p);
            let step = derivatives.at(1, 0) * (q.x - p.x) + derivatives.at(0, 1) * (q.y - p.y);
            Vec3::ZERO.coincides(step, 2.0 * tol)
        })
    })
}

/// True if one of two edges lies wholly on the other within the sum of their tolerances.
fn lies_on(a: EdgeRef<'_>, b: EdgeRef<'_>) -> bool {
    let tol = a.tolerance() + b.tolerance();
    let within = |x: EdgeRef<'_>, y: EdgeRef<'_>| {
        matches!(
            x.curve()
                .max_distance_to_piece(y.curve(), x.t0(), x.t1(), y.t0(), y.t1(), tol),
            DistanceCheck::Within(_)
        )
    };
    within(a, b) || within(b, a)
}

/// See [`crate::AnalysisWorld::fold_check`].
pub(crate) fn fold_check(world: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
    let faces: Vec<FaceId> = match body {
        Some(b) => world.body(b).faces().map(|f| f.id()).collect(),
        None => world.faces().iter().map(|(f, _)| f).collect(),
    };
    fold_check_faces(world, &faces)
}

/// See [`crate::AnalysisWorld::fold_check_faces`].
pub(crate) fn fold_check_faces(world: &World, faces: &[FaceId]) -> Vec<DeepCheckError> {
    let mut faces = faces.to_vec();
    faces.sort_unstable();
    faces.dedup();
    let folds = map_slots(Module::Analysis, &faces, |&f| fold_of(world.face(f)));
    faces
        .iter()
        .zip(folds)
        .filter_map(|(&face, at)| at.map(|at| DeepCheckError::FaceFolds { face, at }))
        .collect()
}

/// A point near a fold of the surface inside `face`, none if it has none there. Only on a surface whose type can fold
/// ([`Surface::can_fold`]); an analytic one turns its normal over only at a pole, where it has none.
///
/// The (u, v) range of the face is subdivided into cells, depth first, in a fixed order. A cell all over which the
/// surface is regular ([`Surface::regularity_in`]) holds no fold. Any other is halved, in the direction in which it is
/// longer in space (by the largest speeds over it), until it is no larger in space than the minimum size of the face.
/// Such a cell is a fold of the face if the surface folds in it ([`folds_in`]), no curve of the loops crosses it and it
/// lies inside the face: a crossed cell of that size lies within about the minimum size of the boundary, nearer than
/// the check resolves anything of the face. Cells that touch a pole are left out: around a pole the normals of a
/// regular surface fan over every direction. So is a cell that lies wholly outside the face ([`CellSides`]), and with
/// it its smaller cells.
///
/// An offset surface tells more of a cell. Where it has reached a centre of curvature of its base at the middle, the
/// cell of the minimum size there is a fold of the face, whatever the size of the cell: a face that is turned over as a
/// whole is found with the first one. And it names the direction in which halving helps, which is taken as long as the
/// cell is longer than the minimum size in it: a wall is halved across its bend, however tall it is. Its cells are
/// measured on the base, since the offset itself has no width along the bend where it runs through the centres.
///
/// The limit: a fold that collapses to one point in space (a rotation whose cross section crosses its axis) lies on
/// the edges of the face that pass through that point as well, so that their curves cross its cells, and the fold is
/// not reported.
///
/// # Cost
/// Nothing on a surface that cannot fold. Otherwise per cell visited that of [`Surface::regularity_in`]; for a cell
/// that is not regular all over also its side, the bounds of the first derivatives and a box, and five normals for one
/// of the minimum size inside the face; the layout of the face for its range and the boxes of the spans of the curves
/// of its loops once.
///
/// The normal cone of a cell narrows with its size ([`pm_geometry::SurfaceEval::normal_cone`]), and so do the bounds of
/// an offset surface, so away from a fold every cell below a size h₀ is excluded, h₀ about the least |S_u × S_v| over
/// the largest second derivative in space: a regular face is covered by about its area over h₀² cells, and a fold of
/// length L by about 2 L / m more, two per level of halving down to the minimum size m. A cone that did not narrow
/// would take every cell down to the minimum size, (diagonal / m)² of them for a face of that diagonal in space; the
/// bound of the cost of the check is that of the cone it is given.
fn fold_of(face: FaceRef<'_>) -> Option<Vec3> {
    let surface = face.surface();
    if !surface.can_fold() {
        return None;
    }
    let range = face.uv_box();
    let (measured, mut cells) = match surface {
        Surface::Offset(offset) => (offset.base(), surface.span_regions(range).collect()),
        _ => (surface, vec![range]),
    };
    let minimum = MIN_FEATURE_FACTOR * face.largest_edge_tolerance();
    let pole_tol = face.largest_edge_tolerance();
    let mut sides = CellSides::of(face);
    while let Some(cell) = cells.pop() {
        let Regularity::Open { ends_at_middle, halve } = surface.regularity_in(cell) else {
            continue;
        };
        if cell.corners().iter().any(|&c| surface.is_pole(c, pole_tol)) {
            continue;
        }
        let side = sides.side_of(cell);
        if side == Some(Containment::Outside) {
            continue;
        }
        // How long the cell is along u and along v, by the largest speeds over it: at a fold the speed at one place may
        // vanish, however long the cell is in that direction. Its size is at most their sum, and at most its box, which
        // sums what a surface far beyond its definition cancels.
        let mid = cell.center();
        let bounds = measured.derivative_bounds(cell).filter(|b| b.is_finite());
        let speeds = bounds.unwrap_or_else(|| {
            let at_mid = measured.derivatives(mid.x, mid.y, 1);
            Vec2::new(at_mid.at(1, 0).length(), at_mid.at(0, 1).length())
        });
        let across = Vec2::new(
            speeds.x * (cell.max.x - cell.min.x),
            speeds.y * (cell.max.y - cell.min.y),
        );
        let diagonal = measured.bounding_box(cell).diagonal();
        let size = match bounds {
            Some(_) => smaller_exact(
                across.x + across.y,
                diagonal,
                "two bounds of the size of a cell, the smaller of which holds",
            ),
            None => diagonal,
        };
        let is_longer_than_minimum = |length: f64| {
            compare_exact(
                length,
                minimum,
                "the size of a cell against the minimum size at which the halving stops: the minimum is the decision, \
                 a cell of the minimum size is examined",
            ) == Ordering::Greater
        };
        // Where an offset surface has run together, a place that no loop crosses may lie on the boundary in space.
        let is_on_face = |side: Option<Containment>| match side {
            Some(Containment::Inside) => true,
            Some(Containment::Boundary(..)) => matches!(surface, Surface::Offset(_)),
            Some(Containment::Outside) | None => false,
        };
        if !is_longer_than_minimum(size) {
            if is_on_face(side) && folds_in(surface, cell) {
                return Some(surface.eval(mid.x, mid.y));
            }
            continue;
        }
        if ends_at_middle {
            let smallest = Box2::around(mid, (cell.max - cell.min) * (0.5 * minimum / size));
            if is_on_face(sides.side_of(smallest)) {
                return Some(surface.eval(mid.x, mid.y));
            }
        }
        let longer = match compare_exact(
            across.x,
            across.y,
            "lengths of a cell in space, of which the larger is halved: either side only decides the shape of the \
             cells, a tie halving v",
        ) {
            Ordering::Greater => ParameterAxis::U,
            Ordering::Less | Ordering::Equal => ParameterAxis::V,
        };
        let axis = halve.filter(|axis| is_longer_than_minimum(across.component(axis.index())));
        // Pushed in reverse, so that the cells are taken in order along the direction halved.
        let [low, high] = axis.unwrap_or(longer).halves(cell);
        cells.extend([high, low]);
    }
    None
}

/// On which side of a face the cells of its (u, v) range lie.
struct CellSides<'w> {
    /// The face.
    face: FaceRef<'w>,
    /// The spans of the curves of its loops, laid out for the first cell that is asked.
    boundary: Option<Vec<BoundarySpan<'w>>>,
    /// The last cell that no curve crosses, with its side.
    last_uncrossed: Option<(Box2, Containment)>,
}

impl<'w> CellSides<'w> {
    /// The sides of the cells of `face`; none asked yet.
    fn of(face: FaceRef<'w>) -> CellSides<'w> {
        CellSides {
            face,
            boundary: None,
            last_uncrossed: None,
        }
    }

    /// The side of the face on which all of `cell` lies, as its centre does: none where a curve of the loops crosses
    /// it. A cell within the resolution of the crossings of a curve ([`BoundarySpan::crosses`]) counts as crossed:
    /// there the side of its centre is not decided (beside the tip of a blend at a run-out, where both contact curves
    /// come together, every path to the centre runs along them). A cell that no curve crosses and that touches the last
    /// such cell has its side: no boundary runs through their union. `Boundary` tells no side: the centre lies on the
    /// boundary in space, within the tolerance of its edge.
    ///
    /// # Cost
    /// The boxes of the spans of the loops against the cell, and a classification where no curve crosses it and it does
    /// not touch the last such cell; for the first cell also the boxes of the spans.
    fn side_of(&mut self, cell: Box2) -> Option<Containment> {
        let boundary = self.boundary.get_or_insert_with(|| boundary_spans(self.face));
        if boundary.iter().any(|span| span.crosses(cell)) {
            return None;
        }
        let side = match self.last_uncrossed {
            Some((known, side)) if known.intersects(&cell) => side,
            _ => self.face.classify(cell.center()),
        };
        self.last_uncrossed = Some((cell, side));
        Some(side)
    }
}

/// A span of the curve of a lane in the parameter plane, with its box.
struct BoundarySpan<'w> {
    /// The curve.
    pcurve: &'w PCurve,
    /// The range of the span.
    range: (f64, f64),
    /// The box of the curve over the range.
    bounds: Box2,
}

impl BoundarySpan<'_> {
    /// Whether the curve comes to within [`UV_CROSSING_TOL`] of `cell`: the box of the span, then of ever smaller parts
    /// of it that meet the cell, until a part is no larger than the cell.
    ///
    /// # Cost
    /// A box per part, O(log(span / cell)) parts per place where the curve meets the cell.
    fn crosses(&self, cell: Box2) -> bool {
        let wide = cell.expanded(UV_CROSSING_TOL);
        if !self.bounds.intersects(&wide) {
            return false;
        }
        let size = cell.diagonal();
        let mut parts = vec![(self.range, self.bounds)];
        while let Some(((t0, t1), bounds)) = parts.pop() {
            if !bounds.intersects(&wide) {
                continue;
            }
            let small = compare_exact(
                bounds.diagonal(),
                size,
                "the size of a part of a curve against the size of a cell, where the search stops: either side only \
                 decides how far it looks",
            ) != Ordering::Greater;
            if small || same_parameter(t0, t1) {
                return true;
            }
            let middle = (t0 + t1) / 2.0;
            parts.push(((t0, middle), self.pcurve.bounding_box(t0, middle)));
            parts.push(((middle, t1), self.pcurve.bounding_box(middle, t1)));
        }
        false
    }
}

/// The spans of the curves of the loops of `face` in the parameter plane over the range of their edges, with their
/// boxes: a bound of the boundary of the face, so that a cell that meets none of them is crossed by no edge.
///
/// # Cost
/// The box of every span of every curve of the loops, once per face.
fn boundary_spans<'w>(face: FaceRef<'w>) -> Vec<BoundarySpan<'w>> {
    let mut spans = Vec::new();
    for lane in face.lanes() {
        let (t0, t1) = (lane.edge().t0(), lane.edge().t1());
        let pcurve = lane.pcurve();
        spans.extend(pcurve.spans(t0, t1).windows(2).map(|w| BoundarySpan {
            pcurve,
            range: (w[0], w[1]),
            bounds: pcurve.bounding_box(w[0], w[1]),
        }));
    }
    spans
}

/// Whether `surface` folds in `cell`, a cell of the minimum size over which it is not known to be regular
/// ([`Surface::regularity_in`]): the normals S_u × S_v at the corners of the cell and at its centre point apart (a
/// negative product of two of them, beyond the angular resolution times their lengths: normals perpendicular within it
/// do not point apart). Across a fold S_u × S_v turns over, so that the normals of its two sides point apart by nearly
/// a half turn at any distance, while on a regular surface a cell of that size turns its normal by far less.
///
/// An offset surface folds in every such cell: its bounds are wider than what is left of its radii over so small a cell
/// only where that is no longer than the cell itself.
fn folds_in(surface: &Surface, cell: Box2) -> bool {
    if matches!(surface, Surface::Offset(_)) {
        return true;
    }
    let normal = |uv: Vec2| {
        let d = surface.derivatives(uv.x, uv.y, 1);
        d.at(1, 0).cross(d.at(0, 1))
    };
    let [a, b, c, d] = cell.corners();
    let normals = [a, b, c, d, cell.center()].map(normal);
    normals.iter().enumerate().any(|(i, a)| {
        normals[i + 1..].iter().any(
            |b| match classify(a.dot(*b), ANGULAR_RESOLUTION * a.length() * b.length()) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            },
        )
    })
}

/// The length of an edge below its minimum size, [`MIN_FEATURE_FACTOR`] times the largest tolerance of the edge and
/// its vertices; none for an edge that meets it.
///
/// # Cost
/// That of [`length_below`].
pub(crate) fn below_minimum_size(edge: EdgeRef<'_>) -> Option<f64> {
    length_below(edge, MIN_FEATURE_FACTOR * edge.largest_tolerance())
}

/// See [`crate::AnalysisEdgeRef::largest_tolerance_borne`].
pub(crate) fn largest_tolerance_borne(edge: EdgeRef<'_>) -> f64 {
    length_below(edge, MIN_FEATURE_FACTOR * MAX_LOCAL_TOL).map_or(MAX_LOCAL_TOL, |length| length / MIN_FEATURE_FACTOR)
}

/// The length of an edge shorter than the size `minimum`; none for an edge that reaches it. A chord of the curve longer
/// than that by more than the linear resolution, to which lengths are measured, proves the edge long enough without
/// measuring its length ([`GeometricAlgorithmsCurve::is_longer_than`]); every other edge is measured.
///
/// # Cost
/// Two or three evaluations of the curve where a chord decides; otherwise the length ([`OrientedEdgeRef::length`]).
fn length_below(edge: EdgeRef<'_>, minimum: f64) -> Option<f64> {
    if edge
        .curve()
        .is_longer_than(edge.t0(), edge.t1(), minimum + LINEAR_RESOLUTION)
    {
        return None;
    }
    let length = edge.length();
    let below = compare_exact(
        length,
        minimum,
        "a length against the minimum size, which is the rule checked: an edge of the minimum size meets it",
    ) == Ordering::Less;
    below.then_some(length)
}

/// True if the check of the edge `e` ([`check_edge`]) reads the same in `world` as in `previous`, so that it finds what
/// it found there: the edge lives in both with the same curve, range and tolerance and the same largest tolerance of
/// itself and its vertices, and its lanes, as many and in the same order, have the same curve in the parameter plane
/// on the same surface.
///
/// This is the one place that says what the check of an edge uses of the objects it reads; [`check_edge`] and
/// [`edge_deviation`] use exactly this.
///
/// # Preconditions
/// `previous` belongs to the family of `world`, and the check of `e` found nothing there (every version a feature
/// leaves has passed its check).
///
/// # Cost
/// O(1) for a handful of values; a comparison of the curves and surfaces is that of two handles of one definition,
/// the value only where they are two.
fn same_edge_check(world: &World, previous: &World, e: EdgeId) -> bool {
    if previous.edges().try_get(e).is_none() {
        return false;
    }
    let (now, then) = (world.edge(e), previous.edge(e));
    let same = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "a stored value against the same value of the earlier version: equal means unchanged",
        ) == Ordering::Equal
    };
    same(now.t0(), then.t0())
        && same(now.t1(), then.t1())
        && same(now.tolerance(), then.tolerance())
        && same(now.largest_tolerance(), then.largest_tolerance())
        && now.curve() == then.curve()
        && now.lanes().count() == then.lanes().count()
        && now
            .lanes()
            .zip(then.lanes())
            .all(|(a, b)| a.pcurve() == b.pcurve() && a.face().surface() == b.face().surface())
}

/// The minimum size, the deviation of the lanes and the range against the period of the curve of an edge.
fn check_edge(world: &World, e: EdgeId, errors: &mut Vec<DeepCheckError>) {
    let edge = world.edge(e);
    if let Some(length) = below_minimum_size(edge) {
        errors.push(DeepCheckError::EdgeTooShort { edge: e, length });
    }
    let deviation = edge_deviation(edge);
    if exceeds_stored_tolerance(deviation, edge.tolerance()) {
        errors.push(DeepCheckError::EdgeOffTolerance {
            edge: e,
            deviation,
            tol: edge.tolerance(),
        });
    }
    if let Some((span, period)) = beyond_period(edge) {
        errors.push(DeepCheckError::EdgeBeyondPeriod { edge: e, span, period });
    }
}

/// The length of the range of `edge` and the period of its curve where the curve is closed and the range is longer
/// than one period beyond the parameter resolution ([`DeepCheckError::EdgeBeyondPeriod`]); empty otherwise, also for
/// a ring over exactly one period.
///
/// # Cost
/// O(1): the period of the curve and one comparison.
fn beyond_period(edge: EdgeRef<'_>) -> Option<(f64, f64)> {
    let period = edge.curve().period()?;
    match compare_parameters(edge.t1(), edge.t0() + period) {
        Comparison::Greater => Some((edge.t1() - edge.t0(), period)),
        Comparison::Less | Comparison::Within => None,
    }
}

/// The distance of a vertex from the ends of the curves of its edges and lanes.
fn check_vertex(world: &World, v: VertexId, errors: &mut Vec<DeepCheckError>) {
    let vertex = world.vertex(v);
    let deviation = vertex_deviation(vertex);
    if exceeds_stored_tolerance(deviation, vertex.tolerance()) {
        errors.push(DeepCheckError::VertexOffTolerance {
            vertex: v,
            deviation,
            tol: vertex.tolerance(),
        });
    }
}

/// See [`crate::AnalysisEdgeRef::deviation`].
pub(crate) fn edge_deviation(edge: EdgeRef<'_>) -> f64 {
    let mut lanes = edge.lanes();
    if let (Some(a), Some(b), None) = (lanes.next(), lanes.next(), lanes.next()) {
        let sides = [a, b].map(|lane| (lane.face().surface(), lane.pcurve()));
        let [first, second] = edge.curve().deviations_on_surfaces(sides, edge.t0(), edge.t1());
        return larger_exact(
            first,
            second,
            "the larger of the two Lane deviations is the Edge deviation",
        );
    }
    largest_exact(
        edge.lanes().map(|l| {
            edge.curve()
                .deviation_on_surface(l.face().surface(), l.pcurve(), edge.t0(), edge.t1())
        }),
        0.0,
        "deviations of one object, the largest of which is its deviation; a tie changes nothing",
    )
}

/// See [`crate::AnalysisVertexRef::deviation`].
pub(crate) fn vertex_deviation(vertex: VertexRef<'_>) -> f64 {
    let p = vertex.point();
    let v = vertex.id();
    let mut deviation: f64 = 0.0;
    for edge in vertex.edges() {
        for (end, t) in [(edge.start(), edge.t0()), (edge.end(), edge.t1())] {
            if end.map(|x| x.id()) != Some(v) {
                continue;
            }
            deviation = larger_exact(
                deviation,
                edge.curve().eval(t).dist(p),
                "deviations of one object, the largest of which is its deviation; a tie changes nothing",
            );
            for lane in edge.lanes() {
                let off = lane.pcurve().eval_on(lane.face().surface(), t).dist(p);
                deviation = larger_exact(
                    deviation,
                    off,
                    "deviations of one object, the largest of which is its deviation; a tie changes nothing",
                );
            }
        }
    }
    deviation
}
