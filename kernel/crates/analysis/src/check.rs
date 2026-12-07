//! The full check: the topology, the full Euler–Poincaré formula, the minimum size of edges and the geometry within
//! the tolerances, over whole bodies or repeated only for what changed since an earlier version of the world; and
//! apart from it, for the tests, faces that fold their surface.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_2;

use pm_arena::ArenaChange;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, UV_CROSSING_TOL};
use pm_geometric_algorithms::DistanceCheck;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, MODEL_SPACING, Vec2, Vec3,
    classify, compare_exact, compare_with_tolerance, larger_exact, largest_exact, same_parameter, smaller_exact,
    total_order_key,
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
    /// The surface of a face folds over itself inside the face: S_u × S_v vanishes along a curve and turns over, so that
    /// the face covers a part of space twice with opposite normals, e.g. a blend whose ball runs along a path more
    /// tightly bent than its radius. Found by [`crate::AnalysisWorld::fold_check`], not by the full check.
    FaceFolds {
        /// The face.
        face: FaceId,
        /// A point of the face near the fold: the centre of the smallest cell of the search where the normals point
        /// apart.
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
/// objects ([`CheckedObjects::check`]). `objects` is called only after the topology holds, so that it may follow the
/// relations of the world.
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
    errors.extend(objects().check(world));
    errors
}

/// See [`crate::AnalysisWorld::check_faces`].
pub(crate) fn check_faces(world: &World, faces: &[FaceId]) -> Vec<DeepCheckError> {
    CheckedObjects::of_faces(world, faces).check(world)
}

/// The objects the geometric checks of the full check look at, one check per object: per edge its minimum size and
/// its deviation ([`check_edge`]), per vertex its deviation ([`check_vertex`]), per loop whether its curves are
/// chained in the parameter plane ([`LoopRef::is_aligned`]), per face whether a loop of it lies on another one
/// ([`coinciding_loops`]).
///
/// Each check reads these stored objects, and nothing else of the world:
///
/// | Check of | Reads |
/// |---|---|
/// | edge | the edge, its vertices, its lanes, their loops, the faces of those |
/// | vertex | the vertex, its edges, their lanes, their loops, the faces of those |
/// | loop | the loop, its face, its lanes, their edges, the vertices of those |
/// | face | the face, its loops, their lanes, their edges |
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
    /// | vertex | its own, its edges', the loops of their lanes |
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
    /// on a periodic surface; per face of several loops the sweep of [`coinciding_loops`].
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
            if let Some(edges) = coinciding_loops(world.face(f)) {
                errors.push(DeepCheckError::LoopsCoincide { face: f, edges });
            }
        }
        errors
    }
}

/// An edge of a loop of `face` that lies on an edge of another loop of it, with that edge; none if no such pair
/// exists. Two edges of different loops are compared when their boxes, grown by the tolerances, meet: the first one
/// in a sweep along x whose curve lies wholly on the other within the sum of their tolerances. Edges that only touch
/// at a point, as the loops at a vertex of the surface may, or cross, are not on each other. One edge with a lane in
/// each of two loops is not two edges on each other: the face lies on both of its sides, at two places, as on a side
/// edge of a twisted sweep that both rims of its side face run along.
///
/// # Cost
/// Nothing on a face of one loop. Otherwise O(lanes · log lanes) for the sweep, plus the projection of the first
/// sample that lies off the other curve for each pair of edges whose boxes meet, usually none.
fn coinciding_loops(face: FaceRef<'_>) -> Option<[EdgeId; 2]> {
    face.loops().nth(1)?;
    let mut lanes: Vec<(Box3, usize, EdgeRef<'_>)> = face
        .loops()
        .enumerate()
        .flat_map(|(k, l)| l.lanes().map(move |lane| (k, lane.edge())))
        .map(|(k, e)| {
            let bounds = e.curve().bounding_box(e.t0(), e.t1()).expanded(e.tolerance());
            (bounds, k, e)
        })
        .collect();
    lanes.sort_by_key(|(bounds, ..)| total_order_key(bounds.min.x));
    for (i, (bounds, k, edge)) in lanes.iter().enumerate() {
        let others = lanes[i + 1..].iter().take_while(|(other, ..)| {
            compare_exact(
                other.min.x,
                bounds.max.x,
                "the ends of two boxes grown by their tolerances: the growth is the margin of the sweep",
            ) != Ordering::Greater
        });
        for (other, l, on) in others {
            if k != l && edge.id() != on.id() && bounds.intersects(other) && lies_on(*edge, *on) {
                return Some([edge.id(), on.id()]);
            }
        }
    }
    None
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
/// The (u, v) range of the face is subdivided into cells, depth first, in a fixed order. A cell whose normal cone
/// ([`SurfaceEval::normal_cone`], a bound of every S_u × S_v over the cell) is narrower than a quarter turn has every
/// normal on one side of a plane: S_u × S_v vanishes nowhere in it, and it holds no fold. A wider cell is halved in the
/// direction in which it is longer in space (by the largest speeds over it), until it is no larger in space than the minimum size of the face; there a
/// fold shows as two of its corners and its centre whose normals point apart (a negative product): across a fold
/// S_u × S_v turns over, so that the normals of its two sides point apart by nearly a half turn at any distance, while
/// on a regular surface a cell of that size turns its normal by far less. The cell is a fold of the face if no curve of
/// the loops crosses it and it lies inside the face: a crossed cell of that size lies within about the minimum size of
/// the boundary, nearer than the check resolves anything of the face. Cells that touch a pole are left out: around a
/// pole the normals of a regular surface fan over every direction. So is a cell that no
/// curve of the loops crosses (it meets none of their boxes, [`BoundarySpan::crosses`]) and whose centre lies outside
/// the face: it lies wholly outside, and so do its smaller cells. A cell that no curve crosses and that touches the
/// last such cell takes its side without a classification: no boundary runs through their union.
///
/// The limit: a fold that collapses to one point in space (a rotation whose cross section crosses its axis) lies on
/// the edges of the face that pass through that point as well, so that their curves cross its cells, and the fold is
/// not reported.
///
/// # Cost
/// Nothing on a surface that cannot fold. Otherwise per cell visited a normal cone, the bounds of the first
/// derivatives and a box, and five normals per cell of the minimum size inside the face; the layout of the face for its
/// range and the boxes of the spans of the curves of its loops once, and a classification per run of touching cells
/// with a wide cone that none of them meets.
///
/// A cell is halved only where its normal cone is as wide as a quarter turn. The cone of a cell narrows with its size
/// ([`pm_geometry::SurfaceEval::normal_cone`]), so away from a fold every cell below a size h₀ is excluded, h₀ about the
/// least |S_u × S_v| over the largest second derivative in space: a regular face is covered by about its area over h₀²
/// cells, and a fold of length L by about 2 L / m more, two per level of halving down to the minimum size m. A cone
/// that did not narrow would take every cell down to the minimum size, (diagonal / m)² of them for a face of that
/// diagonal in space; the bound of the cost of the check is that of the cone it is given.
fn fold_of(face: FaceRef<'_>) -> Option<Vec3> {
    let surface = face.surface();
    if !surface.can_fold() {
        return None;
    }
    let minimum = MIN_FEATURE_FACTOR * face.largest_edge_tolerance();
    let pole_tol = face.largest_edge_tolerance();
    let mut boundary: Option<Vec<BoundarySpan<'_>>> = None;
    let mut cells = vec![face.uv_box()];
    let mut last_uncrossed: Option<(Box2, Containment)> = None;
    while let Some(cell) = cells.pop() {
        let narrow = compare_exact(
            surface.normal_cone(cell).half_angle(),
            FRAC_PI_2,
            "a bound of the normals against the right angle from which they may point apart: the bound encloses \
             them, and a cone of a right angle may hold opposite normals at its rim",
        ) == Ordering::Less;
        if narrow {
            continue;
        }
        let corners = [
            cell.min,
            Vec2::new(cell.max.x, cell.min.y),
            cell.max,
            Vec2::new(cell.min.x, cell.max.y),
        ];
        if corners.iter().any(|&c| surface.is_pole(c, pole_tol)) {
            continue;
        }
        // A cell that no curve of the loops crosses lies wholly inside the face or wholly outside it, as its centre
        // does: outside it holds no fold of the face, and its smaller cells need no look. A cell within the resolution
        // of the crossings of a curve counts as crossed: there the side of its centre is not decided (beside the tip of
        // a blend at a run-out, where both contact curves come together, every path to the centre runs along them).
        let crossed = boundary
            .get_or_insert_with(|| boundary_spans(face))
            .iter()
            .any(|span| span.crosses(cell));
        let side = (!crossed).then(|| match last_uncrossed {
            Some((known, side)) if known.intersects(&cell) => side,
            _ => face.classify(cell.center()),
        });
        if let Some(side) = side {
            last_uncrossed = Some((cell, side));
        }
        if side == Some(Containment::Outside) {
            continue;
        }
        // How long the cell is along u and along v, by the largest speeds over it: at a fold the speed at one place may
        // vanish, however long the cell is in that direction. Its size is at most their sum, and at most its box, which
        // sums what a surface far beyond its definition cancels.
        let mid = cell.center();
        let bounds = surface.derivative_bounds(cell).filter(|b| b.is_finite());
        let speeds = bounds.unwrap_or_else(|| {
            let at_mid = surface.derivatives(mid.x, mid.y, 1);
            Vec2::new(at_mid.at(1, 0).length(), at_mid.at(0, 1).length())
        });
        let (across_u, across_v) = (
            speeds.x * (cell.max.x - cell.min.x),
            speeds.y * (cell.max.y - cell.min.y),
        );
        let diagonal = surface.bounding_box(cell).diagonal();
        let size = match bounds {
            Some(_) => smaller_exact(
                across_u + across_v,
                diagonal,
                "two bounds of the size of a cell, the smaller of which holds",
            ),
            None => diagonal,
        };
        let halve = compare_exact(
            size,
            minimum,
            "the size of a cell against the minimum size at which the halving stops: the minimum is the decision, a \
             cell of the minimum size is examined",
        ) == Ordering::Greater;
        if halve {
            let along_u = compare_exact(
                across_u,
                across_v,
                "lengths of a cell in space, of which the larger is halved: either side only decides the shape of the \
                 cells, a tie halving v",
            ) == Ordering::Greater;
            // Pushed in reverse, so that the cells are taken in order along the direction halved.
            if along_u {
                cells.push(Box2::new(Vec2::new(mid.x, cell.min.y), cell.max));
                cells.push(Box2::new(cell.min, Vec2::new(mid.x, cell.max.y)));
            } else {
                cells.push(Box2::new(Vec2::new(cell.min.x, mid.y), cell.max));
                cells.push(Box2::new(cell.min, Vec2::new(cell.max.x, mid.y)));
            }
            continue;
        }
        if side == Some(Containment::Inside)
            && let Some(at) = fold_in(surface, cell, corners)
        {
            return Some(at);
        }
    }
    None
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

/// The point of `face` at the centre of `cell` if the normals S_u × S_v at the `corners` of the cell and at its centre
/// point apart (a negative product of two of them, beyond the angular resolution times their lengths: normals
/// perpendicular within it do not point apart): a fold of the surface there.
fn fold_in(surface: &Surface, cell: Box2, corners: [Vec2; 4]) -> Option<Vec3> {
    let mid = cell.center();
    let normal = |uv: Vec2| {
        let d = surface.derivatives(uv.x, uv.y, 1);
        d.at(1, 0).cross(d.at(0, 1))
    };
    let normals = [corners[0], corners[1], corners[2], corners[3], mid].map(normal);
    let apart = normals.iter().enumerate().any(|(i, a)| {
        normals[i + 1..].iter().any(
            |b| match classify(a.dot(*b), ANGULAR_RESOLUTION * a.length() * b.length()) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            },
        )
    });
    apart.then(|| surface.eval(mid.x, mid.y))
}

/// The length of an edge below the minimum size `minimum`, none for an edge that meets it. A chord of the curve
/// longer than the minimum size by more than the linear resolution, to which lengths are measured, proves the edge
/// long enough without measuring its length ([`GeometricAlgorithmsCurve::is_longer_than`]); every other edge is
/// measured.
///
/// # Cost
/// Two or three evaluations of the curve where a chord decides; otherwise the length ([`OrientedEdgeRef::length`]).
fn too_short(edge: EdgeRef<'_>, minimum: f64) -> Option<f64> {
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

/// The minimum size and the deviation of the lanes of an edge.
fn check_edge(world: &World, e: EdgeId, errors: &mut Vec<DeepCheckError>) {
    let edge = world.edge(e);
    if let Some(length) = too_short(edge, MIN_FEATURE_FACTOR * edge.largest_tolerance()) {
        errors.push(DeepCheckError::EdgeTooShort { edge: e, length });
    }
    let deviation = edge_deviation(edge);
    if exceeds_tolerance(deviation, edge.tolerance()) {
        errors.push(DeepCheckError::EdgeOffTolerance {
            edge: e,
            deviation,
            tol: edge.tolerance(),
        });
    }
}

/// True if a deviation measured now lies beyond the stored tolerance `tol` it is checked against: by more than
/// [`MODEL_SPACING`], the spacing of `f64` numbers at the edge of the model space. A stored tolerance is itself a
/// deviation, measured when the geometry was made, from points that no coordinate pins down more finely than that
/// spacing; the same geometry measured again, from points computed by another route or at neighbouring places near
/// the largest deviation, differs by that rounding and no more, and is no deviation beyond the tolerance.
fn exceeds_tolerance(deviation: f64, tol: f64) -> bool {
    match compare_with_tolerance(deviation, tol, MODEL_SPACING) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The distance of a vertex from the ends of the curves of its edges and lanes.
fn check_vertex(world: &World, v: VertexId, errors: &mut Vec<DeepCheckError>) {
    let vertex = world.vertex(v);
    let deviation = vertex_deviation(vertex);
    if exceeds_tolerance(deviation, vertex.tolerance()) {
        errors.push(DeepCheckError::VertexOffTolerance {
            vertex: v,
            deviation,
            tol: vertex.tolerance(),
        });
    }
}

/// See [`crate::AnalysisEdgeRef::deviation`].
pub(crate) fn edge_deviation(edge: EdgeRef<'_>) -> f64 {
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
