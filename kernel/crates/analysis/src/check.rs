//! The full check: the topology, the full Euler–Poincaré formula, the minimum size of edges and the geometry within
//! the tolerances; and apart from it, for the tests, faces that fold their surface.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f64::consts::FRAC_PI_2;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, UV_CROSSING_TOL};
use pm_geometric_algorithms::DistanceCheck;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, MIN_FEATURE_FACTOR, Vec2, Vec3, classify, compare_exact, larger_exact,
    largest_exact, same_parameter, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, CheckError, CheckScope, EdgeId, EdgeRef, FaceId, FaceRef, GenusError, LoopId, VertexId, VertexRef, World,
};
use pm_trace::Module;

use crate::parallel::map_slots;

/// A violation the full check finds.
///
/// Deviation: the errors of the topology are wrapped instead of joined into one enum with those of the geometry,
/// because the topology lies below and does not produce the geometric ones. Like the topology the variants carry IDs;
/// the feature layer translates them into names.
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
    let topology = world.check_topology(CheckScope::Feature);
    if !topology.is_empty() {
        return topology.into_iter().map(DeepCheckError::Topology).collect();
    }
    let bodies: Vec<BodyId> = match body {
        Some(b) => vec![b],
        None => world.bodies().iter().map(|(b, _)| b).collect(),
    };
    let mut errors = Vec::new();
    let mut faces: Vec<FaceId> = Vec::new();
    for &b in &bodies {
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
        faces.extend(world.body(b).faces().map(|f| f.id()));
    }
    // In the order of the IDs, so that the errors are.
    let (mut edges, mut vertices) = world.edges_and_vertices(&faces);
    edges.sort_unstable();
    vertices.sort_unstable();
    let loops: BTreeSet<LoopId> = faces
        .iter()
        .flat_map(|&f| world.face(f).loops().map(|l| l.id()))
        .collect();
    for &e in &edges {
        check_edge(world, e, &mut errors);
    }
    for &v in &vertices {
        check_vertex(world, v, &mut errors);
    }
    for &l in &loops {
        if !world.r#loop(l).is_aligned() {
            errors.push(DeepCheckError::LoopNotChained { r#loop: l });
        }
    }
    faces.sort_unstable();
    for &f in &faces {
        if let Some(edges) = coinciding_loops(world.face(f)) {
            errors.push(DeepCheckError::LoopsCoincide { face: f, edges });
        }
    }
    errors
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
    let mut faces: Vec<FaceId> = match body {
        Some(b) => world.body(b).faces().map(|f| f.id()).collect(),
        None => world.faces().iter().map(|(f, _)| f).collect(),
    };
    faces.sort_unstable();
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
/// direction in which it is longer in space, until it is no larger in space than the minimum size of the face; there a
/// fold shows as two of its corners and its centre whose normals point apart (a negative product): across a fold
/// S_u × S_v turns over, so that the normals of its two sides point apart by nearly a half turn at any distance, while
/// on a regular surface a cell of that size turns its normal by far less. The cell is a fold of the face if no curve of
/// the loops crosses it and it lies inside the face: a crossed cell of that size lies within about the minimum size of
/// the boundary, nearer than the check resolves anything of the face. Cells that touch a pole are left out: around a
/// pole the normals of a regular surface fan over every direction. So is a cell that no
/// curve of the loops crosses (it meets none of their boxes, [`BoundarySpan::crosses`]) and whose centre lies outside
/// the face: it lies wholly outside, and so do its smaller cells.
///
/// Decision: cells outside the face are left out before they are halved, not only at the minimum size. A fold of the
/// surface that runs outside the face through its range of (u, v) took the halving down to the minimum size along its
/// whole length, a classification at each cell: on the round r = 20 where two swept tori meet, a fold beside the face,
/// whose loop has a curve of 582 spans, kept the check busy for more than 25 minutes, and 0.23 s with this test.
///
/// Decision: a cell that no curve crosses takes the side of the last such cell if it touches that one, without a
/// classification. No curve comes near either, so that their union is connected and no boundary runs through it. The
/// cells along a fold outside the face are taken one after the other: beside the round of a rim near the axis of its
/// hole (r = 13.82 on a hole of r = 10.65) 2,777 of the 2,920 cells of one face touched the one before, all on the same
/// side, and their classifications were nine tenths of the check. Rejected: the side of every cell so far, kept in a
/// tree, which leaves out 123 more classifications for a structure of its own; the index of the lanes for the
/// classification ([`FaceAlgorithmsFaceRef::classify_with`]), which saves two fifths of each one and leaves their
/// number.
///
/// Decision: a cell is halved in its longer direction in space, not into four. Near the axis the surface moves far
/// faster in u than in v, and quarters came down to 4·10⁻⁷ mm across a fold to be 10⁻⁴ mm along it, millions of cells.
/// Rejected: the sides of its box in space for the direction, which turn with the surface and say nothing of u and v.
///
/// Decision: no classification of a crossed cell of the minimum size. Along a fold beside the boundary every such cell
/// had its centre classified, for a fold nearer to the boundary than the minimum size of the face.
///
/// Decision: the cones, because they bound every normal of a cell and so see a fold however narrow, also between the
/// points of a mesh; on a regular face a few levels of cells suffice, and along a fold the search goes down one chain
/// of cells and stops at the first fold. Rejected: the normals at the points of the mesh of the face at a quality
/// fine enough that its refinement brings the normals of neighbours together, which misses a fold narrower than the
/// points before the refinement and tripled the evaluations of a blend checked after it (the Newton solves of the
/// round of the rim of a revolved lens 3,401 → 11,172); the zero of |S_u × S_v| at sampled points, which a fold
/// crosses between them.
///
/// The limit: a fold that collapses to one point in space (a rotation whose cross section crosses its axis) lies on
/// the edges of the face that pass through that point as well, so that their curves cross its cells, and the fold is
/// not reported.
///
/// # Cost
/// Nothing on a surface that cannot fold; otherwise the layout of the face for its range, a normal cone per cell, the
/// first derivatives and a box per halving, a few cells on a regular face and about two per level of halving down to
/// the minimum size along a fold, five normals per cell of the minimum size inside the face; the boxes of the spans of
/// the curves of the loops once, and a classification per run of touching cells with a wide cone that none of them
/// meets.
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
        let halve = compare_exact(
            surface.bounding_box(cell).diagonal(),
            minimum,
            "the size of a cell against the minimum size at which the halving stops: the minimum is the decision, a \
             cell of the minimum size is examined",
        ) == Ordering::Greater;
        if halve {
            let mid = cell.center();
            let at_mid = surface.derivatives(mid.x, mid.y, 1);
            let (across_u, across_v) = (
                at_mid.at(1, 0).length() * (cell.max.x - cell.min.x),
                at_mid.at(0, 1).length() * (cell.max.y - cell.min.y),
            );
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
    /// Why: the box of a whole span says little where a contact curve turns fast in the parameter plane. Beside the
    /// round of a rim whose contact curve runs near the axis of the hole a fold of the surface runs just outside the
    /// face, inside the boxes of the spans: every cell along it counted as crossed, went down to the minimum size and
    /// was classified, more than two minutes for one face (r = 13.8 on a hole of r = 10.65).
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

/// The minimum size and the deviation of the lanes of an edge.
fn check_edge(world: &World, e: EdgeId, errors: &mut Vec<DeepCheckError>) {
    let edge = world.edge(e);
    let largest = edge.largest_tolerance();
    let length = edge.length();
    let too_short = compare_exact(
        length,
        MIN_FEATURE_FACTOR * largest,
        "a length against the minimum size, which is the rule checked: an edge of the minimum size meets it",
    ) == Ordering::Less;
    if too_short {
        errors.push(DeepCheckError::EdgeTooShort { edge: e, length });
    }
    let deviation = edge_deviation(edge);
    let off = compare_exact(
        deviation,
        edge.tolerance(),
        "a deviation against the stored tolerance, which is the rule checked: a deviation at it meets it",
    ) == Ordering::Greater;
    if off {
        errors.push(DeepCheckError::EdgeOffTolerance {
            edge: e,
            deviation,
            tol: edge.tolerance(),
        });
    }
}

/// The distance of a vertex from the ends of the curves of its edges and lanes.
fn check_vertex(world: &World, v: VertexId, errors: &mut Vec<DeepCheckError>) {
    let vertex = world.vertex(v);
    let deviation = vertex_deviation(vertex);
    let off = compare_exact(
        deviation,
        vertex.tolerance(),
        "a deviation against the stored tolerance, which is the rule checked: a deviation at it meets it",
    ) == Ordering::Greater;
    if off {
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
