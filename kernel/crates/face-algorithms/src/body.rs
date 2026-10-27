//! Whether a point lies in the material of a solid. The nearest hit decides, not the parity: a segment from the point
//! to a point surely inside a face meets the boundary of the body first at a place h; there it comes from inside if it
//! runs along the normal of the face (out of the material). Only one hit counts, so a failure or a degeneracy farther
//! along the segment changes nothing.

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, Line, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{ANGULAR_RESOLUTION, Box3, BoxTree, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, BodyRef, FaceId, FaceRef, ShellRef, World};
use pm_trace::Module;

use crate::classify::{classify as classify_in_face, inner_point};
use crate::source::lane_at;
use crate::{Containment, Containment3};

/// A spatial index over the faces of a body: for many points against the same body, built once.
///
/// Invariant: `faces` ascend by ID; `boxes` and the boxes of `tree` have the same index; `hull` is their union.
/// Established by [`FaceIndex::new`].
///
/// # Cost
/// A box of 48 bytes and an ID per face, plus the tree.
#[derive(Clone, Debug)]
pub struct FaceIndex {
    faces: Vec<FaceId>,
    boxes: Vec<Box3>,
    tree: BoxTree,
    hull: Box3,
}

impl FaceIndex {
    /// The index over the faces of `body`: the box of every face from the box of its surface over its range in the
    /// parameter plane, as the boxes of the analysis, and the tree of the numerics over them.
    ///
    /// # Cost
    /// O(faces of the world) to find the faces, a box per face, O(n log n) for the tree.
    pub fn new(body: BodyRef<'_>) -> FaceIndex {
        FaceIndex::of_faces(body.world(), body.faces().map(|f| f.id()).collect())
    }

    /// The index over the faces of `shell`, as [`FaceIndex::new`] over those of a body. Addition: the orientation of
    /// a single shell is decided against its faces alone ([`crate::FaceAlgorithmsShellRef::points_outward`]).
    ///
    /// # Cost
    /// As [`FaceIndex::new`].
    pub fn of_shell(shell: ShellRef<'_>) -> FaceIndex {
        FaceIndex::of_faces(shell.world(), shell.faces().map(|f| f.id()).collect())
    }

    /// The index over `faces`, sorted by ID.
    fn of_faces(world: &World, mut faces: Vec<FaceId>) -> FaceIndex {
        faces.sort_unstable();
        let boxes: Vec<Box3> = faces
            .iter()
            .map(|&f| {
                let face = world.face(f);
                face.surface().bounding_box(face.uv_box())
            })
            .collect();
        let hull = boxes.iter().fold(Box3::empty(), |h, b| h.union(b));
        FaceIndex {
            tree: BoxTree::new(boxes.clone()),
            faces,
            boxes,
            hull,
        }
    }
}

/// A hit of the segment on the boundary of the body.
#[derive(Clone, Copy, Debug)]
struct Hit {
    /// The distance from the point along the segment.
    t: f64,
    face: FaceId,
    uv: Vec2,
    /// The tolerance of the place: of the edge on a boundary, otherwise the linear resolution.
    tol: f64,
    /// On the boundary of its face.
    boundary: bool,
    /// The segment only touches the surface there.
    grazing: bool,
}

/// See [`crate::FaceAlgorithmsBodyRef::classify`].
pub(crate) fn classify(body: BodyRef<'_>, p: Vec3, index: &FaceIndex) -> Containment3 {
    assert!(body.kind() == BodyKind::Solid, "only a solid has an inside");
    classify_faces(body.world(), p, index, body.name())
}

/// See [`crate::FaceAlgorithmsBodyRef::side`].
pub(crate) fn side(body: BodyRef<'_>, p: Vec3, index: &FaceIndex) -> Containment3 {
    assert!(
        body.kind() == BodyKind::Sheet,
        "only a sheet has sides instead of an inside"
    );
    nearest_decision(body.world(), p, index).unwrap_or_else(|| {
        Bug::raise(
            BugKind::Inconsistent,
            Module::FaceAlgorithms,
            vec![body.name().clone()],
            format!("every segment from {p:?} to a face of the sheet is degenerate"),
        )
    })
}

/// Whether `p` lies in the region the faces of `index` enclose, the normals pointing out of it: outside the hull of
/// their boxes grown by `MAX_LOCAL_TOL` it is outside; otherwise the decision of the first face that is not
/// degenerate. `owner` names the body in a bug.
pub(crate) fn classify_faces(world: &World, p: Vec3, index: &FaceIndex, owner: &Name) -> Containment3 {
    if index.faces.is_empty() || !index.hull.expanded(MAX_LOCAL_TOL).contains(p) {
        return Containment3::Outside;
    }
    nearest_decision(world, p, index).unwrap_or_else(|| {
        Bug::raise(
            BugKind::Inconsistent,
            Module::FaceAlgorithms,
            vec![owner.clone()],
            format!("every segment from {p:?} to a face of the body is degenerate"),
        )
    })
}

/// See [`crate::FaceAlgorithmsShellRef::points_outward`]: a point outside the box of the shell lies outside the region it
/// encloses, so the first hit of a segment from there enters the region; the shell points outwards if the normal there
/// points against the segment, which the decision of the point in body reports as `Outside`.
pub(crate) fn points_outward(shell: ShellRef<'_>, index: &FaceIndex) -> bool {
    assert!(!index.faces.is_empty(), "a shell has faces");
    let reach = index.hull.diagonal() + MAX_LOCAL_TOL;
    let outside = index.hull.max + Vec3::new(reach, reach, reach);
    match nearest_decision(shell.world(), outside, index) {
        Some(Containment3::Outside) => true,
        Some(Containment3::Inside) => false,
        Some(Containment3::OnFace(..)) | None => Bug::raise(
            BugKind::Inconsistent,
            Module::FaceAlgorithms,
            vec![shell.body().name().clone()],
            format!("no segment from {outside:?} decides the orientation of a shell"),
        ),
    }
}

/// The decision by the first face, in the order of the distance of its box from `p` and then of the IDs, whose
/// segment from `p` to its inner point is not degenerate; empty if every one is.
fn nearest_decision(world: &World, p: Vec3, index: &FaceIndex) -> Option<Containment3> {
    let mut order: Vec<usize> = (0..index.faces.len()).collect();
    order.sort_by(|&i, &j| {
        let (di, dj) = (index.boxes[i].distance_to(p), index.boxes[j].distance_to(p));
        di.total_cmp(&dj).then(index.faces[i].cmp(&index.faces[j]))
    });
    order.into_iter().find_map(|i| {
        let target = world.face(index.faces[i]);
        decide(world, p, target, inner_point(target), index)
    })
}

/// The decision by the segment from `p` to the inner point `uv` of `target`; empty if it is degenerate: its nearest
/// hit lies on the boundary of a face, grazes a surface, or another hit lies as near within the sum of the tolerances.
fn decide(world: &World, p: Vec3, target: FaceRef<'_>, uv: Vec2, index: &FaceIndex) -> Option<Containment3> {
    let q = target.point(uv);
    let length = p.dist(q);
    if length <= LINEAR_RESOLUTION {
        return Some(Containment3::OnFace(target.id(), uv));
    }
    let direction = (q - p) * (1.0 / length);
    let segment = Curve::Line(Line::new(p, direction));
    let mut hits: Vec<Hit> = Vec::new();
    for i in index.tree.query_segment(p, q) {
        let face = world.face(index.faces[i]);
        let x = segment
            .intersect_surface(face.surface(), 0.0, length, face.uv_box(), LINEAR_RESOLUTION)
            .ok()?;
        if !x.sections.is_empty() {
            return None;
        }
        for point in &x.points {
            let (boundary, tol) = match classify_in_face(face, point.uv) {
                Containment::Inside => (false, LINEAR_RESOLUTION),
                Containment::Boundary(lane, _) => (true, lane_at(face, lane).edge().tolerance()),
                Containment::Outside => continue,
            };
            let grazing = point.contact == pm_geometric_algorithms::Contact::Tangential
                || direction.dot(face.normal(point.uv)).abs() <= ANGULAR_RESOLUTION;
            hits.push(Hit {
                t: point.t,
                face: face.id(),
                uv: point.uv,
                tol,
                boundary,
                grazing,
            });
        }
    }
    hits.sort_by(|a, b| a.t.total_cmp(&b.t).then(a.face.cmp(&b.face)));
    let nearest = *hits.first()?;
    if nearest.t <= nearest.tol {
        return Some(Containment3::OnFace(nearest.face, nearest.uv));
    }
    let twin = hits[1..].iter().any(|h| h.t - nearest.t <= nearest.tol + h.tol);
    if nearest.boundary || nearest.grazing || twin {
        return None;
    }
    let outward = direction.dot(world.face(nearest.face).normal(nearest.uv));
    Some(if outward > 0.0 {
        Containment3::Inside
    } else {
        Containment3::Outside
    })
}
