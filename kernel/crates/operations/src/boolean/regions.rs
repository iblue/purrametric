//! Phase 6 of the boolean: every piece of a face of an operand is inside, outside or on the other operand. Not every
//! piece on its own: the imprinted shells fall apart along the edges that have a counterpart (the seams) into regions,
//! and all pieces of a region have the same class.
//!
//! **Locally at the seams.** At a seam the class of an adjacent piece follows from the geometry there without a new
//! question: with `inward` of its lane, the direction into the piece, it is inside if `inward` points against the
//! normal of the face of the other operand in whose interior the seam lies, or into the wedge of material of the counterpart edge
//! (on the material side of both tangent planes at a convex edge, of at least one at a concave edge). A dot product
//! perpendicular by the rule for directions over the seam decides nothing, and another seam of the region is used; two
//! seams that contradict each other are a bug, unless one of them says nothing to the second order ([`is_touch`]).
//! A seam is a cut edge with a counterpart in the other operand, and for a sheet target, whose tool is not imprinted,
//! a cut edge of the target with what it lies on there ([`Against`]).
//!
//! **Regions without a deciding seam** (a tool inside the target, a region that only touches the other operand) are
//! classified by the point in body at an inner point of their faces, the first that does not lie on the boundary of
//! the other operand, where a region that only touches it has no side; a region of pieces lying on the other operand
//! is `On` with the orientation of the faces lying on each other.
//!
//! **Against a sheet** inside means behind it (see the module of the boolean): the seams decide the same way, a region
//! without one by the side of the sheet at its inner point. A region of the target that is inside at one seam and
//! outside at another reaches around the rim of the sheet, and one whose inner points lie in the surface of the sheet
//! beyond its rim has no side of it at all: the sheet does not divide the target.
//!
//! **Slits of a sheet target cut by a sheet** ([`AtSlits`]): a chain of cut edges that ends inside a face of the target,
//! where the tool passes through the face and ends, is a slit of the face and separates nothing: no side is read at
//! it, and the other seams of its region decide. A region that holds such a slit and no seam that decides it lies on
//! both sides of the tool there and has no side. Elsewhere a slit is read from both sides as every seam: the contact of
//! an edge lying on a face, whose two sides agree where the other operand only touches the face.

use std::cell::OnceCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, Convexity, FaceIndex, LaneIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, BoxTree, Comparison, DisjointSets, Vec2, Vec3, classify as classify_value, compare_exact,
    larger_exact, larger_tolerance, second_order_angle, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, World};
use pm_trace::{Module, Span, Trace};

use crate::arrangement::stamp::{Against, Stamped};
use crate::arrangement::table::Table;
use crate::arrangement::{face_names, inconsistent};
use crate::boolean::{BooleanError, Operands};

/// The class of a region relative to the other operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Class {
    /// In its material.
    Inside,
    /// Outside its material.
    Outside,
    /// On a face of it, with the orientation of the faces lying on each other.
    On(Orientation),
}

/// What the classification reads at a slit among the seams of a region: a cut edge whose two lanes lie in one loop of
/// a face ([`pm_topology::EdgeRef::is_slit`]), which separates nothing there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AtSlits {
    /// Both sides, as at every seam: the contact of an edge lying on a face, whose sides agree where the other operand
    /// only touches the face.
    Read,
    /// Nothing, for a sheet target cut by a sheet: a chain of cut edges that ends inside a face, where the tool passes
    /// through the face and ends. A region that holds such a slit and no seam that decides it has no side.
    BoundNothing,
}

/// The classes of all faces of both operands after imprinting.
#[derive(Clone, Debug)]
pub(crate) struct Classes {
    /// The side (0 the target, 1 the tool) and the class of every face.
    pub(crate) of_face: BTreeMap<FaceId, (usize, Class)>,
}

impl Class {
    /// True if a piece with this class shows that the operands share volume: a piece of one inside the other, or
    /// lying on it with the same orientation. For two solids that is complete: sharing volume, a piece of the
    /// boundary of one lies in the other, or both boundaries coincide there.
    pub(crate) fn shares_volume(self) -> bool {
        matches!(self, Class::Inside | Class::On(Orientation::Same))
    }
}

/// Phase 6, see the module.
///
/// # Errors
/// [`BooleanError::NotDividing`] if a region of the target lies on both sides of a sheet tool (for a sheet target also
/// where only slits of chains ending inside its faces reach it), or in its surface beyond its rim, where the sheet has
/// no side, or if a solid target changes the side of a sheet tool where no piece of the sheet closes it
/// ([`changes_side_uncut`]). [`BooleanError::Unresolved`] for a region with two answers, for one that runs within the
/// tolerance of the other operand all over ([`ByPoint::OnBoundary`]), and for a piece without an inner point
/// ([`coincident_pieces`]).
pub(crate) fn classify(
    world: &World,
    ops: &Operands,
    table: &Table,
    stamped: &Stamped,
) -> Result<Classes, BooleanError> {
    Trace::span(Span::BooleanClassify, Module::Operations, || {
        let mut seams: BTreeMap<EdgeId, Vec<Against>> = BTreeMap::new();
        for p in &stamped.pairs {
            seams.entry(p.edges[0]).or_default().push(Against::Edge(p.edges[1]));
            seams.entry(p.edges[1]).or_default().push(Against::Edge(p.edges[0]));
        }
        for (&edge, against) in &stamped.lonely {
            seams.entry(edge).or_default().push(against.clone());
        }
        let on = coincident_pieces(world, table, stamped)?;
        let mut of_face = BTreeMap::new();
        for side in 0..2 {
            let faces: Vec<FaceId> = stamped
                .root
                .iter()
                .filter(|&(_, root)| ops.side_of_face(*root) == Some(side))
                .map(|(&f, _)| f)
                .collect();
            let mut sets = DisjointSets::new(faces.len());
            for (i, &f) in faces.iter().enumerate() {
                for lane in world.face(f).lanes() {
                    let e = lane.edge().id();
                    if seams.contains_key(&e) {
                        continue;
                    }
                    if let Some(partner) = lane.partner()
                        && let Ok(j) = faces.binary_search(&partner.face().id())
                    {
                        sets.union(i, j);
                    }
                }
            }
            let regions = sets.groups_of(&faces);
            if ops.sheet_result && side == 1 {
                // The faces of the tool of a sheet target all go; nothing decides about them.
                for region in regions.iter() {
                    for &f in region {
                        of_face.insert(f, (side, Class::Outside));
                    }
                }
                continue;
            }
            let others = OnceCell::new();
            let opposite = if side == 0 { ops.tools() } else { ops.targets() };
            let sheet = ops.sheets[1 - side].then(|| opposite[0]);
            let at_slits = if ops.sheet_result && ops.sheets[1] {
                AtSlits::BoundNothing
            } else {
                AtSlits::Read
            };
            for region in regions.iter() {
                let decided = match region_class(world, region, &seams, &on, at_slits) {
                    Ok(Some(class)) => Ok(class),
                    Ok(None) => match by_point(world, region, others.get_or_init(|| other_indices(world, opposite))) {
                        ByPoint::Decided(class) => Ok(class),
                        ByPoint::Sideless => Err(()),
                        ByPoint::OnBoundary => return Err(BooleanError::Unresolved(region[0])),
                    },
                    Err(()) => Err(()),
                };
                let class = match (decided, sheet) {
                    (Ok(class), _) => class,
                    (Err(()), Some(tool)) => return Err(BooleanError::NotDividing(tool)),
                    (Err(()), None) => return Err(BooleanError::Unresolved(region[0])),
                };
                for &f in region {
                    of_face.insert(f, (side, class));
                }
            }
        }
        if let (true, false, &[tool]) = (ops.sheets[1], ops.sheets[0], ops.tools())
            && changes_side_uncut(world, stamped, &of_face)
        {
            return Err(BooleanError::NotDividing(tool));
        }
        Ok(Classes { of_face })
    })
}

/// True if the boundary of the solid target passes from the back of the sheet tool to its front at a seam without a
/// piece of the sheet that runs into the material there. Such a sheet lies on the boundary of the target and ends at
/// an edge beyond which the target goes on to the other side of it, e.g. a copy of the floor of a pocket, whose walls
/// rise in front of it: its pieces on the target bound the material already and close nothing, so that the part on
/// neither side is closed. A piece of the target on the sheet lies behind it where both face the same way and in front
/// of it where they face each other.
///
/// # Cost
/// O(pairs · log pairs) for the pairs of counterparts of the imprinting.
fn changes_side_uncut(world: &World, stamped: &Stamped, of_face: &BTreeMap<FaceId, (usize, Class)>) -> bool {
    let is_behind = |class: Class| match class {
        Class::Inside | Class::On(Orientation::Same) => true,
        Class::Outside | Class::On(Orientation::Opposite) => false,
    };
    let classes = |edge: EdgeId| {
        let lanes = world.edge(edge).lanes();
        lanes
            .filter_map(|lane| of_face.get(&lane.face().id()))
            .map(|&(_, class)| class)
    };
    // Per edge of the target whose faces lie on both sides, whether a piece of the sheet runs into the material at it.
    let mut closed: BTreeMap<EdgeId, bool> = BTreeMap::new();
    for pair in &stamped.pairs {
        // The target is the participant with the smaller index.
        let [target, tool] = pair.edges;
        if classes(target).any(is_behind) && !classes(target).all(is_behind) {
            *closed.entry(target).or_insert(false) |= classes(tool).any(|class| class == Class::Inside);
        }
    }
    closed.values().any(|&closed| !closed)
}

/// The pieces of faces lying on each other, with their orientation: a piece of one face of a coincident pair whose
/// inner point lies inside a piece of the other face, within the tolerance of its surface.
///
/// The pieces of every face with a tree over their boxes, and of every piece its inner point, the largest tolerance
/// of its edges and the index over its lanes are found once, not once per pair: a plate whose face lies on the caps
/// of a thousand tools taken together has a thousand pairs with that face and a thousand pieces, and its piece with a
/// thousand holes is expensive to find a point in and to classify in without an index. A piece is tried against a
/// piece of the other face only if their boxes, the other's grown by its tolerance, meet (found in the tree), because
/// a point within the tolerance of the other's surface over its range lies in that box; the answers are those
/// without the test.
///
/// # Cost
/// O(pieces · log) to group them and build the trees; per pair and piece of the pair a query of a tree, and a
/// projection and a classification with the index per two pieces whose boxes meet; an inner point per piece that is
/// tried, an index per piece classified in.
///
/// # Errors
/// [`BooleanError::Unresolved`] with the face a piece was cut from that is narrower than the tolerances, so that it has
/// no inner point ([`FaceAlgorithmsFaceRef::inner_points`]).
fn coincident_pieces(
    world: &World,
    table: &Table,
    stamped: &Stamped,
) -> Result<BTreeMap<FaceId, Orientation>, BooleanError> {
    let mut on = BTreeMap::new();
    if table.coincident.is_empty() {
        return Ok(on);
    }
    let mut pieces: BTreeMap<FaceId, Vec<FaceId>> = BTreeMap::new();
    for (&piece, &root) in &stamped.root {
        pieces.entry(root).or_default().push(piece);
    }
    let mut trees: BTreeMap<FaceId, BoxTree> = BTreeMap::new();
    let mut boxes: BTreeMap<FaceId, Box3> = BTreeMap::new();
    let mut points: BTreeMap<FaceId, Vec3> = BTreeMap::new();
    let mut tolerances: BTreeMap<FaceId, f64> = BTreeMap::new();
    let mut indices: BTreeMap<FaceId, LaneIndex> = BTreeMap::new();
    for pair in &table.coincident {
        let both = [&pieces[&pair.faces[0]], &pieces[&pair.faces[1]]];
        for side in 0..2 {
            let mut reaches = Vec::with_capacity(both[1 - side].len());
            for &q in both[1 - side] {
                let other = world.face(q);
                let tol = *tolerances.entry(q).or_insert_with(|| other.largest_edge_tolerance());
                let reach = boxes.entry(q).or_insert_with(|| other.space_box()).expanded(tol);
                reaches.push((q, tol, reach));
            }
            let tree = trees
                .entry(pair.faces[side])
                .or_insert_with(|| BoxTree::new(both[side].iter().map(|&p| world.face(p).space_box()).collect()));
            let mut candidates: Vec<usize> = reaches.iter().flat_map(|(_, _, reach)| tree.query(reach)).collect();
            candidates.sort_unstable();
            candidates.dedup();
            for p in candidates.into_iter().map(|i| both[side][i]) {
                let x = match points.entry(p) {
                    Entry::Occupied(found) => *found.get(),
                    Entry::Vacant(place) => {
                        let face = world.face(p);
                        let uv = face.inner_points().next();
                        *place.insert(face.point(uv.ok_or(BooleanError::Unresolved(stamped.root[&p]))?))
                    }
                };
                let lies_on = reaches.iter().any(|&(q, tol, reach)| {
                    if !reach.contains(x) {
                        return false;
                    }
                    let other = world.face(q);
                    let index = indices.entry(q).or_insert_with(|| LaneIndex::new(other));
                    let (uv, distance) = other.surface().project(x, index.face_range());
                    // Within the tolerance of the face, the point lies on its surface. A distance is not negative.
                    let on_surface = match classify_value(distance, tol) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    };
                    on_surface && other.classify_with(uv, index) == Containment::Inside
                });
                if lies_on {
                    on.insert(p, pair.orientation);
                }
            }
        }
    }
    Ok(on)
}

/// The class of a region from its pieces lying on the other operand or from its seams, read at its slits as `at_slits`
/// says; empty if neither decides.
///
/// # Errors
/// Two seams or two pieces lying on the other operand that contradict each other: an undecided region against a solid,
/// a sheet that does not divide the target against a sheet. With [`AtSlits::BoundNothing`] also a region that holds a
/// slit and no seam that decides it, which lies on both sides of the tool there.
///
/// # Cost
/// Per lane of the region a lookup of its edge among the seams; per seam the test of a slit, O(1) where its two lanes
/// lie in two loops, and its reading ([`at_seam`]).
fn region_class(
    world: &World,
    region: &[FaceId],
    seams: &BTreeMap<EdgeId, Vec<Against>>,
    on: &BTreeMap<FaceId, Orientation>,
    at_slits: AtSlits,
) -> Result<Option<Class>, ()> {
    let on_faces: Vec<Orientation> = region.iter().filter_map(|f| on.get(f).copied()).collect();
    if let Some(&orientation) = on_faces.first() {
        if on_faces.len() != region.len() || on_faces.iter().any(|&o| o != orientation) {
            // Pieces on the other operand and others in one region, or on it with both orientations: the cuts that
            // should part them are missing.
            return Err(());
        }
        return Ok(Some(Class::On(orientation)));
    }
    let all_seams = || {
        region.iter().flat_map(|&f| world.face(f).lanes()).flat_map(|lane| {
            let others = seams.get(&lane.edge().id()).map_or(&[][..], |o| &o[..]);
            others.iter().map(move |against| (lane, against))
        })
    };
    let bounds_nothing = |lane: LaneRef<'_>| at_slits == AtSlits::BoundNothing && lane.edge().is_slit();
    let seams = || all_seams().filter(|&(lane, _)| !bounds_nothing(lane));
    // Where no seam decides, a slit that bounds nothing leaves the region on both sides of the tool.
    let undecided = || {
        if all_seams().any(|(lane, _)| bounds_nothing(lane)) {
            Err(())
        } else {
            Ok(None)
        }
    };
    // At most the first seam that decides and the first one against it are looked at twice: a region almost never
    // holds a seam that only touches.
    let mut classes = seams().filter_map(|(lane, c)| at_seam(world, lane, c));
    let Some(first) = classes.next() else {
        return undecided();
    };
    if classes.all(|class| class == first) {
        return Ok(Some(first));
    }
    let mut firm = seams()
        .filter(|&(lane, c)| !is_touch(world, lane, c))
        .filter_map(|(lane, c)| at_seam(world, lane, c));
    let Some(first) = firm.next() else {
        return undecided();
    };
    match firm.find(|&class| class != first) {
        Some(_) => Err(()),
        None => Ok(Some(first)),
    }
}

/// Whether the seam of `lane` against `against` says nothing about the piece: the direction into the
/// piece is so close to the tangent plane of a face at the seam that the curvatures alone decide on which side
/// the piece goes on. Within the tolerances a line can lie on a face that the surface of the piece touches only further
/// on. At the distance d = √(2 · tol / Δκ) from the point of touch, with Δκ the difference of the curvatures, the
/// surfaces part by the tolerance, at the angle Δκ · d = √(2 · Δκ · tol); at a smaller angle the seam can lie in that
/// zone, and the piece heads for the tangent point without reaching the face behind it. That is what a crescent between
/// a cylinder and a tangent circle does to a body ending just before the tangent point. The largest curvature of each
/// surface in any direction bounds Δκ. Asked only of a region whose seams contradict each other, so that a
/// contradiction of firm seams stays the bug it is (a wrong imprint).
fn is_touch(world: &World, lane: LaneRef<'_>, against: &Against) -> bool {
    let edge = lane.edge();
    let t = (edge.t0() + edge.t1()) / 2.0;
    let x = edge.curve().eval(t);
    let Some(inward) = lane.inward(t).normalized() else {
        return false;
    };
    let other = OtherSide::at(world, against, t, x);
    let largest_curvature = |face: FaceRef<'_>, uv: Vec2| {
        let forms = face.surface().derivatives(uv.x, uv.y, 2).fundamental_forms();
        forms.map_or(0.0, |f| {
            let (h, k) = (f.mean_curvature(), f.gaussian_curvature());
            h.abs()
                + sqrt(larger_exact(
                    h * h - k,
                    0.0,
                    "the discriminant of the principal curvatures, not negative but for rounding",
                ))
        })
    };
    let tol = edge.tolerance() + other.tolerance;
    let own = largest_curvature(lane.face(), lane.pcurve().eval(t));
    other.faces.iter().any(|&(face, uv)| {
        let open = second_order_angle(own + largest_curvature(face, uv), tol);
        classify_value(inward.dot(face.normal(uv)), open) == Comparison::Within
    })
}

/// What the other operand has at the middle of a seam.
struct OtherSide<'w> {
    /// The faces there, each with the point of the seam in its parameters: the face in whose interior the seam lies,
    /// or the faces of the lanes of the edge it lies on.
    faces: Vec<(FaceRef<'w>, Vec2)>,
    /// The tolerance of the edge it lies on; zero in the interior of a face, which has none of its own.
    tolerance: f64,
    /// The edge it lies on with the parameter of the point there; empty in the interior of a face.
    edge: Option<(EdgeRef<'w>, f64)>,
}

impl<'w> OtherSide<'w> {
    /// What lies at the point `x`, the parameter `t` of the seam, against `against`.
    fn at(world: &'w World, against: &Against, t: f64, x: Vec3) -> OtherSide<'w> {
        match against {
            &Against::Edge(other) => {
                let c = world.edge(other);
                let (s, _) = c.curve().project(x, c.t0(), c.t1());
                OtherSide {
                    faces: c.lanes().map(|l| (l.face(), l.pcurve().eval(s))).collect(),
                    tolerance: c.tolerance(),
                    edge: Some((c, s)),
                }
            }
            Against::Face { face, pcurve } => OtherSide {
                faces: vec![(world.face(*face), pcurve.eval(t))],
                tolerance: 0.0,
                edge: None,
            },
        }
    }
}

/// The class of the piece of `lane` at the middle of its seam against `against`: against the normal of a face in
/// whose interior the seam lies (the face it names, or both lanes of its edge in faces with the same normal there),
/// or into the wedge of material of an edge with two faces at an angle. Empty where the direction into the piece is
/// perpendicular to the normals by the rule for directions over the seam (the tolerances of both edges, at least the
/// angular resolution, over its length), and
/// at an edge whose two faces meet with opposite normals (a cusp).
///
/// The size over which that edge has a side ([`FaceAlgorithmsEdgeRef::convexity`]) is the length of the seam, the lever
/// of the directions here: a Boolean makes nothing at the edge that would have a size of its own. Without a side over
/// it the edge is no wedge but flat, and both normals must agree on the class.
fn at_seam(world: &World, lane: LaneRef<'_>, against_other: &Against) -> Option<Class> {
    let edge = lane.edge();
    let t = (edge.t0() + edge.t1()) / 2.0;
    let x = edge.curve().eval(t);
    let inward = lane.inward(t).normalized()?;
    let other = OtherSide::at(world, against_other, t, x);
    let normals: Vec<Vec3> = other.faces.iter().map(|&(face, uv)| face.normal(uv)).collect();
    // The sides of the inward direction against the normals, perpendicular by the rule for directions over the seam:
    // at a seam along which the surfaces touch, the contact curve of a fitted blend on its support among them, the
    // direction into the piece lies in the tangent plane of the other face to what the surfaces are tolerated.
    let size = edge.space_box().diagonal();
    let tol = larger_tolerance(edge.tolerance() + other.tolerance, ANGULAR_RESOLUTION * size);
    let dots: Vec<Comparison> = normals.iter().map(|n| inward.side_within(*n, size, tol)).collect();
    // Normals of unit length parallel within the angular resolution.
    let parallel = |a: Vec3, b: Vec3| match classify_value(a.cross(b).length(), ANGULAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let opposite = |a: Vec3, b: Vec3| {
        compare_exact(
            a.dot(b),
            0.0,
            "unit normals parallel within the angular resolution, whose dot product is ±1 to it",
        ) == Ordering::Less
    };
    // The side of the edge where the normals of its two faces differ; empty where the other operand has one normal there.
    let wedge = match (normals[..].len(), other.edge) {
        (1, _) => None,
        (2, Some(_)) if parallel(normals[0], normals[1]) && opposite(normals[0], normals[1]) => return None,
        (2, Some(_)) if parallel(normals[0], normals[1]) => None,
        (2, Some((c, s))) => Some(c.convexity(s, size)),
        _ => inconsistent(
            face_names(world, other.faces.iter().map(|(face, _)| face.id())),
            "an edge of a solid has one or two lanes".to_string(),
        ),
    };
    let (against, along) = (Comparison::Less, Comparison::Greater);
    let Some(convexity) = wedge else {
        return match dots[0] {
            Comparison::Less => Some(Class::Inside),
            Comparison::Greater => Some(Class::Outside),
            Comparison::Within => None,
        };
    };
    let (d1, d2) = (dots[0], dots[1]);
    match convexity {
        Convexity::Convex(_) if d1 == against && d2 == against => Some(Class::Inside),
        Convexity::Convex(_) if d1 == along || d2 == along => Some(Class::Outside),
        Convexity::Concave(_) if d1 == against || d2 == against => Some(Class::Inside),
        Convexity::Concave(_) if d1 == along && d2 == along => Some(Class::Outside),
        Convexity::Smooth if d1 == against && d2 == against => Some(Class::Inside),
        Convexity::Smooth if d1 == along && d2 == along => Some(Class::Outside),
        Convexity::Convex(_) | Convexity::Concave(_) | Convexity::Smooth => None,
    }
}

/// The bodies of the other operand with an index over their faces, built once for all regions of a side when the
/// first region needs them: most regions are decided at their seams, and the faces of the bodies are found in one
/// pass over the world, not one per body (a batch of a thousand tools).
///
/// # Cost
/// O(faces of the world · log) to find the faces, an index per body.
fn other_indices(world: &World, bodies: &[BodyId]) -> Vec<(BodyId, FaceIndex)> {
    bodies
        .iter()
        .zip(world.faces_of_bodies(bodies))
        .map(|(&b, faces)| (b, FaceIndex::of_faces(world, faces)))
        .collect()
}

/// The class of a region without a deciding seam: the point in body of the other operand at the first inner point of
/// its faces (by ID, per face in the order of [`FaceAlgorithmsFaceRef::inner_points`]) that does not lie on the
/// boundary of the other operand; against a sheet its side. A point on that boundary decides nothing, since the region
/// may only touch the other operand there (a sphere inside a cylinder of its diameter, along its equator), and the
/// next point of the face is asked.
///
/// # Cost
/// Per point asked a classification against every body of the other operand; one point where the first decides.
fn by_point(world: &World, region: &[FaceId], others: &[(BodyId, FaceIndex)]) -> ByPoint {
    let mut sideless = false;
    for &f in region {
        let face = world.face(f);
        for uv in face.inner_points() {
            let x = face.point(uv);
            let mut on_boundary = false;
            for (body, index) in others {
                let b = world.body(*body);
                let class = if b.kind() == BodyKind::Sheet {
                    b.side(x, Some(index))
                } else {
                    Some(b.classify(x, Some(index)))
                };
                match class {
                    Some(Containment3::Inside) => return ByPoint::Decided(Class::Inside),
                    Some(Containment3::OnFace(..)) => on_boundary = true,
                    Some(Containment3::Outside) => {}
                    None => sideless = true,
                }
            }
            if !on_boundary && !sideless {
                return ByPoint::Decided(Class::Outside);
            }
            if !on_boundary {
                // No side of a sheet at this point: no other point of the face has one either.
                break;
            }
        }
    }
    if sideless {
        ByPoint::Sideless
    } else {
        ByPoint::OnBoundary
    }
}

/// What [`by_point`] finds of a region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ByPoint {
    /// A point of it lies inside or outside the other operand, and with it the region.
    Decided(Class),
    /// No face of it has a side of the sheet at its inner point: it lies in the surface of the sheet beyond its rim,
    /// where the sheet divides nothing.
    Sideless,
    /// No point of it lies off the boundary of the other operand: the region runs within the tolerance of that boundary
    /// all over, although the two do not lie on each other as faces do.
    OnBoundary,
}
