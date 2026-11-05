//! Phase 6 of the boolean: every piece of a face of an operand is inside, outside or on the other operand. Not every
//! piece on its own: the imprinted shells fall apart along the edges that have a counterpart (the seams) into regions,
//! and all pieces of a region have the same class.
//!
//! **Locally at the seams.** At a seam the class of an adjacent piece follows from the geometry there without a new
//! question: with `inward` of its lane, the direction into the piece, it is inside if `inward` points against the
//! normal of the face in whose interior the counterpart lies, or into the wedge of material of the counterpart edge (on
//! the material side of both tangent planes at a convex edge, of at least one at a concave edge). A dot product
//! perpendicular by the rule for directions over the seam decides nothing, and another seam of the region is used; two
//! seams that contradict each other are a bug, unless one of them says nothing to the second order ([`is_touch`]).
//!
//! **Regions without a deciding seam** (a tool inside the target, a region that only touches the other operand) are
//! classified by the point in body at the inner point of their first face; a region of pieces lying on the other
//! operand is `On` with the orientation of the faces lying on each other.
//!
//! **Against a sheet** inside means behind it (see the module of the boolean): the seams decide the same way, a region
//! without one by the side of the sheet at its inner point. A region of the target that is inside at one seam and
//! outside at another reaches around the rim of the sheet: the sheet does not divide the target.

use std::cell::OnceCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, Convexity, FaceIndex, LaneIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, BoxTree, Comparison, DisjointSets, Vec3, classify as classify_value, compare_exact,
    larger_exact, larger_tolerance, second_order_angle, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, EdgeId, FaceId, LaneRef, World};

use crate::boolean::stamp::Stamped;
use crate::boolean::table::Table;
use crate::boolean::{BooleanError, Operands, face_names, inconsistent, names_at};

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
/// [`BooleanError::NotDividing`] if a region of the target lies on both sides of a sheet tool.
pub(crate) fn classify(
    world: &World,
    ops: &Operands,
    table: &Table,
    stamped: &Stamped,
) -> Result<Classes, BooleanError> {
    let mut counterparts: BTreeMap<EdgeId, Vec<EdgeId>> = BTreeMap::new();
    for p in &stamped.pairs {
        counterparts.entry(p.edges[0]).or_default().push(p.edges[1]);
        counterparts.entry(p.edges[1]).or_default().push(p.edges[0]);
    }
    let on = coincident_pieces(world, table, stamped);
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
                if counterparts.contains_key(&e) || stamped.lonely.contains(&e) {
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
        if ops.sheets[0] && side == 1 {
            // The faces of the solid tool of a sheet target all go; nothing decides about them.
            for region in regions.iter() {
                for &f in region {
                    of_face.insert(f, (side, Class::Outside));
                }
            }
            continue;
        }
        let others = OnceCell::new();
        let sheet = ops.sheets[1 - side].then(|| ops.tools()[0]);
        for region in regions.iter() {
            let class = match region_class(world, region, &counterparts, &on) {
                Ok(Some(class)) => class,
                Ok(None) => by_point(world, region, others.get_or_init(|| other_indices(world, ops, side))),
                Err(contradiction) => match sheet {
                    Some(tool) => return Err(BooleanError::NotDividing(tool)),
                    None => inconsistent(face_names(world, region.iter().copied()), contradiction),
                },
            };
            for &f in region {
                of_face.insert(f, (side, class));
            }
        }
    }
    Ok(Classes { of_face })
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
fn coincident_pieces(world: &World, table: &Table, stamped: &Stamped) -> BTreeMap<FaceId, Orientation> {
    let mut on = BTreeMap::new();
    if table.coincident.is_empty() {
        return on;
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
                let lies_on = reaches.iter().any(|&(q, tol, reach)| {
                    let x = *points.entry(p).or_insert_with(|| {
                        let face = world.face(p);
                        face.point(face.inner_point())
                    });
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
    on
}

/// The class of a region from its pieces lying on the other operand or from its seams; empty if neither decides.
///
/// # Errors
/// The description of two seams that contradict each other: a bug against a solid, a sheet that does not divide the
/// target against a sheet.
fn region_class(
    world: &World,
    region: &[FaceId],
    counterparts: &BTreeMap<EdgeId, Vec<EdgeId>>,
    on: &BTreeMap<FaceId, Orientation>,
) -> Result<Option<Class>, String> {
    let on_faces: Vec<Orientation> = region.iter().filter_map(|f| on.get(f).copied()).collect();
    if let Some(&orientation) = on_faces.first() {
        if on_faces.len() != region.len() || on_faces.iter().any(|&o| o != orientation) {
            inconsistent(
                face_names(world, region.iter().copied()),
                "a region mixes pieces lying on the other operand with others".to_string(),
            );
        }
        return Ok(Some(Class::On(orientation)));
    }
    let seams = || {
        region.iter().flat_map(|&f| world.face(f).lanes()).flat_map(|lane| {
            let others = counterparts.get(&lane.edge().id()).map_or(&[][..], |o| &o[..]);
            others.iter().map(move |&c| (lane, c))
        })
    };
    // At most the first seam that decides and the first one against it are looked at twice: a region almost never
    // holds a seam that only touches.
    let mut classes = seams().filter_map(|(lane, c)| at_seam(world, lane, c));
    let Some(first) = classes.next() else {
        return Ok(None);
    };
    if classes.all(|class| class == first) {
        return Ok(Some(first));
    }
    let mut firm = seams()
        .filter(|&(lane, c)| !is_touch(world, lane, c))
        .filter_map(|(lane, c)| at_seam(world, lane, c));
    let Some(first) = firm.next() else {
        return Ok(None);
    };
    match firm.find(|&class| class != first) {
        Some(class) => Err(format!("a region is {first:?} at one seam and {class:?} at another")),
        None => Ok(Some(first)),
    }
}

/// Whether the seam of `lane` against the counterpart `other` says nothing about the piece: the direction into the
/// piece is so close to the tangent plane of a face at the counterpart that the curvatures alone decide on which side
/// the piece goes on. Within the tolerances a line can lie on a face that the surface of the piece touches only further
/// on. At the distance d = √(2 · tol / Δκ) from the point of touch, with Δκ the difference of the curvatures, the
/// surfaces part by the tolerance, at the angle Δκ · d = √(2 · Δκ · tol); at a smaller angle the seam can lie in that
/// zone, and the piece heads for the tangent point without reaching the face behind it. That is what a crescent between
/// a cylinder and a tangent circle does to a body ending just before the tangent point. The largest curvature of each
/// surface in any direction bounds Δκ.
///
/// Decision: asked only of a region whose seams contradict each other, so that a seam pays for the second order only
/// where the first has failed, and a contradiction of firm seams stays the bug it is (a wrong imprint). Rejected:
/// taking every contradiction to the point in body, which would hide that bug; asking the second order at every seam.
fn is_touch(world: &World, lane: LaneRef<'_>, other: EdgeId) -> bool {
    let edge = lane.edge();
    let t = (edge.t0() + edge.t1()) / 2.0;
    let x = edge.curve().eval(t);
    let Some(inward) = lane.inward(t).normalized() else {
        return false;
    };
    let c = world.edge(other);
    let (s, _) = c.curve().project(x, c.t0(), c.t1());
    let largest_curvature = |l: LaneRef<'_>, at: f64| {
        let uv = l.pcurve().eval(at);
        let forms = l.face().surface().derivatives(uv.x, uv.y, 2).fundamental_forms();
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
    let tol = edge.tolerance() + c.tolerance();
    let own = largest_curvature(lane, t);
    c.lanes().any(|l| {
        let open = second_order_angle(own + largest_curvature(l, s), tol);
        let n = l.face().normal(l.pcurve().eval(s));
        classify_value(inward.dot(n), open) == Comparison::Within
    })
}

/// The class of the piece of `lane` at the middle of its seam against the counterpart edge `other`: against the
/// normal of a face in whose interior the counterpart lies (both its lanes in faces with the same normal there), or
/// into the wedge of material of a counterpart with two faces at an angle. Empty where the direction into the piece is
/// perpendicular to the normals by the rule for directions over the seam (the tolerances of both edges, at least the
/// angular resolution, over its length), and
/// at a counterpart whose two faces meet with opposite normals (a cusp).
///
/// Decision: a cusp decides nothing, as a dot product within the angular resolution of zero. Its wedge of material
/// has the angle 0 (a knife edge, e.g. a plane tangent to a cylinder, the material between them) or 2π (a crack),
/// which the tangent planes do not tell apart: they coincide. Taken as a face with one normal, the cusp gave the
/// class by whichever of its lanes came first, Outside from the cylinder and Inside from the plane, and a region of
/// a half ring met a block tangent to its end that way at one seam, Outside at the others. Rejected: telling knife
/// and crack apart by the curvatures of both faces across the edge, a second order the boolean asks nowhere else.
fn at_seam(world: &World, lane: LaneRef<'_>, other: EdgeId) -> Option<Class> {
    let edge = lane.edge();
    let t = (edge.t0() + edge.t1()) / 2.0;
    let x = edge.curve().eval(t);
    let inward = lane.inward(t).normalized()?;
    let c = world.edge(other);
    let (s, _) = c.curve().project(x, c.t0(), c.t1());
    let normals: Vec<Vec3> = c.lanes().map(|l| l.face().normal(l.pcurve().eval(s))).collect();
    // The sides of the inward direction against the normals, perpendicular by the rule for directions over the seam:
    // at a seam along which the surfaces touch, the contact curve of a fitted blend on its support among them, the
    // direction into the piece lies in the tangent plane of the other face to what the surfaces are tolerated.
    let size = edge.space_box().diagonal();
    let tol = larger_tolerance(edge.tolerance() + c.tolerance(), ANGULAR_RESOLUTION * size);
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
    let flat = match normals[..] {
        [_] => true,
        [a, b] if parallel(a, b) && opposite(a, b) => return None,
        [a, b] => parallel(a, b) || matches!(c.convexity(s), Convexity::Smooth),
        _ => inconsistent(
            names_at(world, other),
            "an edge of a solid has one or two lanes".to_string(),
        ),
    };
    let (against, along) = (Comparison::Less, Comparison::Greater);
    if flat {
        match dots[0] {
            Comparison::Less => Some(Class::Inside),
            Comparison::Greater => Some(Class::Outside),
            Comparison::Within => None,
        }
    } else {
        let (d1, d2) = (dots[0], dots[1]);
        match c.convexity(s) {
            Convexity::Convex(_) if d1 == against && d2 == against => Some(Class::Inside),
            Convexity::Convex(_) if d1 == along || d2 == along => Some(Class::Outside),
            Convexity::Concave(_) if d1 == against || d2 == against => Some(Class::Inside),
            Convexity::Concave(_) if d1 == along && d2 == along => Some(Class::Outside),
            Convexity::Convex(_) | Convexity::Concave(_) | Convexity::Smooth => None,
        }
    }
}

/// The bodies of the other operand with an index over their faces, built once for all regions of a side when the
/// first region needs them: most regions are decided at their seams, and the faces of the bodies are found in one
/// pass over the world, not one per body (a batch of a thousand tools).
///
/// # Cost
/// O(faces of the world · log) to find the faces, an index per body.
fn other_indices(world: &World, ops: &Operands, side: usize) -> Vec<(pm_topology::BodyId, FaceIndex)> {
    let bodies = if side == 0 { ops.tools() } else { ops.targets() };
    bodies
        .iter()
        .zip(world.faces_of_bodies(bodies))
        .map(|(&b, faces)| (b, FaceIndex::of_faces(world, faces)))
        .collect()
}

/// The class of a region without a deciding seam: the point in body of the other operand at the inner point of its
/// first face (by ID) for which it is not on the boundary; against a sheet its side.
fn by_point(world: &World, region: &[FaceId], others: &[(pm_topology::BodyId, FaceIndex)]) -> Class {
    for &f in region {
        let face = world.face(f);
        let x = face.point(face.inner_point());
        let mut on_boundary = false;
        for (body, index) in others {
            let b = world.body(*body);
            let class = if b.kind() == BodyKind::Sheet {
                b.side(x, Some(index))
            } else {
                b.classify(x, Some(index))
            };
            match class {
                Containment3::Inside => return Class::Inside,
                Containment3::OnFace(..) => on_boundary = true,
                Containment3::Outside => {}
            }
        }
        if !on_boundary {
            return Class::Outside;
        }
    }
    inconsistent(
        face_names(world, region.iter().copied()),
        "every face of a region lies on the boundary of the other operand".to_string(),
    )
}
