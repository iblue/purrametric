//! Phase 6 of the boolean: every piece of a face of an operand is inside, outside or on the other operand. Not every
//! piece on its own: the imprinted shells fall apart along the edges that have a counterpart (the seams) into regions,
//! and all pieces of a region have the same class.
//!
//! **Locally at the seams.** At a seam the class of an adjacent piece follows from the geometry there without a new
//! question: with `inward` of its lane, the direction into the piece, it is inside if `inward` points against the
//! normal of the face in whose interior the counterpart lies, or into the wedge of material of the counterpart edge (on
//! the material side of both tangent planes at a convex edge, of at least one at a concave edge). A dot product within
//! the angular resolution of zero decides nothing, and another seam of the region is used; two seams that contradict
//! each other are a bug.
//!
//! **Regions without a deciding seam** (a tool inside the target, a region that only touches the other operand) are
//! classified by the point in body at the inner point of their first face; a region of pieces lying on the other
//! operand is `On` with the orientation of the faces lying on each other.
//!
//! **Against a sheet** inside means behind it (see the module of the boolean): the seams decide the same way, a region
//! without one by the side of the sheet at its inner point. A region of the target that is inside at one seam and
//! outside at another reaches around the rim of the sheet: the sheet does not divide the target.

use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, Convexity, FaceIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{ANGULAR_RESOLUTION, DisjointSets, Vec3};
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
    /// Whether the tool shares volume with the target: a region of the tool inside, a region of the target inside
    /// the tool, or a region lying on the other with the same orientation. For two solids that is complete: sharing
    /// volume, a piece of the boundary of one lies in the other, or both boundaries coincide there.
    pub(crate) overlap: bool,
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
    let mut overlap = false;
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
        let mut regions: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
        for (i, &f) in faces.iter().enumerate() {
            regions.entry(sets.find(i)).or_default().push(f);
        }
        if ops.sheets[0] && side == 1 {
            // The faces of the solid tool of a sheet target all go; nothing decides about them.
            for region in regions.values() {
                for &f in region {
                    of_face.insert(f, (side, Class::Outside));
                }
            }
            continue;
        }
        let others = other_indices(world, ops, side);
        let sheet = ops.sheets[1 - side].then(|| ops.bodies[ops.bodies.len() - 1]);
        for region in regions.values() {
            let class = match region_class(world, region, &counterparts, &on) {
                Ok(Some(class)) => class,
                Ok(None) => by_point(world, region, &others),
                Err(contradiction) => match sheet {
                    Some(tool) => return Err(BooleanError::NotDividing(tool)),
                    None => inconsistent(face_names(world, region.iter().copied()), contradiction),
                },
            };
            overlap |= matches!(class, Class::Inside | Class::On(Orientation::Same));
            for &f in region {
                of_face.insert(f, (side, class));
            }
        }
    }
    Ok(Classes { of_face, overlap })
}

/// The pieces of faces lying on each other, with their orientation: a piece of one face of a coincident pair whose
/// inner point lies inside a piece of the other face, within the tolerance of its surface.
fn coincident_pieces(world: &World, table: &Table, stamped: &Stamped) -> BTreeMap<FaceId, Orientation> {
    let mut on = BTreeMap::new();
    for pair in &table.coincident {
        let pieces = |root: FaceId| -> Vec<FaceId> {
            stamped
                .root
                .iter()
                .filter(|&(_, r)| *r == root)
                .map(|(&f, _)| f)
                .collect()
        };
        let both = [pieces(pair.faces[0]), pieces(pair.faces[1])];
        for side in 0..2 {
            for &p in &both[side] {
                let face = world.face(p);
                let x = face.point(face.inner_point());
                let lies_on = both[1 - side].iter().any(|&q| {
                    let other = world.face(q);
                    let (uv, distance) = other.surface().project(x, other.uv_box());
                    distance <= other.largest_edge_tolerance() && other.classify(uv) == Containment::Inside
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
    let mut found: Option<Class> = None;
    for &f in region {
        for lane in world.face(f).lanes() {
            let Some(others) = counterparts.get(&lane.edge().id()) else {
                continue;
            };
            for &c in others {
                if let Some(class) = at_seam(world, lane, c) {
                    match found {
                        None => found = Some(class),
                        Some(known) if known != class => {
                            return Err(format!("a region is {known:?} at one seam and {class:?} at another"));
                        }
                        Some(_) => {}
                    }
                }
            }
        }
    }
    Ok(found)
}

/// The class of the piece of `lane` at the middle of its seam against the counterpart edge `other`: against the
/// normal of a face in whose interior the counterpart lies (both its lanes in faces with the same normal there), or
/// into the wedge of material of a counterpart with two faces at an angle. Empty within the angular resolution, and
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
    let dots: Vec<f64> = normals.iter().map(|n| inward.dot(*n)).collect();
    let eps = ANGULAR_RESOLUTION;
    let flat = match normals[..] {
        [_] => true,
        [a, b] if a.dot(b) < 0.0 && a.cross(b).length() <= ANGULAR_RESOLUTION => return None,
        [a, b] => a.cross(b).length() <= ANGULAR_RESOLUTION || matches!(c.convexity(s), Convexity::Smooth),
        _ => inconsistent(
            names_at(world, other),
            "an edge of a solid has one or two lanes".to_string(),
        ),
    };
    if flat {
        if dots[0] < -eps {
            Some(Class::Inside)
        } else if dots[0] > eps {
            Some(Class::Outside)
        } else {
            None
        }
    } else {
        let (d1, d2) = (dots[0], dots[1]);
        match c.convexity(s) {
            Convexity::Convex(_) if d1 < -eps && d2 < -eps => Some(Class::Inside),
            Convexity::Convex(_) if d1 > eps || d2 > eps => Some(Class::Outside),
            Convexity::Concave(_) if d1 < -eps || d2 < -eps => Some(Class::Inside),
            Convexity::Concave(_) if d1 > eps && d2 > eps => Some(Class::Outside),
            Convexity::Convex(_) | Convexity::Concave(_) | Convexity::Smooth => None,
        }
    }
}

/// The bodies of the other operand with an index over their faces, built once for all regions of a side.
fn other_indices(world: &World, ops: &Operands, side: usize) -> Vec<(pm_topology::BodyId, FaceIndex)> {
    let n = ops.bodies.len();
    let bodies: Vec<pm_topology::BodyId> = if side == 0 {
        vec![ops.bodies[n - 1]]
    } else {
        ops.bodies[..n - 1].to_vec()
    };
    bodies.into_iter().map(|b| (b, FaceIndex::new(world.body(b)))).collect()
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
