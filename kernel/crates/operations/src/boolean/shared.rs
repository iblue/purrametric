//! The region two solids share and the places where they only touch, read from the boolean's classification of the
//! pair (phases 1 to 6 of the boolean) instead of assembling a body: what interference detection decides by.
//!
//! **Principle.** Two solids share volume exactly where a piece of the boundary of one lies inside the other or on it
//! with the same sense, as the boolean decides it ([`super::regions::Class::shares_volume`]): the region inside both
//! is bounded by those pieces, the pieces an intersection keeps (the row `Intersect` of the table of the assembly). A
//! place where the boundaries meet and no piece of that region lies is a contact. Its kind is the dimension of the
//! place:
//!
//! | Place where the boundaries meet | A contact where |
//! |---|---|
//! | pieces of each lying on the other with opposite sense | always: an area, which bounds no region (the materials lie on either side of it) |
//! | a cut edge and its counterpart, imprinted (a section of an edge on the other solid) | no face at either edge is a piece of the region: a curve |
//! | a tangential cut piece that is not imprinted (a mere touch along a curve) | no piece of the region carries its middle: a curve |
//! | a group of points of the arrangement, or a point where two surfaces touch | no piece of the region carries it: a point |
//!
//! A place on the boundary of the region bounds it and is no contact: the circle where a pin pressed into a hole
//! leaves it, or the line where a cylinder touches the wall of a box from inside. A gap or a penetration within the
//! sum of the tolerances is no case of its own: the arrangement takes the faces as lying on each other, so it is an
//! area, as the boolean decides it.

use std::collections::BTreeSet;

use pm_geometric_algorithms::Orientation;
use pm_geometry::{Curve, CurveEval};
use pm_numerics::{Box3, BoxTree, Vec3};
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, World};
use pm_trace::{Module, Span, Trace};

use crate::arrangement::NearFaces;
use crate::boolean::assemble::{carries, carrying_box, kept};
use crate::boolean::regions::Class;
use crate::boolean::{BoolOp, BooleanError, Classified, classified, solids_closed};

/// The region two solids share and where they touch outside it, in the world they were classified in
/// ([`crate::OperationsWorld::shared_region`]).
///
/// Invariant: `faces` and the faces of `contacts` are faces of the two solids after imprinting, each once, ascending;
/// no face of `contacts` is one of `faces`. Established by [`crate::OperationsWorld::shared_region`].
#[derive(Clone, Debug, PartialEq)]
pub struct SharedRegion {
    /// The faces that bound the region inside both solids, their normals out of it: the pieces of each solid inside
    /// the other and, once, the pieces of the first lying on the second with the same sense. Empty where the solids
    /// share no volume.
    pub faces: Vec<FaceId>,
    /// Where the solids touch and no piece of the region lies.
    pub contacts: Contacts,
}

/// The places where two solids touch outside the region they share ([`SharedRegion`]), by their dimension.
///
/// A curve along the rim of an area and a point at the end of a curve are places of their own: the kind of a contact
/// is the largest dimension among its places, so a lower one at a higher one changes nothing.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Contacts {
    /// The pieces of the first solid lying on the second with opposite sense, ascending: the areas where they touch.
    pub faces: Vec<FaceId>,
    /// The curves along which they touch.
    pub curves: Vec<ContactCurve>,
    /// The points where they touch.
    pub points: Vec<Vec3>,
}

/// A curve along which two solids touch: a piece of a curve over a range of its parameter.
///
/// Invariant: `t0` < `t1`, both in the domain of `curve`. Established by [`crate::OperationsWorld::shared_region`].
#[derive(Clone, Debug, PartialEq)]
pub struct ContactCurve {
    /// The curve.
    pub curve: Curve,
    /// The start of the piece.
    pub t0: f64,
    /// The end of the piece.
    pub t1: f64,
}

/// See [`crate::OperationsWorld::shared_region`]. Where the caller knows the pairs of a face of `a` and a face of `b` that
/// may meet, `near`, only those are asked against each other.
///
/// # Preconditions
/// As for [`crate::OperationsWorld::shared_region`]; every two faces of the solids that come within their tolerances of
/// each other are a pair of `near`.
pub(crate) fn shared_region(
    world: &mut World,
    a: BodyId,
    b: BodyId,
    near: Option<NearFaces>,
) -> Result<SharedRegion, BooleanError> {
    Trace::span(Span::SharedRegion, Module::Operations, || {
        assert!(
            a != b,
            "the region a solid shares is that with another solid, got {a:?} twice"
        );
        for body in [a, b] {
            assert!(
                world.body(body).kind() == BodyKind::Solid,
                "only solids share a region, {body:?} is a sheet"
            );
        }
        solids_closed(world, &[a, b], &world.faces_of_bodies(&[a, b]))?;
        let Classified {
            table,
            stamped,
            classes,
            ..
        } = classified(world, &[a], &[b], false, near)?;
        let world = &*world;
        let faces: Vec<FaceId> = classes
            .of_face
            .iter()
            .filter(|&(_, &(side, class))| kept(BoolOp::Intersect, side, class))
            .map(|(&face, _)| face)
            .collect();
        let areas: Vec<FaceId> = classes
            .of_face
            .iter()
            .filter(|&(_, &(side, class))| side == 0 && class == Class::On(Orientation::Opposite))
            .map(|(&face, _)| face)
            .collect();
        let region: BTreeSet<FaceId> = faces.iter().copied().collect();
        let tree = BoxTree::new(faces.iter().map(|&f| carrying_box(world.face(f))).collect());
        // A place on a piece of the region bounds the region.
        let on_region = |x: Vec3| {
            tree.query(&Box3::from_point(x))
                .into_iter()
                .any(|i| carries(world.face(faces[i]), x))
        };
        let bounds_region = |edge: EdgeId| world.edge(edge).lanes().any(|l| region.contains(&l.face().id()));
        let mut curves: Vec<ContactCurve> = stamped
            .pairs
            .iter()
            .filter(|pair| !pair.edges.iter().any(|&e| bounds_region(e)))
            .map(|pair| {
                let edge = world.edge(pair.edges[0]);
                ContactCurve {
                    curve: edge.curve().clone(),
                    t0: edge.t0(),
                    t1: edge.t1(),
                }
            })
            .collect();
        curves.extend(
            table
                .pieces
                .iter()
                .filter(|piece| !piece.imprinted && !on_region(piece.curve.eval((piece.t0 + piece.t1) / 2.0)))
                .map(|piece| ContactCurve {
                    curve: piece.curve.clone(),
                    t0: piece.t0,
                    t1: piece.t1,
                }),
        );
        let points: Vec<Vec3> = table
            .groups
            .groups
            .iter()
            .map(|group| group.position)
            .chain(table.touches.iter().map(|touch| touch.position))
            .filter(|&x| !on_region(x))
            .collect();
        Ok(SharedRegion {
            faces,
            contacts: Contacts {
                faces: areas,
                curves,
                points,
            },
        })
    })
}
