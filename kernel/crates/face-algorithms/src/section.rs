//! The cut of a face with a plane: the curves in which the surface of the face meets the plane, within the face.
//!
//! The intersection of the two surfaces is asked over the range of the face, split at the places where an edge of the
//! face pierces the plane (the events, as the Boolean gives them to the intersection of two faces), and each branch of
//! it is kept if it lies inside the face. A branch that runs along the boundary of the face at every place tried is an
//! edge of the face that lies in the plane: the edge answers, not the cut.

use std::collections::BTreeSet;

use pm_geometric_algorithms::{BranchEnds, Hints, IntersectionError, SearchRegion};
use pm_geometry::{CurveEval, Plane, Surface, SurfaceEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Placement, Range, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

use crate::face_face::{pair_tolerance, piece_class, settle_uncertain};
use crate::{FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef, FaceAlgorithmsWorld, FaceSection};

/// See [`crate::FaceAlgorithmsFaceRef::section`].
pub(crate) fn section(face: FaceRef<'_>, plane: &Plane) -> Result<Vec<FaceSection>, IntersectionError> {
    if face.lies_in_plane(plane).is_some() {
        return Ok(Vec::new());
    }
    let tol = pair_tolerance(face.largest_edge_tolerance(), LINEAR_RESOLUTION);
    let uv_a = face.uv_box();
    let space = face.surface().bounding_box(uv_a).expanded(tol);
    let frame = plane.frame();
    let (lo, hi) = space.extent_along(frame.z());
    if Range::new(lo, hi).holds(frame.origin().dot(frame.z())) != Placement::Within {
        return Ok(Vec::new());
    }
    let surface = Surface::Plane(*plane);
    let uv_b = Box2::from_points(space.corners().map(|p| frame.local(p).xy()));
    // The events: where an edge of the face pierces the plane or lies in it, at the ends of the sections.
    let mut through: Vec<Vec3> = Vec::new();
    let mut event = |p: Vec3| {
        if !through.iter().any(|q| q.coincides(p, tol)) {
            through.push(p);
        }
    };
    let edges: BTreeSet<_> = face.lanes().map(|lane| lane.edge().id()).collect();
    for id in edges {
        let edge = face.world().edge(id);
        let hits = edge.intersect_surface(&surface, edge.t0(), edge.t1(), uv_b, tol)?;
        for point in &hits.points {
            event(point.position);
        }
        for section in &hits.sections {
            event(edge.curve().eval(section.t0));
            event(edge.curve().eval(section.t1));
        }
    }
    let hints = Hints {
        through,
        ..Hints::default()
    };
    let region = SearchRegion { uv_a, uv_b, space };
    let x = face
        .world()
        .intersect_surfaces(face.surface(), &surface, &region, &hints, tol)?;
    let mut kept = vec![false; x.branches.len()];
    let mut sections = Vec::new();
    for (i, branch) in x.branches.iter().enumerate() {
        // Inside the face; outside it, or along its boundary, nothing of the cut.
        if let Some(Some([false])) = piece_class([(face, &branch.pcurve_a, false)], (branch.t0, branch.t1)) {
            kept[i] = true;
            sections.push(FaceSection {
                curve: branch.curve.clone(),
                pcurve: branch.pcurve_a.clone(),
                t0: branch.t0,
                t1: branch.t1,
                closed: matches!(branch.ends, BranchEnds::Closed),
                deviation: branch.deviation,
            });
        }
    }
    settle_uncertain(&x, [Some(face), None], tol, |i| kept[i])?;
    Ok(sections)
}
