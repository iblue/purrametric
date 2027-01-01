//! Cutting a face along a line of constant u or v of its surface ([`crate::OperationsWorld::cut_along_parameter`]).
//!
//! 1. **The line.** The place is a share of the range of the face ([`OrientedFaceRef::uv_box`]) in the parameter that is
//!    constant on the line. The curve is the parameter line of the surface there
//!    ([`pm_geometry::SurfaceEval::parameter_line`]), with the parameter of the surface, and its curve in the parameter
//!    plane the straight line there ([`ParameterAxis::line_at`]): the two are one curve, nothing is fitted.
//! 2. **Its range** is that of the face in the other parameter; where the face reaches over a whole period in it, one
//!    period, over which the line closes and has no start.
//! 3. **The stretches** inside the face, between the places where the line meets its boundary
//!    ([`FaceAlgorithmsFaceRef::cuts`]). What runs along an edge of the face is no cut.
//! 4. **Vertices** where the stretches end: on an edge of the face, which is split there, or its vertex; or inside the
//!    face where the line ends in a pole of the surface. Ends within their tolerances of each other are one vertex. A
//!    line that closes without meeting the boundary is a ring edge.
//! 5. **Imprint** of the new edges into the face ([`crate::OperationsWorld::imprint_face`]).
//!
//! | The line | The cut |
//! |---|---|
//! | crosses the face from edge to edge | an edge per stretch inside the face, across holes and notches none |
//! | closes on a periodic surface | a ring edge; an edge from the vertex to itself where it meets the boundary in one place |
//! | runs along the face, open, where the face goes around | one edge, the face stays one piece, cut open |
//! | runs into a pole inside the face | an edge that ends in a vertex at the pole; the face stays one piece |
//! | lies on edges of the face, wholly or in part | no edge along them |
//! | is a pole | [`ParameterCutError::AtPole`] |
//! | has no stretch inside the face | no edge; the world is unchanged |

use std::cmp::Ordering;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{CutPlace, FaceCut, RangeEnds};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{CurveEval, PCurve, ParameterAxis, SurfaceEval};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, clamp_exact, compare_exact, compare_parameters, larger_tolerance, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, VertexId, World};

use crate::imprint::{EdgeSplit, GroupError, GroupMember, ImprintEdge, PointGroups, imprint_face, split_edges};

/// The owner of the vertices of the face among the ends of the stretches: two of them in one group are a detail of the
/// face below the minimum size.
const FACE: usize = 0;

/// Why a face could not be cut along a parameter line. All are failures of the model, not bugs; the world is unchanged
/// by them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterCutError {
    /// The line contracts to a point: a pole of the surface.
    AtPole,
    /// The line could not be intersected with the boundary of the face.
    IntersectionFailed(IntersectionError),
    /// Two ends of the cut, or an end and a vertex of the face, lie so close that they are neither one point nor apart.
    Crowded(GroupError),
}

/// See [`crate::OperationsWorld::cut_along_parameter`].
pub(crate) fn cut_along_parameter(
    world: &mut World,
    face: FaceId,
    held: ParameterAxis,
    share: f64,
) -> Result<Vec<EdgeId>, ParameterCutError> {
    assert!(
        [(0.0, share), (share, 1.0)].iter().all(|&(a, b)| {
            compare_exact(a, b, "a share as given against its bounds, checked as the precondition") != Ordering::Greater
        }),
        "a share lies in [0, 1], got {share}"
    );
    // Steps 1 and 2.
    let f = world.face(face);
    let surface = f.surface();
    let region = f.uv_box();
    let along = held.other();
    let (lo, end) = (region.min.component(held.index()), region.max.component(held.index()));
    // The loops that wind around the surface may lie in several turns of it; the face covers one.
    let hi = held.of(surface.periods()).map_or(end, |period| {
        smaller_exact(
            lo + period,
            end,
            "the end of one turn and that of the range, of which the smaller ends the face; a tie is one end",
        )
    });
    let at = clamp_exact(
        lo + share * (hi - lo),
        lo,
        hi,
        "a place between the ends of a range, which rounding must not put beyond them",
    );
    let curve = surface.parameter_line(along, at).ok_or(ParameterCutError::AtPole)?;
    let pcurve = PCurve::Line2(along.line_at(at));
    let (t0, end) = (region.min.component(along.index()), region.max.component(along.index()));
    // The period of the line, where the face reaches over all of it.
    let period = along
        .of(surface.periods())
        .filter(|&period| match compare_parameters(end, t0 + period) {
            Comparison::Greater | Comparison::Within => curve.repeats_over(period),
            Comparison::Less => false,
        });
    let (t1, ends) = match period {
        Some(period) => (t0 + period, RangeEnds::NoPlace),
        None => (end, RangeEnds::Apart),
    };
    // Step 3.
    let cuts: Vec<FaceCut> = f
        .cuts(&curve, &pcurve, (t0, t1), ends, LINEAR_RESOLUTION)
        .map_err(ParameterCutError::IntersectionFailed)?
        .into_iter()
        .filter(|cut| cut.along.is_none())
        .collect();
    if let ([FaceCut { from, to, .. }], Some(_)) = (&cuts[..], period)
        && from.on.is_none()
        && to.on.is_none()
    {
        let ring = world.add_edge(curve, t0, t1, None, None, None, None);
        imprint_face(world, face, &[ImprintEdge { edge: ring, pcurve }]);
        return Ok(vec![ring]);
    }
    // Step 4: the ends, two per stretch.
    let places: Vec<(CutPlace, Option<EdgeId>)> = cuts
        .iter()
        .flat_map(|cut| [cut.from, cut.to])
        .map(|place| (place, place.on.map(|(lane, _)| f.lane_at(lane).edge().id())))
        .collect();
    let members: Vec<GroupMember> = places
        .iter()
        .map(|&(place, edge)| match (place.on, edge) {
            (Some((_, t)), Some(edge)) => {
                let edge = world.edge(edge);
                let vertex = edge.vertex_at(t);
                GroupMember {
                    position: edge.curve().eval(t),
                    // The vertex holds the ends of both edges: that of the line lies off the edge it meets.
                    tol: larger_tolerance(
                        vertex.map_or(edge.tolerance(), |v| world.vertex(v).tolerance()),
                        edge.curve().eval(t).dist(curve.eval(place.t)),
                    ),
                    vertex,
                    owner: vertex.map(|_| FACE),
                }
            }
            _ => GroupMember {
                position: curve.eval(place.t),
                tol: LINEAR_RESOLUTION,
                vertex: None,
                owner: None,
            },
        })
        .collect();
    let groups = PointGroups::new(&members, &[]).map_err(ParameterCutError::Crowded)?;
    let vertices: Vec<VertexId> = groups
        .groups
        .iter()
        .map(|group| match group.vertex {
            Some(vertex) => {
                world.vertex_mut(vertex).raise_tol(group.tol);
                vertex
            }
            None => world.add_vertex(group.position, Some(group.tol), None),
        })
        .collect();
    let vertex_of = |member: usize| vertices[groups.group_of[member]];
    let splits: Vec<EdgeSplit> = places
        .iter()
        .enumerate()
        .filter_map(|(member, &(place, edge))| {
            Some(EdgeSplit {
                edge: edge?,
                t: place.on?.1,
                vertex: vertex_of(member),
            })
        })
        .collect();
    split_edges(world, &splits);
    // Step 5.
    let edges: Vec<EdgeId> = cuts
        .iter()
        .enumerate()
        .map(|(i, cut)| {
            let (start, end) = (vertex_of(2 * i), vertex_of(2 * i + 1));
            world.add_edge(curve.clone(), cut.from.t, cut.to.t, Some(start), Some(end), None, None)
        })
        .collect();
    if !edges.is_empty() {
        let imprints: Vec<ImprintEdge> = edges
            .iter()
            .map(|&edge| ImprintEdge {
                edge,
                pcurve: pcurve.clone(),
            })
            .collect();
        imprint_face(world, face, &imprints);
    }
    Ok(edges)
}
