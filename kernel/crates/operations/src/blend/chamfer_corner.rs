//! The corner face of chamfers: three chamfers of one convexity at a vertex whose sharp edges they all are do not end
//! in the point of their mitre but in a flat triangle through the points where their contact curves meet pairwise on
//! the faces at the vertex. Its bands keep their surfaces; each loses the triangle of its mitre.
//!
//! Decision: the triangle, not the mitre. Parts from other systems show it at every such corner of 84 measured, with
//! the vertices (0, w, w), (w, 0, w), (w, w, 0) on a cube and no vertex at (w/2, w/2, w/2).
//!
//! Decision: the mitre first and its apex cut off afterwards, as an operation on the result. Every band already ends on
//! its neighbours, the contact curves already meet at the three points, and the triangle only replaces the two edges of
//! each band at the apex by one straight edge. The same holds for different offsets, which have no common centre, and
//! whose bands therefore end along no cross section. Rejected: a centre at the offset from three faces and the bands
//! ending at their cross sections through it, as the sphere of a round corner does: it exists only for equal offsets,
//! so that different offsets would need the bands to end along lines of no constant u anyway. Rejected: a Boolean with
//! a half space, the general way to a result the topology knows already.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, Frame, Line, PCurve, PCurveEval, Plane, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, floored_tolerance, larger_tolerance};
use pm_topology::{BlendKind, BodyId, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopSpec, VertexId, World};

use super::definition::Chain;
use super::trace::all_sharp_blended;
use super::{BlendCell, BlendError, BlendOptions, BlendUnsupported, CornerStyle};

/// The chains that make a corner face: three. Two meet in a mitre on the common face, and the third sharp edge there
/// stays. Four or more have no plane through the points where their contact curves meet, except by chance, and it is
/// not measured what a kernel builds there.
const CORNER_CHAINS: usize = 3;

/// A vertex where three chamfers end, all its sharp edges among them.
#[derive(Clone, Copy, Debug)]
pub(super) struct ChamferCorner {
    /// The vertex, which the sewing removes.
    vertex: VertexId,
    /// Its place, by which the corner finds the apex of the mitre that follows from it.
    point: Vec3,
    /// The chamfers fall off the material.
    convex: bool,
}

/// The corners of the chains of a round whose section has no ball.
///
/// # Errors
/// [`BlendUnsupported::Vertex`] where more than three such chains end at a vertex that is all theirs.
///
/// # Cost
/// O(edges of the chains · edges at their vertices).
pub(super) fn chamfer_corners(
    world: &World,
    chains: &[Chain],
    options: &BlendOptions,
) -> Result<Vec<ChamferCorner>, BlendError> {
    if options.corner == Some(CornerStyle::Mitre) {
        return Ok(Vec::new());
    }
    let chords = || chains.iter().filter(|c| !c.section.rolls_a_ball());
    let mut ends: BTreeMap<VertexId, Vec<&Chain>> = BTreeMap::new();
    for chain in chords() {
        for v in chain.end_vertices(world) {
            ends.entry(v).or_default().push(chain);
        }
    }
    let blended: Vec<EdgeId> = chords().flat_map(|c| c.edges.iter().copied()).collect();
    let mut corners = Vec::new();
    for (v, at) in ends {
        let convex = at[0].convex;
        if at.len() < CORNER_CHAINS || at.iter().any(|c| c.convex != convex) || !all_sharp_blended(world, v, &blended) {
            continue;
        }
        if at.len() > CORNER_CHAINS {
            return Err(BlendError::Unsupported(BlendUnsupported::Vertex(v)));
        }
        corners.push(ChamferCorner {
            vertex: v,
            point: world.vertex(v).point(),
            convex,
        });
    }
    Ok(corners)
}

/// What a band of a corner gives up: the run of its two lanes at the apex, from one point to another.
struct Band {
    face: FaceId,
    from: LaneId,
    to: LaneId,
    /// The vertices the run begins and ends at.
    ends: [VertexId; 2],
}

/// Cuts the apex off the mitre of every corner: per corner a flat triangle through the three other ends of the edges at
/// the apex. Adds the corner faces to `faces`, named by `name`.
///
/// # Errors
/// [`BlendUnsupported::Vertex`] where the mitre has no such apex (the bands ended otherwise, on a face beside them),
/// its three points do not span a plane or the apex lies in it, or a band that is no plane does not hold the straight
/// line between its two points: on a cone with different offsets it is no generator.
///
/// # Cost
/// O(vertices of the body) to find the apex and O(1) per corner beyond that.
pub(super) fn cut_corners(
    world: &mut World,
    body: BodyId,
    corners: &[ChamferCorner],
    faces: &mut Vec<FaceId>,
    name: &mut impl FnMut(&World, BlendCell) -> Name,
) -> Result<(), BlendError> {
    for corner in corners {
        let refused = BlendError::Unsupported(BlendUnsupported::Vertex(corner.vertex));
        let apex = apex_of(world, body, corner, faces).ok_or_else(|| refused.clone())?;
        let bands = bands_at(world, apex).ok_or_else(|| refused.clone())?;
        let name = name(world, BlendCell::Corner(corner.vertex));
        let face = cut_apex(world, apex, &bands, corner.convex, name).ok_or_else(|| refused.clone())?;
        faces.push(face);
    }
    Ok(())
}

/// The apex of the mitre of `corner`: of the vertices with three edges whose faces are all among `faces`, the nearest.
fn apex_of(world: &World, body: BodyId, corner: &ChamferCorner, faces: &[FaceId]) -> Option<VertexId> {
    world
        .body(body)
        .vertices()
        .filter(|v| v.edges().count() == CORNER_CHAINS && v.edges().all(|e| e.faces().all(|f| faces.contains(&f.id()))))
        .min_by(|a, b| {
            compare_exact(
                a.point().dist(corner.point),
                b.point().dist(corner.point),
                "distances of the candidates from the corner, the nearest of which is its apex; a tie keeps the first",
            )
        })
        .map(|v| v.id())
}

/// The bands at `apex`: per face at it the run of two lanes through it. Empty where the faces are not three, each with
/// one such run.
fn bands_at(world: &World, apex: VertexId) -> Option<Vec<Band>> {
    let vertex = world.vertex(apex);
    let mut at: BTreeMap<FaceId, (Option<LaneId>, Option<LaneId>)> = BTreeMap::new();
    for edge in vertex.edges() {
        for lane in edge.lanes() {
            let (start, end) = match lane.direction() {
                Direction::Along => (edge.start(), edge.end()),
                Direction::Against => (edge.end(), edge.start()),
            };
            let entry = at.entry(lane.face().id()).or_default();
            if end.is_some_and(|v| v.id() == apex) {
                entry.0 = Some(lane.id());
            }
            if start.is_some_and(|v| v.id() == apex) {
                entry.1 = Some(lane.id());
            }
        }
    }
    if at.len() != CORNER_CHAINS {
        return None;
    }
    let other_end = |lane: LaneId| {
        let edge = world.lane(lane).edge();
        edge.vertices().map(|v| v.id()).find(|&v| v != apex)
    };
    at.into_iter()
        .map(|(face, run)| {
            let (from, to) = (run.0?, run.1?);
            let ends = [other_end(from)?, other_end(to)?];
            (world.lane(from).next().id() == to && ends[0] != ends[1]).then_some(Band { face, from, to, ends })
        })
        .collect()
}

/// The straight line `curve` of the given length on the surface of its band, with its deviation; empty where the
/// surface does not hold it within the linear resolution. On a plane the bound of a line, the larger of its heights at
/// the ends of its range, is the exact largest distance of its points: empty there means that the line leaves the
/// plane, not that no proof was found.
fn straight_on(surface: &Surface, curve: &Curve, length: f64) -> Option<(PCurve, f64)> {
    let (pcurve, fit) = match surface {
        Surface::Plane(plane) => curve.in_plane(plane, 0.0, length)?,
        _ => curve.pcurve_on(surface, 0.0, length, false).ok()?,
    };
    let deviation = curve.deviation_on_surface(surface, &pcurve, 0.0, length);
    match classify(deviation, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => Some((pcurve, larger_tolerance(fit, deviation))),
        Comparison::Greater => None,
    }
}

/// Replaces the apex by the triangle. Empty, with the world unchanged, where the corner has no such face.
fn cut_apex(world: &mut World, apex: VertexId, bands: &[Band], convex: bool, name: Name) -> Option<FaceId> {
    let mut ends: Vec<VertexId> = bands.iter().flat_map(|b| b.ends).collect();
    ends.sort_unstable();
    ends.dedup();
    let points: [VertexId; CORNER_CHAINS] = ends.try_into().ok()?;
    let [p0, p1, p2] = points.map(|v| world.vertex(v).point());
    let size = p0.dist(p1) + p1.dist(p2) + p2.dist(p0);
    let cross = (p1 - p0).cross(p2 - p0);
    if classify(cross.length(), LINEAR_RESOLUTION * size) != Comparison::Greater {
        return None;
    }
    let normal = cross.normalized()?;
    // The material lies below a convex corner, whose triangle faces the apex it cuts off, and above a concave one.
    let towards_apex = classify((world.vertex(apex).point() - p0).dot(normal), LINEAR_RESOLUTION);
    let facing = match (towards_apex, convex) {
        (Comparison::Within, _) => return None,
        (Comparison::Greater, true) | (Comparison::Less, false) => Facing::Outward,
        (Comparison::Less, true) | (Comparison::Greater, false) => Facing::Inward,
    };
    let plane = Plane::new(Frame::new(p0, normal, p1 - p0)?);
    // The straight curves first, all of them on their surfaces: nothing of the world changes unless the face closes.
    let mut planned = Vec::with_capacity(bands.len());
    for band in bands {
        let [start, end] = band.ends.map(|v| world.vertex(v));
        let length = start.point().dist(end.point());
        let direction = (end.point() - start.point()).normalized()?;
        let curve = Curve::Line(Line::new(start.point(), direction));
        let surface = world.face(band.face).surface().clone();
        let (on_band, deviation) = straight_on(&surface, &curve, length)?;
        // On the sheet of the lane it follows in its loop: a cone has its seam somewhere.
        let begin = on_band.eval(0.0);
        let on_band = on_band.shifted(surface.unrolled(begin, world.lane(band.from).start_uv()) - begin);
        let (on_corner, shift) = curve.in_plane(&plane, 0.0, length)?;
        let tol = floored_tolerance(larger_tolerance(
            larger_tolerance(deviation, shift),
            larger_tolerance(start.tolerance(), end.tolerance()),
        ));
        planned.push((curve, length, tol, on_band, on_corner));
    }
    let shell = world.face(bands[0].face).shell().id();
    let mut lanes = Vec::with_capacity(bands.len());
    for (band, (curve, length, tol, on_band, on_corner)) in bands.iter().zip(planned) {
        let edge = world.add_edge(
            curve,
            0.0,
            length,
            Some(band.ends[0]),
            Some(band.ends[1]),
            Some(tol),
            None,
        );
        world.reroute_loop(
            band.face,
            band.from,
            band.to,
            vec![LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve: on_band,
            }],
        );
        lanes.push((band.ends, edge, on_corner));
    }
    // The edges at the apex went with their last lanes, and the apex with them. Each edge runs the other way in the
    // triangle than in its band, end to end.
    let first = lanes.remove(0);
    let mut at = first.0[0];
    let mut path = vec![LaneSpec {
        edge: first.1,
        direction: Direction::Against,
        pcurve: first.2,
    }];
    while let Some(k) = lanes.iter().position(|l| l.0[1] == at) {
        let next = lanes.remove(k);
        at = next.0[0];
        path.push(LaneSpec {
            edge: next.1,
            direction: Direction::Against,
            pcurve: next.2,
        });
    }
    let surface = Surface::Plane(plane);
    Some(world.add_face(
        shell,
        surface,
        facing,
        name,
        Some(BlendKind::Corner),
        vec![LoopSpec { lanes: path }],
    ))
}
