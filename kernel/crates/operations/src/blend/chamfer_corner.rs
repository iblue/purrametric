//! The corner face of chamfers: three chamfers that end at a vertex whose sharp edges they all are, of one convexity
//! or of both, do not end in their mitres but in a flat triangle through the points where their contact curves meet
//! pairwise on the three faces at the vertex. Its bands keep their surfaces.
//!
//! The mitres are built first, by every round of the blend, and the corner is closed afterwards, as an operation on
//! the result, by the same steps at every corner: every contact curve runs on its face up to its meeting point with
//! the other contact curve there, every band ends at the straight edge between the meeting points on its two faces,
//! and the triangle closes the corner. Where the chamfers have one convexity, the contact curves already meet and the
//! triangle cuts off the apex of the mitres. Where they have both, the band of the round that went first runs through
//! to the third face between the two bands of the other round, whose contact curves on that face stop at it short of
//! their meeting point and run on to it; the bands of that round grow up to the triangle, and the third face gives up
//! the corner between its contact curves and the band of the first round. The same holds for different offsets,
//! which have no common centre.
//!
//! Where another face of the body stands in what the triangle takes away or fills, e.g. because the contact curves
//! leave the third face over its edge before they meet, the corner is closed by the boolean with that solid
//! ([`solid`]).

mod solid;

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, Line, PCurve, PCurveEval, Plane, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, floored_tolerance, larger_tolerance,
    largest_exact,
};
use pm_topology::{
    BlendKind, BlendSide, BodyId, Direction, EdgeId, FaceId, Facing, LaneId, LaneRef, LaneSpec, LoopReroute, LoopSpec,
    ShellId, VertexId, World,
};

use super::trace::all_sharp_blended;
use super::{BlendCell, BlendError, BlendUnsupported, CornerStyle, Round};
use crate::convex::Corner;
use solid::Pyramid;

/// The chains that make a corner face: three, one between each two of the three faces at the vertex. Four or more
/// have no plane through the points where their contact curves meet, except by chance, and it is not measured what a
/// kernel builds there.
const CORNER_CHAINS: usize = 3;

/// The faces around a corner once its mitres are built: per face at the vertex, that face and the band between it and
/// the next one, in this order. Each two neighbours meet in a contact curve.
const RING: usize = 2 * CORNER_CHAINS;

/// A vertex where three chamfers end, all its sharp edges among them, with the three faces there.
///
/// Invariant: `faces` are the three distinct faces at `vertex`, each two of them meeting in one of the three edges the
/// chamfers cut. Established by [`chamfer_corners`].
#[derive(Clone, Copy, Debug)]
pub(super) struct ChamferCorner {
    /// The vertex, which the rounds remove.
    vertex: VertexId,
    /// Its place, by which the corner finds the contact curves nearest to it.
    point: Vec3,
    /// The faces at the vertex, which the rounds cut back; a round that splits one keeps its ID for the first piece.
    faces: [FaceId; CORNER_CHAINS],
}

/// The corners of the chains of `rounds` whose section is a chord: the vertices where three of them that one call
/// builds end and every sharp edge is one of them, where the options of that call ask for no mitre. Chamfers of
/// different calls end at each other in what the later one finds, as they did when they were first built.
///
/// # Errors
/// [`BlendUnsupported::Vertex`] where more than three such chains end at a vertex that is all theirs, or three end at
/// one with other than three faces.
///
/// # Cost
/// O(edges of the chains · edges at their vertices) per call.
pub(super) fn chamfer_corners(world: &World, rounds: &[Round]) -> Result<Vec<ChamferCorner>, BlendError> {
    let mut corners = Vec::new();
    for call in rounds.chunk_by(|a, b| a.options.call == b.options.call) {
        if call[0].options.corner == Some(CornerStyle::Mitre) {
            continue;
        }
        let chords = || call.iter().flat_map(|r| &r.chains).filter(|c| c.section.is_chord());
        let mut ends: BTreeMap<VertexId, usize> = BTreeMap::new();
        for chain in chords() {
            for v in chain.end_vertices(world) {
                *ends.entry(v).or_default() += 1;
            }
        }
        let blended: Vec<EdgeId> = chords().flat_map(|c| c.edges.iter().copied()).collect();
        let size = largest_exact(
            chords().map(|chain| chain.radius),
            0.0,
            "the levers of the chamfers of one call, the largest of which counts",
        );
        for (v, count) in ends {
            if count < CORNER_CHAINS || !all_sharp_blended(world, v, &blended, size) {
                continue;
            }
            let refused = BlendError::Unsupported(BlendUnsupported::Vertex(v));
            if count > CORNER_CHAINS {
                return Err(refused);
            }
            let mut faces: Vec<FaceId> = world.vertex(v).faces().map(|f| f.id()).collect();
            faces.sort_unstable();
            faces.dedup();
            let faces: [FaceId; CORNER_CHAINS] = faces.try_into().map_err(|_| refused)?;
            corners.push(ChamferCorner {
                vertex: v,
                point: world.vertex(v).point(),
                faces,
            });
        }
    }
    Ok(corners)
}

/// Closes every corner with its triangle once all rounds of the blend are built, and returns the new faces of the
/// blend: the triangles, named by `name`, and the pieces of the bands a triangle divides. `pieces` holds, per round,
/// the pieces its imprint split the faces of the body into (the first with the ID of the face, the strips gone), by
/// which a corner follows its faces through the rounds, and the faces of the blend, among which it finds the bands.
///
/// # Errors
/// [`BlendUnsupported::Vertex`] where the corner does not have the shape of the mitres: the faces at the vertex or the
/// band between two of them are not found with their contact curves next to the corner; a contact curve that has to
/// run on to its meeting point is not straight or does not meet the other one; the three meeting points do not span a
/// plane; a band does not hold the straight edge between its two meeting points: on a cone with different offsets
/// it is no generator; or another face stands in the corner and the boolean with its solid gives no body
/// ([`Pyramid::close`]). The world is a working copy then, in no meaningful state.
///
/// # Cost
/// Per corner O(faces of the blend · edges of a face) to find its bands and O(edges of the six faces) beyond that;
/// where a band runs through to the third face the boxes of the faces of the body, and one boolean where another face
/// stands in the corner.
pub(super) fn cut_corners(
    world: &mut World,
    body: BodyId,
    corners: &[ChamferCorner],
    (pieces, blend_faces): (&[BTreeMap<FaceId, Vec<FaceId>>], &[FaceId]),
    name: &mut impl FnMut(&World, BlendCell) -> Name,
) -> Result<Vec<FaceId>, BlendError> {
    let mut pieces = pieces.to_vec();
    let mut faces = blend_faces.to_vec();
    for corner in corners {
        let refused = BlendError::Unsupported(BlendUnsupported::Vertex(corner.vertex));
        let plan = Plan::of(world, body, corner, &pieces, &faces).ok_or_else(|| refused.clone())?;
        let name = name(world, BlendCell::Corner(corner.vertex));
        let shared = |pyramid: &&Pyramid| !pyramid.stands_alone(world, body, &plan.ring);
        let Some(pyramid) = plan.pyramid.as_ref().filter(shared) else {
            faces.push(plan.build(world, name));
            continue;
        };
        let closed = pyramid.close(world, body, &plan.plane, &name).ok_or(refused)?;
        faces.extend(closed.faces);
        pieces.push(closed.pieces);
    }
    Ok(faces.split_off(blend_faces.len()))
}

/// Where a band meets one of its supports next to the corner, along its contact curve: the edge and its vertex at the
/// corner.
#[derive(Clone, Copy, Debug)]
struct Contact {
    edge: EdgeId,
    at_corner: VertexId,
}

/// The run of a face of the ring at the corner: the lane of the contact curve that arrives there, the lanes beyond it
/// to the lane of the other contact curve that leaves, and that lane.
#[derive(Clone, Debug)]
struct Run {
    face: FaceId,
    arrives: LaneId,
    between: Vec<LaneId>,
    leaves: LaneId,
}

/// A straight edge still to be added: the line over a range, its ends, its tolerance, and its curves on the faces of
/// the ring it joins, with the side of the blend where it is the contact curve of a band, and on the triangle.
#[derive(Clone, Debug)]
struct Planned {
    line: Line,
    range: (f64, f64),
    ends: [Place; 2],
    tol: f64,
    on_faces: Vec<(FaceId, PCurve, Option<BlendSide>)>,
    on_corner: Option<PCurve>,
}

/// An end of a planned edge: a vertex of the world, or the meeting point on a face at the vertex, by its index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    Vertex(VertexId),
    Meeting(usize),
}

/// The meeting point of the contact curves on a face at the vertex.
#[derive(Clone, Copy, Debug)]
enum Meeting {
    /// The contact curves end at a common vertex already.
    At(VertexId),
    /// They stop short of each other or run past each other; they meet here, within the tolerance.
    New { point: Vec3, tol: f64 },
}

/// The run of a face of the ring that a corner replaces, from lane `from` to lane `to`, both included, and the path in
/// its place: the planned edges by index, with their directions along the path.
#[derive(Clone, Debug)]
struct Reroute {
    face: FaceId,
    from: LaneId,
    to: LaneId,
    path: Vec<(usize, Direction)>,
}

/// Everything a corner changes, worked out before the world changes.
struct Plan {
    /// The meeting points on the three faces at the vertex.
    meetings: [Meeting; CORNER_CHAINS],
    /// Per face of the ring whose boundary changes, the run it replaces and the path in its place.
    reroutes: Vec<Reroute>,
    /// The new edges: the contact curves that run on to their meeting points, and the edge of the triangle on each band.
    edges: Vec<Planned>,
    /// The edges of the triangle among `edges`, in the order of its loop, each against its direction.
    triangle: [usize; CORNER_CHAINS],
    /// The plane of the triangle, whose normal points out of the material.
    plane: Plane,
    /// The faces around the corner ([`ring`]).
    ring: [FaceId; RING],
    /// What the triangle takes away or fills where a band runs through to the third face; none where the contact curves
    /// meet on every face already.
    pyramid: Option<Pyramid>,
    /// The shell of the corner.
    shell: ShellId,
}

impl Plan {
    /// The plan of `corner` in the body after all rounds; empty where the corner does not have the shape of the mitres
    /// or its triangle cannot be built (see [`cut_corners`]).
    fn of(
        world: &World,
        body: BodyId,
        corner: &ChamferCorner,
        pieces: &[BTreeMap<FaceId, Vec<FaceId>>],
        blend_faces: &[FaceId],
    ) -> Option<Plan> {
        let ring = ring(world, body, corner, pieces, blend_faces)?;
        // The contact between face k of the ring and face k + 1, one of which is a band.
        let contacts: Vec<Contact> = (0..RING)
            .map(|k| {
                let (a, b) = (ring[k], ring[(k + 1) % RING]);
                let (band, support) = if k % 2 == 0 { (b, a) } else { (a, b) };
                contact(world, band, support, corner.point)
            })
            .collect::<Option<_>>()?;
        let runs: Vec<Run> = (0..RING)
            .map(|k| run(world, &ring, ring[k], contacts[(k + RING - 1) % RING], contacts[k]))
            .collect::<Option<_>>()?;
        if !every_edge_goes_whole(world, &runs) {
            return None;
        }
        let meetings: Vec<Meeting> = (0..CORNER_CHAINS)
            .map(|i| meeting(world, &runs[2 * i]))
            .collect::<Option<_>>()?;
        let meetings: [Meeting; CORNER_CHAINS] = meetings.try_into().ok()?;
        let point_of = |p: Place| match p {
            Place::Vertex(v) => world.vertex(v).point(),
            Place::Meeting(i) => match meetings[i] {
                Meeting::At(v) => world.vertex(v).point(),
                Meeting::New { point, .. } => point,
            },
        };
        let tolerance_of = |p: Place| match p {
            Place::Vertex(v) => world.vertex(v).tolerance(),
            Place::Meeting(i) => match meetings[i] {
                Meeting::At(v) => world.vertex(v).tolerance(),
                Meeting::New { tol, .. } => tol,
            },
        };
        // The point of contact k at the corner once the corner is closed: the meeting point on its face at the vertex,
        // face k of the ring where k is even and face k + 1 where it is odd.
        let at_corner = |k: usize| Place::Meeting(((k + k % 2) % RING) / 2);
        let mut edges: Vec<Planned> = Vec::new();
        // Per contact that runs on to its meeting point, the index of its new edge.
        let mut extended: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for (i, meeting) in meetings.iter().enumerate() {
            if let Meeting::New { .. } = meeting {
                for k in [(2 * i + RING - 1) % RING, 2 * i] {
                    let planned = extension(world, contacts[k], point_of(Place::Meeting(i)), Place::Meeting(i))?;
                    extended.insert(contacts[k].edge, edges.len());
                    edges.push(planned);
                }
            }
        }
        let mut reroutes = Vec::new();
        let corner_of = |p: Place| Corner {
            point: point_of(p),
            tolerance: tolerance_of(p),
        };
        let new = |i: &usize| matches!(meetings[*i], Meeting::New { .. });
        let pyramid = match (0..CORNER_CHAINS).filter(new).collect::<Vec<_>>()[..] {
            [] => None,
            [i] => Some(pyramid(world, &ring, &runs[2 * i], i, corner_of)?),
            _ => return None,
        };
        let mut triangle = Vec::with_capacity(CORNER_CHAINS);
        for (k, run) in runs.iter().enumerate() {
            let arriving = world.lane(run.arrives);
            let leaving = world.lane(run.leaves);
            let arrives_new = extended.get(&arriving.edge().id()).copied();
            let leaves_new = extended.get(&leaving.edge().id()).copied();
            if k % 2 == 0 {
                // A face at the vertex: its contacts run on to their meeting point, or it stays as it is.
                match (arrives_new, leaves_new) {
                    (Some(a), Some(l)) => reroutes.push(Reroute {
                        face: run.face,
                        from: run.arrives,
                        to: run.leaves,
                        path: vec![(a, arriving.direction()), (l, leaving.direction())],
                    }),
                    (None, None) => {}
                    _ => return None,
                }
                continue;
            }
            // A band: from where it arrives at the corner to where it leaves, the edge of the triangle.
            if run.between.is_empty() {
                return None;
            }
            let from_point = at_corner(contact_index(&contacts, arriving.edge().id())?);
            let to_point = at_corner(contact_index(&contacts, leaving.edge().id())?);
            let (p, q) = (point_of(from_point), point_of(to_point));
            let length = p.dist(q);
            let line = Line::new(p, (q - p).normalized()?);
            let surface = world.face(run.face).surface();
            let (on_band, deviation) = straight_on(surface, &Curve::Line(line), (0.0, length))?;
            // On the sheet of the lane it follows in its loop: a cone has its seam somewhere.
            let follows = match arrives_new {
                Some(a) => edges[a].pcurve_on(run.face)?.eval(edges[a].range_end(from_point)),
                None => world.lane(run.between[0]).start_uv(),
            };
            let on_band = unrolled_to(surface, on_band, 0.0, follows);
            let tol = floored_tolerance(larger_tolerance(
                deviation,
                larger_tolerance(tolerance_of(from_point), tolerance_of(to_point)),
            ));
            let index = edges.len();
            edges.push(Planned {
                line,
                range: (0.0, length),
                ends: [from_point, to_point],
                tol,
                on_faces: vec![(run.face, on_band, None)],
                on_corner: None,
            });
            triangle.push(index);
            let mut path = Vec::with_capacity(3);
            let from = match arrives_new {
                Some(a) => {
                    path.push((a, arriving.direction()));
                    run.arrives
                }
                None => run.between[0],
            };
            path.push((index, Direction::Along));
            let to = match leaves_new {
                Some(l) => {
                    path.push((l, leaving.direction()));
                    run.leaves
                }
                None => *run.between.last().expect("a band has lanes between its contacts"),
            };
            reroutes.push(Reroute {
                face: run.face,
                from,
                to,
                path,
            });
        }
        // The triangle runs each of its edges against its band, so its loop goes around the other way: from the end of
        // each edge to its start, the start of the next one.
        let triangle: [usize; CORNER_CHAINS] = order_loop(&edges, triangle)?;
        let corners: Vec<Vec3> = triangle.iter().map(|&e| point_of(edges[e].ends[1])).collect();
        let size = corners[0].dist(corners[1]) + corners[1].dist(corners[2]) + corners[2].dist(corners[0]);
        let cross = (corners[1] - corners[0]).cross(corners[2] - corners[1]);
        if classify(cross.length(), LINEAR_RESOLUTION * size) != Comparison::Greater {
            return None;
        }
        // Counterclockwise around the normal of the face, which points out of the material.
        let plane = Plane::new(Frame::new(corners[0], cross.normalized()?, corners[1] - corners[0])?);
        for &e in &triangle {
            let planned = &edges[e];
            let (on_corner, shift) = Curve::Line(planned.line).in_plane(&plane, planned.range.0, planned.range.1)?;
            let edge = &mut edges[e];
            edge.tol = floored_tolerance(larger_tolerance(edge.tol, shift));
            edge.on_corner = Some(on_corner);
        }
        Some(Plan {
            meetings,
            reroutes,
            edges,
            triangle,
            plane,
            ring,
            pyramid,
            shell: world.face(ring[0]).shell().id(),
        })
    }

    /// Changes the world as planned and adds the triangle, named `name`.
    fn build(self, world: &mut World, name: Name) -> FaceId {
        let vertices: [VertexId; CORNER_CHAINS] = self.meetings.map(|m| match m {
            Meeting::At(v) => v,
            Meeting::New { point, tol } => world.add_vertex(point, Some(tol), None),
        });
        let vertex = |p: Place| match p {
            Place::Vertex(v) => v,
            Place::Meeting(i) => vertices[i],
        };
        let ids: Vec<EdgeId> = self
            .edges
            .iter()
            .map(|e| {
                world.add_edge(
                    Curve::Line(e.line),
                    e.range.0,
                    e.range.1,
                    Some(vertex(e.ends[0])),
                    Some(vertex(e.ends[1])),
                    Some(e.tol),
                    None,
                )
            })
            .collect();
        let lane = |index: usize, face: FaceId, direction: Direction| LaneSpec {
            edge: ids[index],
            direction,
            pcurve: self.edges[index]
                .pcurve_on(face)
                .expect("a planned edge has a curve on each face whose loop it joins")
                .clone(),
        };
        let runs = self
            .reroutes
            .iter()
            .map(|r| LoopReroute {
                face: r.face,
                from: r.from,
                to: r.to,
                path: r.path.iter().map(|&(e, d)| lane(e, r.face, d)).collect(),
            })
            .collect();
        crate::align::reroute(world, runs, &Default::default())
            .expect("the new edges have no lanes, and every replaced edge goes with both its lanes");
        // A contact curve that runs on stays the contact curve of its band.
        for (e, planned) in self.edges.iter().enumerate() {
            for &(face, _, side) in &planned.on_faces {
                if let Some(lane) = world.edge(ids[e]).lane_in(face).map(|l| l.id()) {
                    world.lane_mut(lane).set_blend_side(side);
                }
            }
        }
        let lanes = self
            .triangle
            .iter()
            .map(|&e| LaneSpec {
                edge: ids[e],
                direction: Direction::Against,
                pcurve: self.edges[e]
                    .on_corner
                    .clone()
                    .expect("every edge of the triangle has its curve on the plane of the triangle"),
            })
            .collect();
        world.add_face(
            self.shell,
            Surface::Plane(self.plane),
            Facing::Outward,
            name,
            Some(BlendKind::Corner),
            vec![LoopSpec { lanes }],
        )
    }
}

impl Planned {
    /// Its curve on `face`, a face of the ring it joins.
    fn pcurve_on(&self, face: FaceId) -> Option<&PCurve> {
        self.on_faces.iter().find(|(f, _, _)| *f == face).map(|(_, c, _)| c)
    }

    /// The parameter of its end at `end`.
    fn range_end(&self, end: Place) -> f64 {
        if self.ends[0] == end {
            self.range.0
        } else {
            self.range.1
        }
    }
}

/// The solid between the mitres and the triangle at the face at the vertex `third`, whose contact curves stop at a band
/// between them, the run `run` of that face; `corner_of` gives the corner at a place. None where more than one band
/// lies between them.
fn pyramid(
    world: &World,
    ring: &[FaceId; RING],
    run: &Run,
    third: usize,
    corner_of: impl Fn(Place) -> Corner,
) -> Option<Pyramid> {
    let across = |lane: &LaneId| world.lane(*lane).partner().map(|p| p.face().id());
    let through = across(run.between.first()?)?;
    if !run.between.iter().all(|lane| across(lane) == Some(through)) {
        return None;
    }
    let (arrives, leaves) = (world.lane(run.arrives), world.lane(run.leaves));
    let at = 2 * third;
    // Per contact curve its end at the corner, its band and where the triangle ends on that band beyond the third face.
    let beside = |lane: LaneRef<'_>, end: VertexId| {
        let band = lane.partner()?;
        let place = ring.iter().position(|&f| f == band.face().id())?;
        let far = match (place + RING - at) % RING {
            1 => (place + 1) % RING,
            _ => (place + RING - 1) % RING,
        };
        let (end, far) = (corner_of(Place::Vertex(end)), corner_of(Place::Meeting(far / 2)));
        Some((end, (band.face().id(), band.blend_side()), far))
    };
    let one = beside(arrives, arrives.end_vertex()?.id())?;
    let other = beside(leaves, leaves.start_vertex()?.id())?;
    Some(Pyramid {
        corners: [corner_of(Place::Meeting(third)), one.0, other.0, one.2, other.2],
        face: run.face,
        through,
        beside: [one.1, other.1],
        at_ends: [run.arrives, run.leaves]
            .iter()
            .chain(&run.between)
            .map(|&lane| world.lane(lane).edge().id())
            .collect(),
    })
}

/// The faces around the corner, the face at the vertex k at place 2k and the band between it and the next face at
/// place 2k + 1: of the pieces of each face at the vertex, the one on which a face of the blend has its contact curve
/// nearest to the corner, and of the faces of the blend with contact curves on two such pieces, the one whose contact
/// curves come nearest to it. Empty where a face at the vertex is gone or two of them have no band between them.
fn ring(
    world: &World,
    body: BodyId,
    corner: &ChamferCorner,
    pieces: &[BTreeMap<FaceId, Vec<FaceId>>],
    blend_faces: &[FaceId],
) -> Option<[FaceId; RING]> {
    let alive = |f: FaceId| world.faces().try_get(f).is_some() && world.face(f).shell().body().id() == body;
    let bands: Vec<FaceId> = blend_faces.iter().copied().filter(|&f| alive(f)).collect();
    let supports: Vec<Vec<FaceId>> = corner
        .faces
        .iter()
        .map(|&f| pieces_of(pieces, f).into_iter().filter(|&p| alive(p)).collect())
        .collect();
    let reach = |band: FaceId, support: FaceId| {
        contact(world, band, support, corner.point).map(|c| world.vertex(c.at_corner).point().dist(corner.point))
    };
    let mut ring = [corner.faces[0]; RING];
    for (k, candidates) in supports.iter().enumerate() {
        ring[2 * k] = nearest(candidates.iter().copied(), |&x| {
            nearest(bands.iter().filter_map(|&b| reach(b, x)), |&d| Some(d))
        })?;
    }
    for k in 0..CORNER_CHAINS {
        let (a, b) = (ring[2 * k], ring[(2 * k + 2) % RING]);
        ring[2 * k + 1] = nearest(bands.iter().copied(), |&f| Some(reach(f, a)? + reach(f, b)?))?;
    }
    Some(ring)
}

/// Of `candidates`, the one with the smallest `distance`, the first of equal ones; those without a distance do not
/// count.
fn nearest<T>(candidates: impl Iterator<Item = T>, distance: impl Fn(&T) -> Option<f64>) -> Option<T> {
    candidates
        .filter_map(|c| distance(&c).map(|d| (c, d)))
        .min_by(|x, y| {
            compare_exact(
                x.1,
                y.1,
                "distances of candidates from the corner, the nearest of which belongs to it; a tie keeps the first",
            )
        })
        .map(|(c, _)| c)
}

/// The faces `face` became over the rounds whose imprints split the faces of the body into `pieces`: itself where no
/// round split it.
fn pieces_of(pieces: &[BTreeMap<FaceId, Vec<FaceId>>], face: FaceId) -> Vec<FaceId> {
    let mut faces = vec![face];
    for round in pieces {
        faces = faces
            .into_iter()
            .flat_map(|f| round.get(&f).cloned().unwrap_or_else(|| vec![f]))
            .collect();
    }
    faces
}

/// The contact curve of `band` on `support` that comes nearest to `point`, with its vertex there: of the edges between
/// them, those along which the lane of the band is a contact lane ([`LaneRef::blend_side`]). Empty where they share
/// none.
fn contact(world: &World, band: FaceId, support: FaceId, point: Vec3) -> Option<Contact> {
    world
        .face(band)
        .edges()
        .filter(|e| e.lane_in(support).is_some() && e.lane_in(band).is_some_and(|l| l.blend_side().is_some()))
        .flat_map(|e| e.vertices().map(move |v| (e.id(), v.id(), v.point().dist(point))))
        .min_by(|x, y| {
            compare_exact(
                x.2,
                y.2,
                "distances of the ends of the shared edges from the corner, the nearest of which is at the corner",
            )
        })
        .map(|(edge, at_corner, _)| Contact { edge, at_corner })
}

/// The run of `face` at the corner, between its contacts `one` and `other` with its neighbours in `ring`: from the lane
/// of the contact that arrives at its vertex at the corner to the lane of the one that leaves from its vertex there.
/// Empty where the contacts do not arrive and leave there in one loop, or a lane between them is the lane of another
/// contact or borders a face outside the ring.
fn run(world: &World, ring: &[FaceId; RING], face: FaceId, one: Contact, other: Contact) -> Option<Run> {
    let lane_of = |c: Contact| world.edge(c.edge).lane_in(face);
    let (a, b) = (lane_of(one)?, lane_of(other)?);
    let arrives = |lane: LaneRef<'_>, c: Contact| lane.end_vertex().is_some_and(|v| v.id() == c.at_corner);
    let leaves = |lane: LaneRef<'_>, c: Contact| lane.start_vertex().is_some_and(|v| v.id() == c.at_corner);
    let (first, last) = if arrives(a, one) && leaves(b, other) {
        (a, b)
    } else if arrives(b, other) && leaves(a, one) {
        (b, a)
    } else {
        return None;
    };
    let length = first.r#loop().lanes().count();
    let mut between = Vec::new();
    let mut lane = first.next();
    while lane.id() != last.id() {
        let beyond = lane.partner()?.face().id();
        let contact_lane = lane.edge().id() == one.edge || lane.edge().id() == other.edge;
        if between.len() == length || contact_lane || !ring.contains(&beyond) {
            return None;
        }
        between.push(lane.id());
        lane = lane.next();
    }
    Some(Run {
        face,
        arrives: first.id(),
        between,
        leaves: last.id(),
    })
}

/// Whether every edge between the contacts of a run lies between the contacts of the run on its other side too: the
/// corner then takes each such edge away whole.
fn every_edge_goes_whole(world: &World, runs: &[Run]) -> bool {
    let mut removed: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for lane in runs.iter().flat_map(|r| r.between.iter()) {
        *removed.entry(world.lane(*lane).edge().id()).or_default() += 1;
    }
    removed
        .into_iter()
        .all(|(e, count)| count == world.edge(e).lanes().count())
}

/// The meeting point of the contact curves on the face at the vertex whose run is `run`: their common vertex where
/// nothing lies between them; otherwise the point where their straight lines cross. Empty where a contact is not
/// straight, or the two lines are parallel or pass each other farther apart than their tolerances.
fn meeting(world: &World, run: &Run) -> Option<Meeting> {
    let (arrives, leaves) = (world.lane(run.arrives), world.lane(run.leaves));
    if run.between.is_empty() {
        return arrives.end_vertex().map(|v| Meeting::At(v.id()));
    }
    let (a, b) = (arrives.edge(), leaves.edge());
    let (Curve::Line(x), Curve::Line(y)) = (a.curve(), b.curve()) else {
        return None;
    };
    let gap = arrives.end_vertex()?.point().dist(leaves.start_vertex()?.point());
    let tol = a.tolerance() + b.tolerance();
    if x.direction().is_parallel_within(y.direction(), gap, tol) {
        return None;
    }
    let (t, s) = x.closest_parameters(y)?;
    let (p, q) = (x.eval(t), y.eval(s));
    if !p.coincides(q, tol) {
        return None;
    }
    Some(Meeting::New {
        point: (p + q) * 0.5,
        tol: floored_tolerance(p.dist(q)),
    })
}

/// The contact `contact` run on along its straight line from its far end to `point`, the meeting point `end` on its
/// face at the vertex, with its curves on its two faces. Empty where its line does not reach beyond its far end.
fn extension(world: &World, contact: Contact, point: Vec3, end: Place) -> Option<Planned> {
    let edge = world.edge(contact.edge);
    let Curve::Line(line) = edge.curve() else {
        return None;
    };
    let t = (point - line.origin()).dot(line.direction());
    let at_end = edge.end().is_some_and(|v| v.id() == contact.at_corner);
    let (far, far_t) = if at_end {
        (edge.start()?, edge.t0())
    } else {
        (edge.end()?, edge.t1())
    };
    let (range, ends) = if at_end {
        ((far_t, t), [Place::Vertex(far.id()), end])
    } else {
        ((t, far_t), [end, Place::Vertex(far.id())])
    };
    if classify(range.1 - range.0, LINEAR_RESOLUTION) != Comparison::Greater {
        return None;
    }
    let mut on_faces = Vec::with_capacity(2);
    let mut tol = larger_tolerance(edge.tolerance(), far.tolerance());
    for lane in edge.lanes() {
        let surface = lane.face().surface();
        let (pcurve, deviation) = straight_on(surface, &Curve::Line(*line), range)?;
        // On the sheet of the lane it replaces, about the far end, which stays.
        let pcurve = unrolled_to(surface, pcurve, far_t, lane.pcurve().eval(far_t));
        tol = larger_tolerance(tol, deviation);
        on_faces.push((lane.face().id(), pcurve, lane.blend_side()));
    }
    Some(Planned {
        line: *line,
        range,
        ends,
        tol: floored_tolerance(tol),
        on_faces,
        on_corner: None,
    })
}

/// The index of the contact whose edge is `edge`.
fn contact_index(contacts: &[Contact], edge: EdgeId) -> Option<usize> {
    contacts.iter().position(|c| c.edge == edge)
}

/// The edges of the triangle in the order of its loop, which runs each against its direction: after an edge, the one
/// that ends where it starts. Empty where they do not close.
fn order_loop(edges: &[Planned], mut open: Vec<usize>) -> Option<[usize; CORNER_CHAINS]> {
    let mut order = vec![open.remove(0)];
    while !open.is_empty() {
        let at = edges[*order.last().expect("the loop has a first edge")].ends[0];
        let k = open.iter().position(|&e| edges[e].ends[1] == at)?;
        order.push(open.remove(k));
    }
    (edges[order[0]].ends[1] == edges[*order.last().expect("three edges")].ends[0]).then_some(())?;
    order.try_into().ok()
}

/// `pcurve`, moved by a period of `surface` so that its point at `t` lies next to `near`.
fn unrolled_to(surface: &Surface, pcurve: PCurve, t: f64, near: Vec2) -> PCurve {
    let at = pcurve.eval(t);
    pcurve.shifted(surface.unrolled(at, near) - at)
}

/// The straight line `curve` over `range` on `surface`, with its deviation; empty where the surface does not hold it
/// within the linear resolution. On a plane the bound of a line, the larger of its heights at the ends of its range,
/// is the exact largest distance of its points: empty there means that the line leaves the plane, not that no proof
/// was found.
fn straight_on(surface: &Surface, curve: &Curve, (t0, t1): (f64, f64)) -> Option<(PCurve, f64)> {
    let (pcurve, fit) = match surface {
        Surface::Plane(plane) => curve.in_plane(plane, t0, t1)?,
        _ => curve.pcurve_on(surface, t0, t1, false).ok()?,
    };
    let deviation = curve.deviation_on_surface(surface, &pcurve, t0, t1);
    match classify(deviation, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => Some((pcurve, larger_tolerance(fit, deviation))),
        Comparison::Greater => None,
    }
}

#[cfg(test)]
mod tests;
