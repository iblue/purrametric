//! The projection of a curve along a direction onto Faces: the points of the Faces whose image along the direction
//! lies on the image of the curve in a plane, and whose height over that plane lies in a range. That set is the
//! intersection of the Faces with the extrusion of the image over the heights, which the arrangement finds: a sheet
//! that is that extrusion and the Faces are its two participants, phases 1 to 4 find every incidence once, and nothing
//! is stamped. The sheet lives in a clone of the World only, so the World of the caller does not change.
//!
//! **Pieces.** A piece of the set is a cut piece the arrangement would imprint between a Face of the sheet and one of
//! the Faces, or a section between the two participants: an Edge of the sheet on a Face or an Edge of the Faces (the
//! side Edge over a corner of the image on a wall along the direction, the Edge of the sheet at its lowest height on a
//! Face there), or an Edge of the Faces on the sheet (the image runs exactly over it). A piece along an Edge of the
//! Faces lies on the Face of that Edge among the Faces with the smallest name. A touch is no piece: the arrangement
//! imprints no tangential piece that no transversal one ends at.
//!
//! **Chains.** Two pieces join where they end at one group of the arrangement; more than two ends at a group are a
//! branch. The pieces make one chain or several that share no point, each open or closed: e.g. one over the front and
//! one over the back of a body. They come in the order of their starts, those whose starts are one place within the
//! tolerance in the order of their first pieces.
//!
//! **Order.** Every point x of the sheet has the source parameter s, the parameter along the contour of its image in
//! the plane (segment k from k to k + 1 in the direction of travel, a closed contour from 0 below its number of
//! segments), and the height h = (x − o) · d. Points are ordered by s, then by h. An open chain starts at the end that
//! comes first in that order; a closed one at the first group of its pieces, and one closed piece without a group at
//! its first point. From the start the chain leaves along the way whose unit tangent t there is greater in (the rate
//! of s, π(t) · u for the unit tangent u of the image along the contour, then the rate of h, t · d), each compared
//! within the angular resolution: the way along which s grows, and where s stays, the way along which h grows.
//!
//! The sheet has an Edge over every corner of the contour, and a closed contour has a corner at its start also where
//! it is one closed segment: s is continuous on every Face of the sheet, and a curve that goes around a closed contour
//! has a group where s returns to 0, its first point. A closed piece without a group therefore does not go around:
//! its first point is where s is least, a place where its tangent lies along d, found by Brent's method between the
//! samples of the piece around the least one; s grows both ways from there, and it leaves along the way along which h
//! grows.
//!
//! | Situation | Result |
//! |---|---|
//! | no piece | [`ProjectionError::Misses`] |
//! | more than two ends at one group | [`ProjectionError::Branches`] |
//! | a Face lies on the sheet over a region | [`ProjectionError::FaceOnSheet`] |
//! | two Faces of the sheet lie on each other (the image lies on itself): a question of the arrangement between them and a Face fails because one lies on the other | [`ProjectionError::SourceOverlaps`] |
//! | an intersection or a group of the arrangement fails | [`ProjectionError::Intersection`] |
//! | the contour does not join at a corner | [`ProjectionError::Profile`] |
//! | one chain or several | the pieces of each in the order and direction above |

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, Plane};
use pm_naming::{FIRST_NUMBER, Name, NameBody, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, Extremum, LINEAR_RESOLUTION, Transform, Vec3, classify,
    compare_parameters, compare_with_tolerance, larger_tolerance, parameter_resolution_at,
};
use pm_topology::{BodyId, Direction, EdgeId, FaceId, VertexId, World};

use crate::arrangement::table::{Carrier, Neighbours, SectionPartner, Table};
use crate::arrangement::{
    ArrangementError, CandidatePair, Imprint, ParticipantId, ParticipantSpec, Participants, inconsistent,
};
use crate::profile::{ProfileContour, ProfileError, curve_profile};
use crate::sweep::{SweepCell, extruded_curves};

/// The participant of the sheet in the arrangement of a projection.
const SHEET: ParticipantId = ParticipantId(0);

/// The participant of the Faces projected onto.
const CHOSEN: ParticipantId = ParticipantId(1);

/// A curve of a projection: one chain of pieces on the Faces, in its order and direction (see the module).
///
/// Invariant: at least one piece; consecutive pieces end at one group (the end of piece k is the start of piece k + 1
/// with the same place and tolerance), and for a closed chain the end of the last piece is the start of the first;
/// every piece runs along its curve from its start to its end and lies inside its Face. Established by
/// [`crate::OperationsWorld::projection`].
///
/// # Cost
/// Per piece a curve, a curve in the parameter plane and a few names per end.
#[derive(Clone, Debug, PartialEq)]
pub struct Projection {
    /// The pieces in the order of the chain.
    pub pieces: Vec<ProjectedPiece>,
    /// The chain returns to its start.
    pub closed: bool,
}

/// A piece of a [`Projection`]: a range of a Curve on one of the Faces over one segment of the contour, with its ends.
///
/// Invariant: `t0` < `t1`; the curve runs from `ends[0]` to `ends[1]` over its range and lies on the Surface of `face`
/// within the tolerance of the arrangement, as `pcurve` puts it there where it is given. Established by
/// [`crate::OperationsWorld::projection`].
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedPiece {
    /// The Curve the kernel holds for the intersection: the analytic Curve where it is one, otherwise the Curve on the
    /// Surface of the Face, or the Curve of the Edge along which the piece runs.
    pub curve: Curve,
    /// The start of the range of the curve.
    pub t0: f64,
    /// The end of the range of the curve.
    pub t1: f64,
    /// The Face the piece lies on, one of the Faces projected onto.
    pub face: FaceId,
    /// The curve of the piece in the parameter plane of the Surface of `face`, in the parameter of `curve`; none for a
    /// piece along an Edge of the sheet on an Edge of the Faces whose curve on that Face the arrangement does not give.
    pub pcurve: Option<PCurve>,
    /// The segment of the contour the piece lies over (its index in the contour); for a piece on the side Edge over a
    /// corner the segment that starts at that corner, or the last one at the end of an open contour.
    pub source: usize,
    /// The places at its start and its end.
    pub ends: [ProjectedEnd; 2],
}

/// An end of a [`ProjectedPiece`]: the group of the arrangement it ends at, and what bounds it there.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedEnd {
    /// The place of the group.
    pub at: Vec3,
    /// The tolerance of the group, at least the linear resolution.
    pub tol: f64,
    /// The names of the Edges and Vertices of the Faces the group lies on, sorted, each once.
    pub bounds: Vec<Name>,
    /// The corner of the contour the group lies over (its index: the start of segment k is corner k, the end of an
    /// open contour of n segments corner n); none elsewhere.
    pub corner: Option<usize>,
}

/// A Face named in an error of a projection: a Face of the sheet by the segment of the contour it is the extrusion of,
/// or one of the Faces projected onto.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ProjectionFace {
    /// The Face of the sheet over this segment of the contour.
    Source(usize),
    /// One of the Faces projected onto.
    Face(FaceId),
}

/// Why a projection fails. All are failures of the model, not bugs.
#[derive(Clone, Debug, PartialEq)]
pub enum ProjectionError {
    /// The contour does not make a profile ([`crate::OperationsWorld::curve_profile`]).
    Profile(ProfileError),
    /// No piece: the extrusion meets the Faces nowhere.
    Misses,
    /// More than two pieces end at one group: their Faces, sorted, and the place of the group.
    Branches {
        /// The Faces of the pieces at the group.
        faces: Vec<FaceId>,
        /// The place of the group.
        at: Vec3,
    },
    /// A Face lies on the sheet over a region: the Face and the segment whose extrusion it lies on.
    FaceOnSheet {
        /// The Face.
        face: FaceId,
        /// The segment of the contour.
        source: usize,
    },
    /// Two Faces of the sheet lie on each other: the image of the contour lies on itself over a stretch. The two
    /// segments.
    SourceOverlaps {
        /// The two segments, ascending.
        sources: [usize; 2],
    },
    /// An intersection of the arrangement failed, or its points do not group within the largest local tolerance: the
    /// Faces of the question, each once.
    Intersection {
        /// The Faces.
        faces: Vec<ProjectionFace>,
    },
}

/// What an object of the sheet lies over in the contour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SheetPlace {
    /// A side Face or a copy of the Edge of a segment.
    Segment(usize),
    /// A side Edge or a copy of the Vertex of a corner.
    Corner(usize),
}

impl SheetPlace {
    /// The place the extrusion of the contour gave the name `name` for ([`SheetPlace::name`]); none for another name.
    fn of_name(name: &Name) -> Option<SheetPlace> {
        let NameBody::Numbered {
            owner: None,
            kind,
            number,
        } = name.body()
        else {
            return None;
        };
        let index = usize::try_from(number.checked_sub(FIRST_NUMBER)?).ok()?;
        match kind {
            Token::Side | Token::Copy => Some(SheetPlace::Segment(index)),
            Token::Corner => Some(SheetPlace::Corner(index)),
            _ => None,
        }
    }

    /// The name of an object of the sheet over this place: a side Face (`side`) or a copy of the Edge of a segment, a
    /// side Edge or a copy of the Vertex of a corner, numbered by the index of the place.
    fn name(self, side: bool) -> Name {
        let (token, index) = match (self, side) {
            (SheetPlace::Segment(k), true) => (Token::Side, k),
            (SheetPlace::Segment(k), false) => (Token::Copy, k),
            (SheetPlace::Corner(c), _) => (Token::Corner, c),
        };
        Name::numbered(
            None,
            token,
            FIRST_NUMBER + u32::try_from(index).expect("a contour has fewer segments than u32"),
        )
    }
}

/// A piece of the set before it is ordered: its curve with its range, the Face, the curve there, what it lies over and
/// the groups at its ends (none for a closed piece).
struct Raw {
    curve: Curve,
    t0: f64,
    t1: f64,
    face: FaceId,
    pcurve: Option<PCurve>,
    over: SheetPlace,
    groups: Option<(usize, usize)>,
    tol: f64,
}

/// The sheet in the clone of the World: what each of its Faces, Edges and Vertices lies over.
struct Sheet {
    faces: BTreeMap<FaceId, usize>,
    edges: BTreeMap<EdgeId, SheetPlace>,
    vertices: BTreeMap<VertexId, usize>,
}

/// The contour in its plane, for the source parameter of a point.
struct Contour<'a> {
    contour: &'a ProfileContour,
    origin: Vec3,
    d: Vec3,
}

impl Contour<'_> {
    /// The number of segments, the period of s for a closed contour.
    fn len(&self) -> usize {
        self.contour.segments.len()
    }

    /// The height of `x` over the plane.
    fn height(&self, x: Vec3) -> f64 {
        (x - self.origin).dot(self.d)
    }

    /// The source parameter of `x` over `over` (see the module), and the unit tangent of the image there along the
    /// contour (none over a corner, where no rate of s is read).
    fn place(&self, x: Vec3, over: SheetPlace) -> (f64, Option<Vec3>) {
        let n = self.len();
        let (s, along) = match over {
            SheetPlace::Corner(c) => (c as f64, None),
            SheetPlace::Segment(k) => {
                let segment = &self.contour.segments[k];
                let image = x - self.d * self.height(x);
                let (t, _) = segment.curve.project(image, segment.t0, segment.t1);
                let fraction = (t - segment.t0) / (segment.t1 - segment.t0);
                let tangent = segment.curve.derivative(t).normalized();
                match segment.direction {
                    Direction::Along => (k as f64 + fraction, tangent),
                    Direction::Against => (k as f64 + 1.0 - fraction, tangent.map(|u| -u)),
                }
            }
        };
        // A closed contour returns to its start: s = n is s = 0.
        let wraps = self.contour.ends.is_none()
            && matches!(
                compare_parameters(s, n as f64),
                Comparison::Within | Comparison::Greater
            );
        (if wraps { s - n as f64 } else { s }, along)
    }
}

/// The key of a place in the order of the module: s, h and the tolerance of the place.
#[derive(Clone, Copy, Debug)]
struct Key {
    s: f64,
    h: f64,
    tol: f64,
}

/// The order of two places by s, then h within the sum of their tolerances; none where both are within, the same
/// point of the sheet.
fn order(a: Key, b: Key) -> Option<Ordering> {
    match compare_parameters(a.s, b.s) {
        Comparison::Less => Some(Ordering::Less),
        Comparison::Greater => Some(Ordering::Greater),
        Comparison::Within => match compare_with_tolerance(a.h, b.h, a.tol + b.tol) {
            Comparison::Less => Some(Ordering::Less),
            Comparison::Greater => Some(Ordering::Greater),
            Comparison::Within => None,
        },
    }
}

/// See [`crate::OperationsWorld::projection`].
pub(crate) fn projection(
    world: &World,
    plane: &Plane,
    contour: &ProfileContour,
    (h0, h1): (f64, f64),
    faces: &[FaceId],
) -> Result<Vec<Projection>, ProjectionError> {
    assert!(!faces.is_empty(), "a curve is projected onto at least one Face");
    let d = plane.frame().z();
    let mut world = world.clone();
    let lift = Transform::from_translation(d * h0);
    // A closed contour of one segment has its corner at its start, where s returns to 0 (see the module).
    let corners = match (&contour.ends, contour.corners.is_empty()) {
        (None, true) => {
            let segment = &contour.segments[0];
            let t = match segment.direction {
                Direction::Along => segment.t0,
                Direction::Against => segment.t1,
            };
            vec![segment.curve.eval(t)]
        }
        _ => contour.corners.clone(),
    };
    let lifted = ProfileContour {
        segments: contour
            .segments
            .iter()
            .map(|segment| {
                let mut moved = segment.clone();
                moved.curve = segment.curve.transformed(&lift);
                moved
            })
            .collect(),
        corners: corners.iter().map(|&c| lift.apply_point(c)).collect(),
        ends: contour.ends.clone(),
    };
    let lifted_plane = Plane::new(plane.frame().transformed(&lift));
    let profile = curve_profile(&mut world, lifted_plane, &[lifted]).map_err(ProjectionError::Profile)?;
    let (segment_of, corner_of) = profile_places(&world, &profile);
    let bodies = extruded_curves(
        &mut world,
        &profile,
        d * (h1 - h0),
        Name::numbered(None, Token::Body, FIRST_NUMBER),
        |_, cell| match cell {
            SweepCell::Side(edge, _) => Some(SheetPlace::Segment(segment_of[&edge]).name(true)),
            SweepCell::EdgeCopy(edge, _) => Some(SheetPlace::Segment(segment_of[&edge]).name(false)),
            SweepCell::Rail(vertex, _) | SweepCell::VertexCopy(vertex, _) => {
                Some(SheetPlace::Corner(corner_of[&vertex]).name(false))
            }
            SweepCell::Cap(..) => None,
        },
    )
    .expect("the heights of a projection are longer than the minimum size, by its precondition");
    let sheet = sheet_places(&world, &bodies);
    let one_body = faces
        .iter()
        .all(|&f| world.face(f).body().id() == world.face(faces[0]).body().id());
    let participants = Participants::new(
        &world,
        vec![
            ParticipantSpec {
                faces: sheet.faces.keys().copied().collect(),
                imprint: Imprint::EdgesOnly,
                embedded: false,
            },
            ParticipantSpec {
                faces: faces.to_vec(),
                imprint: Imprint::EdgesOnly,
                embedded: one_body,
            },
        ],
    );
    let table =
        Table::build(&world, &participants, Neighbours::Intersected).map_err(|error| failed(&world, &sheet, &error))?;
    for coincident in &table.coincident {
        let [a, b] = coincident.faces;
        match (participants.of_face(a), participants.of_face(b)) {
            (Some(SHEET), Some(CHOSEN)) => {
                return Err(ProjectionError::FaceOnSheet {
                    face: b,
                    source: sheet.faces[&a],
                });
            }
            (Some(SHEET), Some(SHEET)) => {
                let (x, y) = (sheet.faces[&a], sheet.faces[&b]);
                return Err(ProjectionError::SourceOverlaps {
                    sources: [x.min(y), x.max(y)],
                });
            }
            _ => {}
        }
    }
    let raws = pieces(&world, &participants, &table, &sheet);
    let contour = Contour {
        contour,
        origin: plane.frame().origin(),
        d,
    };
    chained(&world, &table, &sheet, &contour, raws)
}

/// Per Edge of the profile the segment it is the copy of, and per Vertex the corner.
fn profile_places(
    world: &World,
    profile: &crate::CurveProfile,
) -> (BTreeMap<EdgeId, usize>, BTreeMap<VertexId, usize>) {
    let contour = &profile.contours[0];
    let mut segments = BTreeMap::new();
    let mut corners = BTreeMap::new();
    for (k, step) in contour.steps.iter().enumerate() {
        segments.insert(step.edge, k);
        let edge = world.edge(step.edge);
        let (start, end) = match step.direction {
            Direction::Along => (edge.start(), edge.end()),
            Direction::Against => (edge.end(), edge.start()),
        };
        if let Some(v) = start {
            corners.entry(v.id()).or_insert(k);
        }
        if let (Some(v), false) = (end, contour.closed) {
            corners.entry(v.id()).or_insert(k + 1);
        }
    }
    (segments, corners)
}

/// What every Face, Edge and Vertex of the sheet lies over, read from the names the extrusion gave them.
fn sheet_places(world: &World, bodies: &[BodyId]) -> Sheet {
    let mut sheet = Sheet {
        faces: BTreeMap::new(),
        edges: BTreeMap::new(),
        vertices: BTreeMap::new(),
    };
    for &body in bodies {
        let body = world.body(body);
        for face in body.faces() {
            let Some(SheetPlace::Segment(k)) = SheetPlace::of_name(face.name()) else {
                panic!("a side Face of the sheet of a projection is named after its segment");
            };
            sheet.faces.insert(face.id(), k);
        }
        for edge in body.edges() {
            if let Some(place) = edge.name().and_then(SheetPlace::of_name) {
                sheet.edges.insert(edge.id(), place);
            }
        }
        for vertex in body.vertices() {
            if let Some(SheetPlace::Corner(c)) = vertex.name().and_then(SheetPlace::of_name) {
                sheet.vertices.insert(vertex.id(), c);
            }
        }
    }
    sheet
}

/// The error of a failed arrangement: the Faces of the question, each once; where the question failed because what it
/// asked about lies on a Face ([`IntersectionError::Coincident`]) and two of its Faces belong to the sheet, the sheet
/// lies on itself there: [`ProjectionError::SourceOverlaps`] with their segments.
fn failed(world: &World, sheet: &Sheet, error: &ArrangementError) -> ProjectionError {
    let of_edge = |e: EdgeId| world.edge(e).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
    let of_vertex = |v: VertexId| world.vertex(v).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
    let mut faces: Vec<FaceId> = match error {
        ArrangementError::IntersectionFailed(pair, _) => match *pair {
            CandidatePair::VertexVertex(a, b) => [of_vertex(a), of_vertex(b)].concat(),
            CandidatePair::VertexEdge(v, e) => [of_vertex(v), of_edge(e)].concat(),
            CandidatePair::EdgeEdge(a, b) => [of_edge(a), of_edge(b)].concat(),
            CandidatePair::VertexFace(v, f) => [of_vertex(v), vec![f]].concat(),
            CandidatePair::EdgeFace(e, f) => [of_edge(e), vec![f]].concat(),
            CandidatePair::FaceFace(a, b) => vec![a, b],
            CandidatePair::CutFace([a, b], f) => vec![a, b, f],
        },
        ArrangementError::ToleranceExceeded(..) => Vec::new(),
        ArrangementError::BelowMinimumSize(a, b) => [of_vertex(*a), of_vertex(*b)].concat(),
        ArrangementError::SeamedRing(e) => of_edge(*e),
        ArrangementError::NoRing(f) => vec![*f],
        ArrangementError::NotManifold(edges) => edges.iter().flat_map(|&e| of_edge(e)).collect(),
    };
    faces.sort_unstable();
    faces.dedup();
    let mut named: Vec<ProjectionFace> = faces
        .into_iter()
        .map(|f| match sheet.faces.get(&f) {
            Some(&k) => ProjectionFace::Source(k),
            None => ProjectionFace::Face(f),
        })
        .collect();
    named.sort_unstable();
    named.dedup();
    let sources: Vec<usize> = named
        .iter()
        .filter_map(|face| match face {
            ProjectionFace::Source(k) => Some(*k),
            ProjectionFace::Face(_) => None,
        })
        .collect();
    match (error, sources.as_slice()) {
        (ArrangementError::IntersectionFailed(_, IntersectionError::Coincident(_)), &[a, b]) => {
            ProjectionError::SourceOverlaps { sources: [a, b] }
        }
        _ => ProjectionError::Intersection { faces: named },
    }
}

/// The pieces of the set (see the module): the imprinted cut pieces between a Face of the sheet and a chosen Face, and
/// the sections between the two participants.
fn pieces(world: &World, participants: &Participants, table: &Table, sheet: &Sheet) -> Vec<Raw> {
    let groups = |ends: Option<(usize, usize)>| ends.map(|(a, b)| (table.group_of_event(a), table.group_of_event(b)));
    let mut raws = Vec::new();
    for piece in &table.pieces {
        if piece.of != [SHEET, CHOSEN] || !piece.imprinted {
            continue;
        }
        raws.push(Raw {
            curve: piece.curve.clone(),
            t0: piece.t0,
            t1: piece.t1,
            face: piece.faces[1],
            pcurve: Some(piece.pcurves[1].clone()),
            over: SheetPlace::Segment(sheet.faces[&piece.faces[0]]),
            groups: groups(piece.ends),
            tol: larger_tolerance(piece.deviation, LINEAR_RESOLUTION),
        });
    }
    // The chosen Face of an Edge of the chosen Faces with the smallest name, and the curve of the Edge there.
    let first_face = |edge: EdgeId| {
        world
            .edge(edge)
            .lanes()
            .filter(|lane| participants.of_face(lane.face().id()) == Some(CHOSEN))
            .min_by(|a, b| a.face().name().cmp(b.face().name()))
            .map(|lane| (lane.face().id(), lane.pcurve().clone()))
            .expect("an Edge of the chosen Faces lies on one of them")
    };
    let over_edge = |edge: EdgeId| {
        *sheet
            .edges
            .get(&edge)
            .expect("every Edge of the sheet lies over the contour")
    };
    for section in &table.sections {
        let of_edge = participants
            .of_edge(section.edge)
            .expect("the Edge of a section takes part");
        let of_partner = match &section.partner {
            SectionPartner::OnFace { face, .. } => participants.of_face(*face),
            SectionPartner::OnEdge { edge, .. } => participants.of_edge(*edge),
        }
        .expect("the partner of a section takes part");
        if of_edge == of_partner {
            continue;
        }
        let (face, pcurve, over) = if of_edge == CHOSEN {
            let (face, pcurve) = first_face(section.edge);
            let over = match &section.partner {
                SectionPartner::OnFace { face, .. } => SheetPlace::Segment(sheet.faces[face]),
                SectionPartner::OnEdge { edge, .. } => over_edge(*edge),
            };
            (face, Some(pcurve.clone()), over)
        } else {
            let over = over_edge(section.edge);
            match &section.partner {
                SectionPartner::OnFace { face, pcurve } => (*face, Some(pcurve.clone()), over),
                SectionPartner::OnEdge { edge, pcurves, .. } => {
                    let (face, _) = first_face(*edge);
                    let pcurve = pcurves.iter().find(|(f, _)| *f == face).map(|(_, p)| p.clone());
                    (face, pcurve, over)
                }
            }
        };
        let edge = world.edge(section.edge);
        raws.push(Raw {
            curve: edge.curve().clone(),
            t0: section.t0,
            t1: section.t1,
            face,
            pcurve,
            over,
            groups: groups(section.ends),
            tol: larger_tolerance(section.deviation, LINEAR_RESOLUTION),
        });
    }
    raws
}

/// The bounds of the group `g`: the names of the Edges and Vertices of the chosen Faces it lies on, and the corner of
/// the contour it lies over.
fn bounds(world: &World, table: &Table, sheet: &Sheet, g: usize) -> (Vec<Name>, Option<usize>) {
    let mut names: Vec<Name> = Vec::new();
    let mut corner = None;
    let note_vertex = |v: VertexId, names: &mut Vec<Name>, corner: &mut Option<usize>| match sheet.vertices.get(&v) {
        Some(&c) => *corner = Some(c),
        None if !sheet_has_vertex(world, sheet, v) => names.extend(world.vertex(v).name().cloned()),
        None => {}
    };
    for &m in &table.groups.groups[g].members {
        match table.events.get(m) {
            Some(event) => {
                for (carrier, of) in event.on.iter().zip(event.of) {
                    match (*carrier, of) {
                        (Carrier::OnEdge(e, _), CHOSEN) => names.extend(world.edge(e).name().cloned()),
                        (Carrier::OnEdge(e, _), _) => {
                            if let Some(SheetPlace::Corner(c)) = sheet.edges.get(&e) {
                                corner = Some(*c);
                            }
                        }
                        (Carrier::OnVertex(v), _) => note_vertex(v, &mut names, &mut corner),
                        _ => {}
                    }
                }
            }
            None => {
                if let Some(v) = table.members[m].vertex {
                    note_vertex(v, &mut names, &mut corner);
                }
            }
        }
    }
    names.sort();
    names.dedup();
    (names, corner)
}

/// True if `v` is a Vertex of the sheet.
fn sheet_has_vertex(world: &World, sheet: &Sheet, v: VertexId) -> bool {
    world.vertex(v).faces().any(|f| sheet.faces.contains_key(&f.id()))
}

/// The parameter of the first point of the closed piece `raw` without a group in the order of the module: the place
/// of its least s. The samples of the piece at its tolerance give the least one, in s and within the parameter
/// resolution in h, and Brent's method finds the least s between its neighbours, where s has its minimum.
///
/// # Limits
/// Where the piece runs along a ruling of the sheet over a stretch (s constant there), the first point is the place on
/// that stretch Brent's method ends at, not the one of least h.
///
/// # Cost
/// The samples of the piece, a projection onto the segment per sample and per step of Brent's method.
fn first_point(raw: &Raw, contour: &Contour<'_>) -> f64 {
    let ts = raw.curve.sample(raw.t0, raw.t1, raw.tol, None);
    let key = |t: f64| {
        let x = raw.curve.eval(t);
        Key {
            s: contour.place(x, raw.over).0,
            h: contour.height(x),
            tol: raw.tol,
        }
    };
    // The last sample is the first one again.
    let n = ts.len() - 1;
    let least = (1..n).fold(0, |best, i| match order(key(ts[i]), key(ts[best])) {
        Some(Ordering::Less) => i,
        // The same place of the sheet within the tolerance of the piece: either is its first point.
        Some(Ordering::Equal | Ordering::Greater) | None => best,
    });
    let period = raw.t1 - raw.t0;
    let (a, b) = match least {
        0 => (ts[n - 1] - period, ts[1]),
        i => (ts[i - 1], ts[i + 1]),
    };
    let s = |t: f64| contour.place(raw.curve.eval(t), raw.over).0;
    let (t, _) = Extremum::maximize(|t| -s(t), a, b, parameter_resolution_at(a.abs() + b.abs()));
    t
}

/// The pieces as chains, each in the order and direction of the module, in the order of their starts.
///
/// # Errors
/// [`ProjectionError::Misses`] for no piece, [`ProjectionError::Branches`].
fn chained(
    world: &World,
    table: &Table,
    sheet: &Sheet,
    contour: &Contour<'_>,
    mut raws: Vec<Raw>,
) -> Result<Vec<Projection>, ProjectionError> {
    if raws.is_empty() {
        return Err(ProjectionError::Misses);
    }
    // A closed piece without a group starts at its first point.
    for raw in raws.iter_mut().filter(|raw| raw.groups.is_none()) {
        assert!(
            raw.curve.period().is_some(),
            "a closed piece without a group is a whole periodic curve"
        );
        let start = first_point(raw, contour);
        (raw.t0, raw.t1) = (start, start + (raw.t1 - raw.t0));
    }
    let group = |g: usize| &table.groups.groups[g];
    // The pieces at every group, each with the end there (0 the start, 1 the end).
    let mut at: BTreeMap<usize, Vec<(usize, usize)>> = BTreeMap::new();
    for (i, raw) in raws.iter().enumerate() {
        if let Some((a, b)) = raw.groups {
            at.entry(a).or_default().push((i, 0));
            at.entry(b).or_default().push((i, 1));
        }
    }
    if let Some((&g, ends)) = at.iter().find(|(_, ends)| ends.len() > 2) {
        let mut faces: Vec<FaceId> = ends.iter().map(|&(i, _)| raws[i].face).collect();
        faces.sort_unstable();
        faces.dedup();
        return Err(ProjectionError::Branches {
            faces,
            at: group(g).position,
        });
    }
    let key = |g: usize, over: SheetPlace| {
        let position = group(g).position;
        Key {
            s: contour.place(position, over).0,
            h: contour.height(position),
            tol: group(g).tol,
        }
    };
    // The key of every group, read over the first piece that ends there.
    let keys: BTreeMap<usize, Key> = at.iter().map(|(&g, ends)| (g, key(g, raws[ends[0].0].over))).collect();
    let first = |candidates: &mut dyn Iterator<Item = usize>| {
        candidates.reduce(|a, b| match order(keys[&a], keys[&b]) {
            Some(Ordering::Greater) => b,
            Some(_) => a,
            None => inconsistent(
                Vec::new(),
                format!("two groups {a} and {b} of a projection lie at one place of the sheet"),
            ),
        })
    };
    let mut sets = DisjointSets::new(raws.len());
    for ends in at.values() {
        if let [(a, _), (b, _)] = ends[..] {
            sets.union(a, b);
        }
    }
    // The ways that leave the start: the piece and whether it is run against its curve.
    let leaving = |i: usize, reversed: bool| {
        let raw = &raws[i];
        let t = if reversed { raw.t1 } else { raw.t0 };
        let tangent = raw
            .curve
            .derivative(t)
            .normalized()
            .map(|u| if reversed { -u } else { u });
        let tangent = tangent.unwrap_or_else(|| {
            inconsistent(
                Vec::new(),
                format!("a piece of a projection is not regular at its end {t}"),
            )
        });
        let place = raw.curve.eval(t);
        let (_, along) = contour.place(place, raw.over);
        let image = tangent - contour.d * tangent.dot(contour.d);
        (along.map_or(0.0, |u| image.dot(u)), tangent.dot(contour.d))
    };
    // True if the way `a` is taken before the way `b` (see the module).
    let before = |a: (f64, f64), b: (f64, f64)| match compare_with_tolerance(a.0, b.0, ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less => false,
        Comparison::Within => !matches!(compare_with_tolerance(a.1, b.1, ANGULAR_RESOLUTION), Comparison::Less),
    };
    let end_of = |g: Option<usize>, raw: &Raw, t: f64| -> ProjectedEnd {
        match g {
            Some(g) => {
                let (bounds, corner) = bounds(world, table, sheet, g);
                ProjectedEnd {
                    at: group(g).position,
                    tol: group(g).tol,
                    bounds,
                    corner,
                }
            }
            None => ProjectedEnd {
                at: raw.curve.eval(t),
                tol: raw.tol,
                bounds: Vec::new(),
                corner: None,
            },
        }
    };
    // Every chain with the key of its start.
    let mut chains: Vec<(Key, Projection)> = Vec::new();
    for members in sets.groups() {
        let of_chain = |ends: &[(usize, usize)]| members.contains(&ends[0].0);
        let groups: Vec<usize> = at.iter().filter(|(_, ends)| of_chain(ends)).map(|(&g, _)| g).collect();
        let ends_of: Vec<usize> = groups.iter().copied().filter(|g| at[g].len() == 1).collect();
        let closed = ends_of.is_empty();
        let mut order_of: Vec<(usize, bool)> = Vec::with_capacity(members.len());
        let key = if groups.is_empty() {
            // One closed piece without a group. At its first point, its least s, its tangent lies along d: s grows both
            // ways, and the way along which h grows leaves.
            let only = members[0];
            let (_, rate_of_h) = leaving(only, false);
            let reversed = match classify(rate_of_h, ANGULAR_RESOLUTION) {
                Comparison::Greater => false,
                Comparison::Less => true,
                Comparison::Within => inconsistent(
                    Vec::new(),
                    "the tangent of a closed piece at its least s lies across the direction".to_string(),
                ),
            };
            order_of.push((only, reversed));
            let raw = &raws[only];
            let start = raw.curve.eval(raw.t0);
            Key {
                s: contour.place(start, raw.over).0,
                h: contour.height(start),
                tol: raw.tol,
            }
        } else {
            let start = if closed {
                first(&mut groups.iter().copied()).expect("a closed chain of several pieces has groups")
            } else {
                first(&mut ends_of.iter().copied()).expect("an open chain has two ends")
            };
            let ways: Vec<(usize, bool)> = at[&start].iter().map(|&(i, end)| (i, end == 1)).collect();
            let mut way = ways[0];
            if let [a, b] = ways[..]
                && !before(leaving(a.0, a.1), leaving(b.0, b.1))
            {
                way = b;
            }
            loop {
                order_of.push(way);
                let (a, b) = raws[way.0]
                    .groups
                    .expect("a piece of a chain of several pieces has ends");
                let next = if way.1 { a } else { b };
                if next == start || at[&next].len() == 1 {
                    break;
                }
                let &(i, end) = at[&next]
                    .iter()
                    .find(|&&(i, _)| i != way.0)
                    .expect("a group of a chain has two pieces");
                way = (i, end == 1);
            }
            keys[&start]
        };
        let pieces = order_of
            .into_iter()
            .map(|(i, reversed)| {
                let raw = &raws[i];
                let (g0, g1) = match raw.groups {
                    Some((a, b)) => (Some(a), Some(b)),
                    None => (None, None),
                };
                let ends = [end_of(g0, raw, raw.t0), end_of(g1, raw, raw.t1)];
                let source = match raw.over {
                    SheetPlace::Segment(k) => k,
                    SheetPlace::Corner(c) => c.min(contour.len() - 1),
                };
                if reversed {
                    let [a, b] = ends;
                    ProjectedPiece {
                        curve: raw.curve.reversed(),
                        t0: -raw.t1,
                        t1: -raw.t0,
                        face: raw.face,
                        pcurve: raw.pcurve.as_ref().map(PCurve::reversed),
                        source,
                        ends: [b, a],
                    }
                } else {
                    ProjectedPiece {
                        curve: raw.curve.clone(),
                        t0: raw.t0,
                        t1: raw.t1,
                        face: raw.face,
                        pcurve: raw.pcurve.clone(),
                        source,
                        ends,
                    }
                }
            })
            .collect();
        chains.push((key, Projection { pieces, closed }));
    }
    // The chain with the first start again and again: an order with a tolerance is no order to sort by.
    let mut ordered = Vec::with_capacity(chains.len());
    while !chains.is_empty() {
        let next = (1..chains.len()).fold(0, |best, i| match order(chains[i].0, chains[best].0) {
            Some(Ordering::Less) => i,
            Some(Ordering::Equal | Ordering::Greater) | None => best,
        });
        ordered.push(chains.remove(next).1);
    }
    Ok(ordered)
}
