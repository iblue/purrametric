//! Offset Edges: new edges beside selected edges, in the faces beside them.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{Comparison, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, Vec3, compare_with_tolerance, larger_exact};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::ops::splits::EdgeSplits;
use crate::ops::{Outcome, edge_index, face_index, open_ratio};
use crate::sharpness::FACE_SIDES_MAX;
use crate::source::GeometrySource;

/// The ratio at which two splits that come from the two ends of one edge meet: the middle.
const MEETING: f64 = 0.5;

/// Which faces beside the chosen edges are offset.
#[derive(Clone, Debug, PartialEq)]
pub enum OffsetSide {
    /// The faces on both sides of every chosen edge; a boundary edge has one.
    Both,
    /// The listed faces: of every chosen edge the sides that are in the list. Every chosen edge must have a face in it.
    Faces(Vec<CageFaceId>),
}

/// The parameters of the tool Offset Edges.
///
/// In every face beside a chosen edge (on the chosen sides) a new edge is made parallel to the chosen edge: it joins the
/// points that lie at the ratio from the chosen edge on the two sides of the face next to it, counted from the ends of
/// the chosen edge. The face is split along it into a strip next to the chosen edge and what remains. Where a face has
/// several chosen sides in a row (a chain that turns a corner of the face) the new edges of its sides meet where the lines
/// through them cross; where it has chosen sides that are not in a row, each run is offset on its own.
///
/// Where chosen edges are neighbours in a chain and the faces beside them share a side, the point on that side is the
/// same vertex for both: the new edges join. Where a chain ends inside the surface, the face beyond its last chosen edge
/// is not offset, and gets the end of the new edge as a corner on its side: a quad becomes a face of five sides.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Debug, PartialEq)]
pub struct OffsetEdgesParameters {
    /// The edges to offset: at least one.
    pub edges: Vec<CageEdgeId>,
    /// The distance as a ratio of the faces beside, strictly between 0 and 1.
    pub ratio: f64,
    /// Which faces beside the edges are offset.
    pub side: OffsetSide,
}

/// A run of chosen sides of a face: the sides from position `start` on, `length` of them, counted round the face.
#[derive(Clone, Copy, Debug)]
struct Run {
    start: usize,
    length: usize,
}

/// A face that is offset, with its sides in order and its runs of chosen sides.
struct Offset {
    face: FaceIndex,
    sides: Vec<HalfEdgeIndex>,
    runs: Vec<Run>,
}

/// A side next to a run, and the vertex of it that the run's end lies at: the point of the offset is taken from there.
#[derive(Clone, Copy, Debug)]
struct Beside {
    side: HalfEdgeIndex,
    from: VertexIndex,
}

/// Runs the tool Offset Edges.
///
/// The new vertices on the sides next to the runs are numbered first, in the order of the faces and, in a face, of its
/// runs (the one before the run, then the one after it), then the vertices where the new edges of a run's sides cross, in
/// the same order. The part of a face that remains keeps its handle and number, the strips are new faces. The two halves of
/// a side that got a vertex keep its tag; the new edges are smooth and left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges, the ratio and the sides.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no edge, [`CageError::UnknownElement`] for an edge or face the cage does not hold,
/// [`CageError::NotFinite`] or [`CageError::RatioOutOfRange`] with [`Parameter::Ratio`] for a ratio that is not strictly
/// between 0 and 1, [`CageError::NoFaceBeside`] for a chosen edge none of whose faces is chosen,
/// [`CageError::OffsetFace`] for a face all of whose sides are chosen, or whose new edges for two sides in a row run
/// parallel, [`CageError::OffsetTooLarge`] for a side that gets points from both its ends that would meet or pass each
/// other (the ratio is a half or more), [`CageError::FaceTooManyCorners`] for a face that would get more than the most
/// corners, and the violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O(chosen edges · valence) and the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &OffsetEdgesParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let ratio = open_ratio(parameters.ratio, Parameter::Ratio)?;
    let topology = cage.topology();
    let mut edges = parameters
        .edges
        .iter()
        .map(|&edge| edge_index(cage, edge))
        .collect::<Result<Vec<EdgeIndex>, _>>()?;
    edges.sort_unstable();
    edges.dedup();
    if edges.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let wanted: Option<BTreeSet<FaceIndex>> = match &parameters.side {
        OffsetSide::Both => None,
        OffsetSide::Faces(faces) => Some(
            faces
                .iter()
                .map(|&face| face_index(cage, face))
                .collect::<Result<_, _>>()?,
        ),
    };

    // The faces beside the chosen edges, and for each the half-edges of its chosen sides.
    let mut chosen: BTreeMap<FaceIndex, BTreeSet<HalfEdgeIndex>> = BTreeMap::new();
    for &edge in &edges {
        let first = topology.edge_half_edge(edge);
        let mut found = false;
        for h in std::iter::once(first).chain(topology.twin(first)) {
            let face = topology.face(h);
            if wanted.as_ref().is_none_or(|faces| faces.contains(&face)) {
                chosen.entry(face).or_default().insert(h);
                found = true;
            }
        }
        if !found {
            return Err(CageError::NoFaceBeside(topology.edge_id(edge)));
        }
    }
    let offsets = chosen
        .into_iter()
        .map(|(face, sides)| Offset::new(cage, face, &sides))
        .collect::<Result<Vec<_>, _>>()?;

    // The points on the sides next to the runs: one for every side and end it is taken from.
    let mut builder = CageBuilder::new(cage);
    let mut splits = EdgeSplits::new();
    let mut points: BTreeMap<(EdgeIndex, VertexIndex), CageVertexId> = BTreeMap::new();
    for offset in &offsets {
        for run in &offset.runs {
            for beside in offset.beside(topology, run) {
                let edge = topology.edge(beside.side);
                if points.contains_key(&(edge, beside.from)) {
                    continue;
                }
                let (origin, target) = (
                    cage.position_at(topology.origin(beside.side)),
                    cage.position_at(topology.target(beside.side)),
                );
                let toward_other = if topology.origin(beside.side) == beside.from {
                    target - origin
                } else {
                    origin - target
                };
                let vertex = builder.add_vertex(cage.position_at(beside.from) + toward_other * ratio);
                points.insert((edge, beside.from), vertex);
                let first_end = topology.edge_ends(edge)[0];
                splits.insert(edge, if first_end == beside.from { ratio } else { 1.0 - ratio }, vertex);
            }
        }
    }
    // Two points on one side, from its two ends, must not meet or pass each other.
    for edge in splits.edges() {
        if splits.on_edge(edge).len() > 1
            && compare_with_tolerance(ratio, MEETING, PARAMETER_RESOLUTION) != Comparison::Less
        {
            return Err(CageError::OffsetTooLarge(topology.edge_id(edge)));
        }
    }
    // The vertices where the new edges of two sides in a row cross.
    let mut crossings: Vec<Vec<Vec<CageVertexId>>> = Vec::with_capacity(offsets.len());
    for offset in &offsets {
        let mut per_run = Vec::with_capacity(offset.runs.len());
        for run in &offset.runs {
            let at = offset.crossings(cage, run, ratio)?;
            per_run.push(
                at.into_iter()
                    .map(|point| builder.add_vertex(point))
                    .collect::<Vec<_>>(),
            );
        }
        crossings.push(per_run);
    }

    // Every offset face becomes what remains of it and a strip for every run.
    let mut rebuilt = BTreeSet::new();
    let mut polylines: Vec<Vec<CageVertexId>> = Vec::new();
    for (offset, crossing) in offsets.iter().zip(&crossings) {
        let ring = splits.corners(cage, offset.face);
        let corner = |at: usize| topology.vertex_id(topology.origin(offset.sides[at % offset.sides.len()]));
        let mut strips: Vec<Vec<CageVertexId>> = Vec::with_capacity(offset.runs.len());
        let mut inside: BTreeSet<CageVertexId> = BTreeSet::new();
        for (run, middle) in offset.runs.iter().zip(crossing) {
            let [before, after] = offset.beside(topology, run);
            let start = points[&(topology.edge(before.side), before.from)];
            let end = points[&(topology.edge(after.side), after.from)];
            let first = ring
                .iter()
                .position(|&c| c == corner(run.start))
                .expect("a corner of the face");
            let last = ring
                .iter()
                .position(|&c| c == corner(run.start + run.length))
                .expect("a corner of the face");
            let span = (last + ring.len() - first) % ring.len();
            let mut strip: Vec<CageVertexId> = (0..=span).map(|k| ring[(first + k) % ring.len()]).collect();
            inside.extend(strip.iter().copied());
            strip.push(end);
            strip.extend(middle.iter().rev().copied());
            strip.push(start);
            strips.push(strip);
            polylines.push(
                std::iter::once(start)
                    .chain(middle.iter().copied())
                    .chain(std::iter::once(end))
                    .collect(),
            );
        }
        let mut remainder: Vec<CageVertexId> = Vec::with_capacity(ring.len());
        for &c in &ring {
            if let Some(at) = offset.runs.iter().position(|run| corner(run.start) == c) {
                remainder.extend(crossing[at].iter().copied());
            }
            if !inside.contains(&c) {
                remainder.push(c);
            }
        }
        let id = topology.face_id(offset.face);
        if remainder.len() > FACE_SIDES_MAX || strips.iter().any(|strip| strip.len() > FACE_SIDES_MAX) {
            return Err(CageError::FaceTooManyCorners(id));
        }
        builder.replace_face(id, &remainder);
        for strip in &strips {
            builder.add_face(strip);
        }
        rebuilt.insert(offset.face);
    }
    splits.insert_into_faces(cage, &mut builder, &rebuilt)?;
    splits.tag_pieces(cage, &mut builder, |tag| tag);

    let mut selection = Elements::default();
    for polyline in &polylines {
        for pair in polyline.windows(2) {
            selection.edges.push(
                builder
                    .edge_between(pair[0], pair[1])
                    .expect("the strip of a run has the new edges of its polyline as sides"),
            );
        }
    }
    Outcome::checked(builder.finish(), selection)
}

impl Offset {
    /// The offset of a face for the chosen half-edges of its sides.
    ///
    /// # Errors
    /// [`CageError::OffsetFace`] if every side of the face is chosen.
    fn new(cage: &Cage, face: FaceIndex, chosen: &BTreeSet<HalfEdgeIndex>) -> Result<Offset, CageError> {
        let topology = cage.topology();
        let sides: Vec<HalfEdgeIndex> = topology.face_half_edges(face).collect();
        let n = sides.len();
        let picked: Vec<bool> = sides.iter().map(|h| chosen.contains(h)).collect();
        if picked.iter().all(|&p| p) {
            return Err(CageError::OffsetFace(topology.face_id(face)));
        }
        let mut runs = Vec::new();
        for start in 0..n {
            if picked[start] && !picked[(start + n - 1) % n] {
                let length = (0..n).take_while(|&k| picked[(start + k) % n]).count();
                runs.push(Run { start, length });
            }
        }
        Ok(Offset { face, sides, runs })
    }

    /// The side before a run and the side after it, each with the vertex its point is taken from: the end of the run.
    fn beside(&self, topology: &crate::topology::CageTopology, run: &Run) -> [Beside; 2] {
        let n = self.sides.len();
        let before = self.sides[(run.start + n - 1) % n];
        let after = self.sides[(run.start + run.length) % n];
        [
            Beside {
                side: before,
                from: topology.origin(self.sides[run.start]),
            },
            Beside {
                side: after,
                from: topology.origin(after),
            },
        ]
    }

    /// The points where the new edges of two chosen sides in a row of a run cross, in the order of the run.
    ///
    /// The new edge of a chosen side is the line through the points at the ratio on the two sides next to it, counted
    /// from its ends; two such lines of sides in a row meet where they are nearest to each other.
    ///
    /// # Errors
    /// [`CageError::OffsetFace`] if two of the lines are parallel within the linear resolution over their length.
    fn crossings(&self, cage: &Cage, run: &Run, ratio: f64) -> Result<Vec<Vec3>, CageError> {
        let topology = cage.topology();
        let n = self.sides.len();
        if run.length < 2 {
            return Ok(Vec::new());
        }
        // The corners of the run, and the corners of the sides before and after it.
        let v: Vec<Vec3> = (0..=run.length)
            .map(|j| cage.position_at(topology.origin(self.sides[(run.start + j) % n])))
            .collect();
        let before = cage.position_at(topology.origin(self.sides[(run.start + n - 1) % n]));
        let after = cage.position_at(topology.target(self.sides[(run.start + run.length) % n]));
        let lines: Vec<(Vec3, Vec3)> = (0..run.length)
            .map(|j| {
                let previous = if j == 0 { before } else { v[j - 1] };
                let next = if j + 1 == run.length { after } else { v[j + 2] };
                let from = v[j] + (previous - v[j]) * ratio;
                let to = v[j + 1] + (next - v[j + 1]) * ratio;
                (from, to - from)
            })
            .collect();
        let degenerate = || CageError::OffsetFace(topology.face_id(self.face));
        let mut points = Vec::with_capacity(run.length - 1);
        for pair in lines.windows(2) {
            let ((pa, da), (pb, db)) = (pair[0], pair[1]);
            let (Some(ua), Some(ub)) = (da.normalized(), db.normalized()) else {
                return Err(degenerate());
            };
            let size = larger_exact(da.length(), db.length(), "both are lengths of lines of the same face");
            if ua.is_parallel_within(ub, size, LINEAR_RESOLUTION) {
                return Err(degenerate());
            }
            let (s, t) = Vec3::nearest_on_lines(pa, da, pb, db);
            points.push((pa + da * s + (pb + db * t)) * 0.5);
        }
        Ok(points)
    }
}

#[cfg(test)]
#[path = "offset_edges_tests.rs"]
mod tests;
