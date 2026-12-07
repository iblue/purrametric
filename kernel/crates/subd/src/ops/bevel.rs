//! Bevel: chosen edges replaced by a strip of faces.
//!
//! Around a vertex with chosen edges the faces are the corners (face, vertex) in the order of the fan. Every corner has a
//! level, the number of its two sides that are chosen, and the corner of level 1 or 2 gets a new vertex:
//!
//! | Level of the corner | The new vertex of the corner |
//! |---|---|
//! | 2 | on the bisector of the corner, at the width from both chosen sides |
//! | 1 | on the unchosen side of the corner, at the distance from the vertex at which the point is the width from the chosen side |
//! | 0 | none |
//!
//! A corner of level 0 keeps the vertex where one of its two sides is not shortened. An unchosen edge with a new vertex
//! on it at a vertex is shortened: it ends at the new vertex. The strip of a chosen edge joins the new vertices of the
//! corners of its two faces at both its ends; the new vertices around a vertex are a face if there are three or more.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageVertexId, EdgeIndex, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::measure::has_area_along;
use crate::ops::{Outcome, count, edge_index, size};
use crate::sharpness::{FACE_SIDES_MAX, Sharpness};
use crate::source::GeometrySource;

/// The parameters of the tool Bevel.
///
/// Every chosen edge, which has two faces, is replaced by a strip of `segments` rows of quads. The width is measured in
/// the face from the chosen edge, perpendicular to it.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Debug, PartialEq)]
pub struct BevelParameters {
    /// The edges to bevel: at least one, each with two faces.
    pub edges: Vec<CageEdgeId>,
    /// The width of the bevel on each side of an edge, in millimetres; above the linear resolution.
    pub width: f64,
    /// The number of rows of quads across a strip, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX): the
    /// strip is cut across into equal parts, so that the section is a straight line.
    pub segments: u32,
}

/// The corner of a face at a vertex with chosen edges: the half-edge of the face that leaves the vertex and the one that
/// arrives at it.
#[derive(Clone, Copy, Debug)]
struct Corner {
    face: FaceIndex,
    vertex: VertexIndex,
    leaving: HalfEdgeIndex,
    arriving: HalfEdgeIndex,
}

/// The fewest new vertices around a vertex that are a face: with fewer there is no polygon to cover.
const POLYGON_CORNERS_MIN: usize = 3;

/// The distance from a vertex along an unchosen edge at which a new vertex lies, for the edges that get one near the vertex.
type Distances = BTreeMap<(EdgeIndex, VertexIndex), f64>;

/// The position of the new vertex of every corner of level 2.
type Bisectors = BTreeMap<(FaceIndex, VertexIndex), Vec3>;

/// The state of one bevel: the cage, the chosen edges and the new vertices made so far.
struct Bevel<'a> {
    cage: &'a Cage,
    chosen: BTreeSet<EdgeIndex>,
    corners: Vec<Corner>,
    /// The new vertex of every corner of level 1 or 2.
    corner_vertex: BTreeMap<(FaceIndex, VertexIndex), CageVertexId>,
    /// The new vertex on an unchosen edge near one of its ends: it shortens the edge there.
    edge_point: BTreeMap<(EdgeIndex, VertexIndex), CageVertexId>,
}

impl<'a> Bevel<'a> {
    fn topology(&self) -> &crate::topology::CageTopology {
        self.cage.topology()
    }

    fn is_chosen(&self, half_edge: HalfEdgeIndex) -> bool {
        self.chosen.contains(&self.topology().edge(half_edge))
    }

    /// The number of the two sides of the corner that are chosen.
    fn level(&self, corner: &Corner) -> usize {
        usize::from(self.is_chosen(corner.leaving)) + usize::from(self.is_chosen(corner.arriving))
    }

    /// The unchosen side of a corner of level 1: the half-edge, and the chosen one.
    fn sides(&self, corner: &Corner) -> (HalfEdgeIndex, HalfEdgeIndex) {
        if self.is_chosen(corner.leaving) {
            (corner.arriving, corner.leaving)
        } else {
            (corner.leaving, corner.arriving)
        }
    }

    /// The vertex that shortens an edge at a vertex, if it is shortened there.
    fn shortened(&self, half_edge: HalfEdgeIndex, vertex: VertexIndex) -> Option<CageVertexId> {
        self.edge_point.get(&(self.topology().edge(half_edge), vertex)).copied()
    }

    /// The vertices that replace a corner in its face, in the order the face runs through them: the new vertex of a
    /// corner of level 1 or 2, and for a corner of level 0 the new vertices of the sides that are shortened, with the
    /// vertex itself between them where it is still the end of a side that is not.
    fn replacement(&self, corner: &Corner) -> Vec<CageVertexId> {
        let topology = self.topology();
        if self.level(corner) > 0 {
            return vec![self.corner_vertex[&(corner.face, corner.vertex)]];
        }
        let (before, after) = (
            self.shortened(corner.arriving, corner.vertex),
            self.shortened(corner.leaving, corner.vertex),
        );
        let mut sequence = Vec::with_capacity(3);
        sequence.extend(before);
        if before.is_none() || after.is_none() {
            sequence.push(topology.vertex_id(corner.vertex));
        }
        sequence.extend(after);
        sequence
    }
}

/// Runs the tool Bevel.
///
/// The new vertices of the corners are numbered vertex by vertex (in the order of the vertices of the chosen edges) and
/// around each in the order of its fan; then the vertices across the strips, edge by edge. The faces beside the chosen
/// edges and those at their ends keep their handles and numbers and take their new corners; the strips are new faces, then
/// the faces over the new vertices at a vertex. The pieces of an edge that is shortened keep its tag; the new edges are
/// smooth. The new faces are left selected. A vertex all of whose edges are shortened or chosen is removed (a frozen
/// vertex then fails the operation).
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges, the width and the number of segments.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no edge, [`CageError::UnknownElement`] for an edge the cage does not hold,
/// [`CageError::SizeNotPositive`] with [`Parameter::BevelWidth`] for a width that is not a positive finite number,
/// [`CageError::CountOutOfRange`] with [`Parameter::Segments`] for a number of segments that is 0 or above the most,
/// [`CageError::BevelBoundary`] for a chosen edge with one face, [`CageError::BevelTooLarge`] naming a chosen edge if the
/// width does not fit: a new vertex would lie at or beyond the other end of the edge it lies on (or beyond the new vertex
/// from that end), the sides of a corner are parallel, or a face beside a chosen edge would turn over,
/// [`CageError::FaceWithoutNormal`] for a face beside a chosen edge without area, [`CageError::FaceTooManyCorners`]
/// for a face that would get more than the most corners, and the violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O((chosen edges + vertices at their ends) · valence · segments) and the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &BevelParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let width = size(parameters.width, Parameter::BevelWidth)?;
    let segments = count(parameters.segments, Parameter::Segments)?;
    let topology = cage.topology();
    let chosen = parameters
        .edges
        .iter()
        .map(|&edge| edge_index(cage, edge))
        .collect::<Result<BTreeSet<EdgeIndex>, _>>()?;
    if chosen.is_empty() {
        return Err(CageError::EmptySelection);
    }
    for &edge in &chosen {
        if topology.is_boundary_edge(edge) {
            return Err(CageError::BevelBoundary(topology.edge_id(edge)));
        }
    }
    let affected: BTreeSet<VertexIndex> = chosen.iter().flat_map(|&edge| topology.edge_ends(edge)).collect();
    let mut corners = Vec::new();
    for &vertex in &affected {
        for h in topology.fan(vertex) {
            corners.push(Corner {
                face: topology.face(h),
                vertex,
                leaving: h,
                arriving: topology.prev(h),
            });
        }
    }
    let mut bevel = Bevel {
        cage,
        chosen,
        corners,
        corner_vertex: BTreeMap::new(),
        edge_point: BTreeMap::new(),
    };

    let mut builder = CageBuilder::new(cage);
    let (distances, bisectors) = bevel.measure(width)?;
    bevel.create_corner_vertices(&mut builder, &distances, &bisectors);
    let rows = bevel.create_rows(&mut builder, segments);
    let (end_edges, strips) = (rows.end_edges, rows.strips);

    // The faces at the vertices take their new corners.
    let corner_of: BTreeMap<(FaceIndex, VertexIndex), Corner> = bevel
        .corners
        .iter()
        .map(|&corner| ((corner.face, corner.vertex), corner))
        .collect();
    let faces: BTreeSet<FaceIndex> = bevel.corners.iter().map(|corner| corner.face).collect();
    let mut selection = Elements::default();
    for &face in &faces {
        let mut new_corners: Vec<CageVertexId> = Vec::new();
        for h in topology.face_half_edges(face) {
            let vertex = topology.origin(h);
            match corner_of.get(&(face, vertex)) {
                Some(corner) => new_corners.extend(bevel.replacement(corner)),
                None => new_corners.push(topology.vertex_id(vertex)),
            }
        }
        let new_corners = along_end_edges(&new_corners, &end_edges);
        let id = topology.face_id(face);
        if new_corners.len() > FACE_SIDES_MAX {
            return Err(CageError::FaceTooManyCorners(id));
        }
        bevel.check_not_turned_over(builder.cage(), face, &new_corners)?;
        builder.replace_face(id, &new_corners);
    }
    for strip in &strips {
        selection.faces.push(builder.add_face(strip));
    }
    // The new vertices around a vertex are a face if there are three or more.
    for &vertex in &affected {
        let around = bevel.vertex_polygon(vertex);
        if around.len() >= POLYGON_CORNERS_MIN {
            let around = along_end_edges(&around, &end_edges);
            if around.len() > FACE_SIDES_MAX {
                return Err(CageError::FaceTooManyCorners(
                    topology.face_id(bevel.corners_of(vertex)[0].face),
                ));
            }
            selection.faces.push(builder.add_face(&around));
        }
    }
    bevel.tag_shortened_edges(&mut builder);
    Outcome::checked(builder.finish(), selection)
}

/// What the strips of a bevel are made of.
struct Rows {
    /// The vertices across a strip at its ends, between the new vertices of the two corners: for the pair of vertices (the
    /// smaller handle first), the first of the pair as seen from the first corner and the vertices between them from it.
    end_edges: BTreeMap<(CageVertexId, CageVertexId), (CageVertexId, Vec<CageVertexId>)>,
    /// The corners of every strip, in the order of the chosen edges.
    strips: Vec<Vec<CageVertexId>>,
}

/// The vertices of `corners` with those across the ends of the strips inserted between the neighbours they lie between.
fn along_end_edges(
    corners: &[CageVertexId],
    end_edges: &BTreeMap<(CageVertexId, CageVertexId), (CageVertexId, Vec<CageVertexId>)>,
) -> Vec<CageVertexId> {
    let n = corners.len();
    let mut along = Vec::with_capacity(n);
    for (k, &from) in corners.iter().enumerate() {
        let to = corners[(k + 1) % n];
        along.push(from);
        let key = if from < to { (from, to) } else { (to, from) };
        if let Some((first, between)) = end_edges.get(&key) {
            if *first == from {
                along.extend(between.iter().copied());
            } else {
                along.extend(between.iter().rev().copied());
            }
        }
    }
    along
}

impl Bevel<'_> {
    fn corners_of(&self, vertex: VertexIndex) -> Vec<Corner> {
        self.corners
            .iter()
            .copied()
            .filter(|corner| corner.vertex == vertex)
            .collect()
    }

    /// The distances along the unchosen sides of the corners of level 1 and the positions of the corners of level 2.
    ///
    /// A corner of level 1 asks for a point on its unchosen side at the distance from the vertex where it is the width
    /// away from the chosen side, the width over the sine of the angle between the two sides; two corners that ask for a
    /// point on the same side near the same vertex share it, at the mean of the distances.
    ///
    /// # Errors
    /// [`CageError::BevelTooLarge`] for sides that are parallel, or where the points of an edge do not fit on it, and for
    /// a corner of level 2 whose sides turn back on each other.
    fn measure(&self, width: f64) -> Result<(Distances, Bisectors), CageError> {
        let (cage, topology) = (self.cage, self.topology());
        let mut asked: BTreeMap<(EdgeIndex, VertexIndex), Vec<(f64, CageEdgeId)>> = BTreeMap::new();
        let mut bisectors = Bisectors::new();
        for corner in &self.corners {
            let level = self.level(corner);
            if level == 1 {
                let (unchosen, chosen) = self.sides(corner);
                let chosen_edge = topology.edge_id(topology.edge(chosen));
                let along = |h: HalfEdgeIndex| {
                    let (a, b) = (topology.origin(h), topology.target(h));
                    let vector = if a == corner.vertex {
                        cage.position_at(b) - cage.position_at(a)
                    } else {
                        cage.position_at(a) - cage.position_at(b)
                    };
                    vector.normalized().ok_or(CageError::BevelTooLarge(chosen_edge))
                };
                let (toward_chosen, toward_unchosen) = (along(chosen)?, along(unchosen)?);
                let sine = toward_chosen.cross(toward_unchosen).length();
                if classify(sine, ANGULAR_RESOLUTION) != Comparison::Greater {
                    return Err(CageError::BevelTooLarge(chosen_edge));
                }
                asked
                    .entry((topology.edge(unchosen), corner.vertex))
                    .or_default()
                    .push((width / sine, chosen_edge));
            } else if level == 2 {
                let at = |h: HalfEdgeIndex| {
                    cage.inward_direction(h)
                        .ok_or(CageError::FaceWithoutNormal(topology.face_id(topology.face(h))))
                };
                let (m1, m2) = (at(corner.leaving)?, at(corner.arriving)?);
                let denominator = 1.0 + m1.dot(m2);
                if classify(denominator, ANGULAR_RESOLUTION) != Comparison::Greater {
                    return Err(CageError::BevelTooLarge(
                        topology.edge_id(topology.edge(corner.leaving)),
                    ));
                }
                bisectors.insert(
                    (corner.face, corner.vertex),
                    cage.position_at(corner.vertex) + (m1 + m2) * (width / denominator),
                );
            }
        }
        let distances: Distances = asked
            .iter()
            .map(|(&key, list)| (key, list.iter().map(|&(d, _)| d).sum::<f64>() / list.len() as f64))
            .collect();
        // The points on an edge from its two ends must lie on it, apart.
        for (&(edge, from), &distance) in &distances {
            let [a, b] = topology.edge_ends(edge);
            let length = cage.position_at(a).dist(cage.position_at(b));
            let other = if from == a { b } else { a };
            let reach = distance + distances.get(&(edge, other)).copied().unwrap_or(0.0);
            if compare_with_tolerance(reach, length, LINEAR_RESOLUTION) != Comparison::Less {
                return Err(CageError::BevelTooLarge(asked[&(edge, from)][0].1));
            }
        }
        Ok((distances, bisectors))
    }

    /// Creates the new vertices of the corners and the points that shorten the unchosen edges, vertex by vertex and in the
    /// order of the fan around each.
    fn create_corner_vertices(&mut self, builder: &mut CageBuilder, distances: &Distances, bisectors: &Bisectors) {
        let (cage, topology) = (self.cage, self.cage.topology());
        for corner in self.corners.clone() {
            match self.level(&corner) {
                2 => {
                    let at = bisectors[&(corner.face, corner.vertex)];
                    self.corner_vertex
                        .insert((corner.face, corner.vertex), builder.add_vertex(at));
                }
                1 => {
                    let (unchosen, _) = self.sides(&corner);
                    let edge = topology.edge(unchosen);
                    let key = (edge, corner.vertex);
                    let vertex = match self.edge_point.get(&key) {
                        Some(&existing) => existing,
                        None => {
                            let far = topology.other_end(edge, corner.vertex);
                            let direction = (cage.position_at(far) - cage.position_at(corner.vertex))
                                .normalized()
                                .expect("an edge that took a distance has a length");
                            let at = cage.position_at(corner.vertex) + direction * distances[&key];
                            let vertex = builder.add_vertex(at);
                            self.edge_point.insert(key, vertex);
                            vertex
                        }
                    };
                    self.corner_vertex.insert((corner.face, corner.vertex), vertex);
                }
                _ => {}
            }
        }
    }

    /// Creates the vertices across the strips and lists their corners: for every chosen edge the quads between the new
    /// vertices of the corners of its two faces at its two ends, cut into `segments` rows.
    fn create_rows(&self, builder: &mut CageBuilder, segments: usize) -> Rows {
        let topology = self.cage.topology();
        let mut end_edges: BTreeMap<(CageVertexId, CageVertexId), (CageVertexId, Vec<CageVertexId>)> = BTreeMap::new();
        let mut strips = Vec::new();
        for &edge in &self.chosen {
            let h = topology.edge_half_edge(edge);
            let t = topology.twin(h).expect("a chosen edge has two faces");
            let (u, v) = (topology.origin(h), topology.target(h));
            let (face_a, face_b) = (topology.face(h), topology.face(t));
            let ends = [
                (self.corner_vertex[&(face_a, v)], self.corner_vertex[&(face_b, v)]),
                (self.corner_vertex[&(face_a, u)], self.corner_vertex[&(face_b, u)]),
            ];
            // The vertices across the strip at each end, from the first face to the second, ends included.
            let mut across: Vec<Vec<CageVertexId>> = Vec::with_capacity(2);
            for &(from, to) in &ends {
                let key = if from < to { (from, to) } else { (to, from) };
                let between = match end_edges.get(&key) {
                    Some((first, between)) => {
                        if *first == from {
                            between.clone()
                        } else {
                            between.iter().rev().copied().collect()
                        }
                    }
                    None => {
                        let (a, b) = (cage_position(builder, from), cage_position(builder, to));
                        let between: Vec<CageVertexId> = (1..segments)
                            .map(|row| builder.add_vertex(a + (b - a) * (row as f64 / segments as f64)))
                            .collect();
                        end_edges.insert(key, (from, between.clone()));
                        between
                    }
                };
                let mut line = vec![from];
                line.extend(between);
                line.push(to);
                across.push(line);
            }
            let [at_v, at_u] = [&across[0], &across[1]];
            for row in 0..segments {
                strips.push(vec![at_v[row], at_u[row], at_u[row + 1], at_v[row + 1]]);
            }
        }
        Rows { end_edges, strips }
    }

    /// The new vertices around a vertex, in the order that goes round it the way its faces run: the replacements of the
    /// corners of the fan, last face first, with a vertex that two neighbouring replacements end and begin with once.
    fn vertex_polygon(&self, vertex: VertexIndex) -> Vec<CageVertexId> {
        let mut around: Vec<CageVertexId> = Vec::new();
        for corner in self.corners_of(vertex) {
            // A face runs through its corner clockwise about the vertex; the face over the corners runs the other way.
            around.extend(self.replacement(&corner).into_iter().rev());
        }
        around.dedup();
        while around.len() > 1 && around.first() == around.last() {
            around.pop();
        }
        around
    }

    /// Checks that a face that takes new corners keeps its orientation: the area of its new corners along its old normal
    /// is positive.
    ///
    /// # Errors
    /// [`CageError::BevelTooLarge`] naming a chosen edge of the face, [`CageError::FaceWithoutNormal`].
    fn check_not_turned_over(&self, built: &Cage, face: FaceIndex, corners: &[CageVertexId]) -> Result<(), CageError> {
        let (cage, topology) = (self.cage, self.cage.topology());
        let Some(chosen_side) = topology.face_half_edges(face).find(|&h| self.is_chosen(h)) else {
            return Ok(());
        };
        let normal = cage
            .face_normal(face)
            .ok_or(CageError::FaceWithoutNormal(topology.face_id(face)))?;
        let positions: Vec<Vec3> = corners.iter().map(|&v| built.vertex(v).position()).collect();
        if !has_area_along(&positions, normal) {
            return Err(CageError::BevelTooLarge(topology.edge_id(topology.edge(chosen_side))));
        }
        Ok(())
    }

    /// Gives the pieces of every shortened edge the tag of the edge.
    fn tag_shortened_edges(&self, builder: &mut CageBuilder) {
        let (cage, topology) = (self.cage, self.cage.topology());
        let shortened: BTreeSet<EdgeIndex> = self.edge_point.keys().map(|&(edge, _)| edge).collect();
        for edge in shortened {
            let tag = cage.edge(topology.edge_id(edge)).sharpness();
            if tag == Sharpness::Smooth {
                continue;
            }
            let [a, b] = topology.edge_ends(edge);
            let mut chain = vec![topology.vertex_id(a)];
            chain.extend(self.edge_point.get(&(edge, a)).copied());
            chain.extend(self.edge_point.get(&(edge, b)).copied());
            chain.push(topology.vertex_id(b));
            for pair in chain.windows(2) {
                if let Some(piece) = builder.edge_between(pair[0], pair[1]) {
                    builder.set_sharpness(piece, tag);
                }
            }
        }
    }
}

/// The position of a vertex the builder holds.
fn cage_position(builder: &CageBuilder, vertex: CageVertexId) -> Vec3 {
    builder.cage().vertex(vertex).position()
}

#[cfg(test)]
#[path = "bevel_tests.rs"]
mod tests;
