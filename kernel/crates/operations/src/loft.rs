//! The loft through planar sections: a solid from a stack of planar sheets, one per section, with two caps and one
//! side face per matched piece through all sections ([`crate::OperationsWorld::loft`]). This module holds the matching
//! of the sections, steps 1 to 7 below: which piece of each section runs into which piece of the next, and where a
//! section is split so that every section has as many pieces as the richest one. The surfaces, their checks and the
//! cells of the result, steps 8 to 10, are built from it in [`build`].
//!
//! 1. **Profiles:** per sheet its profile ([`profile`]), the centroid of the area of every loop and of the face.
//! 2. **Course:** per section the direction of the loft there, from the centroid of the section before to that of the
//!    section after it (at the ends to the only neighbour). A section whose plane contains it fails; a section whose
//!    normal points against it is read backwards, so that all loops run the same way about the loft. A section that
//!    does not lie surely beyond the minimum size from the plane of the section before fails.
//! 3. **Loops:** outer to outer, a hole to the hole of the section before with the nearest centroid across the
//!    course, relative to the centroids of the sections.
//! 4. **Reference:** the section of the start vertex, or the first section with vertices from the start of its loop;
//!    without vertices section 0 from the start of its curve. From there section by section to both sides.
//! 5. **Equal counts:** in order, with the shift of the least sum of distances relative to the centroids of the loops
//!    across the course.
//! 6. **Split points:** a ring against points in as many arcs of equal parameter length, from the point of the ring
//!    nearest to the start of its neighbour; two rings seam on seam; a poorer loop against a richer one by the nearest
//!    fraction of the arc length from the pair of starts, every piece of the poorer one split into equal parameter
//!    parts.
//! 7. **Splitting:** the sheets split at the split points ([`OperationsWorld::split_edges`]).
//!
//! Decisions: the vertices of a loop are matched relative to the centroid of the area of their own loop, so that a
//! hole that moves within its section is matched as an outer loop that moves is; the course and the holes relative to
//! the centroids of the sections. A section is the area centroid of its face, defined for every section, also for
//! planes that are not parallel and for rings.
//!
//! **Cost:** per pair of neighbouring sections O(m²) for equal counts (m shifts of m distances each) and O(m) for
//! unequal ones (the fractions of both loops merged as two sorted lists); per loop an area integral for its centroid;
//! a `split_edge` per split point.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, MODEL_EXTENT, TARGET_DIVISOR, Vec3, compare_exact,
    compare_with_tolerance, first_of_least, larger_exact, part_bounds, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, LaneId, VertexId, World};

use crate::prelude::*;
use crate::product::{Profile, profile, tolerance};
use crate::{EdgeSplit, SweepEnd};

/// The accuracy of the integrals of the area of a loop for its centroid, relative to the square of the diagonal of
/// the box of the loop: the linear resolution over the extent of the model space, [`TARGET_DIVISOR`] below it, as
/// fine as a coordinate in the model space supports. The centroid only orders and directs (the course of the loft,
/// the nearest hole, the distances of matched vertices), so it needs no more than to lie well within the linear
/// resolution. Depends on the linear resolution and the model space.
const CENTROID_TARGET: f64 = LINEAR_RESOLUTION / MODEL_EXTENT / TARGET_DIVISOR;

/// Why a loft fails. Sections that are no planar sheets, a start that lies on none of them and a face the callback
/// leaves unnamed are violated preconditions, bugs of the caller, not failures. The numbers are indices of sections in
/// the order of the loft, or of matched pieces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoftError {
    /// The plane of this section contains the direction of the loft there, or the loft has no direction there (its
    /// neighbours have one centroid).
    SectionAlongLoft(u32),
    /// This section has another number of loops than the one before.
    LoopCountMismatch(u32),
    /// Two holes of this section lie as near to a hole of the section before, within the tolerance, or two of its
    /// holes are nearest to the same hole there.
    HolesAmbiguous(u32),
    /// The centroid of this section lies within the minimum size of the plane of the section before.
    TooShort(u32),
    /// Splitting this section gives a piece shorter than the minimum size.
    PieceTooShort(u32),
    /// Two vertices of this section fall to the same vertex of its richer neighbour, or one to the vertex that its
    /// start is matched to.
    MatchAmbiguous(u32),
    /// The side faces leave this cap to both sides.
    Reverses(SweepEnd),
    /// The side face of this matched piece is not regular. The pieces are numbered through the chains of loops, the
    /// outer loop first, each from the piece at its start.
    Folds(u32),
    /// The curve of a section in the parameter plane of the side face of this matched piece does not converge: the fit
    /// that a cubic map needs, where every section is smooth at an end of the piece. Numbered as for `Folds`.
    ///
    /// Deviation: a variant of its own for the failure of [`pm_geometric_algorithms::loft`]. It is no fold and no
    /// failure of the matching, and naming it as one of them would send the user looking for the wrong cause.
    NotConverged(u32),
    /// Two faces of the result cut each other.
    CrossesItself,
}

/// What an object of a loft arises from. The IDs are those of the section sheets, which lie in the same world; the
/// sections are in the order of the loft, and the edges and vertices of the sheets are those after splitting.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LoftCell<'a> {
    /// A side face: per section, in order, the edge of the piece it runs through.
    Side(&'a [EdgeId]),
    /// A cap: the face of the first or the last section.
    Cap(FaceId, SweepEnd),
    /// A side edge: per section the vertex or the split point it runs through.
    Rail(&'a [VertexId]),
    /// The copy of an edge of the first or the last section.
    EdgeCopy(EdgeId, SweepEnd),
    /// The copy of a vertex of the first or the last section.
    VertexCopy(VertexId, SweepEnd),
}

/// A section of a loft as the matching reads it.
///
/// Decision: the centroids are read here, not with the profile ([`Profile`]), which the sweep shares and which needs
/// no integral of an area there.
///
/// Invariant: `loop_centroids` has one entry per loop of the profile, in its order; `outer` is the place of the outer
/// loop there. Established by [`read_section`].
pub(crate) struct Section {
    /// The sheet of the section.
    pub(crate) body: BodyId,
    /// Its profile; read again after splitting.
    pub(crate) profile: Profile,
    /// The tolerance of the decisions about it ([`tolerance`]).
    pub(crate) tol: f64,
    /// The centroid of the area of its face.
    pub(crate) centroid: Vec3,
    /// Per loop of the face the centroid of the area the loop encloses.
    pub(crate) loop_centroids: Vec<Vec3>,
    /// The place of the outer loop among the loops of the face.
    pub(crate) outer: usize,
}

/// How the loft runs through a section.
///
/// Invariant: `direction` has length 1. Established by [`courses`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Course {
    /// The direction of the loft at the section: from the centroid of the section before to that of the section
    /// after, at the ends to the only neighbour.
    pub(crate) direction: Vec3,
    /// The normal of the section points against `direction`: its loops are read backwards, so that all loops of all
    /// sections run counterclockwise about the direction of the loft.
    pub(crate) reversed: bool,
}

/// Where a piece of a loop being matched begins.
///
/// Invariant: a `Vertex` is the vertex of the edge of its piece at the start of the piece; `Seam` begins only the one
/// piece of a ring that is not split. Established by [`read_loop`], [`split_piece`] and [`split_ring`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// At a vertex of the sheet.
    Vertex(VertexId),
    /// At the start of the curve of a ring edge, which has no vertex.
    Seam,
    /// Inside an edge, where the sheet is split.
    Split,
}

/// A piece of a loop being matched: a range of an edge, run in the direction in which the loop is read.
///
/// Invariant: `from` and `to` lie in the range of the edge (for a ring edge up to a period beyond it), `from` < `to`
/// for `Along` and `from` > `to` for `Against`. Established by [`read_loop`] and kept by every split.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece {
    /// The edge of the sheet.
    edge: EdgeId,
    /// `Along`: the loop is read along the curve of the edge.
    direction: Direction,
    /// The parameter where the piece begins.
    from: f64,
    /// The parameter where it ends.
    to: f64,
    /// What lies where it begins.
    start: Place,
}

/// A matched piece of one section after splitting: an edge of the sheet, whole, and how the loft runs through it.
///
/// Invariant: `range` is the range of the edge, ordered by `direction`. Established by [`split`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MatchedPiece {
    /// The edge of the sheet after splitting.
    pub(crate) edge: EdgeId,
    /// `Along`: the loft runs through the edge along its curve, from the start of the piece to its end about the
    /// direction of the loft.
    pub(crate) direction: Direction,
    /// The parameters of the curve at the start and the end of the piece in that direction.
    pub(crate) range: (f64, f64),
}

/// The pieces of one chain of loops matched across all sections.
///
/// Invariant: every entry of `pieces` and of `rails` has one entry per section; rail i runs through the vertices at
/// the start of piece i; `rails` is empty for a chain of rings and has one entry per piece otherwise. Established by
/// [`split`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct MatchedLoop {
    /// Per matched piece, per section in the order of the loft, the piece of that section.
    pub(crate) pieces: Vec<Vec<MatchedPiece>>,
    /// Per side edge, per section, the vertex it runs through.
    pub(crate) rails: Vec<Vec<VertexId>>,
}

/// The sections of a loft matched and split.
///
/// Invariant: `sections` has one entry per section; `loops` holds the outer chain first, then the chains of the holes
/// in the order of the holes of section 0. Established by [`match_sections`].
pub(crate) struct Matching {
    /// The sections, their profiles read after splitting.
    pub(crate) sections: Vec<Section>,
    /// The matched chains of loops.
    pub(crate) loops: Vec<MatchedLoop>,
}

/// The index of a section or a piece in an error.
///
/// # Parameters
/// - `k`: the index as a place in a list.
fn index(k: usize) -> u32 {
    u32::try_from(k).expect("a loft has fewer than 2³² sections and pieces")
}

/// Matches the sections `bodies` of a loft and splits their sheets, so that each matched chain of loops has the same
/// number of pieces in every section, in the same order (see the module).
///
/// Decision: `start` begins the outer chain only; every chain of holes begins at the first section with vertices on
/// its loop, at the start of that loop. A start lies on one loop, and nothing measured tells where the holes of a loft
/// begin; the start of the loop is the knowledge of the construction (the first corner of the boundary of a region).
///
/// # Parameters
/// - `world`: the world of the sheets, which are split.
/// - `bodies`: the sheets of the sections in the order of the loft.
/// - `start`: a vertex on the outer loop of one section, where matching begins; empty for the start of the loop of the
///   first section with vertices.
///
/// # Returns
/// The sections and the matched chains of loops; the course of the loft lives on in the direction of each piece.
///
/// # Preconditions
/// At least two sections, each a sheet of one face on a plane; `start` lies on the outer loop of one of them.
///
/// # Errors
/// [`LoftError::TooShort`] and [`LoftError::SectionAlongLoft`] from the courses ([`courses`]);
/// [`LoftError::LoopCountMismatch`] and [`LoftError::HolesAmbiguous`] from matching the loops ([`match_loops`]);
/// [`LoftError::MatchAmbiguous`] and [`LoftError::PieceTooShort`] from matching the pieces ([`match_chain`]). Nothing
/// is split before all of them are decided.
///
/// # Cost
/// See the module; per split point a vertex and a `split_edge`.
pub(crate) fn match_sections(
    world: &mut World,
    bodies: &[BodyId],
    start: Option<VertexId>,
) -> Result<Matching, LoftError> {
    assert!(
        bodies.len() >= 2,
        "a loft has at least two sections, got {}",
        bodies.len()
    );
    let sections: Vec<Section> = bodies.iter().map(|&b| read_section(world, b)).collect();
    let courses = courses(&sections)?;
    let chains = match_loops(&sections, &courses)?;
    let plans = chains
        .iter()
        .enumerate()
        .map(|(c, chain)| match_chain(world, &sections, &courses, chain, if c == 0 { start } else { None }))
        .collect::<Result<Vec<_>, _>>()?;
    let loops = split(world, &plans);
    let sections = sections
        .into_iter()
        .map(|s| Section {
            profile: profile(world, s.body).expect("a sheet split at points of its edges stays a planar sheet"),
            ..s
        })
        .collect();
    Ok(Matching { sections, loops })
}

/// The section of the sheet `body`: its profile, tolerance and the centroids of its loops and its face.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `body`: the sheet.
///
/// # Preconditions
/// `body` is a sheet of one face on a plane.
///
/// # Cost
/// The profile ([`profile`]); per loop the integrals of its area ([`OrientedLoopRef::uv_area_centroid`]).
fn read_section(world: &World, body: BodyId) -> Section {
    let Some(p) = profile(world, body) else {
        panic!("the section {body:?} of a loft is a sheet of one face on a plane");
    };
    let face = world.face(p.face);
    let outer = face
        .outer_loop()
        .expect("a planar sheet lies inside its outer loop, which a plane always has");
    let mut area = 0.0;
    let mut moment = Vec3::ZERO;
    let mut loop_centroids = Vec::with_capacity(p.loops.len());
    for lp in face.loops() {
        let (a, uv) = lp
            .uv_area_centroid(CENTROID_TARGET)
            .expect("the area of a loop of lines, arcs and curves of a sketch converges");
        let centroid = p.plane.eval(uv.x, uv.y);
        area += a;
        moment = moment + centroid * a;
        loop_centroids.push(centroid);
    }
    let tol = tolerance(world, &p);
    Section {
        body,
        tol,
        centroid: moment * (1.0 / area),
        loop_centroids,
        outer,
        profile: p,
    }
}

/// The course of the loft through every section (see [`Course`]).
///
/// 1. Every section from the second on must lie surely beyond the minimum size from the plane of the section before:
///    the distance of its centroid from that plane against [`MIN_FEATURE_FACTOR`] times the sum of the tolerances of
///    both, with that sum as the tolerance; within it the distance fails as below it.
/// 2. The direction at a section is from the centroid of the section before to that of the section after it, at the
///    ends to the only neighbour; its side against the normal of the section by [`Vec3::side_within`] over the size of
///    the section with its tolerance: `Within` fails, `Less` reads the section backwards.
///
/// # Parameters
/// - `sections`: the sections in the order of the loft, at least two.
///
/// # Errors
/// [`LoftError::TooShort`] for the first section too near the plane of the one before; [`LoftError::SectionAlongLoft`]
/// for the first section whose plane contains the direction, or whose neighbours have the same centroid.
///
/// # Cost
/// O(sections).
fn courses(sections: &[Section]) -> Result<Vec<Course>, LoftError> {
    let n = sections.len();
    for k in 1..n {
        let (before, this) = (&sections[k - 1], &sections[k]);
        let tol = before.tol + this.tol;
        let height = (this.centroid - before.profile.origin).dot(before.profile.normal).abs();
        match compare_with_tolerance(height, MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => return Err(LoftError::TooShort(index(k))),
            Comparison::Greater => {}
        }
    }
    (0..n)
        .map(|k| {
            let (a, b) = (k.saturating_sub(1), (k + 1).min(n - 1));
            let s = &sections[k];
            let Some(direction) = (sections[b].centroid - sections[a].centroid).normalized() else {
                return Err(LoftError::SectionAlongLoft(index(k)));
            };
            let reversed = match s.profile.normal.side_within(direction, s.profile.size, s.tol) {
                Comparison::Within => return Err(LoftError::SectionAlongLoft(index(k))),
                Comparison::Less => true,
                Comparison::Greater => false,
            };
            Ok(Course { direction, reversed })
        })
        .collect()
}

/// The position of `x` relative to `centre` across the unit direction `d`.
///
/// # Parameters
/// - `x`: the point.
/// - `centre`: the point it is measured from.
/// - `d`: the direction across which it is measured, of length 1.
fn across(x: Vec3, centre: Vec3, d: Vec3) -> Vec3 {
    (x - centre).perpendicular_to(d)
}

/// The chains of loops matched across the sections: per chain, per section, the place of its loop in the profile. The
/// outer loops form the first chain; every hole of section 0 starts a chain, in the order of the holes, and continues
/// in each next section k with the hole whose centroid is nearest across the course of k, both relative to the
/// centroids of their sections.
///
/// # Parameters
/// - `sections`: the sections in the order of the loft.
/// - `courses`: the course of the loft through each section ([`courses`]).
///
/// # Errors
/// [`LoftError::LoopCountMismatch`] for the first section with another number of loops than the one before;
/// [`LoftError::HolesAmbiguous`] where the second nearest hole lies within the sum of the tolerances of both sections
/// as near as the nearest, or two holes are nearest to the same one.
///
/// # Cost
/// O(holes²) per pair of neighbouring sections.
fn match_loops(sections: &[Section], courses: &[Course]) -> Result<Vec<Vec<usize>>, LoftError> {
    let holes = |s: &Section| {
        (0..s.loop_centroids.len())
            .filter(|&l| l != s.outer)
            .collect::<Vec<usize>>()
    };
    let first = &sections[0];
    let mut chains: Vec<Vec<usize>> = std::iter::once(first.outer)
        .chain(holes(first))
        .map(|l| vec![l])
        .collect();
    for k in 1..sections.len() {
        let (before, this) = (&sections[k - 1], &sections[k]);
        if this.loop_centroids.len() != before.loop_centroids.len() {
            return Err(LoftError::LoopCountMismatch(index(k)));
        }
        let (d, tol) = (courses[k].direction, before.tol + this.tol);
        let earlier = holes(before);
        let mut successor: BTreeMap<usize, usize> = BTreeMap::new();
        for h in holes(this) {
            let at = across(this.loop_centroids[h], this.centroid, d);
            let distances: Vec<f64> = earlier
                .iter()
                .map(|&g| at.dist(across(before.loop_centroids[g], before.centroid, d)))
                .collect();
            let nearest = first_of_least(&distances, tol);
            // Another hole within the tolerance of the nearest distance is as near: the measurement does not decide.
            let rival = distances.iter().enumerate().any(|(i, &distance)| {
                i != nearest
                    && match compare_with_tolerance(distance, distances[nearest], tol) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    }
            });
            if rival || successor.insert(earlier[nearest], h).is_some() {
                return Err(LoftError::HolesAmbiguous(index(k)));
            }
        }
        for chain in &mut chains {
            let last = *chain.last().expect("a chain starts with a loop of section 0");
            chain.push(if last == before.outer {
                this.outer
            } else {
                successor[&last]
            });
        }
    }
    Ok(chains)
}

/// The pieces of the loop of `lanes` in the order in which the loop is read: from the start of its first lane along
/// the lanes, or for `reversed` backwards from the same point. A ring edge is one piece from the start of its curve
/// around, run with the loop.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `lanes`: the lanes of the loop in its order.
/// - `reversed`: the loop is read backwards ([`Course::reversed`]).
///
/// # Cost
/// O(lanes), one allocation.
fn read_loop(world: &World, lanes: &[LaneId], reversed: bool) -> Vec<Piece> {
    let piece = |l: LaneId| {
        let lane = world.lane(l);
        let (start, end) = lane.range();
        let direction = if reversed {
            lane.direction().reversed()
        } else {
            lane.direction()
        };
        let vertex = if reversed {
            lane.end_vertex()
        } else {
            lane.start_vertex()
        };
        let (from, to) = if lane.edge().is_ring() {
            direction.ordered(lane.edge().t0(), lane.edge().t1())
        } else if reversed {
            (end, start)
        } else {
            (start, end)
        };
        Piece {
            edge: lane.edge().id(),
            direction,
            from,
            to,
            start: vertex.map_or(Place::Seam, |v| Place::Vertex(v.id())),
        }
    };
    if reversed {
        lanes.iter().rev().map(|&l| piece(l)).collect()
    } else {
        lanes.iter().map(|&l| piece(l)).collect()
    }
}

/// The number of points of a loop being matched: its pieces, or 0 for a ring not split yet.
///
/// # Parameters
/// - `pieces`: the pieces of the loop.
fn points(pieces: &[Piece]) -> usize {
    match pieces {
        [single] if single.start == Place::Seam => 0,
        _ => pieces.len(),
    }
}

/// The point where `p` begins: its vertex, or the point of its curve.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `p`: the piece.
fn point_of(world: &World, p: &Piece) -> Vec3 {
    match p.start {
        Place::Vertex(v) => world.vertex(v).point(),
        Place::Seam | Place::Split => world.edge(p.edge).curve().eval(p.from),
    }
}

/// The length of the piece `p`.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `p`: the piece.
fn length_of(world: &World, p: &Piece) -> f64 {
    let lo = smaller_exact(p.from, p.to, "the ends of a piece, ordered; a tie changes nothing");
    let hi = larger_exact(p.from, p.to, "the ends of a piece, ordered; a tie changes nothing");
    world
        .edge(p.edge)
        .curve()
        .length(lo, hi)
        .expect("the length of a piece of a curve of a section converges: it is smooth within its spans")
}

/// The reference of a chain and its pieces from its start: the section whose loop holds `start`, beginning there;
/// without `start` the first section with vertices, beginning at the start of its loop; a chain of rings begins at
/// section 0, at the start of its curve.
///
/// # Parameters
/// - `read`: per section the pieces of its loop in the chain as read ([`read_loop`]).
/// - `start`: the start vertex of the loft, for the outer chain.
///
/// # Preconditions
/// `start`, if given, is a vertex of the loop of one of the sections in `read`.
fn reference(read: &[Vec<Piece>], start: Option<VertexId>) -> (usize, Vec<Piece>) {
    if let Some(v) = start {
        for (k, pieces) in read.iter().enumerate() {
            if let Some(i) = pieces.iter().position(|p| p.start == Place::Vertex(v)) {
                let mut from_start = pieces.clone();
                from_start.rotate_left(i);
                return (k, from_start);
            }
        }
        panic!("the start {v:?} of a loft is a vertex on the outer loop of one of its sections");
    }
    let k = read.iter().position(|pieces| points(pieces) > 0).unwrap_or(0);
    (k, read[k].clone())
}

/// The pieces of the chain `chain` matched across all sections: per section, the same number of pieces, piece i of
/// every section running into piece i of the next. From the reference ([`reference`]) the sections after it one by one
/// against the one before, then the sections before it one by one against the one after ([`match_neighbour`]).
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections in the order of the loft.
/// - `courses`: the course of the loft through each section.
/// - `chain`: per section the place of the loop of the chain in its profile ([`match_loops`]).
/// - `start`: the start vertex of the loft for the outer chain, empty for the chains of holes.
///
/// # Errors
/// [`LoftError::MatchAmbiguous`] from [`match_neighbour`]; [`LoftError::PieceTooShort`] for the first section with a
/// piece from a split that is not surely longer than [`MIN_FEATURE_FACTOR`] times its tolerance.
///
/// # Cost
/// O(sections · m²) for m pieces, a length per piece.
fn match_chain(
    world: &World,
    sections: &[Section],
    courses: &[Course],
    chain: &[usize],
    start: Option<VertexId>,
) -> Result<Vec<Vec<Piece>>, LoftError> {
    let n = sections.len();
    let read: Vec<Vec<Piece>> = (0..n)
        .map(|k| read_loop(world, &sections[k].profile.loops[chain[k]], courses[k].reversed))
        .collect();
    let (reference, first) = reference(&read, start);
    let mut matched: Vec<Option<Vec<Piece>>> = vec![None; n];
    matched[reference] = Some(first);
    let at = |k: usize| Neighbour {
        section: k,
        centroid: sections[k].loop_centroids[chain[k]],
        tol: sections[k].tol,
    };
    for k in reference + 1..n {
        match_neighbour(world, &mut matched, at(k - 1), at(k), &read[k], courses[k].direction)?;
    }
    for k in (0..reference).rev() {
        match_neighbour(world, &mut matched, at(k + 1), at(k), &read[k], courses[k].direction)?;
    }
    let matched: Vec<Vec<Piece>> = matched
        .into_iter()
        .map(|m| m.expect("every section is matched from the reference"))
        .collect();
    for (k, pieces) in matched.iter().enumerate() {
        let tol = sections[k].tol;
        for (i, p) in pieces.iter().enumerate() {
            let next = &pieces[(i + 1) % pieces.len()];
            if p.start != Place::Split && next.start != Place::Split {
                continue;
            }
            // A piece within the tolerance of the minimum size is not surely longer, and fails as one below it.
            match compare_with_tolerance(length_of(world, p), MIN_FEATURE_FACTOR * tol, tol) {
                Comparison::Less | Comparison::Within => return Err(LoftError::PieceTooShort(index(k))),
                Comparison::Greater => {}
            }
        }
    }
    Ok(matched)
}

/// A section of a chain as one side of a pair being matched.
///
/// Invariant: `centroid` is the centroid of the loop of the chain in the section `section`, `tol` its tolerance.
/// Established by [`match_chain`].
#[derive(Clone, Copy)]
struct Neighbour {
    /// The index of the section.
    section: usize,
    /// The centroid of its loop in the chain.
    centroid: Vec3,
    /// Its tolerance.
    tol: f64,
}

/// Matches the loop of the section `new`, read as `read`, against the matched section `known`, with `d` the course of
/// `new`:
/// - **Rings:** `known` a ring not split yet (all sections so far are rings): seam on seam, the ring as read.
/// - **Ring against points:** `new` a ring, `known` with m points: m arcs of equal parameter length ([`split_ring`]).
/// - **Equal counts:** the read loop turned by the shift of the least sum of distances ([`least_shift`]).
/// - **Unequal counts:** the start of `known` paired with the nearest point of `new` ([`nearest_point`]), then by the
///   fractions of the arc length ([`by_fraction`]): every piece of the poorer loop split into as many equal parameter
///   parts as the richer one has pieces between the points matched to its ends. Where the poorer one is `known`, every
///   matched section is split alike, so that all keep the same pieces.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `matched`: per section its matched pieces, empty for a section not matched yet.
/// - `known`: the matched neighbour.
/// - `new`: the section to match.
/// - `read`: the pieces of the loop of `new` as read ([`read_loop`]).
/// - `d`: the course of the loft through `new`.
///
/// # Errors
/// [`LoftError::MatchAmbiguous`] for the poorer section where two of its points fall to the same point.
///
/// # Cost
/// O(m²) for equal counts, O(m) otherwise, per matched section for a split of `known`.
fn match_neighbour(
    world: &World,
    matched: &mut [Option<Vec<Piece>>],
    known: Neighbour,
    new: Neighbour,
    read: &[Piece],
    d: Vec3,
) -> Result<(), LoftError> {
    let ours = matched[known.section]
        .clone()
        .expect("a section is matched against one matched before");
    let tol = known.tol + new.tol;
    let pieces = match (points(&ours), points(read)) {
        (0, 0) => read.to_vec(),
        (0, _) => unreachable!("a chain with vertices is matched from a section with vertices"),
        (m, 0) => split_ring(world, &read[0], point_of(world, &ours[0]), m),
        (a, b) if a == b => {
            let mut turned = read.to_vec();
            turned.rotate_left(least_shift(
                world,
                (&ours, known.centroid),
                (read, new.centroid),
                d,
                tol,
            ));
            turned
        }
        (a, b) => {
            let start = across(point_of(world, &ours[0]), known.centroid, d);
            let mut turned = read.to_vec();
            turned.rotate_left(nearest_point(world, start, (read, new.centroid), d, tol));
            if a < b {
                let counts =
                    by_fraction(world, &ours, &turned, tol).ok_or(LoftError::MatchAmbiguous(index(known.section)))?;
                for m in matched.iter_mut().flatten() {
                    *m = refined(m, &counts);
                }
                turned
            } else {
                let counts =
                    by_fraction(world, &turned, &ours, tol).ok_or(LoftError::MatchAmbiguous(index(new.section)))?;
                refined(&turned, &counts)
            }
        }
    };
    matched[new.section] = Some(pieces);
    Ok(())
}

/// The shift s for which point (s + i) of the loop `read` is matched to point i of the loop `ours`: the least sum of
/// the distances of matched points across `d`, each relative to the centroid of its loop. Sums within m times `tol` of
/// the least one are a tie (a symmetric profile), resolved by the order of the loop: the first such shift.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `ours`: the pieces of the matched loop from its start, and the centroid of the loop.
/// - `read`: the pieces of the loop to match as read, and the centroid of the loop.
/// - `d`: the course of the loft, across which the distances are measured.
/// - `tol`: the sum of the tolerances of both sections.
///
/// # Preconditions
/// Both loops have the same number m ≥ 1 of points.
///
/// # Cost
/// O(m²) distances.
fn least_shift(world: &World, ours: (&[Piece], Vec3), read: (&[Piece], Vec3), d: Vec3, tol: f64) -> usize {
    let m = ours.0.len();
    let relative = |(pieces, centroid): (&[Piece], Vec3)| -> Vec<Vec3> {
        pieces.iter().map(|p| across(point_of(world, p), centroid, d)).collect()
    };
    let (a, b) = (relative(ours), relative(read));
    let sums: Vec<f64> = (0..m)
        .map(|s| (0..m).map(|i| b[(s + i) % m].dist(a[i])).sum())
        .collect();
    first_of_least(&sums, m as f64 * tol)
}

/// The place of the point of the loop `read` nearest to `target` across `d`, relative to the centroid of the loop;
/// within `tol` of the nearest the first in the order of the loop.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `target`: the point to come nearest to, relative to the centroid of its own loop, across `d`.
/// - `read`: the pieces of the loop as read, and the centroid of the loop.
/// - `d`: the course of the loft, across which the distances are measured.
/// - `tol`: the sum of the tolerances of both sections.
///
/// # Cost
/// O(points).
fn nearest_point(world: &World, target: Vec3, (read, centroid): (&[Piece], Vec3), d: Vec3, tol: f64) -> usize {
    let distances: Vec<f64> = read
        .iter()
        .map(|p| across(point_of(world, p), centroid, d).dist(target))
        .collect();
    first_of_least(&distances, tol)
}

/// The fractions of the arc length of the loop of `pieces` at the start of each piece, from the start of the first,
/// and the length of the loop.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `pieces`: the pieces of the loop from its start.
fn fractions(world: &World, pieces: &[Piece]) -> (Vec<f64>, f64) {
    let lengths: Vec<f64> = pieces.iter().map(|p| length_of(world, p)).collect();
    let total: f64 = lengths.iter().sum();
    let mut at = 0.0;
    let fractions = lengths
        .iter()
        .map(|&l| {
            let f = at / total;
            at += l;
            f
        })
        .collect();
    (fractions, total)
}

/// Per piece of the poorer loop, the number of pieces of the richer loop that its ends enclose, with the starts of
/// both loops matched: every other point of the poorer one is matched to the point of the richer one whose fraction of
/// the arc length from the start is nearest to its own. Two candidates whose distances differ by at most `tol` over
/// the length of the richer loop are a tie, resolved by the order of the loop: the earlier one. Empty where two points
/// of the poorer loop fall to the same point of the richer one, or one to its start.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `poorer`: the pieces of the poorer loop from its start.
/// - `richer`: the pieces of the richer loop from the point matched to that start.
/// - `tol`: the sum of the tolerances of both sections, a length.
///
/// # Preconditions
/// The poorer loop has fewer points than the richer one, at least one.
///
/// # Cost
/// O(a + b) for a and b points, a length per piece.
fn by_fraction(world: &World, poorer: &[Piece], richer: &[Piece], tol: f64) -> Option<Vec<usize>> {
    let (f, _) = fractions(world, poorer);
    let (g, total) = fractions(world, richer);
    let (a, b) = (f.len(), g.len());
    let tol = tol / total;
    let mut matched = vec![0];
    let mut below = 0;
    for &fraction in &f[1..] {
        // The fractions of the richer loop ascend; the last one at or below this fraction, exactly, to find its two
        // neighbours. Which of them is nearer is decided with the tolerance below.
        while below + 1 < b
            && compare_exact(
                g[below + 1],
                fraction,
                "ascending fractions of one loop against a fraction of the other, to find its neighbours",
            )
            .is_le()
        {
            below += 1;
        }
        let above = if below + 1 < b { g[below + 1] } else { 1.0 };
        // Within the tolerance both neighbours are as near: the order of the loop decides, the earlier one.
        let nearest = match compare_with_tolerance(fraction - g[below], above - fraction, tol) {
            Comparison::Less | Comparison::Within => below,
            Comparison::Greater => below + 1,
        };
        let previous = *matched.last().expect("the starts are matched first");
        if nearest <= previous || nearest >= b {
            return None;
        }
        matched.push(nearest);
    }
    matched.push(b);
    debug_assert_eq!(matched.len(), a + 1);
    Some(matched.windows(2).map(|w| w[1] - w[0]).collect())
}

/// The pieces with piece i split into `counts[i]` parts of equal parameter length.
///
/// # Parameters
/// - `pieces`: the pieces of a loop.
/// - `counts`: per piece the number of its parts, at least 1.
fn refined(pieces: &[Piece], counts: &[usize]) -> Vec<Piece> {
    pieces
        .iter()
        .zip(counts)
        .flat_map(|(p, &c)| split_piece(p, c))
        .collect()
}

/// The piece `p` in `parts` parts of equal parameter length, the first beginning where it begins, the others at split
/// points.
///
/// # Parameters
/// - `p`: the piece.
/// - `parts`: the number of parts, at least 1.
fn split_piece(p: &Piece, parts: usize) -> Vec<Piece> {
    let bounds: Vec<f64> = part_bounds(p.from, p.to, parts).collect();
    bounds
        .windows(2)
        .enumerate()
        .map(|(i, w)| Piece {
            from: w[0],
            to: w[1],
            start: if i == 0 { p.start } else { Place::Split },
            ..*p
        })
        .collect()
}

/// The ring `ring` in `m` arcs of equal parameter length, the first beginning at the point of the ring nearest to
/// `toward` ([`GeometricAlgorithmsCurve::project`]; on a circle in the direction of `toward` about its centre), all at
/// split points, in the direction the ring is read.
///
/// Deviation: the projection is that of [`GeometricAlgorithmsCurve::project`], already public; the private one of the
/// geometric algorithms behind it stays private, so that there is one public way to project a point onto a curve.
///
/// # Parameters
/// - `world`: the world of the sheet.
/// - `ring`: the one piece of a ring not split yet.
/// - `toward`: the start of the matched neighbour.
/// - `m`: the number of arcs, the points of the neighbour.
fn split_ring(world: &World, ring: &Piece, toward: Vec3, m: usize) -> Vec<Piece> {
    let edge = world.edge(ring.edge);
    let (t, _) = edge.curve().project(toward, edge.t0(), edge.t1());
    let around = Piece {
        from: t,
        to: t + (ring.to - ring.from),
        start: Place::Split,
        ..*ring
    };
    split_piece(&around, m)
        .into_iter()
        .map(|p| Piece {
            start: Place::Split,
            ..p
        })
        .collect()
}

/// Splits the sheets at the split points of `plans` (per chain, per section, its pieces) and returns the matched
/// chains: a vertex at every split point, on the curve of its edge with the tolerance of the edge, the edges split
/// there ([`OperationsWorld::split_edges`]); then per piece the edge of the sheet that begins at the vertex of its start
/// in its direction.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `plans`: per chain, per section, its matched pieces ([`match_chain`]).
///
/// # Cost
/// A vertex and a `split_edge` per split point; O(pieces · pieces of an edge) for finding the edges.
fn split(world: &mut World, plans: &[Vec<Vec<Piece>>]) -> Vec<MatchedLoop> {
    let mut splits = Vec::new();
    let mut starts: Vec<Vec<Vec<Option<VertexId>>>> = Vec::with_capacity(plans.len());
    for plan in plans {
        let mut of_plan = Vec::with_capacity(plan.len());
        for pieces in plan {
            let mut of_section = Vec::with_capacity(pieces.len());
            for p in pieces {
                let vertex = match p.start {
                    Place::Vertex(v) => Some(v),
                    Place::Seam => None,
                    Place::Split => {
                        let edge = world.edge(p.edge);
                        let (point, tol) = (edge.curve().eval(p.from), edge.tol());
                        let v = world.add_vertex(point, tol, None);
                        splits.push(EdgeSplit {
                            edge: p.edge,
                            t: p.from,
                            vertex: v,
                        });
                        Some(v)
                    }
                };
                of_section.push(vertex);
            }
            of_plan.push(of_section);
        }
        starts.push(of_plan);
    }
    let split_into: BTreeMap<EdgeId, Vec<EdgeId>> = world
        .split_edges(&splits)
        .into_iter()
        .map(|s| (s.edge, s.pieces))
        .collect();
    plans
        .iter()
        .zip(&starts)
        .map(|(plan, starts)| {
            let n = plan.len();
            let m = plan[0].len();
            let pieces = (0..m)
                .map(|i| {
                    (0..n)
                        .map(|k| {
                            let p = &plan[k][i];
                            let edge = match starts[k][i] {
                                None => p.edge,
                                Some(v) => split_into
                                    .get(&p.edge)
                                    .map_or(&[p.edge][..], |pieces| &pieces[..])
                                    .iter()
                                    .copied()
                                    .find(|&e| world.edge(e).data().vertices_along(p.direction).0 == Some(v))
                                    .expect("a piece begins at the vertex of its start, which the split put there"),
                            };
                            let e = world.edge(edge);
                            MatchedPiece {
                                edge,
                                direction: p.direction,
                                range: p.direction.ordered(e.t0(), e.t1()),
                            }
                        })
                        .collect()
                })
                .collect();
            let rails = if starts.iter().all(|s| s.iter().all(Option::is_some)) {
                (0..m)
                    .map(|i| {
                        (0..n)
                            .map(|k| starts[k][i].expect("every piece of a chain with vertices begins at one"))
                            .collect()
                    })
                    .collect()
            } else {
                Vec::new()
            };
            MatchedLoop { pieces, rails }
        })
        .collect()
}

mod build;

pub(crate) use build::loft;

#[cfg(test)]
mod operation_tests;
#[cfg(test)]
mod tests;
