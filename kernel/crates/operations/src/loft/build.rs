//! The loft built from its matched sections: per matched piece the maps from u to the curves of its sections and the
//! surface through them, the checks of the surfaces, and the cells of the result.
//!
//! 8. **Surfaces and checks:** the nodes in v from the chord lengths between the centroids of the sections; per piece
//!    the maps of its sections ([`map_of`]) and the surface ([`pm_geometric_algorithms::loft`]), moved onto the guides
//!    of its side edges where it has any ([`guidance_of`], [`pm_geometric_algorithms::guided_loft`]); the surface of
//!    the piece must be regular over the whole face and leave the first and the last section to one side, the same
//!    side for every piece.
//! 9. **Cells:** the copies of the vertices and edges of the first and the last section, a side edge per matched vertex
//!    (smooth where every section is smooth there and no guide runs, along the guide where one does), the caps from the
//!    faces of the first and the last section, a side face per piece, all through the rules of the product
//!    ([`add_cap`], [`add_side`]).
//! 10. **Penetration:** a result that runs through itself fails.
//!
//! The orientation follows the rules of the sweep with the derivative S_v of the loft surface at the first section in
//! place of the vector of an extrusion: the material goes to the side of the normal of the first section if n₀ · S_v >
//! 0 (`up`), so the cap at the start is reversed if `up`, the cap at the end if nₙ · S_v < 0, and a side face faces by
//! [`side_facing`].
//!
//! **Cost:** per piece the weights of the blend once, a loft surface from n + 1 shared curves, the normal cone over its
//! face (subdivided only along a fold) and an interval of S_v per end; O(pieces × sections) objects; the test of the
//! penetration O(faces²) box tests and an intersection per pair whose boxes meet.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_geometry::{
    Curve, CurveEval, GuidedLoftSurface, LoftBlend, LoftGuidance, LoftGuide, LoftSection, LoftSurface, NormalCone,
    PCurve, REGULARITY_MAX_DEPTH, SectionMap, SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Comparison, Range, Vec2, Vec3, classify, compare_exact, larger_tolerance, largest_tolerance, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, LaneSpec, ShellId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use super::{
    LoftCell, LoftError, MatchedLoop, MatchedPiece, Matching, Section, SheetConnection, SheetGuide, index,
    match_sections,
};
use crate::SweepEnd;
use crate::product::{SideLoops, SidePiece, Swept, add_cap, add_side, is_smooth, side_facing};
use crate::unnamed;

/// The largest slope of the map of a section at a smooth vertex relative to the secant of its piece: 2, the most the
/// harmonic mean of the lengths of two pieces reaches against either of them on lines and arcs (Fritsch and Butland),
/// below the bound 3 within which a cubic map with these slopes at its ends is monotone. Taken as the limit of every
/// speed, also on ellipses and splines, both ends of a piece may reach it together and the map stays monotone; the bound
/// 3 itself is not, where both ends reach it. Follows from the mathematics of the cubic.
const SMOOTH_SLOPE_LIMIT: f64 = 2.0;

/// A matched piece of a loft with everything its side face needs.
///
/// Invariant: `edges` holds one edge per section, `lofted` passes through their pieces. Established by [`loft`].
struct Side {
    /// The chain of the piece.
    chain: usize,
    /// The place of the piece in its chain.
    piece: usize,
    /// Per section the edge of the piece.
    edges: Vec<EdgeId>,
    /// The surface through the pieces with its curves in the parameter plane.
    lofted: Swept,
}

/// The nodes in v of the sections: 0 at the first, then the chord lengths between their centroids added up.
///
/// # Parameters
/// - `sections`: the sections in the order of the loft.
///
/// # Cost
/// O(sections).
fn nodes(sections: &[Section]) -> Vec<f64> {
    let mut at = 0.0;
    let mut nodes = Vec::with_capacity(sections.len());
    for (k, s) in sections.iter().enumerate() {
        if k > 0 {
            at += s.centroid.dist(sections[k - 1].centroid);
        }
        nodes.push(at);
    }
    nodes
}

/// Per side edge of `chain` whether every section is smooth at its vertex ([`is_smooth`]): the side faces beside it
/// join tangentially, so the maps of the sections share a speed there and the side edge is smooth. A split point inside
/// a curve is smooth by the same test, at an angle of 0.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections, their profiles read after splitting.
/// - `chain`: the matched chain.
///
/// # Cost
/// O(rails × sections), the lengths of two edges per vertex.
fn smooth_rails(world: &World, sections: &[Section], chain: &MatchedLoop) -> Vec<bool> {
    chain
        .rails
        .iter()
        .map(|rail| {
            rail.iter()
                .zip(sections)
                .all(|(&v, s)| s.profile.joins.get(&v).is_some_and(|&join| is_smooth(world, v, join)))
        })
        .collect()
}

/// The length of the edge of a matched piece and the speed |C′| of its curve at its start (`at_start`) or its end in the
/// direction of the loft.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `p`: the matched piece.
/// - `at_start`: at the start of the piece, otherwise at its end.
fn length_and_speed(world: &World, p: &MatchedPiece, at_start: bool) -> (f64, f64) {
    let edge = world.edge(p.edge);
    let t = if at_start { p.range.0 } else { p.range.1 };
    (edge.length(), edge.curve().derivative(t).length())
}

/// The speed in space at the smooth side edge `rail` of `chain` in section `k`, shared by the pieces before and after
/// it: the harmonic mean of their lengths, 2 · ℓ_A · ℓ_B / (ℓ_A + ℓ_B) (Fritsch and Butland), at most so large that the
/// slope of the map of either piece relative to its secant stays within [`SMOOTH_SLOPE_LIMIT`].
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `chain`: the matched chain.
/// - `rail`: the side edge, at the start of piece `rail`.
/// - `k`: the section.
fn smooth_speed(world: &World, chain: &MatchedLoop, rail: usize, k: usize) -> f64 {
    let m = chain.pieces.len();
    let (before, after) = (&chain.pieces[(rail + m - 1) % m][k], &chain.pieces[rail][k]);
    let (la, ca) = length_and_speed(world, before, false);
    let (lb, cb) = length_and_speed(world, after, true);
    let harmonic = 2.0 * la * lb / (la + lb);
    let limit = |p: &MatchedPiece, speed: f64| SMOOTH_SLOPE_LIMIT * (p.range.1 - p.range.0).abs() * speed;
    [limit(before, ca), limit(after, cb)]
        .into_iter()
        .fold(harmonic, |s, l| {
            smaller_exact(
                s,
                l,
                "a speed and its limits, the smallest of which keeps both maps monotone; a tie changes nothing",
            )
        })
}

/// The map of section `k` of piece `i` of `chain`: affine in the parameter of its curve, except at an end at a smooth
/// side edge (`smooth`), where its slope is the shared speed ([`smooth_speed`]) over the speed of its curve there, a
/// monotone cubic; the other end of such a piece keeps the slope of the secant.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `chain`: the matched chain.
/// - `smooth`: per side edge of the chain whether it is smooth ([`smooth_rails`]).
/// - `i`: the piece.
/// - `k`: the section.
///
/// # Cost
/// O(1), the lengths of up to four edges.
fn map_of(world: &World, chain: &MatchedLoop, smooth: &[bool], i: usize, k: usize) -> SectionMap {
    let p = &chain.pieces[i][k];
    let (t_start, t_end) = p.range;
    let secant = t_end - t_start;
    let m = chain.pieces.len();
    let slope_at = |rail: usize, at_start: bool| {
        (!chain.rails.is_empty() && smooth[rail]).then(|| {
            let (_, speed) = length_and_speed(world, p, at_start);
            smooth_speed(world, chain, rail, k) / speed * sign_of(secant)
        })
    };
    match (slope_at(i, true), slope_at((i + 1) % m, false)) {
        (None, None) => SectionMap::Affine { t_start, t_end },
        (start, end) => SectionMap::Hermite {
            t_start,
            t_end,
            slope_start: start.unwrap_or(secant),
            slope_end: end.unwrap_or(secant),
        },
    }
}

/// The sign of the secant of a map, ±1: +1 where the piece runs along its curve, −1 against it.
///
/// # Parameters
/// - `secant`: the difference of the parameters at the end and at the start of a piece, which differ.
fn sign_of(secant: f64) -> f64 {
    match compare_exact(secant, 0.0, "the difference of the two ends of a piece, which differ") {
        Ordering::Greater => 1.0,
        Ordering::Less | Ordering::Equal => -1.0,
    }
}

/// True if the parameters of a side edge ascend from the first section to the last.
///
/// # Parameters
/// - `rail`: a side edge of a loft with its parameters at the first and the last section ([`pm_geometric_algorithms::Lofted::rails`]).
fn ascends(rail: &(Curve, f64, f64, PCurve)) -> bool {
    compare_exact(rail.1, rail.2, "the parameters of a side edge at two sections apart") == Ordering::Less
}

/// The surface a piece defines before it is folded: the loft surface through its sections, moved onto the guides of
/// its side edges where it has any. What its checks ask.
///
/// The guided surface is boxed: it holds the curves of its guides by value and is some six times the size of the
/// plain one. One allocation per guided piece, beside those of its surface.
enum General {
    /// Without guides.
    Loft(LoftSurface),
    /// Moved onto guides.
    Guided(Box<GuidedLoftSurface>),
}

impl General {
    /// The cone of the normals over `region` ([`SurfaceEval::normal_cone`]).
    fn normal_cone(&self, region: Box2) -> NormalCone {
        match self {
            General::Loft(s) => s.normal_cone(region),
            General::Guided(s) => s.normal_cone(region),
        }
    }

    /// The range of `direction` · S_v over `region` ([`LoftSurface::v_slope_range`]).
    fn v_slope_range(&self, region: Box2, direction: Vec3) -> Range {
        match self {
            General::Loft(s) => s.v_slope_range(region, direction),
            General::Guided(s) => s.v_slope_range(region, direction),
        }
    }
}

/// The guide the side edge at the start of piece `piece` of the outer chain runs along, with its index among the
/// guides and the parameters of its chain at the sections; empty for a side edge without a guide.
///
/// Special case: a straight guide between two sections, of lines only (which join tangentially, so they lie on one
/// line and run by its length), is no guide to the surface. It runs from the point of the first
/// section to that of the last, as the ruled loft does at that end, and its parameter runs in proportion to v as the
/// point of the loft does; the similarity of the guided surface is the identity there. Left out, the faces fold to the
/// analytic surface the loft has without it (the plane of two segments). Tested against the guided surface.
///
/// # Parameters
/// - `matching`: the matched sections.
/// - `guides`: the guides of the loft.
/// - `piece`: the piece of the outer chain.
fn guide_at(matching: &Matching, guides: &[SheetGuide], piece: usize) -> Option<(usize, LoftGuide)> {
    let g = matching.loops[0].connections[piece]?.checked_sub(matching.connections)?;
    let guide = &guides[g];
    let straight = guide.chain.pieces().iter().all(|p| matches!(p.curve, Curve::Line(_)));
    if matching.sections.len() == 2 && straight {
        return None;
    }
    Some((
        g,
        LoftGuide {
            chain: guide.chain.clone(),
            parameters: matching.guides[g].parameters.clone(),
        },
    ))
}

/// How piece `piece` of the outer chain moves onto guides, with the indices of its guides: its ends onto the guides
/// of their side edges, or, for a chain of rings not split, the ring onto its one guide, scaled about the centroids of
/// the outer loops and lifted along the normals of the sections, turned to point along the loft ([`LoftGuidance`]).
/// Empty for a piece beside no guide.
///
/// # Parameters
/// - `matching`: the matched sections.
/// - `guides`: the guides of the loft.
/// - `piece`: the piece of the outer chain.
fn guidance_of(matching: &Matching, guides: &[SheetGuide], piece: usize) -> Option<(LoftGuidance, Vec<usize>)> {
    let chain = &matching.loops[0];
    let start = guide_at(matching, guides, piece);
    if chain.rails.is_empty() {
        let (g, guide) = start?;
        let centres = matching.sections.iter().map(|s| s.loop_centroids[s.outer]).collect();
        let normals = matching
            .sections
            .iter()
            .zip(&matching.courses)
            .map(|(s, c)| {
                if c.reversed {
                    -s.profile.normal
                } else {
                    s.profile.normal
                }
            })
            .collect();
        return Some((
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            },
            vec![g],
        ));
    }
    let end = guide_at(matching, guides, (piece + 1) % chain.pieces.len());
    if start.is_none() && end.is_none() {
        return None;
    }
    let indices = start.iter().chain(end.iter()).map(|(g, _)| *g).collect();
    Some((
        LoftGuidance::Ends {
            start: start.map(|(_, guide)| guide),
            end: end.map(|(_, guide)| guide),
        },
        indices,
    ))
}

/// True if the loft surface is regular over `region`: its normal cone there excludes the zero, or it does over each
/// quarter, down to [`REGULARITY_MAX_DEPTH`]; a cell not proven then is not regular. Subdivides only where the cone
/// does not prove it, along a fold.
///
/// # Parameters
/// - `surface`: the loft surface of a piece.
/// - `region`: the region of its parameter plane.
/// - `depth`: the number of quarterings so far.
fn is_regular(surface: &General, region: Box2, depth: usize) -> bool {
    if !surface.normal_cone(region).is_all() {
        return true;
    }
    if depth == REGULARITY_MAX_DEPTH {
        return false;
    }
    region.quarters().into_iter().all(|q| is_regular(surface, q, depth + 1))
}

/// The side to which the loft surface leaves the section at its node `v`, over the whole piece u ∈ [0, 1]: true where
/// `normal` · S_v > 0, false where it is negative; empty where it changes or is not decided. Decided per range of u by
/// interval arithmetic ([`General::v_slope_range`]), the range of `normal` · S_v times the length `height` of the
/// loft in v (the distance the surface leaves the plane by over the loft) against the tolerance `tol`; a range that does
/// not decide is halved, down to [`REGULARITY_MAX_DEPTH`].
///
/// # Parameters
/// - `surface`: the loft surface of a piece.
/// - `v`: the node of the section.
/// - `normal`: the normal of the section.
/// - `height`: the length of the loft in v, the last node.
/// - `tol`: the tolerance of the section.
fn leaves_to(surface: &General, v: f64, normal: Vec3, height: f64, tol: f64) -> Option<bool> {
    let mut side = None;
    let mut cells = vec![(0.0, 1.0, 0)];
    while let Some((u0, u1, depth)) = cells.pop() {
        let range = surface.v_slope_range(Box2::new(Vec2::new(u0, v), Vec2::new(u1, v)), normal);
        // The bounds of the range, as distances over the loft, against the tolerance: within it the side is not
        // decided.
        let above = match classify(range.lo() * height, tol) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        let below = match classify(range.hi() * height, tol) {
            Comparison::Less => true,
            Comparison::Greater | Comparison::Within => false,
        };
        if above || below {
            if side.is_some_and(|s| s != above) {
                return None;
            }
            side = Some(above);
            continue;
        }
        if depth == REGULARITY_MAX_DEPTH {
            return None;
        }
        let middle = (u0 + u1) / 2.0;
        cells.push((middle, u1, depth + 1));
        cells.push((u0, middle, depth + 1));
    }
    side
}

/// Merges the side `side` of one piece at an end of the loft into the side of all pieces there.
///
/// # Errors
/// [`LoftError::Reverses`] where the piece leaves the section to no one side or to the other side than the pieces
/// before.
///
/// # Parameters
/// - `all`: the side of the pieces so far, empty before the first.
/// - `side`: the side of this piece ([`leaves_to`]).
/// - `end`: the end of the loft, for the error.
fn same_side(all: &mut Option<bool>, side: Option<bool>, end: SweepEnd) -> Result<(), LoftError> {
    let Some(side) = side else {
        return Err(LoftError::Reverses(end));
    };
    if all.is_some_and(|s| s != side) {
        return Err(LoftError::Reverses(end));
    }
    *all = Some(side);
    Ok(())
}

/// See [`crate::OperationsWorld::loft`].
pub(crate) fn loft(
    world: &mut World,
    bodies: &[BodyId],
    start: Option<VertexId>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    body: Name,
    mut name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    Trace::span(Span::Loft, Module::Operations, || {
        let matching = match_sections(world, bodies, start, connections, guides)?;
        let sections = &matching.sections;
        let n = sections.len();
        let nodes = nodes(sections);
        let height = nodes[n - 1];
        let whole = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, height));
        let mut smooth: Vec<Vec<bool>> = matching
            .loops
            .iter()
            .map(|chain| smooth_rails(world, sections, chain))
            .collect();
        // A side edge along a guide joins its faces only where the guide lets them, which nothing proves: not smooth,
        // and the maps of the sections stay affine there.
        let guided: Vec<bool> = (0..matching.loops[0].connections.len())
            .map(|rail| guide_at(&matching, guides, rail).is_some())
            .collect();
        for (smooth, &guided) in smooth[0].iter_mut().zip(&guided) {
            *smooth = *smooth && !guided;
        }
        let (mut up, mut end_up) = (None, None);
        let mut sides = Vec::new();
        for (c, chain) in matching.loops.iter().enumerate() {
            for i in 0..chain.pieces.len() {
                let piece = index(sides.len());
                let edges: Vec<EdgeId> = chain.pieces[i].iter().map(|p| p.edge).collect();
                let pieces: Vec<LoftSection> = (0..n)
                    .map(|k| {
                        let curve = world.edge(edges[k]).curve().clone();
                        LoftSection::new(curve, map_of(world, chain, &smooth[c], i, k))
                    })
                    .collect();
                let plain = LoftSurface::new(pieces.clone(), LoftBlend::new(&nodes));
                let guidance = if c == 0 {
                    guidance_of(&matching, guides, i)
                } else {
                    None
                };
                let general = match guidance {
                    None => General::Loft(plain),
                    Some((guidance, indices)) => {
                        for (guide, g) in guidance.guides().into_iter().zip(indices) {
                            if !guide.runs_monotone(plain.blend()) {
                                return Err(LoftError::GuideReverses(index(g)));
                            }
                        }
                        General::Guided(Box::new(GuidedLoftSurface::new(plain, guidance)))
                    }
                };
                if !is_regular(&general, whole, 0) {
                    return Err(LoftError::Folds(piece));
                }
                let (first, last) = (&sections[0], &sections[n - 1]);
                same_side(
                    &mut up,
                    leaves_to(&general, nodes[0], first.profile.normal, height, first.tol),
                    SweepEnd::Start,
                )?;
                same_side(
                    &mut end_up,
                    leaves_to(&general, height, last.profile.normal, height, last.tol),
                    SweepEnd::End,
                )?;
                let tol = largest_tolerance(edges.iter().map(|&e| world.edge(e).tolerance()));
                let lofted = match &general {
                    General::Loft(_) => pm_geometric_algorithms::loft(&pieces, &nodes, tol),
                    General::Guided(g) => {
                        pm_geometric_algorithms::guided_loft(&pieces, &nodes, g.guidance().clone(), tol)
                    }
                }
                .map_err(|_| LoftError::NotConverged(piece))?;
                sides.push(Side {
                    chain: c,
                    piece: i,
                    edges,
                    lofted: Swept::Lofted(Box::new(lofted)),
                });
            }
        }
        let up = up.expect("a loft has a piece");
        let end_up = end_up.expect("a loft has a piece");
        let rails = RailKinds {
            smooth: &smooth,
            guided: &guided,
        };
        build(world, &matching, rails, &sides, (up, end_up), body, &mut name)
    })
}

/// What the side edges are: per chain, per side edge, whether it is smooth, and for the outer chain whether it runs
/// along a guide.
///
/// Invariant: `smooth` has an entry per side edge of every chain, `guided` one per piece of the outer chain.
/// Established by [`loft`].
#[derive(Clone, Copy)]
struct RailKinds<'a> {
    /// Per chain, per side edge, whether it is smooth.
    smooth: &'a [Vec<bool>],
    /// Per piece of the outer chain, whether the side edge at its start runs along a guide.
    guided: &'a [bool],
}

/// The vertices and edges of the copies of the first and the last section, by the object of the section and its end.
///
/// Invariant: every vertex and every edge of the first and the last section has its copy, the copy of an edge between
/// the copies of its vertices. Established by [`build`].
#[derive(Default)]
struct Copies {
    /// Per vertex of the first or the last section its copy.
    vertices: BTreeMap<(VertexId, SweepEnd), VertexId>,
    /// Per edge of the first or the last section its copy.
    edges: BTreeMap<(EdgeId, SweepEnd), EdgeId>,
}

/// Creates the cells of the loft (see the module): asks the names of all faces before anything is created, then the
/// body, the copies, the side edges, the caps and the side faces, and checks that the result does not run through
/// itself.
///
/// # Parameters
/// - `world`: the world of the sheets and the result.
/// - `matching`: the matched sections.
/// - `rails`: which side edges are smooth and which run along a guide.
/// - `sides`: the matched pieces with their surfaces.
/// - `up`, `end_up`: the side faces leave the first and the last section to the side of its normal.
/// - `body`: the name of the result.
/// - `name`: the callback of the feature.
///
/// # Errors
/// [`LoftError::CrossesItself`] if two faces of the result cut each other; the result is removed then.
fn build(
    world: &mut World,
    matching: &Matching,
    rails: RailKinds<'_>,
    sides: &[Side],
    (up, end_up): (bool, bool),
    body: Name,
    name: &mut impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    let sections = &matching.sections;
    let n = sections.len();
    let ends = [(SweepEnd::Start, &sections[0]), (SweepEnd::End, &sections[n - 1])];
    let mut face_name = |world: &World, cell: LoftCell<'_>| name(world, cell).unwrap_or_else(|| unnamed(cell));
    let caps = ends.map(|(end, s)| face_name(world, LoftCell::Cap(s.profile.face, end)));
    let side_names: Vec<Name> = sides
        .iter()
        .map(|side| face_name(world, LoftCell::Side(&side.edges)))
        .collect();
    let result = world.add_body(BodyKind::Solid, body);
    let shell = world.add_shell(result);
    let mut copies = Copies::default();
    for (end, s) in ends {
        for &v in &s.profile.vertices {
            let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
            let copy = world.add_vertex(point, tol, name(world, LoftCell::VertexCopy(v, end)));
            copies.vertices.insert((v, end), copy);
        }
    }
    for (end, s) in ends {
        for &e in &s.profile.edges {
            let data = world.edge(e).data().clone();
            let at = |v: Option<VertexId>| v.map(|v| copies.vertices[&(v, end)]);
            let copy = world.add_edge(
                data.curve().clone(),
                data.t0(),
                data.t1(),
                at(data.start()),
                at(data.end()),
                data.tol(),
                name(world, LoftCell::EdgeCopy(e, end)),
            );
            copies.edges.insert((e, end), copy);
        }
    }
    let rails = add_rails(world, matching, rails, sides, &copies, name);
    let cells = Cells {
        shell,
        matching,
        copies,
        rails,
        up,
    };
    for ((end, s), cap) in ends.into_iter().zip(caps) {
        let reversed = match end {
            SweepEnd::Start => up,
            SweepEnd::End => !end_up,
        };
        add_cap(
            world,
            shell,
            &s.profile,
            s.profile.plane.clone(),
            |e| cells.copies.edges[&(e, end)],
            reversed,
            cap,
        );
    }
    for (side, side_name) in sides.iter().zip(side_names) {
        cells.add_side_face(world, side, side_name);
    }
    if world.body(result).crosses_itself() {
        world.remove_body(result);
        return Err(LoftError::CrossesItself);
    }
    Ok(result)
}

/// Creates the side edge of every matched vertex: the rail at u = 0 of the piece that begins there, from the copy of
/// its vertex in the first section to that in the last, run along its parameter (the ends swapped where its parameter
/// falls from the first section to the last), with the tolerance of the vertex in the first section or the distance of
/// its ends from the copies, the larger (a guide meets the sections within their tolerance), smooth where every section
/// is smooth there and no guide runs. Returns per chain, per side edge, the edge.
///
/// Decision: the rail of the piece that begins at the vertex, not of the one that ends there: both run through the same
/// points of the sections, through the same straight line or guide between two sections and through the same v line of
/// surfaces equal along it through more, and the one at u = 1 of the piece before is the curve of the side edge in the
/// parameter plane of that piece.
///
/// # Parameters
/// - `world`: the world of the sheets and the result.
/// - `matching`: the matched sections.
/// - `kinds`: which side edges are smooth and which run along a guide.
/// - `sides`: the matched pieces with their surfaces, chain by chain, each in the order of its pieces.
/// - `copies`: the copies of the first and the last section.
/// - `name`: the callback of the feature.
///
/// # Cost
/// An edge per matched vertex.
fn add_rails(
    world: &mut World,
    matching: &Matching,
    kinds: RailKinds<'_>,
    sides: &[Side],
    copies: &Copies,
    name: &mut impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Vec<Vec<EdgeId>> {
    let n = matching.sections.len();
    let mut rails: Vec<Vec<EdgeId>> = vec![Vec::new(); matching.loops.len()];
    for side in sides {
        let chain = &matching.loops[side.chain];
        let Some(vertices) = chain.rails.get(side.piece) else {
            continue;
        };
        let Swept::Lofted(lofted) = &side.lofted else {
            unreachable!("a side of a loft is lofted");
        };
        let (curve, t_first, t_last, _) = &lofted.rails[0];
        let (first, last) = (
            copies.vertices[&(vertices[0], SweepEnd::Start)],
            copies.vertices[&(vertices[n - 1], SweepEnd::End)],
        );
        let (t0, t1, a, b) = if ascends(&lofted.rails[0]) {
            (*t_first, *t_last, first, last)
        } else {
            (*t_last, *t_first, last, first)
        };
        let vertex = world.vertex(vertices[0]);
        let tol = if side.chain == 0 && kinds.guided[side.piece] {
            // A guide meets the sections within their tolerance: its ends lie that far from the copies of the vertices.
            let miss = |t: f64, v: VertexId| curve.eval(t).dist(world.vertex(v).point());
            Some(larger_tolerance(
                vertex.tolerance(),
                larger_tolerance(miss(t0, a), miss(t1, b)),
            ))
        } else {
            vertex.tol()
        };
        let cell_name = name(world, LoftCell::Rail(vertices));
        let rail = world.add_edge(curve.clone(), t0, t1, Some(a), Some(b), tol, cell_name);
        if kinds.smooth[side.chain][side.piece] {
            world.edge_mut(rail).set_smooth(true);
        }
        rails[side.chain].push(rail);
    }
    rails
}

/// What the side faces are built from: the shell, the matching, the copies, the side edges and the side the material
/// goes to at the first section.
///
/// Invariant: `copies` holds every vertex and edge of the first and the last section, `rails` per chain one edge per
/// side edge. Established by [`build`].
struct Cells<'a> {
    /// The shell of the result.
    shell: ShellId,
    /// The matched sections.
    matching: &'a Matching,
    /// The copies of the first and the last section.
    copies: Copies,
    /// Per chain, per side edge, the edge.
    rails: Vec<Vec<EdgeId>>,
    /// The material goes to the side of the normal of the first section.
    up: bool,
}

/// The planned lane of `edge` in `direction` with the curve `pcurve`, and the range of the edge.
///
/// # Parameters
/// - `world`: the world of the edge.
/// - `edge`: the edge.
/// - `direction`: the direction of the lane along the edge.
/// - `pcurve`: the curve of the edge in the parameter plane of the face, in the parameter of the edge.
fn piece_of(world: &World, edge: EdgeId, direction: Direction, pcurve: &PCurve) -> SidePiece {
    let e = world.edge(edge);
    (
        LaneSpec {
            edge,
            direction,
            pcurve: pcurve.clone(),
        },
        e.t0(),
        e.t1(),
    )
}

impl Cells<'_> {
    /// The side face of `side`, named `name`: its loop runs around the region of the piece in the parameter plane of its
    /// loft surface, counterclockwise seen from the face where the face normal points along the normal of the loft surface
    /// S_u × S_v: the copy of the first section along u, the side edge at u = 1 up to the last section, the copy of the last
    /// section back, the side edge at u = 0 down; clockwise the other way round. A ring gives two loops, its copies.
    ///
    /// The face normal points along C₀′ × S_v (C₀′ the derivative of the curve of the first section) where the lane of
    /// that edge runs along it exactly if `up` ([`side_facing`] before the reversal of the surface), and S_u × S_v points
    /// along C₀′ × S_v where the first piece runs along its curve: so the loop is counterclockwise where both agree.
    ///
    /// # Parameters
    /// - `world`: the world of the result.
    /// - `side`: the matched piece.
    /// - `name`: the name of the side face.
    fn add_side_face(&self, world: &mut World, side: &Side, name: Name) {
        let (matching, copies, up) = (self.matching, &self.copies, self.up);
        let chain = &matching.loops[side.chain];
        let n = matching.sections.len();
        let Swept::Lofted(lofted) = &side.lofted else {
            unreachable!("a side of a loft is lofted");
        };
        let (first, last) = (&chain.pieces[side.piece][0], &chain.pieces[side.piece][n - 1]);
        let lane = world
            .edge(first.edge)
            .lanes()
            .next()
            .expect("an edge of a sheet has its lane")
            .direction();
        let facing = side_facing(lane, up, &side.lofted);
        let counterclockwise = ((lane == Direction::Along) == up) == (first.direction == Direction::Along);
        let directed = |d: Direction, forwards: bool| if forwards { d } else { d.reversed() };
        let bottom = piece_of(
            world,
            copies.edges[&(first.edge, SweepEnd::Start)],
            directed(first.direction, counterclockwise),
            &lofted.sections[0],
        );
        let top = piece_of(
            world,
            copies.edges[&(last.edge, SweepEnd::End)],
            directed(last.direction, !counterclockwise),
            &lofted.sections[n - 1],
        );
        let loops = if chain.rails.is_empty() {
            SideLoops::Rings { bottom, top }
        } else {
            let m = chain.pieces.len();
            let edges = &self.rails[side.chain];
            // The side edge at u = 0 (k = 0) or u = 1 (k = 1) of this piece, run up from the first section or down.
            let rail = |k: usize, upwards: bool| {
                let edge = edges[(side.piece + k) % m];
                let along = if ascends(&lofted.rails[k]) {
                    Direction::Along
                } else {
                    Direction::Against
                };
                piece_of(world, edge, directed(along, upwards), &lofted.rails[k].3)
            };
            let (ahead, back) = if counterclockwise {
                (rail(1, true), rail(0, false))
            } else {
                (rail(0, true), rail(1, false))
            };
            SideLoops::Between {
                bottom,
                ahead: Some(ahead),
                top,
                back: Some(back),
            }
        };
        add_side(world, self.shell, &side.lofted, facing, loops, name);
    }
}
