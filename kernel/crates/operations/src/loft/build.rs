//! The loft built from its matched sections: per matched piece the maps from u to the curves of its sections and the
//! surface through them, the checks of the surfaces, and the cells of the result.
//!
//! 8. **Surfaces and checks:** the nodes in v from the chord lengths between the centroids of the sections; per piece
//!    the maps of its sections ([`map_of`]) and the surface ([`pm_geometric_algorithms::loft`]), moved onto the guides
//!    of its stretch where the loft has any ([`outer_guidance`], [`pm_geometric_algorithms::guided_loft`]); the
//!    surface of the piece must be regular over the whole face. In a solid it must also leave the first and the last
//!    section to one side, the same side for every piece, as a cap lies in the plane of the section there. A sheet has
//!    no cap, and its side faces may leave a section to both sides.
//! 9. **Cells:** the copies of the vertices and edges of the first and the last section, a side edge per matched vertex
//!    (along the guide where one runs, smooth where the side faces join tangentially), the caps from the faces
//!    of the first and the last section, a side face per piece, all
//!    through the rules of the product ([`add_cap`], [`add_side`]). A loft of the side alone ([`loft_surface`]) has
//!    the same cells without the caps, and is a sheet per chain of loops; through open contours it has one side edge
//!    more than pieces, the last one at the u = 1 of its last piece, and its side faces face as those of a loop that
//!    runs as the contour of the first section does.
//! 10. **Penetration:** a result that runs through itself fails.
//!
//! The orientation follows the rules of the sweep with the derivative S_v of the loft surface at the first sheet in
//! place of the vector of an extrusion: the material goes to the side of the normal of the first sheet if n₀ · S_v > 0
//! (`up`), so the cap at the start is reversed if `up`, the cap at the end if nₙ · S_v < 0, and a side face faces by
//! [`side_facing`]. The side faces of a sheet that leave the first section to both sides face as if they left it to the
//! side the course of the loft goes to. The first sheet is the reference section of the surfaces
//! ([`pm_geometric_algorithms::reference_section`]), also where a point comes before it.
//!
//! A point at an end ([`crate::LoftEnds`]) is a section of every surface ([`LoftSection::of_point`]), its node the
//! chord from the centroid of the sheet beside it; it has no copy and no cap, and the side edges end in one vertex
//! there, its apex ([`LoftCell::Apex`]), where every side face closes ([`SideLoops::Apex`]).
//!
//! **Cost:** per piece the weights of the blend once, a loft surface from n + 1 shared curves, the normal cone over its
//! face (subdivided only along a fold) and an interval of S_v per end; O(pieces × sections) objects; the test of the
//! penetration O(faces²) box tests and an intersection per pair whose boxes meet.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::{GeometricAlgorithmsCurve, GuidedEnd};
use pm_geometry::{
    Circle, Curve, CurveEval, Frame, GuidedLoftSurface, Line2, LoftAnchor, LoftBlend, LoftGuidance, LoftGuide,
    LoftSection, LoftSurface, NormalCone, PCurve, ParameterAxis, Plane, REGULARITY_MAX_DEPTH, SectionMap, StretchMap,
    SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Comparison, Range, Vec2, Vec3, classify, compare_exact, compare_parameters, floored_tolerance,
    larger_tolerance, largest_tolerance, same_parameter, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, LaneSpec, ShellId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use super::{
    GuideInfluence, LoftCell, LoftEnds, LoftError, LoftProfile, MatchedLoop, MatchedPiece, Matching, Section,
    SheetConnection, SheetGuide, index, match_sections,
};
use crate::SweepEnd;
use crate::product::{SideLoops, SidePiece, Swept, add_cap, add_side, is_smooth, sheet_bodies, side_facing};
use crate::unnamed;

/// The largest slope of the map of a section at a smooth vertex relative to the secant of its piece: 2, the most the
/// harmonic mean of the lengths of two pieces reaches against either of them on lines and arcs (Fritsch and Butland),
/// below the bound 3 within which a cubic map with these slopes at its ends is monotone. Taken as the limit of every
/// speed, also on ellipses and splines, both ends of a piece may reach it together and the map stays monotone; the bound
/// 3 itself is not, where both ends reach it. Follows from the mathematics of the cubic.
const SMOOTH_SLOPE_LIMIT: f64 = 2.0;

/// A part of a matched piece of a loft with everything its side face needs: the whole piece, or where the joints of
/// its guides cut it, the part between two of them, or between a section and a joint ([`LoftGuidance::joints`]).
///
/// Invariant: `edges` holds one edge per section, `lofted` passes through their pieces; `range` lies in the range of
/// the nodes, the parts of one piece follow each other in v from the first node to the last, and `guide_pieces` is
/// empty exactly where `range` is the whole range. Established by [`loft`].
struct Side {
    /// The chain of the piece.
    chain: usize,
    /// The place of the piece in its chain.
    piece: usize,
    /// Per section the edge of the piece.
    edges: Vec<EdgeId>,
    /// The part of the piece along v, from 0 at the first section on.
    part: usize,
    /// Its range of v.
    range: (f64, f64),
    /// Per guide the part follows, its index among the guides of the loft and the piece of its chain it runs on
    /// there; empty for a piece no joint cuts.
    guide_pieces: Vec<(u32, u32)>,
    /// The surface through the pieces with its curves in the parameter plane, the guides alone on their pieces where
    /// joints cut the piece.
    lofted: Swept,
}

/// The nodes in v of the sections with the points at the ends: 0 at the first, then the chord lengths between their
/// centroids added up, a point standing for its centroid.
///
/// # Parameters
/// - `sections`: the sheets or curves of the sections in the order of the loft.
/// - `ends`: the points at the ends.
///
/// # Cost
/// O(sections).
fn nodes(sections: &[Section], ends: LoftEnds) -> Vec<f64> {
    let centroids: Vec<Vec3> = ends
        .start
        .map(|p| p.point)
        .into_iter()
        .chain(sections.iter().map(|s| s.centroid))
        .chain(ends.end.map(|p| p.point))
        .collect();
    let mut at = 0.0;
    let mut nodes = Vec::with_capacity(centroids.len());
    for (k, &c) in centroids.iter().enumerate() {
        if k > 0 {
            at += c.dist(centroids[k - 1]);
        }
        nodes.push(at);
    }
    nodes
}

/// Per side edge of `chain` whether every section is smooth at its vertex ([`is_smooth`]).
/// A split point inside a curve is smooth by the same test, at an angle of 0.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `sections`: the sections, their profiles read after splitting.
/// - `chain`: the matched chain.
///
/// # Cost
/// O(rails × sections), the lengths of two edges per vertex.
fn smooth_sections(world: &World, sections: &[Section], chain: &MatchedLoop) -> Vec<bool> {
    chain
        .rails
        .iter()
        .map(|rail| {
            rail.iter().zip(sections).all(|(&v, s)| {
                let through = s.profile.joins.get(&v).and_then(|join| join.through());
                through.is_some_and(|steps| is_smooth(world, v, steps))
            })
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
/// - `rail`: the side edge, between two pieces: smooth, so not at an end of an open chain.
/// - `k`: the section.
fn smooth_speed(world: &World, chain: &MatchedLoop, rail: usize, k: usize) -> f64 {
    let beside = |piece: Option<usize>| &chain.pieces[piece.expect("a smooth side edge joins two pieces")][k];
    let (before, after) = (beside(chain.piece_before(rail)), beside(chain.piece_after(rail)));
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

/// The map of section `k` of piece `i` of `chain`: affine in the parameter of its curve, except at an end
/// with shared speed, where its slope is the shared speed ([`smooth_speed`]) over the speed of its curve there, a
/// monotone cubic; the other end of such a piece keeps the slope of the secant.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `chain`: the matched chain.
/// - `shared`: per side edge whether the two pieces share a speed there.
/// - `i`: the piece.
/// - `k`: the section.
///
/// # Cost
/// O(1), the lengths of up to four edges.
fn map_of(world: &World, chain: &MatchedLoop, shared: &[bool], i: usize, k: usize) -> SectionMap {
    let p = &chain.pieces[i][k];
    let (t_start, t_end) = p.range;
    let secant = t_end - t_start;
    let slope_at = |rail: usize, at_start: bool| {
        (!chain.rails.is_empty() && shared[rail]).then(|| {
            let (_, speed) = length_and_speed(world, p, at_start);
            smooth_speed(world, chain, rail, k) / speed * sign_of(secant)
        })
    };
    match (slope_at(i, true), slope_at(chain.rail_after(i), false)) {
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
    Loft(Box<LoftSurface>),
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

    /// The point at `(u, v)`.
    fn eval(&self, at: Vec2) -> Vec3 {
        match self {
            General::Loft(s) => s.eval(at.x, at.y),
            General::Guided(s) => s.eval(at.x, at.y),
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

/// The index among the guides of the loft of the guide the side edge at the start of piece `rail` of the outer chain
/// runs along; empty for a side edge without a guide.
///
/// # Parameters
/// - `matching`: the matched sections.
/// - `rail`: the piece of the outer chain whose start is the side edge.
fn guide_on(matching: &Matching, rail: usize) -> Option<usize> {
    matching.loops[0].connections[rail]?.checked_sub(matching.connections)
}

/// How a piece of the outer chain moves onto guides ([`outer_guidance`]).
struct PieceGuidance {
    /// What the surface follows.
    guidance: LoftGuidance,
    /// The indices among the guides of the loft of those of `guidance`, in its order.
    indices: Vec<usize>,
    /// What its ends at u = 0 and u = 1 run along.
    ends: [GuidedEnd; 2],
}

/// How the pieces of the outer chain move onto the guides of the loft ([`LoftGuidance`]) under the influence
/// `influence` ([`GuideInfluence`]). The outer loop is cut into stretches at its cuts: with
/// [`GuideInfluence::ToNextSharp`], as CADFS
/// moves a loft onto its guides, at its sharp side edges (`sharp`); with [`GuideInfluence::ToNextGuide`] nowhere;
/// an open chain is cut at its two ends as well, which join no pieces. Every piece of a stretch follows the guides of
/// the whole stretch, kept at the cuts at its ends that no guide runs along. The anchors of a stretch are its guides
/// and its kept ends in the order of the loop (from its first cut, or from side edge 0 where it has none), and a piece
/// lies between the nearest anchor at or before its start and the nearest at or after its end, at the fractions of the
/// length of the outer loop between them, the lengths of the pieces averaged over the sections. A stretch follows its
/// anchors by the affine map of them ([`StretchMap::Affine`]) for [`GuideInfluence::ToNextSharp`], by the blend of
/// their moves alone ([`StretchMap::Identity`]) for [`GuideInfluence::ToNextGuide`]. So a closed loop without cuts and
/// with one guide moves along with it, unscaled. Except where the influence reaches to the next sharp side edge and
/// that guide makes a surface of revolution ([`revolves`]): then the ring is scaled and turned about its centre onto it
/// ([`LoftGuidance::Ring`]). Empty for a piece of a stretch without guides.
///
/// Special case: straight guides between two sections move nothing. Such a guide runs from the point of the first
/// section to that of the last, as the ruled loft does at that end, and its parameter runs in proportion to v as the
/// point of the loft does, so its move is 0; where every guide of a stretch is straight the map is the identity, and
/// its pieces are the loft without them, which folds to the analytic surface it has (the plane of two segments).
/// Tested against the guided surface.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `matching`: the matched sections.
/// - `guides`: the guides of the loft.
/// - `sharp`: per side edge of the outer chain whether it is sharp in some section.
/// - `influence`: how far the move of a guide reaches.
///
/// # Cost
/// O(pieces²) for the anchors and fractions of every piece, the lengths of the pieces once.
fn outer_guidance(
    world: &World,
    matching: &Matching,
    guides: &[SheetGuide],
    sharp: &[bool],
    influence: GuideInfluence,
) -> Vec<Option<PieceGuidance>> {
    let chain = &matching.loops[0];
    let m = chain.pieces.len();
    let map = match influence {
        GuideInfluence::ToNextSharp => StretchMap::Affine,
        GuideInfluence::ToNextGuide => StretchMap::Identity,
    };
    // The side edges a stretch ends at: the sharp ones, or with an influence past them the ends of an open chain.
    let rails = chain.rails.len();
    let cut: Vec<bool> = (0..rails)
        .map(|r| match influence {
            GuideInfluence::ToNextSharp => sharp[r],
            GuideInfluence::ToNextGuide => !chain.closed && (r == 0 || r + 1 == rails),
        })
        .collect();
    let rings = influence == GuideInfluence::ToNextSharp;
    let normals: Vec<Vec3> = matching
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
    let loft_guide = |g: usize| LoftGuide {
        chain: guides[g].chain.clone(),
        parameters: matching.guides[g].parameters.clone(),
        alone: None,
    };
    let ring = |g: usize, ends: [GuidedEnd; 2]| PieceGuidance {
        guidance: LoftGuidance::Ring {
            guide: loft_guide(g),
            centres: matching.sections.iter().map(|s| s.loop_centroids[s.outer]).collect(),
            normals: normals.clone(),
        },
        indices: vec![g],
        ends,
    };
    // A chain of rings not split: one piece, around from its guide.
    if chain.rails.is_empty() {
        return vec![guide_on(matching, 0).map(|g| {
            let ends = [GuidedEnd::Guide(0); 2];
            if rings && revolves(world, matching, guides, g) {
                return ring(g, ends);
            }
            PieceGuidance {
                guidance: LoftGuidance::Span {
                    anchors: vec![LoftAnchor::Guide(loft_guide(g))],
                    normals: normals.clone(),
                    between: [0, 0],
                    fractions: [0.0, 1.0],
                    map,
                },
                indices: vec![g],
                ends,
            }
        })];
    }
    let straight = |g: usize| {
        matching.sections.len() == 2
            && guides[g]
                .chain
                .pieces()
                .iter()
                .all(|p| matches!(p.curve, Curve::Line(_)))
    };
    let corners: Vec<usize> = (0..rails).filter(|&r| cut[r]).collect();
    let guided: Vec<usize> = (0..rails).filter(|&r| guide_on(matching, r).is_some()).collect();
    let revolving = (rings && corners.is_empty() && guided.len() == 1)
        .then(|| guide_on(matching, guided[0]).expect("a guided side edge"))
        .filter(|&g| revolves(world, matching, guides, g));
    if let Some(g) = revolving {
        let end_at = |r: usize| {
            if r == guided[0] {
                GuidedEnd::Guide(0)
            } else {
                GuidedEnd::Moved
            }
        };
        return (0..m)
            .map(|i| (!straight(g)).then(|| ring(g, [end_at(i), end_at((i + 1) % m)])))
            .collect();
    }
    // The lengths of the pieces, averaged over the sections.
    let lengths: Vec<f64> = chain
        .pieces
        .iter()
        .map(|p| p.iter().map(|q| world.edge(q.edge).length()).sum::<f64>() / p.len() as f64)
        .collect();
    // A loop with fewer than two cuts is one stretch that closes: it ends at the side edge it begins at.
    let closed = chain.closed && corners.len() < 2;
    let mut out: Vec<Option<PieceGuidance>> = (0..m).map(|_| None).collect();
    // Each stretch by the side edge it begins at and the number of its pieces: around a loop from every cut to the
    // next (from side edge 0 where it has none), along an open chain between two cuts that follow each other, its
    // ends among them.
    let stretches: Vec<(usize, usize)> = if !chain.closed {
        corners.windows(2).map(|pair| (pair[0], pair[1] - pair[0])).collect()
    } else if closed {
        vec![(corners.first().copied().unwrap_or(0), m)]
    } else {
        (0..corners.len())
            .map(|k| {
                let (begin, next) = (corners[k], corners[(k + 1) % corners.len()]);
                (begin, (next + m - begin) % m)
            })
            .collect()
    };
    // The points of a side edge in the sections: where its piece begins, or at the end of an open chain where the
    // last piece ends.
    let kept = |r: usize| -> Vec<Vec3> {
        let (piece, at_start) = chain.piece_after(r).map_or((m - 1, false), |piece| (piece, true));
        chain.pieces[piece]
            .iter()
            .map(|p| {
                let t = if at_start { p.range.0 } else { p.range.1 };
                world.edge(p.edge).curve().eval(t)
            })
            .collect()
    };
    for &(begin, steps) in &stretches {
        // The side edges of the walk, at their distance along the chain from its start.
        let side_edge = |w: usize| if chain.closed { (begin + w) % m } else { begin + w };
        let mut at = 0.0;
        let mut walk: Vec<(usize, f64)> = Vec::with_capacity(steps + 1);
        for w in 0..=steps {
            walk.push((side_edge(w), at));
            if w < steps {
                at += lengths[side_edge(w)];
            }
        }
        // The anchors: per place on the walk (without its end where the walk closes) a guide, or a kept corner.
        let mut anchors = Vec::new();
        let mut places = Vec::new();
        let mut indices = Vec::new();
        for (w, &(r, _)) in walk.iter().enumerate().take(if closed { steps } else { steps + 1 }) {
            let anchor = match guide_on(matching, r) {
                Some(g) => {
                    indices.push(g);
                    LoftAnchor::Guide(loft_guide(g))
                }
                None if cut[r] => LoftAnchor::Kept(kept(r)),
                None => continue,
            };
            anchors.push(anchor);
            places.push(w);
        }
        if indices.is_empty() || indices.iter().all(|&g| straight(g)) {
            continue;
        }
        // What the side edge at each place on the walk runs along: a guide by its index among those of the anchors,
        // a kept corner, or nothing.
        let end_at = |w: usize| {
            let place = if closed { w % steps } else { w };
            match places.iter().position(|&p| p == place) {
                Some(a) => match anchors[a] {
                    LoftAnchor::Guide(_) => GuidedEnd::Guide(
                        anchors[..a]
                            .iter()
                            .filter(|x| matches!(x, LoftAnchor::Guide(_)))
                            .count(),
                    ),
                    LoftAnchor::Kept(_) => GuidedEnd::Kept,
                },
                None => GuidedEnd::Moved,
            }
        };
        let total = walk[steps].1;
        for w in 0..steps {
            let piece = walk[w].0;
            // The nearest anchor at or before the start and at or after the end, around the loop where it closes.
            let a = places.iter().rposition(|&p| p <= w);
            let b = places.iter().position(|&p| p > w);
            let (a, from) = match a {
                Some(a) => (a, walk[places[a]].1),
                None => (places.len() - 1, walk[places[places.len() - 1]].1 - total),
            };
            let (b, to) = match b {
                Some(b) => (b, walk[places[b]].1),
                None => (0, walk[places[0]].1 + total),
            };
            let span = to - from;
            let fractions = [(walk[w].1 - from) / span, (walk[w + 1].1 - from) / span];
            out[piece] = Some(PieceGuidance {
                guidance: LoftGuidance::Span {
                    anchors: anchors.clone(),
                    normals: normals.clone(),
                    between: [a, b],
                    fractions,
                    map,
                },
                indices: indices.clone(),
                ends: [end_at(w), end_at(w + 1)],
            });
        }
    }
    out
}

/// True if the one guide `g` of a closed outer loop without sharp side edges makes the surface of revolution of the
/// guide: every outer loop one circle (all its pieces on the circle of the first within the sum of their tolerances),
/// the circles about one axis ([`pm_geometry::Circle::is_coaxial_with`], within the sum of the tolerances of the
/// first section and of each other), and every curve of the guide in the plane through that axis and the point of the
/// guide at the first section, within the linear resolution ([`GeometricAlgorithmsCurve::in_plane`]). That criterion
/// is sufficient, not necessary: where a curve of the guide lies in the plane but not provably (a NURBS piece asked
/// beyond its knots), the answer is false and the loft takes the general construction, its sections moved along the
/// guide instead of turned about the axis.
///
/// Only there is every ring scaled about its centre onto the guide, which makes the surface of revolution of the
/// guide; elsewhere one guide moves the section along it unscaled.
///
/// # Parameters
/// - `world`: the world of the sheets.
/// - `matching`: the matched sections.
/// - `guides`: the guides of the loft.
/// - `g`: the guide.
///
/// # Cost
/// O(pieces × sections) comparisons of circles, one per curve of the guide.
fn revolves(world: &World, matching: &Matching, guides: &[SheetGuide], g: usize) -> bool {
    let chain = &matching.loops[0];
    let circle_of = |e: EdgeId| match world.edge(e).curve() {
        Curve::Circle(c) => Some(*c),
        _ => None,
    };
    // Per section its circle, if its outer loop is one.
    let circles: Option<Vec<Circle>> = (0..matching.sections.len())
        .map(|k| {
            let first = chain.pieces[0][k].edge;
            let circle = circle_of(first)?;
            chain
                .pieces
                .iter()
                .all(|p| {
                    let e = p[k].edge;
                    let tol = world.edge(first).tolerance() + world.edge(e).tolerance();
                    circle_of(e).is_some_and(|c| circle.coincides(&c, tol))
                })
                .then_some(circle)
        })
        .collect();
    let Some(circles) = circles else {
        return false;
    };
    let sections = &matching.sections;
    let coaxial = circles
        .iter()
        .zip(sections)
        .all(|(c, s)| circles[0].is_coaxial_with(c, sections[0].tol + s.tol));
    if !coaxial {
        return false;
    }
    let axis = circles[0].frame().z();
    let centre = circles[0].frame().origin();
    let guide = &guides[g].chain;
    let at = guide.eval(matching.guides[g].parameters[0]);
    let Some(meridian) = Frame::new(centre, axis.cross((at - centre).perpendicular_to(axis)), axis) else {
        return false;
    };
    let plane = Plane::new(meridian);
    guide
        .pieces()
        .iter()
        .all(|p| p.curve.in_plane(&plane, p.t0, p.t1).is_some())
}

/// Where the loft surface is not regular over `region`, none if it is: its normal cone there excludes the zero, or it
/// does over each quarter, down to [`REGULARITY_MAX_DEPTH`]; the first cell not proven then is not regular, and its
/// middle is the place. Subdivides only where the cone does not prove it, along a fold.
///
/// # Parameters
/// - `surface`: the loft surface of a piece.
/// - `region`: the region of its parameter plane.
/// - `depth`: the number of quarterings so far.
fn fold_in(surface: &General, region: Box2, depth: usize) -> Option<Vec2> {
    if !surface.normal_cone(region).is_all() {
        return None;
    }
    if depth == REGULARITY_MAX_DEPTH {
        return Some((region.min + region.max) * 0.5);
    }
    region
        .quarters()
        .into_iter()
        .find_map(|q| fold_in(surface, q, depth + 1))
}

/// The side to which the loft surface leaves the section at its node `v`, over the whole piece u ∈ [0, 1]: true where
/// `normal` · S_v > 0, false where it is negative; where it changes or is not decided, the first u it does so at as the
/// error. Decided per range of u by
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
fn leaves_to(surface: &General, v: f64, normal: Vec3, height: f64, tol: f64) -> Result<bool, f64> {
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
                return Err(u0);
            }
            side = Some(above);
            continue;
        }
        let middle = (u0 + u1) / 2.0;
        if depth == REGULARITY_MAX_DEPTH {
            return Err(middle);
        }
        cells.push((middle, u1, depth + 1));
        cells.push((u0, middle, depth + 1));
    }
    Ok(side.expect("the ranges cover the piece, and each decides or fails"))
}

/// Merges the side `side` of one piece at an end of the loft into the side of all pieces there.
///
/// # Errors
/// The first u of the piece at which it leaves the section to no one side, or to the other side than the pieces before.
///
/// # Parameters
/// - `all`: the side of the pieces so far, empty before the first.
/// - `side`: the side of this piece ([`leaves_to`]).
fn same_side(all: &mut Option<bool>, side: Result<bool, f64>) -> Result<(), f64> {
    let side = side?;
    if all.is_some_and(|s| s != side) {
        return Err(0.0);
    }
    *all = Some(side);
    Ok(())
}

/// See [`crate::OperationsWorld::loft`].
#[allow(
    clippy::too_many_arguments,
    reason = "the sections, the points at their ends, the start, the connections and the guides of a loft with their influence"
)]
pub(crate) fn loft(
    world: &mut World,
    bodies: &[BodyId],
    ends: LoftEnds,
    start: super::LoftAlignment,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    influence: GuideInfluence,
    body: Name,
    name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    Trace::span(Span::Loft, Module::Operations, || {
        let sections: Vec<LoftProfile> = bodies.iter().map(|&b| LoftProfile::Sheet(b)).collect();
        let matching = match_sections(world, &sections, ends, start, connections, guides)?;
        let target = Target {
            kind: BodyKind::Solid,
            name: body,
        };
        lofted(world, &matching, guides, influence, target, name)
    })
}

/// See [`crate::OperationsWorld::loft_surface`].
#[allow(
    clippy::too_many_arguments,
    reason = "the sections, the points at their ends, the start, the connections and the guides of a loft with their influence"
)]
pub(crate) fn loft_surface(
    world: &mut World,
    sections: &mut [LoftProfile],
    ends: LoftEnds,
    start: super::LoftAlignment,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    influence: GuideInfluence,
    body: Name,
    name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<Vec<BodyId>, LoftError> {
    Trace::span(Span::Loft, Module::Operations, || {
        let matching = match_sections(world, &*sections, ends, start, connections, guides)?;
        // The profiles of curves follow the split and the direction of the matching, whatever becomes of the loft.
        for (k, section) in sections.iter_mut().enumerate() {
            if let LoftProfile::Curves(curves) = section {
                curves.contours[0].steps = matching.loops[0].steps(k);
            }
        }
        let target = Target {
            kind: BodyKind::Sheet,
            name: body,
        };
        let sheet = lofted(world, &matching, guides, influence, target, name)?;
        Ok(sheet_bodies(world, sheet))
    })
}

/// The body a loft builds.
struct Target {
    /// A solid, with the faces of the first and the last section as its caps, or a sheet of one shell of the side
    /// faces alone, whose pieces the caller makes bodies of ([`sheet_bodies`]).
    kind: BodyKind,
    /// Its name.
    name: Name,
}

/// The loft through the matched sections `matching` as the one body `target`: the surfaces of the pieces, their
/// checks and the cells of the result (steps 8 to 10 of the module). The other parameters as for
/// [`crate::OperationsWorld::loft`].
fn lofted(
    world: &mut World,
    matching: &Matching,
    guides: &[SheetGuide],
    influence: GuideInfluence,
    target: Target,
    mut name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    {
        let sections = &matching.sections;
        let n = sections.len();
        let ends = matching.ends;
        let nodes = nodes(sections, ends);
        let height = nodes[nodes.len() - 1];
        // The node of sheet k among all sections.
        let node = |k: usize| nodes[k + ends.before()];
        let mut shared: Vec<Vec<bool>> = matching
            .loops
            .iter()
            .map(|chain| smooth_sections(world, sections, chain))
            .collect();
        // The section maps share a speed at smooth vertices except where a guide or the correction between
        // anchors can change the transverse derivative. The finished faces determine tangency along each rail.
        let sharp: Vec<bool> = shared[0].iter().map(|&s| !s).collect();
        let outer = outer_guidance(world, matching, guides, &sharp, influence);
        // Per place where a piece of the outer chain begins or the open chain ends: whether its side edge runs along
        // a guide that a piece beside it follows, and whether the map of the stretch of its piece misses an anchor.
        let chain = &matching.loops[0];
        let places = chain.connections.len();
        let guided: Vec<bool> = (0..places)
            .map(|rail| guide_on(matching, rail).is_some() && chain.pieces_beside(rail).any(|p| outer[p].is_some()))
            .collect();
        let missed: Vec<bool> = (0..places)
            .map(|rail| {
                chain
                    .piece_after(rail)
                    .and_then(|piece| outer[piece].as_ref())
                    .is_some_and(|g| matches!(g.ends[0], GuidedEnd::Moved) && !g.guidance.carries_every_anchor())
            })
            .collect();
        for ((share, &guided), &missed) in shared[0].iter_mut().zip(&guided).zip(&missed) {
            *share = *share && !guided && !missed;
        }
        let (mut up, mut end_up) = (None, None);
        let mut leaves_to_both = false;
        let mut sides = Vec::new();
        let mut piece = 0;
        for (c, chain) in matching.loops.iter().enumerate() {
            for i in 0..chain.pieces.len() {
                let at = index(piece);
                piece += 1;
                let edges: Vec<EdgeId> = chain.pieces[i].iter().map(|p| p.edge).collect();
                let pieces: Vec<LoftSection> = ends
                    .start
                    .map(|p| LoftSection::of_point(p.point))
                    .into_iter()
                    .chain((0..n).map(|k| {
                        let curve = world.edge(edges[k]).curve().clone();
                        LoftSection::new(curve, map_of(world, chain, &shared[c], i, k))
                    }))
                    .chain(ends.end.map(|p| LoftSection::of_point(p.point)))
                    .collect();
                let plain = LoftSurface::new(pieces.clone(), LoftBlend::new(&nodes));
                let guidance = if c == 0 {
                    outer.get(i).and_then(Option::as_ref)
                } else {
                    None
                };
                if let Some(g) = guidance {
                    for (guide, &k) in g.guidance.guides().into_iter().zip(&g.indices) {
                        if let Some(at) = guide.turns_back(plain.blend()) {
                            return Err(LoftError::GuideTurnsBack { guide: index(k), at });
                        }
                    }
                }
                // The bounds of the parts in v: the sections at the ends, the joints of the guides between.
                let joints = guidance
                    .map(|g| {
                        let tols: Vec<f64> = g.indices.iter().map(|&k| guides[k].tol).collect();
                        g.guidance.joints(plain.blend(), &tols)
                    })
                    .unwrap_or_default();
                let bounds: Vec<f64> = std::iter::once(nodes[0])
                    .chain(joints.iter().copied())
                    .chain(std::iter::once(height))
                    .collect();
                let tol = largest_tolerance(edges.iter().map(|&e| world.edge(e).tolerance()));
                let last_part = bounds.len() - 2;
                for (part, range) in bounds.windows(2).enumerate() {
                    let (lo, hi) = (range[0], range[1]);
                    let followed = guidance.map(|g| {
                        if joints.is_empty() {
                            g.guidance.clone()
                        } else {
                            g.guidance.alone_at(plain.blend(), (lo + hi) / 2.0)
                        }
                    });
                    let general = match &followed {
                        None => General::Loft(Box::new(plain.clone())),
                        Some(f) => General::Guided(Box::new(GuidedLoftSurface::new(plain.clone(), f.clone()))),
                    };
                    let region = Box2::new(Vec2::new(0.0, lo), Vec2::new(1.0, hi));
                    if let Some(there) = fold_in(&general, region, 0) {
                        return Err(LoftError::Folds {
                            piece: at,
                            at: general.eval(there),
                        });
                    }
                    let (first, last) = (&sections[0], &sections[n - 1]);
                    if part == 0 {
                        let v = node(0);
                        let side = leaves_to(&general, v, first.profile.normal, height, first.tol);
                        if let Err(u) = same_side(&mut up, side) {
                            // A cap lies in the plane of the section; a sheet has none.
                            if target.kind == BodyKind::Solid {
                                return Err(LoftError::Reverses {
                                    end: SweepEnd::Start,
                                    at: general.eval(Vec2::new(u, v)),
                                });
                            }
                            leaves_to_both = true;
                        }
                    }
                    // A point after the last sheet leaves no cap there to face, and a sheet has none.
                    if part == last_part && ends.end.is_none() && target.kind == BodyKind::Solid {
                        let v = node(n - 1);
                        let side = leaves_to(&general, v, last.profile.normal, height, last.tol);
                        if let Err(u) = same_side(&mut end_up, side) {
                            return Err(LoftError::Reverses {
                                end: SweepEnd::End,
                                at: general.eval(Vec2::new(u, v)),
                            });
                        }
                    }
                    let lofted = match (followed, guidance) {
                        (Some(f), Some(g)) => {
                            pm_geometric_algorithms::guided_loft(&pieces, &nodes, f, g.ends, Range::new(lo, hi), tol)
                        }
                        _ => pm_geometric_algorithms::loft(&pieces, &nodes, tol),
                    }
                    .map_err(|_| LoftError::NotConverged(at))?;
                    let guide_pieces = match (&general, guidance) {
                        (General::Guided(s), Some(g)) if !joints.is_empty() => s
                            .guidance()
                            .guides()
                            .into_iter()
                            .zip(&g.indices)
                            .map(|(guide, &k)| {
                                (
                                    index(k),
                                    index(guide.alone.expect("a part between joints follows its guides alone")),
                                )
                            })
                            .collect(),
                        _ => Vec::new(),
                    };
                    sides.push(Side {
                        chain: c,
                        piece: i,
                        edges: edges.clone(),
                        part,
                        range: (lo, hi),
                        guide_pieces,
                        lofted: Swept::Lofted(Box::new(lofted)),
                    });
                }
            }
        }
        // A sheet faces as the side faces of the solid; one that no solid has faces by the course.
        let up = if leaves_to_both {
            !matching.courses[0].reversed
        } else {
            up.expect("a loft has a piece")
        };
        build(world, matching, &guided, &sides, (up, end_up), target, &mut name)
    }
}

/// The vertices and edges of the copies of the first and the last section, by the object of the section and its end,
/// and the apexes of the points at the ends.
///
/// Invariant: every vertex and every edge of the first and the last sheet has its copy where no point lies beyond it,
/// the copy of an edge between the copies of its vertices; every point at an end its apex. Established by [`build`].
#[derive(Default)]
struct Copies {
    /// Per vertex of the first or the last section its copy.
    vertices: BTreeMap<(VertexId, SweepEnd), VertexId>,
    /// Per edge of the first or the last section its copy.
    edges: BTreeMap<(EdgeId, SweepEnd), EdgeId>,
    /// Per end with a point its apex.
    apexes: BTreeMap<SweepEnd, VertexId>,
}

impl Copies {
    /// The vertex a side edge through `vertex` of the sheet at the end `end` ends in: the apex of a point beyond it, or
    /// the copy of the vertex.
    fn rail_end(&self, vertex: VertexId, end: SweepEnd) -> VertexId {
        self.apexes
            .get(&end)
            .copied()
            .unwrap_or_else(|| self.vertices[&(vertex, end)])
    }
}

/// Creates the cells of the loft (see the module): asks the names of all faces before anything is created, then the
/// body, the copies, the side edges with the vertices where joints cut them, the edges across the pieces at the
/// joints, the caps of a solid and the side faces, and checks that the result does not run through itself.
///
/// # Parameters
/// - `world`: the world of the sheets and the result.
/// - `matching`: the matched sections.
/// - `guided`: per connection of the outer chain whether the side edge follows a guide.
/// - `sides`: the parts of the matched pieces with their surfaces, chain by chain, piece by piece, part by part.
/// - `up`: the side faces leave the first sheet to the side of its normal.
/// - `end_up`: the side faces leave the last sheet to the side of its normal; empty for a sheet and where a point
///   follows the last sheet.
/// - `target`: the body to build: a solid, with caps, or a sheet, without, and its name.
/// - `name`: the callback of the feature.
///
/// # Errors
/// [`LoftError::CrossesItself`] if two faces of the result cut each other; the result is removed then.
fn build(
    world: &mut World,
    matching: &Matching,
    guided: &[bool],
    sides: &[Side],
    (up, end_up): (bool, Option<bool>),
    target: Target,
    name: &mut impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    let sections = &matching.sections;
    let n = sections.len();
    // The ends with a sheet, which have copies and caps; a point there has neither.
    let ends: Vec<(SweepEnd, &Section)> = [(SweepEnd::Start, &sections[0]), (SweepEnd::End, &sections[n - 1])]
        .into_iter()
        .filter(|&(end, _)| matching.ends.at(end).is_none())
        .collect();
    let mut face_name = |world: &World, cell: LoftCell<'_>| name(world, cell).unwrap_or_else(|| unnamed(cell));
    let caps: Option<Vec<Name>> = match target.kind {
        BodyKind::Solid => Some(
            ends.iter()
                .map(|&(end, s)| face_name(world, LoftCell::Cap(s.profile.face().face, end)))
                .collect(),
        ),
        BodyKind::Sheet => None,
    };
    let side_names: Vec<Name> = sides
        .iter()
        .map(|side| face_name(world, LoftCell::Side(&side.edges, &side.guide_pieces)))
        .collect();
    let result = world.add_body(target.kind, target.name);
    let shell = world.add_shell(result);
    let mut copies = Copies::default();
    // The side edges end in the apex of a point; rings that are not split have no side edge, and their side face
    // closes in a pole there without a vertex.
    let railed = matching.loops.iter().any(|chain| !chain.rails.is_empty());
    for end in [SweepEnd::Start, SweepEnd::End] {
        if let Some(point) = matching.ends.at(end).filter(|_| railed) {
            let apex = world.add_vertex(point.point, point.tol, name(world, LoftCell::Apex(end)));
            copies.apexes.insert(end, apex);
        }
    }
    for &(end, s) in &ends {
        for &v in &s.profile.vertices {
            let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
            let copy = world.add_vertex(point, tol, name(world, LoftCell::VertexCopy(v, end)));
            copies.vertices.insert((v, end), copy);
        }
    }
    for &(end, s) in &ends {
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
    let parts = Parts::of(matching, sides);
    let rails = add_rails(world, matching, guided, &parts, &copies, name);
    let joints = add_joints(world, matching, &parts, &rails, name);
    let cells = Cells {
        shell,
        matching,
        copies,
        rails,
        joints,
        up,
    };
    for ((end, s), cap) in ends.into_iter().zip(caps.into_iter().flatten()) {
        let reversed = match end {
            SweepEnd::Start => up,
            SweepEnd::End => !end_up.expect("the side of the last sheet is read where it has a cap"),
        };
        add_cap(
            world,
            shell,
            s.profile.face(),
            s.profile.face().plane.clone(),
            |lane| {
                Some(LaneSpec {
                    edge: cells.copies.edges[&(lane.edge, end)],
                    ..lane
                })
            },
            reversed,
            cap,
        );
    }
    for (side, side_name) in sides.iter().zip(side_names) {
        cells.add_side_face(world, side, side_name);
    }
    for rail in cells.rails.iter().flatten().flatten() {
        let smooth = world.edge(rail.edge).joins_smoothly_along(crate::CONVEXITY_SAMPLES);
        world.edge_mut(rail.edge).set_smooth(smooth);
    }
    if world.body(result).crosses_itself() {
        world.remove_body(result);
        return Err(LoftError::CrossesItself);
    }
    Ok(result)
}

/// The parts of the matched pieces by chain and piece, and where the side edges are cut.
///
/// Invariant: `parts` holds per chain, per piece, the places of its parts in the list of sides in their order along
/// v, at least one; `cuts` per chain, per side edge, the values of v strictly inside the loft where a part of a piece
/// beside it ends, ascending, those within the parameter resolution of each other once. Established by
/// [`Parts::of`].
struct Parts<'a> {
    /// The parts of the pieces.
    sides: &'a [Side],
    /// Per chain, per piece, the places of its parts in `sides`.
    parts: Vec<Vec<Vec<usize>>>,
    /// Per chain, per side edge, where it is cut.
    cuts: Vec<Vec<Vec<f64>>>,
}

impl<'a> Parts<'a> {
    /// The parts of `sides` and the cuts of the side edges of `matching`: a side edge is cut where a part of the piece
    /// before it or of the piece after it ends inside the loft.
    fn of(matching: &Matching, sides: &'a [Side]) -> Parts<'a> {
        let mut parts: Vec<Vec<Vec<usize>>> = matching
            .loops
            .iter()
            .map(|chain| vec![Vec::new(); chain.pieces.len()])
            .collect();
        for (k, side) in sides.iter().enumerate() {
            parts[side.chain][side.piece].push(k);
        }
        let inner = |chain: usize, piece: usize| -> Vec<f64> {
            let list = &parts[chain][piece];
            list[..list.len() - 1].iter().map(|&k| sides[k].range.1).collect()
        };
        let cuts = matching
            .loops
            .iter()
            .enumerate()
            .map(|(c, chain)| {
                (0..chain.rails.len())
                    .map(|r| {
                        let mut all: Vec<f64> = Vec::new();
                        for v in chain.pieces_beside(r).flat_map(|piece| inner(c, piece)) {
                            if !all.iter().any(|&x| same_parameter(x, v)) {
                                all.push(v);
                            }
                        }
                        all.sort_by(|a, b| compare_exact(*a, *b, "cuts of a side edge, apart, sorted"));
                        all
                    })
                    .collect()
            })
            .collect();
        Parts { sides, parts, cuts }
    }

    /// The part of piece `piece` of chain `chain` whose range holds [lo, hi].
    fn part_over(&self, chain: usize, piece: usize, lo: f64, hi: f64) -> &'a Side {
        let sides = self.sides;
        self.parts[chain][piece]
            .iter()
            .map(|&k| &sides[k])
            .find(|s| {
                compare_parameters(s.range.0, lo) != Comparison::Greater
                    && compare_parameters(s.range.1, hi) != Comparison::Less
            })
            .expect("the parts of a piece cover the loft, and every cut of a side edge beside it ends one of them")
    }
}

/// The parameter of the curve of a side edge where it reaches v, between the nodes `(v0, vn)`: affine in v from its
/// parameter at the first section to that at the last. A side edge between two sections is a straight line by its
/// length or a guide whose parameter runs in proportion to v, and one through more is the v line of the surface
/// ([`pm_geometric_algorithms::Lofted::rails`]), also on a folded surface, whose curves in the parameter plane run
/// otherwise.
fn rail_parameter(rail: &(Curve, f64, f64, PCurve), (v0, vn): (f64, f64), v: f64) -> f64 {
    rail.1 + (rail.2 - rail.1) * ((v - v0) / (vn - v0))
}

/// The side edge at u = 0 (`end` 0) or at u = 1 (`end` 1) of the part `side`, with its parameters at the first and
/// the last section and its curve in the parameter plane of the part.
fn rail_of(side: &Side, end: usize) -> &(Curve, f64, f64, PCurve) {
    let Swept::Lofted(l) = &side.lofted else {
        unreachable!("a side of a loft is lofted");
    };
    &l.rails[end]
}

/// An edge of a side edge: its range of v, the edge, and its vertex at the upper end of the range.
#[derive(Clone, Copy)]
struct RailEdge {
    /// The range of v.
    range: (f64, f64),
    /// The edge.
    edge: EdgeId,
    /// The vertex at the upper end of the range.
    upper: VertexId,
}

/// The side edges of a chain, each as its edges in the order of v.
type RailEdges = Vec<Vec<RailEdge>>;

/// Creates the side edge of every matched vertex: the rail at u = 0 of the piece that begins there, from the copy of
/// its vertex in the first section to that in the last, cut where a part of a piece beside it ends ([`Parts`]); each
/// edge the rail of the part of the piece over its range, run along its parameter (the ends swapped where its parameter
/// falls from the first section to the last), with the tolerance of the vertex in the first section or the distance of
/// its ends from its vertices, the larger (a guide meets the sections within their tolerance).
/// A cut has a vertex on the rail of the part below it, with the distance
/// of the rail of the part above as its tolerance where they differ. Returns per chain, per side edge, its edges with
/// their ranges of v. The side edge at the end of an open chain is the rail at u = 1 of its last piece.
///
/// # Parameters
/// - `world`: the world of the sheets and the result.
/// - `matching`: the matched sections.
/// - `guided`: per connection of the outer chain whether the side edge follows a guide.
/// - `parts`: the parts of the pieces and the cuts of the side edges.
/// - `copies`: the copies of the first and the last section.
/// - `name`: the callback of the feature.
///
/// # Cost
/// An edge per matched vertex and cut, a vertex per cut.
fn add_rails(
    world: &mut World,
    matching: &Matching,
    guided: &[bool],
    parts: &Parts<'_>,
    copies: &Copies,
    name: &mut impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Vec<RailEdges> {
    let n = matching.sections.len();
    let nodes = (parts.sides[0].range.0, parts.sides[parts.sides.len() - 1].range.1);
    let mut all = Vec::with_capacity(matching.loops.len());
    for (c, chain) in matching.loops.iter().enumerate() {
        let mut edges: RailEdges = Vec::with_capacity(chain.rails.len());
        for (r, vertices) in chain.rails.iter().enumerate() {
            // The piece whose rail the side edge is: the one that begins there at its u = 0, or at the end of an open
            // chain the last one at its u = 1.
            let (piece, end) = chain
                .piece_after(r)
                .map_or((chain.pieces.len() - 1, 1), |piece| (piece, 0));
            let lofted = |lo: f64, hi: f64| rail_of(parts.part_over(c, piece, lo, hi), end);
            let cuts = &parts.cuts[c][r];
            let bounds: Vec<f64> = std::iter::once(nodes.0)
                .chain(cuts.iter().copied())
                .chain(std::iter::once(nodes.1))
                .collect();
            // The vertices along the side edge: the copies at the ends, a new one at every cut.
            let mut along = vec![copies.rail_end(vertices[0], SweepEnd::Start)];
            for (k, &v) in cuts.iter().enumerate() {
                let below = lofted(bounds[k], v);
                let above = lofted(v, bounds[k + 2]);
                let point = below.0.eval(rail_parameter(below, nodes, v));
                let off = above.0.eval(rail_parameter(above, nodes, v)).dist(point);
                let cell_name = name(world, LoftCell::JointVertex(vertices, index(k + 1)));
                along.push(world.add_vertex(point, Some(floored_tolerance(off)), cell_name));
            }
            along.push(copies.rail_end(vertices[n - 1], SweepEnd::End));
            let mut pieces = Vec::with_capacity(bounds.len() - 1);
            for (k, range) in bounds.windows(2).enumerate() {
                let part = parts.part_over(c, piece, range[0], range[1]);
                let rail = rail_of(part, end);
                let (curve, ta, tb) = (
                    &rail.0,
                    rail_parameter(rail, nodes, range[0]),
                    rail_parameter(rail, nodes, range[1]),
                );
                let (a, b) = (along[k], along[k + 1]);
                let (t0, t1, start, end) =
                    if compare_exact(ta, tb, "the parameters of a side edge at two places apart") == Ordering::Less {
                        (ta, tb, a, b)
                    } else {
                        (tb, ta, b, a)
                    };
                let vertex = world.vertex(vertices[0]);
                let tol = if c == 0 && guided[r] {
                    // A guide meets the sections within their tolerance: its ends lie that far from the vertices.
                    let miss = |t: f64, v: VertexId| curve.eval(t).dist(world.vertex(v).point());
                    Some(larger_tolerance(
                        vertex.tolerance(),
                        larger_tolerance(miss(t0, start), miss(t1, end)),
                    ))
                } else {
                    vertex.tol()
                };
                let cell_name = name(world, LoftCell::Rail(vertices, index(k), &part.guide_pieces));
                let edge = world.add_edge(curve.clone(), t0, t1, Some(start), Some(end), tol, cell_name);
                pieces.push(RailEdge {
                    range: (range[0], range[1]),
                    edge,
                    upper: b,
                });
            }
            edges.push(pieces);
        }
        all.push(edges);
    }
    all
}

/// Creates the edge across every piece at every joint that cuts it: the u line of the surface of the part below the
/// joint, from the vertex of the cut on the side edge at u = 0 to that on the side edge at u = 1 (a ring edge without
/// vertices on a piece of a chain of rings), with the parameter u of the surface, smooth: the surfaces of the parts on
/// both sides join tangentially there, only their curvature changes. Its tolerance is its distance from the surface of
/// the part above. Returns per chain, per piece, its edges across in the order of v.
///
/// # Parameters
/// - `world`: the world of the result.
/// - `matching`: the matched sections.
/// - `parts`: the parts of the pieces.
/// - `rails`: the edges of the side edges ([`add_rails`]).
/// - `name`: the callback of the feature.
///
/// # Cost
/// An edge per joint of a piece, and the deviation of its curve from the surface above.
fn add_joints(
    world: &mut World,
    matching: &Matching,
    parts: &Parts<'_>,
    rails: &[RailEdges],
    name: &mut impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Vec<Vec<Vec<EdgeId>>> {
    let mut all = Vec::with_capacity(matching.loops.len());
    for (c, chain) in matching.loops.iter().enumerate() {
        let mut per_piece = Vec::with_capacity(chain.pieces.len());
        for (i, list) in parts.parts[c].iter().enumerate() {
            let mut across = Vec::with_capacity(list.len() - 1);
            for (k, pair) in list.windows(2).enumerate() {
                let (below, above) = (&parts.sides[pair[0]], &parts.sides[pair[1]]);
                let v = below.range.1;
                let curve = below
                    .lofted
                    .surface()
                    .parameter_line(ParameterAxis::U, v)
                    .expect("a loft surface has every u line, without a pole");
                let line = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
                let off = curve.deviation_on_surface(above.lofted.surface(), &line, 0.0, 1.0);
                // The vertex of the cut at v on a side edge: where its edge below ends.
                let vertex_at = |r: usize| {
                    rails[c][r]
                        .iter()
                        .find(|e| same_parameter(e.range.1, v))
                        .expect("a side edge beside a piece is cut at every joint of its parts")
                        .upper
                };
                let ends = (!chain.rails.is_empty()).then(|| (vertex_at(i), vertex_at(chain.rail_after(i))));
                let cell_name = name(world, LoftCell::Joint(&below.edges, index(k + 1)));
                let edge = world.add_edge(
                    curve,
                    0.0,
                    1.0,
                    ends.map(|e| e.0),
                    ends.map(|e| e.1),
                    Some(floored_tolerance(off)),
                    cell_name,
                );
                world.edge_mut(edge).set_smooth(true);
                across.push(edge);
            }
            per_piece.push(across);
        }
        all.push(per_piece);
    }
    all
}

/// What the side faces are built from: the shell, the matching, the copies, the side edges, the edges across at the
/// joints and the side the material goes to at the first section.
///
/// Invariant: `copies` holds every vertex and edge of the first and the last section, `rails` per chain, per side edge
/// its edges, `joints` per chain, per piece, one edge per joint of its parts. Established by [`build`].
struct Cells<'a> {
    /// The shell of the result.
    shell: ShellId,
    /// The matched sections.
    matching: &'a Matching,
    /// The copies of the first and the last section.
    copies: Copies,
    /// Per chain, per side edge, its edges with their ranges of v.
    rails: Vec<RailEdges>,
    /// Per chain, per piece, the edges across it at the joints of its parts, in the order of v.
    joints: Vec<Vec<Vec<EdgeId>>>,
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
    /// The side face of the part `side`, named `name`: its loop runs around the region of the part in the parameter
    /// plane of its loft surface, counterclockwise seen from the face where the face normal points along the normal of
    /// the loft surface S_u × S_v: the copy of the first section or the edge across at the joint below along u, the
    /// edges of the side edge at u = 1 up to the last section or the joint above, the copy of the last section or the
    /// edge across at the joint above back, the edges of the side edge at u = 0 down; clockwise the other way round. A
    /// ring gives two loops, its rims.
    ///
    /// The face normal points along C₀′ × S_v (C₀′ the derivative of the curve of the first section) where the lane of
    /// that edge runs along it exactly if `up` ([`side_facing`] before the reversal of the surface), and S_u × S_v points
    /// along C₀′ × S_v where the first piece runs along its curve: so the loop is counterclockwise where both agree.
    ///
    /// # Parameters
    /// - `world`: the world of the result.
    /// - `side`: the part of a matched piece.
    /// - `name`: the name of the side face.
    fn add_side_face(&self, world: &mut World, side: &Side, name: Name) {
        let (matching, copies, up) = (self.matching, &self.copies, self.up);
        let chain = &matching.loops[side.chain];
        let n = matching.sections.len();
        let ends = matching.ends;
        // The curves of the first and the last sheet among those of all sections.
        let (first_curve, last_curve) = (ends.before(), ends.before() + n - 1);
        let Swept::Lofted(lofted) = &side.lofted else {
            unreachable!("a side of a loft is lofted");
        };
        let (first, last) = (&chain.pieces[side.piece][0], &chain.pieces[side.piece][n - 1]);
        let lane = matching.sections[0].profile.direction_of(first.edge);
        let facing = side_facing(lane, up, &side.lofted);
        let counterclockwise = ((lane == Direction::Along) == up) == (first.direction == Direction::Along);
        let directed = |d: Direction, forwards: bool| if forwards { d } else { d.reversed() };
        let across = &self.joints[side.chain][side.piece];
        // The edge across at v, along u in the parameter plane.
        let joint = |k: usize, v: f64, forwards: bool| {
            let line = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
            piece_of(world, across[k], directed(Direction::Along, forwards), &line)
        };
        let curve_of = |k: usize| {
            lofted.sections[k]
                .as_ref()
                .expect("a sheet has its curve on the side face")
        };
        // At an end with a point no copy: the side face closes at its apex.
        let bottom = if side.part > 0 {
            Some(joint(side.part - 1, side.range.0, counterclockwise))
        } else {
            ends.start.is_none().then(|| {
                piece_of(
                    world,
                    copies.edges[&(first.edge, SweepEnd::Start)],
                    directed(first.direction, counterclockwise),
                    curve_of(first_curve),
                )
            })
        };
        let top = if side.part < across.len() {
            Some(joint(side.part, side.range.1, !counterclockwise))
        } else {
            ends.end.is_none().then(|| {
                piece_of(
                    world,
                    copies.edges[&(last.edge, SweepEnd::End)],
                    directed(last.direction, !counterclockwise),
                    curve_of(last_curve),
                )
            })
        };
        let loops = if chain.rails.is_empty() {
            match (bottom, top) {
                (Some(bottom), Some(top)) => SideLoops::Rings { bottom, top },
                (rim, None) | (None, rim) => SideLoops::Apex {
                    bottom: rim,
                    ahead: Vec::new(),
                    back: Vec::new(),
                },
            }
        } else {
            // The edges of the side edge at u = 0 (k = 0) or u = 1 (k = 1) of this part, run up from the first
            // section or down.
            let beside = [side.piece, chain.rail_after(side.piece)];
            let rail = |k: usize, upwards: bool| {
                let along = if ascends(&lofted.rails[k]) {
                    Direction::Along
                } else {
                    Direction::Against
                };
                let (lo, hi) = side.range;
                let mut edges: Vec<SidePiece> = self.rails[side.chain][beside[k]]
                    .iter()
                    .filter(|e| {
                        compare_parameters(e.range.0, lo) != Comparison::Less
                            && compare_parameters(e.range.1, hi) != Comparison::Greater
                    })
                    .map(|e| piece_of(world, e.edge, directed(along, upwards), &lofted.rails[k].3))
                    .collect();
                if !upwards {
                    edges.reverse();
                }
                edges
            };
            let (ahead, back) = if counterclockwise {
                (rail(1, true), rail(0, false))
            } else {
                (rail(0, true), rail(1, false))
            };
            match (bottom, top) {
                (Some(bottom), Some(top)) => SideLoops::Between {
                    bottom,
                    ahead,
                    top,
                    back,
                },
                (bottom, None) => SideLoops::Apex { bottom, ahead, back },
                // The loop from the copy at the end: down the side edge behind it to the apex, up the one ahead.
                (None, top) => SideLoops::Apex {
                    bottom: top,
                    ahead: back,
                    back: ahead,
                },
            }
        };
        add_side(world, self.shell, &side.lofted, facing, loops, name);
    }
}
