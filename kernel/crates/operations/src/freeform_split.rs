//! The cuts of a Face to rebuild where its held sides change their curvature with a jump.
//!
//! A net has a continuous curvature, a side that runs from a line into an arc has not. Where no net up to the most
//! spans follows such a side, the Face is cut at the jumps: every piece has sides without one and gets a net of its
//! own. How the nets of two pieces are held to each other along their cut belongs to [`crate::freeform`].
//!
//! Cuts run in one direction, each from a side of the square to the opposite one:
//!
//! | The jumps | The cuts |
//! |---|---|
//! | on one of two opposite sides | from each jump to the other side, to the place that keeps the order of the cuts |
//! | on both | from jump to jump where two lie opposite each other ([`paired`]), from those left over as above |
//! | a cut that would leave a strip not wider than [`NARROWEST_STRIP`] beside a corner or another cut | left out, with its jumps: the piece it would divide has to follow them ([`SquareSides::cuts`]) |

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometry::{
    ChainPiece, Curve, CurveChain, CurveEval, NurbsCurve2, PCurve, SQUARE_SIDES, SidesMap, Surface, SurfaceCurve,
    SurfaceEval,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, SolveError, compare_parameters, compare_with_tolerance,
    largest_exact, smaller_exact, total_order_key,
};
use pm_topology::{Direction, EdgeId, FaceId, VertexId, World};

use crate::freeform::FREEFORM_MAX_SPANS;
use crate::imprint::{EdgePieces, EdgeSplit, ImprintEdge, imprint_face, split_edges};

/// The largest distance of two jumps on opposite sides that share a cut, as a part of the side: a cut that leans by a
/// quarter of its side still leaves pieces with wide corners. Two jumps farther apart are two changes of the Face, and
/// each gets a cut of its own.
const PAIR_REACH: f64 = 0.25;

/// The width a strip between two cuts, or a cut and a corner, has to exceed, as a part of the shorter extent of the
/// Face, its length along the cuts or across them: a twentieth. Even with one span across it, the rows of control points
/// of a strip lie as near to each other as those of a single net with 20 spans, about as many as such a net needs for a
/// side with a jump. A narrower strip would crowd them more than the net it is to spare.
const NARROWEST_STRIP: f64 = 0.05;

/// The shortest piece of an Edge a cut leaves beside its end, as a part of the side: half the shortest span of a net
/// with the most spans. A cut that ends nearer to a Vertex than this ends in it.
const SHORTEST_PART: f64 = 0.5 / FREEFORM_MAX_SPANS as f64;

/// The Edges of a Face along the four sides of the square of its net.
///
/// Invariant: every Edge of the Face lies on one side, once. Established by the caller.
pub(crate) struct SquareSides<'a> {
    /// The Surface of the Face.
    pub(crate) surface: &'a Surface,
    /// Its sides map.
    pub(crate) map: &'a SidesMap,
    /// Per side and piece of the map its Edge and whether it is held.
    pub(crate) edges: [Vec<(EdgeId, bool)>; SQUARE_SIDES],
}

/// The cuts of a Face, before they are made.
pub(crate) struct FaceCuts<'a> {
    /// Its Edges.
    pub(crate) sides: SquareSides<'a>,
    /// The direction of the net the cuts run across.
    pub(crate) across: usize,
    /// The cuts in their order along that direction.
    pub(crate) cuts: Vec<Cut>,
}

/// Where a cut ends.
#[derive(Clone, Copy, Debug, PartialEq)]
enum CutEnd {
    /// In a Vertex of the Face.
    Vertex(VertexId),
    /// Inside an Edge, at this parameter of it.
    Inside(EdgeId, f64),
}

/// A cut through a Face, before it is made.
#[derive(Clone, Debug)]
pub(crate) struct Cut {
    /// Its ends, the start of its curve first.
    ends: [CutEnd; 2],
    /// The Vertices at which a side jumps and from which it runs: one or two.
    jumps: Vec<VertexId>,
    /// Its curve in the parameter plane of the Face, over [0, 1].
    pcurve: PCurve,
}

/// A cut that divided a Face.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CutEdge {
    /// The Edge along it.
    pub(crate) edge: EdgeId,
    /// The Face it divided; the ID stays with one of the pieces.
    pub(crate) face: FaceId,
    /// The Vertices at which a side of the Face jumps and from which the cut runs: one or two.
    pub(crate) jumps: Vec<VertexId>,
}

/// Where a piece of a divided Face came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Origin {
    /// The Face before the cuts.
    pub(crate) face: FaceId,
    /// The Edge of the piece along which the first direction of its net runs, as on the whole Face.
    pub(crate) direction: EdgeId,
}

/// What the cuts of several Faces made of a World.
///
/// Invariant: `pieces` lists the pieces of the Faces in the order of the Faces, those of one along the cuts.
/// Established by [`divided`].
#[derive(Clone, Debug)]
pub(crate) struct Division {
    /// Every piece with where it came from; a Face without a cut is its own piece.
    pub(crate) pieces: Vec<(FaceId, Option<Origin>)>,
    /// The cuts.
    pub(crate) cuts: Vec<CutEdge>,
    /// The Edges of the Faces that the ends of the cuts divided.
    pub(crate) edges: Vec<EdgePieces>,
}

impl Division {
    /// The Edge before the cuts that `edge` is or is a piece of; none for a cut.
    pub(crate) fn edge_before(&self, edge: EdgeId) -> Option<EdgeId> {
        if self.cuts.iter().any(|cut| cut.edge == edge) {
            return None;
        }
        let split = self.edges.iter().find(|split| split.pieces.contains(&edge));
        Some(split.map_or(edge, |split| split.edge))
    }

    /// The Face before the cuts that `face` is or is a piece of.
    pub(crate) fn face_before(&self, face: FaceId) -> FaceId {
        let piece = self.pieces.iter().find(|&&(piece, _)| piece == face);
        piece.and_then(|&(_, origin)| origin).map_or(face, |origin| origin.face)
    }
}

/// The sides of the square that run along the direction `d` of the net: the one at the start of the other direction,
/// then the one at its end.
const fn sides_along(d: usize) -> [usize; 2] {
    if d == 0 { [0, 2] } else { [3, 1] }
}

/// The place along its direction of the share `share` of side `side`, and the share of a place: the sides 0 and 1 run
/// with their direction, 2 and 3 against it.
fn turned(side: usize, share: f64) -> f64 {
    if side < 2 { share } else { 1.0 - share }
}

/// A Vertex inside a side at which its curvature jumps.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Jump {
    /// Its place along the direction of the side.
    place: f64,
    /// The change of the curvature there, in 1/mm ([`CurveChain::curvature_jump`]).
    size: f64,
    /// The Vertex.
    vertex: VertexId,
}

/// The places of a cut on two opposite sides, with the jumps it runs from.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pairing {
    /// Its place on either side.
    places: [f64; 2],
    /// The index of the jump it meets on either side, one at least.
    jumps: [Option<usize>; 2],
}

/// The step of the best choice of pairs from a jump of either side on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PairStep {
    /// Both jumps share a cut.
    Pair,
    /// The jump of the first list has none opposite.
    SkipLow,
    /// The jump of the second list has none opposite.
    SkipHigh,
}

/// The cuts along a direction, from the places `low` and `high` of the jumps on its two sides: their places on either
/// side ascend from cut to cut.
///
/// Two jumps at most [`PAIR_REACH`] apart can share a cut. Of all choices of pairs in the order of both sides the one
/// with the most pairs is taken, of those the one with the least sum of squared distances. A jump left over gets a cut
/// to the place that divides the other side between the neighbouring pairs, or the ends, as the jump divides its own;
/// so no two cuts cross.
///
/// # Preconditions
/// The places lie inside (0, 1), each list ascending.
///
/// # Cost
/// O(n · m).
fn paired(low: &[f64], high: &[f64]) -> Vec<Pairing> {
    let (n, m) = (low.len(), high.len());
    // From the jumps i and j on: the number of pairs, the sum of their squares, the first step. Behind the last jump of
    // one list those of the other have none opposite.
    let mut best = vec![vec![(0_usize, 0.0_f64, PairStep::SkipLow); m + 1]; n + 1];
    for entry in &mut best[n][..m] {
        entry.2 = PairStep::SkipHigh;
    }
    for i in (0..n).rev() {
        for j in (0..m).rev() {
            let apart = (low[i] - high[j]).abs();
            let pair = match compare_parameters(apart, PAIR_REACH) {
                Comparison::Less | Comparison::Within => {
                    let rest = best[i + 1][j + 1];
                    Some((rest.0 + 1, rest.1 + apart * apart, PairStep::Pair))
                }
                Comparison::Greater => None,
            };
            let skips = [
                (best[i + 1][j].0, best[i + 1][j].1, PairStep::SkipLow),
                (best[i][j + 1].0, best[i][j + 1].1, PairStep::SkipHigh),
            ];
            // Of sums within the resolution the first: a pair before a jump left over.
            let is_better = |a: &(usize, f64, PairStep), b: &(usize, f64, PairStep)| {
                a.0 > b.0 || a.0 == b.0 && compare_parameters(a.1, b.1) == Comparison::Less
            };
            let found = pair.into_iter().chain(skips);
            best[i][j] = found
                .reduce(|first, next| if is_better(&next, &first) { next } else { first })
                .expect("two of the steps are always possible");
        }
    }
    let mut cuts: Vec<Pairing> = Vec::new();
    // The jumps left over since the last pair, and the places of that pair.
    let (mut single, mut from): ([Vec<usize>; 2], _) = ([Vec::new(), Vec::new()], [0.0, 0.0]);
    let close = |cuts: &mut Vec<Pairing>, single: &mut [Vec<usize>; 2], from: [f64; 2], to: [f64; 2]| {
        let mut between = Vec::new();
        for (side, jumps) in single.iter_mut().enumerate() {
            for jump in jumps.drain(..) {
                let place = [low, high][side][jump];
                let part = (place - from[side]) / (to[side] - from[side]);
                let mut cut = Pairing {
                    places: [0, 1].map(|k| from[k] + (to[k] - from[k]) * part),
                    jumps: [None; 2],
                };
                cut.places[side] = place;
                cut.jumps[side] = Some(jump);
                between.push((part, cut));
            }
        }
        between.sort_by_key(|&(part, _)| total_order_key(part));
        cuts.extend(between.into_iter().map(|(_, cut)| cut));
    };
    let (mut i, mut j) = (0, 0);
    while i < n || j < m {
        match best[i][j].2 {
            PairStep::Pair => {
                let to = [low[i], high[j]];
                close(&mut cuts, &mut single, from, to);
                cuts.push(Pairing {
                    places: to,
                    jumps: [Some(i), Some(j)],
                });
                from = to;
                (i, j) = (i + 1, j + 1);
            }
            PairStep::SkipLow => {
                single[0].push(i);
                i += 1;
            }
            PairStep::SkipHigh => {
                single[1].push(j);
                j += 1;
            }
        }
    }
    close(&mut cuts, &mut single, from, [1.0, 1.0]);
    cuts
}

/// The cut to leave out of `cuts`, because a strip beside it would be at most `narrowest` wide on one of the two sides
/// they end on; none where every strip is wider.
///
/// # Parameters
/// - `cuts`: per cut its distance from the start of either side, in mm, ascending on both.
/// - `lengths`: the lengths of the two sides.
/// - `narrowest`: the width a strip has to exceed, in mm.
/// - `size`: the larger change of the curvature at the jumps of a cut.
/// - `vertex`: a Vertex of a cut that names it.
///
/// # Returns
/// The index of the cut. One beside a corner goes before one beside another cut only, since the corner stays; of several the one with the
/// smaller change, which the net of the piece follows more easily; of equal ones the one with the smaller ID.
fn left_out(
    cuts: &[[f64; 2]],
    lengths: [f64; 2],
    narrowest: f64,
    size: impl Fn(usize) -> f64,
    vertex: impl Fn(usize) -> VertexId,
) -> Option<usize> {
    let bounds: Vec<[f64; 2]> = [[0.0; 2]]
        .into_iter()
        .chain(cuts.iter().copied())
        .chain([lengths])
        .collect();
    // Per strip, before the first cut and after each, whether it is narrow.
    let narrow: Vec<bool> = bounds
        .windows(2)
        .map(|pair| {
            let widths = [0, 1].map(|k| pair[1][k] - pair[0][k]);
            let is_wide = |&width: &f64| match compare_with_tolerance(width, narrowest, LINEAR_RESOLUTION) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            };
            !widths.iter().all(is_wide)
        })
        .collect();
    let last = cuts.len().checked_sub(1)?;
    let is_at_corner = |k: usize| k == 0 && narrow[0] || k == last && narrow[last + 1];
    let goes_before = |a: usize, b: usize| match compare_parameters(size(a) / size(b), 1.0) {
        Comparison::Less => true,
        Comparison::Greater => false,
        Comparison::Within => vertex(a) < vertex(b),
    };
    let weakest = |among: &dyn Fn(usize) -> bool| {
        let found = (0..cuts.len()).filter(|&k| among(k));
        found.reduce(|first, next| if goes_before(next, first) { next } else { first })
    };
    weakest(&is_at_corner).or_else(|| weakest(&|k| narrow[k] || narrow[k + 1]))
}

impl SquareSides<'_> {
    /// The Vertex in which piece `piece` of side `side` begins.
    fn joint(&self, world: &World, side: usize, piece: usize) -> VertexId {
        let edge = world.edge(self.edges[side][piece].0);
        let is_reversed = self.map.pieces(side)[piece].reversed;
        let vertex = if is_reversed { edge.end() } else { edge.start() };
        vertex.expect("an Edge that is a part of a side has ends").id()
    }

    /// The Vertices inside side `side` between two held Edges at which its curvature jumps, in their order along the
    /// direction of the side: by more than leaves the curve within [`MAX_LOCAL_TOL`] of its continuation over
    /// the shorter Edge ([`CurveChain::curvature_jumps`]).
    fn jumps(&self, world: &World, side: usize) -> Vec<Jump> {
        let runs = self.map.pieces(side);
        let chained = |piece: usize| {
            let run = &runs[piece];
            let (edge, is_held) = self.edges[side][piece];
            is_held.then(|| ChainPiece::new(world.edge(edge).curve().clone(), run.t0, run.t1, run.reversed))
        };
        let mut found: Vec<Jump> = (1..runs.len())
            .filter_map(|piece| {
                let pair = CurveChain::new(vec![chained(piece - 1)?, chained(piece)?], false);
                let jumps = !pair.curvature_jumps(MAX_LOCAL_TOL).is_empty();
                jumps.then(|| Jump {
                    place: turned(side, self.map.shares(side)[piece]),
                    size: pair.curvature_jump(1),
                    vertex: self.joint(world, side, piece),
                })
            })
            .collect();
        found.sort_by_key(|jump| total_order_key(jump.place));
        found
    }

    /// The length of side `side`, in mm.
    fn length(&self, world: &World, side: usize) -> Result<f64, SolveError> {
        let runs = self.map.pieces(side).iter().zip(&self.edges[side]);
        let lengths = runs.map(|(run, &(edge, _))| {
            let curve = world.edge(edge).curve().clone();
            ChainPiece::new(curve, run.t0, run.t1, run.reversed).length()
        });
        lengths.sum()
    }

    /// The end of a cut on side `side` at the place `place`, with the place it takes: the nearest Vertex inside the side
    /// if it is nearer than [`SHORTEST_PART`], otherwise a point inside an Edge.
    fn end(&self, world: &World, side: usize, place: f64) -> (CutEnd, f64) {
        let shares = self.map.shares(side);
        let vertices = (1..shares.len() - 1).map(|piece| (piece, turned(side, shares[piece])));
        let near = vertices
            .min_by_key(|&(_, at)| total_order_key((at - place).abs()))
            .filter(|&(_, at)| match compare_parameters((at - place).abs(), SHORTEST_PART) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            })
            .map(|(piece, at)| (CutEnd::Vertex(self.joint(world, side, piece)), at));
        near.unwrap_or_else(|| {
            let (piece, t) = self.map.on_side(side, turned(side, place));
            (CutEnd::Inside(self.edges[side][piece].0, t), place)
        })
    }

    /// Whether a side along the direction `d` of the net jumps ([`SquareSides::jumps`]).
    ///
    /// # Cost
    /// The curvatures at the Vertices of two sides.
    pub(crate) fn jump_along(&self, world: &World, d: usize) -> bool {
        sides_along(d)
            .into_iter()
            .any(|side| !self.jumps(world, side).is_empty())
    }

    /// The cuts across the direction `d` at the jumps of the two sides along it, in their order along `d`; none where no
    /// side has a jump. As long as they leave a strip that is not wider than [`NARROWEST_STRIP`] allows, one is left out
    /// ([`left_out`]) and the others are placed again without its jumps.
    ///
    /// The curve of a cut is the image of the straight line of the square between its ends, so it lies inside the Face
    /// wherever the map does not fold.
    ///
    /// # Errors
    /// Those of the fit of its curve ([`pm_geometry::Nurbs::fit`]) and of the lengths of the sides.
    ///
    /// # Cost
    /// The curvatures at the Vertices of two sides, a fit per cut, and O(n³) for n jumps, of which there are a few.
    pub(crate) fn cuts(&self, world: &World, d: usize) -> Result<Vec<Cut>, SolveError> {
        let sides = sides_along(d);
        let mut jumps = sides.map(|side| self.jumps(world, side));
        let lengths = [self.length(world, sides[0])?, self.length(world, sides[1])?];
        let along = 0.5 * (lengths[0] + lengths[1]);
        let [before, after] = sides_along(1 - d);
        let across = 0.5 * (self.length(world, before)? + self.length(world, after)?);
        let narrowest = NARROWEST_STRIP * smaller_exact(along, across, "either extent of a Face as wide as it is long");
        loop {
            let [low, high] = [0, 1].map(|k| jumps[k].iter().map(|jump| jump.place).collect::<Vec<_>>());
            let pairs = paired(&low, &high);
            let ends: Vec<[(CutEnd, f64); 2]> = pairs
                .iter()
                .map(|pair| [0, 1].map(|k| self.end(world, sides[k], pair.places[k])))
                .collect();
            // The jumps a cut runs from.
            let of = |k: usize| -> Vec<Jump> {
                let met = jumps.iter().zip(pairs[k].jumps);
                met.filter_map(|(jumps, met)| Some(jumps[met?])).collect()
            };
            let places: Vec<[f64; 2]> = ends.iter().map(|ends| ends.map(|(_, place)| place)).collect();
            let distances: Vec<[f64; 2]> = places
                .iter()
                .map(|at| [at[0] * lengths[0], at[1] * lengths[1]])
                .collect();
            let size = |k: usize| {
                let sizes = of(k).into_iter().map(|jump| jump.size);
                largest_exact(
                    sizes,
                    0.0,
                    "changes of the curvature, the largest of which speaks for the cut",
                )
            };
            let vertex = |k: usize| {
                let vertices = of(k).into_iter().map(|jump| jump.vertex);
                vertices.min().expect("a cut runs from a jump")
            };
            let Some(out) = left_out(&distances, lengths, narrowest, size, vertex) else {
                let made = (0..pairs.len()).map(|k| {
                    Ok(Cut {
                        ends: ends[k].map(|(end, _)| end),
                        jumps: of(k).iter().map(|jump| jump.vertex).collect(),
                        pcurve: self.line(d, places[k])?,
                    })
                });
                return made.collect();
            };
            let without = pairs[out].jumps;
            for (side, jump) in without.into_iter().enumerate() {
                if let Some(jump) = jump {
                    jumps[side].remove(jump);
                }
            }
        }
    }

    /// The image of the straight line of the square across the direction `d` from the place `ends[0]` on its first side
    /// along `d` to `ends[1]` on the second, over [0, 1]. It starts and ends on the sides themselves, from which the
    /// map parts where they leave a gap at a corner ([`SidesMap::side_point`]): by as much as at its ends the image is
    /// moved, evenly between them.
    fn line(&self, d: usize, ends: [f64; 2]) -> Result<PCurve, SolveError> {
        let mapped = |across: f64| {
            let along = ends[0] + (ends[1] - ends[0]) * across;
            let [s, t] = if d == 0 { [along, across] } else { [across, along] };
            self.map.point(s, t)
        };
        let sides = sides_along(d);
        let on_side = |k: usize| self.map.side_point(sides[k], turned(sides[k], ends[k]));
        let gaps = [on_side(0) - mapped(0.0), on_side(1) - mapped(1.0)];
        let at = |across: f64| mapped(across) + gaps[0] * (1.0 - across) + gaps[1] * across;
        // The sides that run beside the cut meet their Vertices at these places: the image has a joint there.
        let beside = sides_along(1 - d);
        let mut breaks: Vec<f64> = beside
            .iter()
            .flat_map(|&side| self.map.shares(side).iter().map(move |&share| turned(side, share)))
            .collect();
        breaks.sort_by_key(|&place| total_order_key(place));
        breaks.dedup_by(|b, a| compare_parameters(*b - *a, SHORTEST_PART) != Comparison::Greater);
        // The ends are exact: the last break took the place of the end where it lay within the shortest part of it.
        let last = breaks.len() - 1;
        breaks[last] = 1.0;
        let in_space = |uv: pm_numerics::Vec2| self.surface.eval(uv.x, uv.y);
        let (fitted, _) = NurbsCurve2::fit(
            breaks,
            |across| Ok(at(across)),
            |_, fitted, exact| in_space(fitted).dist(in_space(exact)),
        )?;
        Ok(PCurve::Nurbs2(Arc::new(fitted)))
    }
}

/// Whether two cuts of different Faces would end inside one Edge, which one of them would have to follow the other to.
fn meets(taken: &BTreeSet<EdgeId>, cuts: &[Cut]) -> bool {
    let mut ends = cuts.iter().flat_map(|cut| cut.ends);
    ends.any(|end| matches!(end, CutEnd::Inside(edge, _) if taken.contains(&edge)))
}

/// The Face beside the Edge `edge` whose Lane runs with its curve if `is_forward`, against it otherwise.
fn beside(world: &World, edge: EdgeId, is_forward: bool) -> FaceId {
    let mut lanes = world.edge(edge).lanes();
    let lane = lanes.find(|lane| (lane.direction() == Direction::Along) == is_forward);
    lane.expect("a cut has a Lane in either direction").face().id()
}

/// Makes the cuts of the Faces, each given with its cuts, if it has any. Every other Face keeps its Surface and its ID;
/// one beside a divided Edge gets a Vertex more. A Face with a cut that ends inside an Edge in which a cut of an
/// earlier Face ends stays whole.
///
/// The Edge of a cut is held to the Surface of the Face it divides and gets no name.
///
/// # Preconditions
/// The cuts of a Face come from [`SquareSides::cuts`] in this World; the Faces are distinct.
///
/// # Cost
/// A split per end inside an Edge and `imprint_face` per Face.
pub(crate) fn divided(world: &mut World, faces: &[(FaceId, Option<FaceCuts<'_>>)]) -> Division {
    // The ends inside Edges become Vertices of all of them at once.
    let mut taken: BTreeSet<EdgeId> = BTreeSet::new();
    let mut splits = Vec::new();
    let mut lines: Vec<Vec<(EdgeId, &Cut)>> = Vec::new();
    for (_, found) in faces {
        let mut own = Vec::new();
        for (cuts, cut) in found
            .iter()
            .filter(|found| !meets(&taken, &found.cuts))
            .flat_map(|found| found.cuts.iter().map(move |cut| (found, cut)))
            .collect::<Vec<_>>()
        {
            let ends = cut.ends.map(|end| match end {
                CutEnd::Vertex(vertex) => vertex,
                CutEnd::Inside(edge, t) => {
                    let (point, tol) = (world.edge(edge).curve().eval(t), world.edge(edge).tolerance());
                    let vertex = world.add_vertex(point, Some(tol), None);
                    taken.insert(edge);
                    splits.push(EdgeSplit { edge, t, vertex });
                    vertex
                }
            });
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(
                cuts.sides.surface.clone(),
                cut.pcurve.clone(),
            )));
            let [start, end] = ends.map(Some);
            own.push((world.add_edge(curve, 0.0, 1.0, start, end, None, None), cut));
        }
        lines.push(own);
    }
    let edges = split_edges(world, &splits);
    let pieces_of: BTreeMap<EdgeId, &[EdgeId]> = edges.iter().map(|split| (split.edge, &split.pieces[..])).collect();
    let (mut pieces, mut cuts) = (Vec::new(), Vec::new());
    for ((face, found), own) in faces.iter().zip(lines) {
        let face = *face;
        let Some(FaceCuts { sides, across, .. }) = found.as_ref().filter(|_| !own.is_empty()) else {
            pieces.push((face, None));
            continue;
        };
        let imprinted: Vec<ImprintEdge> = own
            .iter()
            .map(|(edge, cut)| ImprintEdge {
                edge: *edge,
                pcurve: cut.pcurve.clone(),
            })
            .collect();
        imprint_face(world, face, &imprinted);
        // A Face lies left of its Lanes. A cut runs with the other direction of the net: across the first one the piece
        // before the cut lies left of it, across the second one the piece after it.
        let before_is_forward = *across == 0;
        let first_side: Vec<EdgeId> = sides.edges[0]
            .iter()
            .flat_map(|(edge, _)| pieces_of.get(edge).map_or(vec![*edge], |pieces| pieces.to_vec()))
            .collect();
        for k in 0..=own.len() {
            let before = k.checked_sub(1).map(|k| own[k].0);
            let part = match before {
                Some(cut) => beside(world, cut, !before_is_forward),
                None => beside(world, own[0].0, before_is_forward),
            };
            let bounds = |edge: &EdgeId| world.edge(*edge).lanes().any(|lane| lane.face().id() == part);
            // Across the second direction the cut before a piece is its first side.
            let direction = before
                .filter(|_| *across == 1)
                .or_else(|| first_side.iter().copied().find(bounds))
                .expect("a piece has an Edge on the first side of the Face or a cut before it");
            pieces.push((part, Some(Origin { face, direction })));
        }
        cuts.extend(own.into_iter().map(|(edge, cut)| CutEdge {
            edge,
            face,
            jumps: cut.jumps.clone(),
        }));
    }
    Division { pieces, cuts, edges }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pairs of `low` and `high`, rounded to the third decimal in thousandths.
    fn rounded(low: &[f64], high: &[f64]) -> Vec<[i64; 2]> {
        let cuts = paired(low, high);
        cuts.into_iter()
            .map(|cut| cut.places.map(|place| (place * 1000.0).round() as i64))
            .collect()
    }

    #[test]
    fn jumps_opposite_each_other_share_a_cut() {
        assert_eq!(rounded(&[0.3, 0.7], &[0.35, 0.6]), [[300, 350], [700, 600]]);
        // The one farther off is left over, and its cut keeps its place between the pair and the end.
        assert_eq!(rounded(&[0.36, 0.775], &[0.303]), [[360, 303], [775, 755]]);
        assert_eq!(rounded(&[0.303], &[0.36, 0.775]), [[303, 360], [755, 775]]);
    }

    #[test]
    fn a_jump_without_one_opposite_gets_a_cut_of_its_own() {
        assert_eq!(rounded(&[], &[]), Vec::<[i64; 2]>::new());
        assert_eq!(rounded(&[0.4], &[]), [[400, 400]]);
        assert_eq!(rounded(&[], &[0.4, 0.8]), [[400, 400], [800, 800]]);
        // Too far apart for one cut.
        assert_eq!(rounded(&[0.2], &[0.8]), [[200, 200], [800, 800]]);
    }

    #[test]
    fn as_many_pairs_as_the_order_allows_are_taken_and_of_those_the_nearest() {
        // Alone 0.5 and 0.5 would be the nearest pair, but then 0.4 and 0.6 would stay without one.
        assert_eq!(rounded(&[0.4, 0.5], &[0.5, 0.6]), [[400, 500], [500, 600]]);
        assert_eq!(rounded(&[0.4, 0.5], &[0.52]), [[400, 416], [500, 520]]);
    }

    /// The cuts of [`left_out`] on two sides of length 100, a strip of at most 5 being narrow, taken out one after the
    /// other: which of `places` stay. The Vertices have the order of the places.
    fn kept(places: &[[f64; 2]], sizes: &[f64]) -> Vec<usize> {
        let mut world = World::new();
        let vertices: Vec<VertexId> = places
            .iter()
            .map(|_| world.add_vertex(pm_numerics::Vec3::ZERO, None, None))
            .collect();
        let mut kept: Vec<usize> = (0..places.len()).collect();
        loop {
            let cuts: Vec<[f64; 2]> = kept.iter().map(|&k| places[k]).collect();
            match left_out(&cuts, [100.0; 2], 5.0, |k| sizes[kept[k]], |k| vertices[kept[k]]) {
                Some(out) => kept.remove(out),
                None => return kept,
            };
        }
    }

    #[test]
    fn a_cut_beside_a_narrow_strip_is_left_out() {
        assert_eq!(kept(&[[50.0, 50.0]], &[1.0]), [0]);
        // At a corner, on either side: exactly the limit is too narrow.
        for (place, stays) in [(5.1, true), (5.0, false), (4.9, false), (94.9, true), (95.1, false)] {
            assert_eq!(!kept(&[[place, 50.0]], &[1.0]).is_empty(), stays, "{place}");
            assert_eq!(!kept(&[[50.0, place]], &[1.0]).is_empty(), stays, "{place}");
        }
        // Between two cuts the one with the smaller jump goes, of equal ones the first Vertex.
        let near = [[40.0, 40.0], [44.0, 48.0]];
        assert_eq!(kept(&near, &[1.0, 2.0]), [1]);
        assert_eq!(kept(&near, &[2.0, 1.0]), [0]);
        assert_eq!(kept(&near, &[1.0, 1.0]), [1]);
        // One beside a corner goes first, however large its jump: the two others are far enough apart then.
        let three = [[4.0, 4.0], [8.0, 8.0], [50.0, 50.0]];
        assert_eq!(kept(&three, &[9.0, 1.0, 1.0]), [1, 2]);
        // The weakest of three goes alone where the others are apart without it.
        let row = [[40.0, 40.0], [44.0, 44.0], [48.0, 48.0]];
        assert_eq!(kept(&row, &[3.0, 1.0, 2.0]), [0, 2]);
        assert_eq!(kept(&row, &[1.0, 3.0, 2.0]), [1]);
        assert_eq!(kept(&[], &[]), Vec::<usize>::new());
    }

    #[test]
    fn the_cuts_ascend_on_both_sides() {
        let places = [0.1, 0.22, 0.31, 0.48, 0.5, 0.77, 0.9];
        for chosen in 0..1_usize << places.len() {
            let of = |keep: bool| -> Vec<f64> {
                let picked = places.iter().enumerate();
                picked
                    .filter(|(k, _)| (chosen >> k & 1 == 1) == keep)
                    .map(|(_, &x)| x)
                    .collect()
            };
            let cuts = paired(&of(true), &of(false));
            for pair in cuts.windows(2) {
                assert!(
                    (0..2).all(|side| pair[0].places[side] < pair[1].places[side]),
                    "{cuts:?}"
                );
            }
            // Every jump has the cut that names it, at its place.
            for (side, places) in [of(true), of(false)].iter().enumerate() {
                let named: Vec<(usize, f64)> = cuts
                    .iter()
                    .filter_map(|cut| Some((cut.jumps[side]?, cut.places[side])))
                    .collect();
                assert_eq!(named, places.iter().copied().enumerate().collect::<Vec<_>>());
            }
        }
    }
}
