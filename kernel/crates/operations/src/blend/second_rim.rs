//! A second rim in the corner of a chain: an Edge that nobody chose and that a blend along the chain would take away.
//!
//! The corner of a chain is what its blend takes away from convex Edges, or fills at concave ones. The balls that
//! touch both supports of the chain shrink to nothing towards its Edges. Where the two supports meet again near by, in
//! the other rim of half a slim cone, beyond a notch that divides an Edge, or in the other mouth of a bore just below
//! the surface of a shaft, the balls shrink to nothing there too, and between the two rims lies a narrowest place. A
//! ball that does not fit through it rolls around both rims. Its band is a right round of the two together, and
//! nothing about the band tells that one of them was not chosen.
//!
//! The strips of the supports bound the corner. So a strip on the left side of a chain and one on its right side must
//! not meet in a second rim. Strips of several chains can hang together, as those around a rib do. At each place of
//! their rim they belong to the chains whose blended Edges or contacts come next along it. A second rim is
//! - **an Edge** between the two strips that opens like the chain and is not blended, or
//! - **what an earlier chamfer or round made of such an Edge**: Faces that lead from the one strip to the other and
//!   stand between the two supports, where these would meet again and open like the chain ([`Bridge`]).
//!
//! A Face with a Vertex or an Edge in common with the chain is no second rim: it closes the corner at an end. So does a
//! Face that crosses the line in which the two supports meet, as a slanted cut across the corner beyond the end of an
//! open chain. The Faces of a chamfer or a round run along the line of their rim.
//!
//! The limits: a corner that takes too much without a second rim in it, as where the ball does not fit through a neck
//! between the supports and cuts off what lies behind it, is not found here. Nor is a chamfer beside an open chain
//! whose width changes along its rim by more than [`CROSSING_SINE`] allows: it counts as a cut across the corner.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, MIN_CUT_SINE, Vec3, classify, compare_exact, compare_with_tolerance, part_bounds,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, LaneId, LaneRef, World};

use super::BlendError;
use super::definition::Chain;
use super::stitch::{Imprinted, pieces_of, whole_of};
use super::trace::{Traced, TracedPiece, support_lanes};
use crate::imprint::EdgePieces;

/// Into how many equal parts an Edge is divided to compare the normals beside it. Along the closed rim of a bore the
/// normal of its wall turns once around, by an eighth of a turn from place to place, so that some place always shows it
/// turned away from the supports.
const PARTS: usize = 8;

/// The sine of the angle to the line in which two sides meet up to which a Face runs along that line, and from which on
/// it crosses it: a tenth. A cut across a corner leans far more. A chamfer or a round of constant size runs along the
/// line of its rim, but where the supports are twisted along it, the normals of all three lean out of the plane across
/// it, by at most the width of the chamfer over the least radius of curvature of the supports.
const CROSSING_SINE: f64 = 0.1;

/// A side of a chain: the index of the chain, and 0 for its left side, 1 for its right one.
type Side = (usize, usize);

/// Checks that no second rim joins the strips on the two sides of a chain.
///
/// # Parameters
/// - `world`: the World with the supports imprinted, nothing taken away yet;
/// - `chains`, `traced`: the chains and their sheet;
/// - `imprinted`: what the imprint made of the supports;
/// - `split_pieces`: the splits of the Edges since the World the blend was traced in.
///
/// # Errors
/// [`BlendError::TakesAnotherEdge`] with the first Edge of the chain and the second rim, both in the World the blend was
/// traced in. What a chamfer or a round made of a rim is named by an Edge it has in common with a strip. Of several rims
/// the one with the smallest ID is named.
///
/// # Cost
/// One pass over the Lanes of the strips, and from each Lane that goes with them the way along the rim to the next
/// blended Edge or contact. Only where Faces that close no chain lie beside its strips on both sides, the walk of
/// [`Bridge::far_edges`].
pub(super) fn check(
    world: &World,
    (chains, traced): (&[Chain], &Traced),
    imprinted: &Imprinted,
    split_pieces: &[EdgePieces],
) -> Result<(), BlendError> {
    let corners = Corners::new(world, (chains, traced), imprinted, split_pieces);
    let mut rims = corners.shared_edges();
    if rims.is_empty() {
        rims = corners.bridged_rims();
    }
    let named = rims
        .into_iter()
        .map(|(chain, rim)| (whole_of(split_pieces, rim), chain))
        .min();
    named.map_or(Ok(()), |(rim, chain)| {
        Err(BlendError::TakesAnotherEdge(chains[chain].edges[0], rim))
    })
}

/// What the blend takes away beside its chains, on the imprinted supports.
struct Corners<'a> {
    world: &'a World,
    chains: &'a [Chain],
    imprinted: &'a Imprinted,
    /// The Lanes of the strips at the blended Edges and at the contacts, each with the sides of the chains it bounds.
    bounds: BTreeMap<LaneId, BTreeSet<Side>>,
    /// The pieces of the blended Edges.
    blended: BTreeSet<EdgeId>,
    /// The Faces beside a blended Edge or at a Vertex of one.
    at_chains: BTreeSet<FaceId>,
}

impl<'a> Corners<'a> {
    /// See [`check`] for the parameters.
    fn new(
        world: &'a World,
        (chains, traced): (&'a [Chain], &Traced),
        imprinted: &'a Imprinted,
        split_pieces: &[EdgePieces],
    ) -> Self {
        let mut bounds: BTreeMap<LaneId, BTreeSet<Side>> = BTreeMap::new();
        let side_of =
            |piece: &TracedPiece, side: usize| (piece.chain, chains[piece.chain].side_along(piece.edge, side));
        for piece in &traced.pieces {
            for edge in pieces_of(split_pieces, piece.edge) {
                for (side, lane) in support_lanes(world.edge(edge), piece.convex).into_iter().enumerate() {
                    bounds.entry(lane.id()).or_default().insert(side_of(piece, side));
                }
            }
        }
        for (&edge, bound) in &imprinted.bounds {
            // A corner between bands has contacts of its own, which bound the strip of no chain.
            let Some(piece) = traced.pieces.get(bound.owner) else {
                continue;
            };
            let on_strip = |lane: &LaneRef<'_>| bound.replacement.is_none_or(|direction| lane.direction() == direction);
            for lane in world.edge(edge).lanes().filter(on_strip) {
                let support = imprinted.origin.get(&lane.face().id());
                for side in (0..2).filter(|&side| support == Some(&piece.supports[side])) {
                    bounds.entry(lane.id()).or_default().insert(side_of(piece, side));
                }
            }
        }
        let blended: BTreeSet<EdgeId> = traced
            .sheet
            .blended
            .iter()
            .flat_map(|&e| pieces_of(split_pieces, e))
            .collect();
        let at_chains = blended
            .iter()
            .map(|&e| world.edge(e))
            .flat_map(|e| e.faces().chain(e.vertices().flat_map(|v| v.faces())))
            .map(|f| f.id())
            .collect();
        Self {
            world,
            chains,
            imprinted,
            bounds,
            blended,
            at_chains,
        }
    }

    /// The Lanes of the strips that go with them: neither blended, nor a contact that stays, nor inside a region.
    fn lost_lanes(&self) -> impl Iterator<Item = LaneRef<'a>> + '_ {
        let strips = self.imprinted.regions.of_strip.keys();
        let lanes = strips.flat_map(|&strip| self.world.face(strip).lanes());
        lanes.filter(|lane| {
            let edge = lane.edge().id();
            !self.blended.contains(&edge)
                && !self.imprinted.bounds.contains_key(&edge)
                && !self.imprinted.regions.inner.contains(&edge)
        })
    }

    /// The Lane next to one on the rim of a region of strips, ahead of it or behind it.
    ///
    /// # Preconditions
    /// The Lane is one of a strip and not inside its region.
    fn along_the_rim(&self, lane: LaneRef<'a>, ahead: bool) -> LaneRef<'a> {
        let step = |lane: LaneRef<'a>| if ahead { lane.next() } else { lane.previous() };
        let mut to = step(lane);
        while self.imprinted.regions.inner.contains(&to.edge().id()) {
            to = step(
                to.partner()
                    .expect("strips hang together across an Edge with two Lanes"),
            );
        }
        to
    }

    /// The sides of the chains in whose corner a lost Lane of a strip lies: those of the blended Edge or the contact
    /// that comes next on the rim of the region, ahead and behind. A rim without either, as the whole mouth of a bore,
    /// lies in the corner of every chain that bounds the region.
    ///
    /// # Cost
    /// The rim up to the next Lane that bounds a chain, each step a search in its Loop; the whole region only for a rim
    /// without one.
    fn sides_at(&self, lane: LaneRef<'a>) -> BTreeSet<Side> {
        let mut sides = BTreeSet::new();
        for ahead in [true, false] {
            let mut at = self.along_the_rim(lane, ahead);
            while at.id() != lane.id() {
                if let Some(here) = self.bounds.get(&at.id()) {
                    sides.extend(here);
                    break;
                }
                at = self.along_the_rim(at, ahead);
            }
        }
        if !sides.is_empty() {
            return sides;
        }
        let of_strip = &self.imprinted.regions.of_strip;
        let region = of_strip.get(&lane.face().id());
        let strips = of_strip.iter().filter(|&(_, of)| Some(of) == region);
        strips
            .flat_map(|(&strip, _)| self.world.face(strip).lanes())
            .filter_map(|lane| self.bounds.get(&lane.id()))
            .flatten()
            .copied()
            .collect()
    }

    /// The lost Edges in which strips of both sides of a chain meet and which open like the chain, with its index.
    fn shared_edges(&self) -> Vec<(usize, EdgeId)> {
        let strips = &self.imprinted.regions.of_strip;
        let mut out = Vec::new();
        for lane in self.lost_lanes() {
            let Some(partner) = lane.partner().filter(|other| strips.contains_key(&other.face().id())) else {
                continue;
            };
            let edge = lane.edge();
            let middle = (edge.t0() + edge.t1()) / 2.0;
            // An edge without a side for the size of the blend is no rim: the ball rolls over it.
            let opens_like = |chain: &Chain| match edge.convexity(middle, chain.radius) {
                Convexity::Convex(_) => chain.convex,
                Convexity::Concave(_) => !chain.convex,
                Convexity::Smooth => false,
            };
            let right = self.sides_at(partner);
            for (chain, side) in self.sides_at(lane) {
                if side == 0 && right.contains(&(chain, 1)) && opens_like(&self.chains[chain]) {
                    out.push((chain, edge.id()));
                }
            }
        }
        out
    }

    /// The Edges in which Faces that stand between the two sides of a chain meet a strip of its right side, with the
    /// index of the chain.
    fn bridged_rims(&self) -> Vec<(usize, EdgeId)> {
        let is_free = |face: FaceRef<'_>| {
            let id = face.id();
            !self.imprinted.origin.contains_key(&id) && !self.at_chains.contains(&id)
        };
        let mut beside: BTreeMap<Side, Vec<LaneId>> = BTreeMap::new();
        for lane in self.lost_lanes() {
            if lane.partner().is_some_and(|partner| is_free(partner.face())) {
                for side in self.sides_at(lane) {
                    beside.entry(side).or_default().push(lane.id());
                }
            }
        }
        let mut out = Vec::new();
        for (&(chain, side), left) in &beside {
            if side == 0
                && let Some(right) = beside.get(&(chain, 1))
            {
                let bridge = Bridge {
                    world: self.world,
                    rims: [left, right],
                    is_free: &is_free,
                    convex: self.chains[chain].convex,
                    has_ends: !self.chains[chain].closed,
                };
                out.extend(bridge.far_edges().into_iter().map(|edge| (chain, edge)));
            }
        }
        out
    }
}

/// The Faces that lead from the Faces on one side of a blended line to those on the other and stand between the two, as
/// a chamfer or a round of an Edge between them does. The two sides, continued over their rims, lead towards each other
/// and would meet in an Edge that opens like the line ([`Bridge::opens_like_the_line`]). And over every Edge on the way
/// the normal of such a Face is as near to the middle of the normals of both sides there as those are themselves.
///
/// The round back of a wedge joins its two flanks as smoothly as a round of a rim does, but they part from each other
/// towards it.
///
/// The wall of a bore that leads from the one side to the other does not stand between them: its normal turns once
/// around, and so away from both sides somewhere. Nor does a Face across the line, whose normal points along it.
///
/// A slanted cut across the corner beyond an end of the line does stand between the two sides, and yet is no chamfer of
/// a rim: it crosses the line, and what is left of the corner gets smaller along it ([`Bridge::crosses`]).
struct Bridge<'a> {
    world: &'a World,
    /// Per side the Lanes of its Faces at the Faces that are free.
    rims: [&'a [LaneId]; 2],
    /// Whether a Face may be one of those between. The Faces of both sides are none, nor those that close the line at
    /// its ends.
    is_free: &'a dyn Fn(FaceRef<'_>) -> bool,
    /// Whether the two sides bend outwards at the line.
    convex: bool,
    /// Whether the line has ends, at which a Face may cross it. A closed one has none.
    has_ends: bool,
}

impl Bridge<'_> {
    /// The Edges in which the Faces between that lead over from the first side meet the second one.
    ///
    /// # Cost
    /// [`PARTS`] + 1 places per Lane of the rims and twice as many per Edge of a Face reached, each projected onto the
    /// rims of both sides.
    fn far_edges(&self) -> Vec<EdgeId> {
        let opening = |side: usize| {
            let lanes = self.rims[side].iter().copied();
            lanes.filter(move |&lane| self.opens_like_the_line(side, self.world.lane(lane)))
        };
        let far: BTreeSet<LaneId> = opening(1).collect();
        let mut lanes: Vec<LaneId> = opening(0).collect();
        let mut entered = BTreeSet::new();
        let mut out = Vec::new();
        while let Some(lane) = lanes.pop() {
            let edge = self.world.lane(lane).edge();
            let Some(opposite) = self.world.lane(lane).partner() else {
                continue;
            };
            let face = opposite.face();
            let arrives = far.contains(&opposite.id());
            if !arrives && (entered.contains(&face.id()) || !(self.is_free)(face)) || !self.stands_between(edge) {
                continue;
            }
            if arrives {
                out.push(edge.id());
            } else if !self.crosses(face) {
                entered.insert(face.id());
                lanes.extend(face.lanes().map(|l| l.id()).filter(|&l| l != opposite.id()));
            }
        }
        out
    }

    /// Whether the two sides would meet again beyond a Lane of one of them, in an Edge that opens like the line: all
    /// along the Lane its Face lies behind the other side where the line bends outwards, and in front of it where the
    /// line bends inwards, and so meets it when continued over the Lane.
    fn opens_like_the_line(&self, side: usize, lane: LaneRef<'_>) -> bool {
        let edge = lane.edge();
        let face_lies = if self.convex {
            Comparison::Less
        } else {
            Comparison::Greater
        };
        part_bounds(edge.t0(), edge.t1(), PARTS).all(|t| {
            let other = self.normal(1 - side, edge.curve().eval(t));
            let inward = lane.inward(t);
            classify(inward.dot(other), MIN_CUT_SINE * inward.length()) == face_lies
        })
    }

    /// Whether a Face crosses the line in which the two sides meet, at some place of its rim. Such a Face closes the
    /// corner at an end of the line, or belongs to what stands on the Face that does. The line is that in which the
    /// tangent planes of both sides beside the place cut each other.
    fn crosses(&self, face: FaceRef<'_>) -> bool {
        self.has_ends
            && face.lanes().any(|lane| {
                let edge = lane.edge();
                part_bounds(edge.t0(), edge.t1(), PARTS).any(|t| {
                    let [near, far] = self.normals(edge.curve().eval(t));
                    let line = near.cross(far);
                    let along = face.normal(lane.pcurve().eval(t)).dot(line).abs();
                    compare_with_tolerance(along, CROSSING_SINE * line.length(), ANGULAR_RESOLUTION)
                        == Comparison::Greater
                })
            })
    }

    /// Whether the free Faces of the Edge stand between the two sides all along it. Between sides whose normals are
    /// nearly opposite nothing stands: the middle of the normals is nearly at right angles to both, as the direction of
    /// the line is, so that it tells no Face between them from one across the line.
    fn stands_between(&self, edge: EdgeRef<'_>) -> bool {
        part_bounds(edge.t0(), edge.t1(), PARTS).all(|t| {
            let at = edge.curve().eval(t);
            let [near, far] = self.normals(at);
            let sum = near + far;
            // The cosine of the angle between the middle and each of both unit normals.
            let level = sum.length() / 2.0;
            if compare_with_tolerance(level, MIN_CUT_SINE, MIN_CUT_SINE) != Comparison::Greater {
                return false;
            }
            let middle = sum * (1.0 / sum.length());
            edge.lanes().filter(|lane| (self.is_free)(lane.face())).all(|lane| {
                let own = lane.face().normal(lane.pcurve().eval(t));
                compare_with_tolerance(own.dot(middle), level, MIN_CUT_SINE) != Comparison::Less
            })
        })
    }

    /// The normals of both sides beside a point.
    fn normals(&self, at: Vec3) -> [Vec3; 2] {
        [0, 1].map(|side| self.normal(side, at))
    }

    /// The normal of a side at the place of its rims nearest to a point.
    ///
    /// # Preconditions
    /// The side has a rim.
    fn normal(&self, side: usize, at: Vec3) -> Vec3 {
        let places = self.rims[side].iter().map(|&lane| {
            let lane = self.world.lane(lane);
            let (t, distance) = lane.edge().project(at);
            (lane, t, distance)
        });
        let (lane, t, _) = places
            .min_by(|a, b| {
                compare_exact(
                    a.2,
                    b.2,
                    "distances of one point from the rims of a side, the nearest of which gives the normal; of rims at \
                     the same distance the first",
                )
            })
            .expect("a side with a rim");
        lane.face().normal(lane.pcurve().eval(t))
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::Frame;
    use pm_numerics::LINEAR_RESOLUTION;
    use pm_topology::BodyId;

    use super::*;
    use crate::blend_tests::{
        assert_valid_with_volume, chamfer, drop_corners, drop_prism, edge_between, fillet, half_cone,
    };
    use crate::boolean_tests::{block, column_on, extruded_from, name_all};
    use crate::prelude::*;
    use crate::tests::segment;
    use crate::{BlendResult, BoolOp, ProfileLoop};

    /// `body` without `tool`, named.
    fn without(world: &mut World, body: BodyId, tool: BodyId) -> BodyId {
        let bodies = world.boolean(body, &[tool], BoolOp::Subtract).expect("a cut").bodies;
        name_all(world);
        bodies[0]
    }

    /// A cylinder of radius `r` from `from` along the unit vector `axis`, `length` long.
    fn rod(world: &mut World, n: u32, (from, axis): (Vec3, Vec3), r: f64, length: f64) -> BodyId {
        let beside = if axis.cross(Vec3::X).length() > 0.5 {
            Vec3::X
        } else {
            Vec3::Y
        };
        let frame = Frame::new(from, axis, beside).expect("not parallel");
        column_on(world, n, frame, r, length)
    }

    /// The Edges of `body` whose middle fulfils `at`.
    fn edges_at(world: &World, body: BodyId, at: impl Fn(Vec3) -> bool) -> Vec<EdgeId> {
        let edges = world.body(body).edges();
        edges.filter(|e| at(e.middle())).map(|e| e.id()).collect()
    }

    /// A shaft of radius 10 about the x axis, 40 long, with a bore of radius 2 along y whose axis passes 7 above that of
    /// the shaft; with the two mouths of the bore, both between its wall and the mantle of the shaft, that at y > 0
    /// first. The wall above the bore is 1 thick at y = 0: a ball of radius 0.5 just fits between the two mouths.
    fn bored_shaft(world: &mut World) -> (BodyId, [EdgeId; 2]) {
        let shaft = rod(world, 1, (Vec3::ZERO, Vec3::X), 10.0, 40.0);
        let bore = rod(world, 2, (Vec3::new(20.0, -15.0, 7.0), Vec3::Y), 2.0, 30.0);
        let body = without(world, shaft, bore);
        let mouth = |side: f64| edges_at(world, body, |p| (p.x - 20.0).abs() < 5.0 && side * p.y > 0.0)[0];
        (body, [mouth(1.0), mouth(-1.0)])
    }

    /// Asserts that a blend took nothing but its own corner: it is built, and `other` is as long as it was.
    fn assert_leaves(
        world: &World,
        result: Result<BlendResult, BlendError>,
        (other, length): (EdgeId, f64),
        what: &str,
    ) {
        result.unwrap_or_else(|e| panic!("{what}: {e:?}"));
        let now = world.edge(other).length();
        assert!((now - length).abs() < 1e-9, "{what}: {now} against {length}");
    }

    #[test]
    fn a_ball_that_does_not_fit_beside_the_other_mouth_of_a_bore_takes_it() {
        for (r, fits) in [(0.3, true), (0.4, true), (0.51, false), (1.0, false), (2.0, false)] {
            let mut world = World::new();
            let (body, [mouth, other]) = bored_shaft(&mut world);
            let length = world.edge(other).length();
            let result = fillet(&mut world, body, &[(vec![mouth], r)]);
            if fits {
                assert_leaves(&world, result, (other, length), &format!("radius {r}"));
            } else {
                assert_eq!(
                    result.unwrap_err(),
                    BlendError::TakesAnotherEdge(mouth, other),
                    "radius {r}"
                );
            }
        }
    }

    /// Asserts that a round of 0.3 of the first mouth of [`bored_shaft`] leaves the other one as `treat` made it, and
    /// that one of 0.51 is refused by an Edge of it.
    fn assert_counts_as_treated(treat: impl Fn(&mut World, BodyId, EdgeId)) {
        let mut world = World::new();
        let (body, [mouth, other]) = bored_shaft(&mut world);
        treat(&mut world, body, other);
        name_all(&mut world);
        let treated = edges_at(&world, body, |p| (p.x - 20.0).abs() < 5.0 && p.y < 0.0);
        assert!(!treated.contains(&other), "the rim itself is gone");
        let lengths = |world: &World| treated.iter().map(|&e| world.edge(e).length()).collect::<Vec<_>>();
        let mut rounded = world.clone();
        fillet(&mut rounded, body, &[(vec![mouth], 0.3)]).expect("the ball fits beside the other mouth");
        assert_eq!(lengths(&rounded), lengths(&world));
        let error = fillet(&mut world, body, &[(vec![mouth], 0.51)]).unwrap_err();
        let named = matches!(error, BlendError::TakesAnotherEdge(e, rim) if e == mouth && treated.contains(&rim));
        assert!(named, "{error:?}");
    }

    #[test]
    fn a_round_of_the_other_mouth_stands_between_the_supports() {
        assert_counts_as_treated(|world, body, edge| {
            fillet(world, body, &[(vec![edge], 0.2)]).expect("a round");
        });
    }

    #[test]
    fn a_chamfer_of_the_other_mouth_stands_between_the_supports() {
        assert_counts_as_treated(|world, body, edge| {
            chamfer(world, body, vec![edge], 0.2, 0.2).expect("a chamfer");
        });
    }

    #[test]
    fn a_chamfer_with_rounded_rims_stands_between_the_supports_with_all_its_faces() {
        assert_counts_as_treated(|world, body, edge| {
            let made = chamfer(world, body, vec![edge], 0.2, 0.2).expect("a chamfer").faces[0];
            name_all(world);
            let rims: Vec<EdgeId> = world.face(made).edges().map(|e| e.id()).collect();
            let chains = [rims[0], rims[1]].map(|rim| (vec![rim], 0.05));
            fillet(world, body, &chains).expect("rounds of both rims of the chamfer");
        });
    }

    #[test]
    fn a_mouth_chosen_as_well_is_no_second_rim() {
        let mut world = World::new();
        let (body, mouths) = bored_shaft(&mut world);
        let chains = mouths.map(|mouth| (vec![mouth], 0.24));
        fillet(&mut world, body, &chains).expect("both balls fit beside each other");
        assert_eq!(world.body(body).faces().count(), 6);
    }

    #[test]
    fn a_ball_too_large_for_half_a_cone_takes_the_other_edge_of_its_cut() {
        // Radius 6 to 11 over a height of 5: the ball of radius 2 stands beside the narrow end, those from about 3.5 on
        // turn back before it and come along the other Edge.
        for (r, fits) in [(1.0, true), (2.0, true), (3.6, false), (4.0, false)] {
            let mut world = World::new();
            let (body, [edge, other]) = half_cone(&mut world, (6.0, 11.0), 5.0);
            let length = world.edge(other).length();
            let result = fillet(&mut world, body, &[(vec![edge], r)]);
            if fits {
                assert_leaves(&world, result, (other, length), &format!("radius {r}"));
            } else {
                assert_eq!(
                    result.unwrap_err(),
                    BlendError::TakesAnotherEdge(edge, other),
                    "radius {r}"
                );
            }
        }
    }

    /// A block of 100 × 40 × 30 whose upper front Edge a nick of the shape of a wedge interrupts around x = 95: 4 wide
    /// at the top, 2 deep and 2 into the block; with the longer and the shorter part of that Edge.
    fn nicked_block(world: &mut World) -> (BodyId, [EdgeId; 2]) {
        let p = |x: f64, z: f64| Vec3::new(x, -1.0, z);
        let corners = [
            p(97.0, 31.0),
            p(97.0, 30.0),
            p(95.0, 28.0),
            p(93.0, 30.0),
            p(93.0, 31.0),
        ];
        let count = corners.len();
        let loops = [ProfileLoop {
            segments: (0..count)
                .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
                .collect(),
            corners: corners.to_vec(),
        }];
        let stock = block(world, 1, Vec3::ZERO, Vec3::new(100.0, 40.0, 30.0));
        let across = Frame::new(corners[0], Vec3::Y, Vec3::X).expect("not parallel");
        let wedge = extruded_from(world, 2, across, &loops, 3.0);
        let body = without(world, stock, wedge);
        let part = |a: f64, b: f64| edge_between(world, body, Vec3::new(a, 0.0, 30.0), Vec3::new(b, 0.0, 30.0));
        (body, [part(0.0, 93.0), part(97.0, 100.0)])
    }

    #[test]
    fn a_corner_that_passes_a_nick_takes_the_edge_beyond_it() {
        for (r, fits) in [(1.0, true), (2.0, true), (3.6, false), (8.0, false)] {
            let mut world = World::new();
            let (body, [edge, beyond]) = nicked_block(&mut world);
            let length = world.edge(beyond).length();
            let result = fillet(&mut world, body, &[(vec![edge], r)]);
            if fits {
                assert_leaves(&world, result, (beyond, length), &format!("radius {r}"));
            } else {
                assert_eq!(
                    result.unwrap_err(),
                    BlendError::TakesAnotherEdge(edge, beyond),
                    "radius {r}"
                );
            }
        }
    }

    #[test]
    fn an_edge_at_the_foot_of_a_rib_belongs_to_the_corner_of_the_chains_that_end_there() {
        // A floor, a wall behind it and a rib between both. All Edges around the foot of the rib and up its sides are
        // rounded, and the Edge between floor and wall on its left, but not the one on its right. The strips on the
        // floor and on the wall hang together all around the rib. What goes of the Edge on the right is the corner of
        // the two chains that end at its Vertex, not of the chain on the left, though that lies between the same two
        // Faces.
        let mut world = World::new();
        let floor = block(&mut world, 1, Vec3::new(0.0, 0.0, -5.0), Vec3::new(40.0, 20.0, 0.0));
        let wall = block(&mut world, 2, Vec3::new(0.0, 20.0, -5.0), Vec3::new(40.0, 25.0, 20.0));
        let rib = block(&mut world, 3, Vec3::new(18.0, 10.0, -5.0), Vec3::new(22.0, 25.0, 12.0));
        let body = world
            .boolean(floor, &[wall, rib], BoolOp::Unite)
            .expect("one body")
            .bodies[0];
        name_all(&mut world);
        let p = Vec3::new;
        let chosen = [
            (p(0.0, 20.0, 0.0), p(18.0, 20.0, 0.0)),
            (p(18.0, 20.0, 0.0), p(18.0, 20.0, 12.0)),
            (p(18.0, 10.0, 0.0), p(18.0, 20.0, 0.0)),
            (p(18.0, 10.0, 0.0), p(22.0, 10.0, 0.0)),
            (p(22.0, 10.0, 0.0), p(22.0, 20.0, 0.0)),
            (p(22.0, 20.0, 0.0), p(22.0, 20.0, 12.0)),
        ];
        let chains = chosen.map(|(a, b)| (vec![edge_between(&world, body, a, b)], 1.0));
        let right = edge_between(&world, body, p(22.0, 20.0, 0.0), p(40.0, 20.0, 0.0));
        fillet(&mut world, body, &chains).expect("six rounds");
        assert!(
            (world.edge(right).length() - 17.0).abs() < 1e-9,
            "the corner takes 1 of 18"
        );
    }

    #[test]
    fn a_wall_that_is_rounded_over_its_whole_width_has_no_rim_around_its_foot() {
        // A wall 2 thick on a plate, its top two slopes that meet in a crest, at 45° to the sides of the wall. A round
        // of the crest takes both slopes and stands on both sides, whose normals are opposite: no way around the wall
        // or over the plate is a chamfer between them.
        let mut world = World::new();
        let p = |y: f64, z: f64| Vec3::new(0.0, y, z);
        let corners = [
            p(-8.0, -4.0),
            p(8.0, -4.0),
            p(8.0, 0.0),
            p(1.0, 0.0),
            p(1.0, 10.0),
            p(0.0, 11.0),
            p(-1.0, 10.0),
            p(-1.0, 0.0),
            p(-8.0, 0.0),
        ];
        let count = corners.len();
        let loops = [ProfileLoop {
            segments: (0..count)
                .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
                .collect(),
            corners: corners.to_vec(),
        }];
        let body = extruded_from(
            &mut world,
            1,
            Frame::new(corners[0], Vec3::X, Vec3::Y).expect("not parallel"),
            &loops,
            30.0,
        );
        name_all(&mut world);
        let crest = edge_between(&world, body, p(0.0, 11.0), Vec3::new(30.0, 0.0, 11.0));
        for r in [0.5, 1.0] {
            let mut world = world.clone();
            let result = fillet(&mut world, body, &[(vec![crest], r)]);
            assert!(
                !matches!(result, Err(BlendError::TakesAnotherEdge(..))),
                "radius {r}: {result:?}"
            );
        }
    }

    #[test]
    fn a_corner_that_passes_a_nick_takes_the_chamfer_of_the_edge_beyond_it() {
        for (r, fits) in [(2.0, true), (3.6, false), (8.0, false)] {
            let mut world = World::new();
            let (body, [edge, beyond]) = nicked_block(&mut world);
            let made = chamfer(&mut world, body, vec![beyond], 1.0, 1.0)
                .expect("a chamfer")
                .faces[0];
            name_all(&mut world);
            let rims: Vec<EdgeId> = world.face(made).edges().map(|e| e.id()).collect();
            let result = fillet(&mut world, body, &[(vec![edge], r)]);
            if fits {
                result.unwrap_or_else(|e| panic!("radius {r}: {e:?}"));
            } else {
                let error = result.unwrap_err();
                let named = matches!(error, BlendError::TakesAnotherEdge(e, rim) if e == edge && rims.contains(&rim));
                assert!(named, "radius {r}: {error:?}");
            }
        }
    }

    /// A block of 60 × 60 × 50 whose upright Edge at the origin ends in cuts across the upper corner. Each step of
    /// `steps` gives the distance from that Edge along the diagonal of the block and the height at which a cut begins,
    /// the last one the end of the last cut in the top; with that Edge.
    fn cut_corner(world: &mut World, steps: &[(f64, f64)]) -> (BodyId, EdgeId) {
        let diagonal = Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero");
        // Beyond its first and its last step the tool goes on in the same planes, out of the block.
        let continued = |(a, from): (f64, f64), (b, to): (f64, f64)| (2.0 * b - a, 2.0 * to - from);
        let outer = continued(steps[1], steps[0]);
        let upper = continued(steps[steps.len() - 2], steps[steps.len() - 1]);
        let mut outline = vec![outer];
        outline.extend(&steps[1..steps.len() - 1]);
        outline.extend([upper, (outer.0, upper.1)]);
        // The outline runs counterclockwise as seen against this direction.
        let across = diagonal.cross(Vec3::Z);
        let start = across * -100.0;
        let corners: Vec<Vec3> = outline
            .iter()
            .map(|&(s, z)| start + diagonal * s + Vec3::Z * z)
            .collect();
        let frame = Frame::new(corners[0], across, diagonal).expect("not parallel");
        let count = corners.len();
        let loops = [ProfileLoop {
            segments: (0..count)
                .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
                .collect(),
            corners: corners.clone(),
        }];
        let stock = block(world, 1, Vec3::ZERO, Vec3::new(60.0, 60.0, 50.0));
        let tool = extruded_from(world, 2, frame, &loops, 200.0);
        let body = without(world, stock, tool);
        let edge = edge_between(world, body, Vec3::ZERO, Vec3::Z * steps[0].1);
        (body, edge)
    }

    #[test]
    fn cuts_across_the_corner_at_the_end_of_an_edge_belong_to_its_corner() {
        // Two cuts, the second one steeper or flatter than the first, and three. The first one ends the Edge. The others
        // have nothing in common with it, lead from the one side to the other and lean towards the middle of both. The
        // volumes are integrals over the corner: the section of the blend is the same at every height.
        let steeper = [(0.0, 40.0), (4.0, 44.0), (7.0, 50.0)];
        let flatter = [(0.0, 40.0), (3.0, 46.0), (7.0, 50.0)];
        let three = [(0.0, 38.0), (2.0, 42.0), (5.0, 45.0), (7.0, 50.0)];
        let cases = [
            (
                &steeper[..],
                [(3.0, 179_713.579_660), (7.0, 179_348.763_558), (16.0, 177_252.586_486)],
                177_969.679_438,
            ),
            (
                &flatter[..],
                [(3.0, 179_795.749_315), (7.0, 179_410.242_052), (16.0, 177_252.841_489)],
                177_972.339_719,
            ),
            (
                &three[..],
                [(3.0, 179_696.945_499), (7.0, 179_332.794_902), (16.0, 177_252.458_985)],
                177_968.349_297,
            ),
        ];
        for (steps, rounds, bevelled) in cases {
            let mut world = World::new();
            let (body, edge) = cut_corner(&mut world, steps);
            for (r, volume) in rounds {
                let mut world = world.clone();
                fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("radius {r}: {e:?}"));
                assert_valid_with_volume(&mut world, body, volume);
            }
            chamfer(&mut world, body, vec![edge], 9.0, 9.0).expect("a chamfer up to the top");
            assert_valid_with_volume(&mut world, body, bevelled);
        }
    }

    #[test]
    fn the_round_back_of_a_wedge_does_not_stand_between_its_flanks() {
        // The flanks of the drop meet in its sharp corner and nowhere else. They touch the arc of its back, whose normal
        // is that of the flank at either end, as at a round of a rim. But they part from each other towards it.
        let mut world = World::new();
        let (body, _) = drop_prism(&mut world);
        let [corner, upper, lower] = drop_corners();
        let sharp = edge_between(&world, body, corner, corner + Vec3::Z * 10.0);
        let inside = |touch: Vec3| (corner + touch) * 0.5 + Vec3::Z * 5.0;
        assert_eq!(bridged(&world, body, [inside(upper), inside(lower)]), vec![sharp]);
    }

    /// The Edges by which a [`Bridge`] leads from the Face of `body` that lies in the plane through `from` to the one
    /// in the plane through `to`, each a point inside its Face, over all other Faces. The line between both opens
    /// outwards and has ends.
    fn bridged(world: &World, body: BodyId, [from, to]: [Vec3; 2]) -> Vec<EdgeId> {
        let face_at = |p: Vec3| {
            let faces = world.body(body).faces();
            let mut at = faces.filter(|f| f.distance_below(p, LINEAR_RESOLUTION).is_some());
            at.next().expect("a Face at the point").id()
        };
        let sides = [from, to].map(face_at);
        let is_free = |face: FaceRef<'_>| !sides.contains(&face.id());
        let rims = sides.map(|side| world.face(side).lanes().map(|l| l.id()).collect::<Vec<LaneId>>());
        let bridge = Bridge {
            world,
            rims: [&rims[0], &rims[1]],
            is_free: &is_free,
            convex: true,
            has_ends: true,
        };
        bridge.far_edges()
    }

    #[test]
    fn a_chamfer_stands_between_its_faces_and_the_wall_of_a_bore_does_not() {
        let at = [Vec3::new(10.0, 0.0, 10.0), Vec3::new(10.0, 10.0, 20.0)];
        let stock = |world: &mut World| {
            let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 20.0));
            name_all(world);
            body
        };
        // The two Faces meet in an Edge, and the sides of the block across that Edge lead over nothing.
        let mut world = World::new();
        let body = stock(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0));
        assert!(bridged(&world, body, at).iter().all(|&e| e == edge), "no Face between");
        // A chamfer of that Edge leads over, and so does a round.
        let mut chamfered = world.clone();
        let made = chamfer(&mut chamfered, body, vec![edge], 1.0, 1.0)
            .expect("a chamfer")
            .faces[0];
        let far = bridged(&chamfered, body, at);
        assert_eq!(far.len(), 1);
        assert!(chamfered.edge(far[0]).faces().any(|f| f.id() == made));
        let mut rounded = world.clone();
        let made = fillet(&mut rounded, body, &[(vec![edge], 2.0)]).expect("a round").faces[0];
        let far = bridged(&rounded, body, at);
        assert_eq!(far.len(), 1);
        assert!(rounded.edge(far[0]).faces().any(|f| f.id() == made));
        // A bore beneath a chamfer: its wall leads from the front to the top as well, and stands between them nowhere
        // but above its axis.
        let axis = Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero");
        let bore = rod(&mut chamfered, 9, (Vec3::new(20.0, -5.0, 11.0), axis), 0.5, 20.0);
        let bored = without(&mut chamfered, body, bore);
        let far = bridged(&chamfered, bored, at);
        assert_eq!(far.len(), 1, "the chamfer alone");
        assert!(chamfered.edge(far[0]).middle().dist(Vec3::new(20.0, 1.0, 20.0)) < 1e-9);
    }

    #[test]
    fn nothing_stands_between_the_parallel_sides_of_a_block() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 20.0));
        name_all(&mut world);
        let at = [Vec3::new(10.0, 0.0, 10.0), Vec3::new(10.0, 20.0, 10.0)];
        assert_eq!(bridged(&world, body, at), vec![]);
    }
}
