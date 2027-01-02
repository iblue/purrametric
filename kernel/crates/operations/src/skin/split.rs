//! The vertices of a skin whose corners end at different points.
//!
//! A corner of a face ends where its two new edges meet on the offset of the face ([`super::corner::corner_point`]).
//! Where the corners at a vertex end at different points, the vertex becomes those points, and what lies between two of
//! them belongs to the faces whose corners it separates. The faces around the vertex are its **fan**, each the
//! neighbour of the next over the edge between them; it is open where it runs from one boundary edge of the faces of
//! the skin to another, and closed where it runs around. An open fan is not split here: its ends follow the rule of
//! [`super::mitre`]. The vertex is a node ([`super::gap`]): where a gap draws several vertices together, the fan runs
//! around the gap, which the rule for a closed fan then closes. Where the gap is an **annulus**, a region with two
//! boundary loops, its rings, the faces around it are two **cycles**, one around each ring ([`Around`]): faces with
//! corners, each the neighbour of the next, or one face without corners whose loop lies wholly on the ring, an
//! **inner** face.
//!
//! | Fan | Its corners | The new vertex |
//! |---|---|---|
//! | closed, of four faces or more | end at different points | two faces apart in the fan become neighbours: three faces meet in a point each, and between two points lies a new edge on the intersection of the offsets of the two new neighbours; where the two points are one, the new neighbours meet in it only |
//! | closed, of three faces | end at different points | none: three faces have one common point, or the curves do not belong together |
//! | closed, with two faces that are one face of the image (one surface, one facing, one image) | end at different points | the triangulations that join the two: their new edge is a curve on their surface, straight in its parameter plane the short way between its points, and the two are merged along it once the body is built; a triple of them and a third face meets where their surface meets the third, nearest the middle of the node |
//! | two cycles around an annulus, at least one with corners | – | a triangulation between the two cycles: each triangle a side of one cycle (the edge at a corner of it) and a face of the other, the point where that edge, run on into the gap, meets that face; between two triangles that follow each other a new edge between a face of each cycle. An inner face is bounded by those new edges alone |
//!
//! **Which faces become neighbours.** A closed fan of k faces is a polygon with the faces for its corners and their
//! edges for its sides; a triangulation of it names the triples that meet in a point and, with its diagonals, the new
//! neighbours. The point of a triple is found before any new edge ([`triples`]): where its faces follow each other in
//! the fan it is the point the corner of the middle one ends at, otherwise the point at the distances of its three
//! faces, sought from the middle of the node ([`super::gap::Node::middle`]). An annulus is closed by a triangulation
//! between its two cycles: walking around it, each triangle steps on along one cycle over one of its sides, so that a
//! triangulation is an interleaving of the sides of the two cycles, whose triangles each hold one side ([`between`]).
//! The point of such a triangle is where the edge of its side grows along its curve until it meets the third face, by
//! principle 1 of Delete and Patch. A cycle of one inner face has no side: every triangle holds it. The new edge
//! between a face of each cycle is the branch of the intersection of their surfaces between the points of the two
//! triangles at it, which runs along the rings wherever it goes (`drawn_region` of the skin); of a closed branch the
//! arc along which the ring of a face of it with a corner runs, in the order of its loop ([`Closure::arc`]). Each face
//! of a cycle needs its surface out to the ring of the other cycle ([`held_across`]). The triangulation taken is the
//! one in which no face is turned over: the path of every face around the vertex, from the edge that arrives over the
//! new edges to the edge that leaves, each of the two from the place of its other end, does not cross itself; for an
//! inner face the closed path of its new edges. Of several of that kind the one in which no path folds back: a new edge
//! that runs back beside a side of a face leaves a sliver of the face between the two and turns its path twice by a
//! half turn ([`FOLDED_TURN`]). A vertex with none of that kind, or with several (faces that form a saddle), is not
//! split.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, BranchEnds, BranchGuess, Contact, MeetingPoint, PROJECTION_TARGET};
use pm_geometry::{Carrier, Curve, CurveEval, Line2, PCurve, PCurveEval, Plane, Surface, SurfaceCurve, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, MAX_LOCAL_TOL, Vec2, Vec3, classify, compare_exact, compare_parameters,
    first_order_reach, floored_tolerance, larger_exact, larger_tolerance, part_bound, smaller_exact,
};
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, LaneRef, LoopId, VertexId};

use super::beside::Beside;
use super::corner::CornerPoint;
use super::drawn::drawn_region;
use super::edge::held_on;
use super::gap::{Gaps, Node};
use super::kind::EdgeKind;
use super::lanes::{
    Corner, Inner, corners_at, end_of, inner_loops_at, lane_beyond, lane_end, lanes_of_new_edge, place_of,
};
use super::moving::Moving;
use super::needed::search_region;
use super::plan::{CornerPlan, EdgePlan, FacePlan, Hang, Image, VertexPlan, at_point};
use super::vertex::{VertexPoints, place};
use super::{EDGE_PLACES, SkinError};

/// A split of a vertex.
struct Split {
    /// The pairs of new neighbours whose edge has a length.
    joined: BTreeSet<(usize, usize)>,
    /// The plan of the vertex.
    plan: VertexPlan,
    /// By how much the paths of its faces turn at its points, in rad (the angles between the pieces of [`Closure::path`] that follow each other).
    turning: f64,
}

/// The new edges a face keeps at a split vertex, per pair of new neighbours: the places of the two points it runs
/// between, and its range between them.
type Kept = BTreeMap<(usize, usize), ([usize; 2], (f64, f64))>;

/// The most faces of a closed fan, or of the two cycles of an annulus together, that are split: eight, whose polygon
/// has 132 triangulations, and whose cycles are walked in at most 280 interleavings of their sides. More faces than
/// that at one vertex come from no operation on a part; the number of triangulations grows by a factor of about four
/// per face.
const SPLIT_FACES_MAX: usize = 8;

/// How much more the paths of the faces of a split turn on the whole than those of another for it to be the folded one
/// of the two ([`Closure::split`]), in rad: a half turn. A new edge that runs back beside a side of a face turns the
/// path of that face by a half turn at its one end and back at the other, and a new edge lies in two faces: a folded
/// split turns by two half turns more than the one that is not, and two that differ by nothing but the faces they join,
/// as at a saddle, by about none. Half way between the two.
const FOLDED_TURN: f64 = PI;

/// The range of a straight new edge ([`Closure::straight`]): its curve runs from the one point at 0 to the other at 1,
/// by the length of the line between their feet in the parameter plane.
const STRAIGHT_RANGE: (f64, f64) = (0.0, 1.0);

/// The fewest faces of a closed fan that is split: four. Three faces have one common point, and fewer meet in no point.
const SPLIT_FAN_MIN: usize = 4;

/// The point three faces of a split vertex meet in, with (u, v) of its foot on the surface of each.
pub(super) struct TriplePoint {
    pub(super) position: Vec3,
    pub(super) feet: Vec<(FaceId, Vec2)>,
    /// The parameter of the point on a side (its two faces, the lower first) that keeps an image, where the corner or
    /// the edge that found the point found it on that image.
    at: Vec<((usize, usize), f64)>,
}

impl TriplePoint {
    /// (u, v) of the foot of the point on the surface of each of its three faces.
    pub(super) fn feet(&self) -> &[(FaceId, Vec2)] {
        &self.feet
    }
}

/// A triangle of the split of a vertex: three of its faces that meet in a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Triangle {
    /// Three faces of a closed fan, by their numbers in the fan, ascending.
    Of([usize; 3]),
    /// A side of a cycle of an annulus and a face of the other cycle, by their numbers ([`Layout::of_annulus`]).
    AtSide(usize, usize),
}

/// The points three faces of a split vertex meet in, per triangle.
pub(super) type Triples = BTreeMap<Triangle, TriplePoint>;

/// A point three faces meet in as it is found: its position, its parameters on the sides it was found on (by their two
/// faces, the lower first) and the feet on the faces it was found with.
type Found = (Vec3, Vec<((usize, usize), f64)>, Vec<(FaceId, Vec2)>);

/// The faces of the skin around a node as its split reads them.
pub(super) enum Around<'w> {
    /// One fan: its corners in its order, each the neighbour of the next over the edge its path leaves along, and
    /// whether it is closed.
    Fan(Vec<Corner<'w>>, bool),
    /// An annulus: the two cycles of faces around its rings.
    Annulus([Cycle<'w>; 2]),
}

/// The faces around one ring of an annulus.
pub(super) enum Cycle<'w> {
    /// Faces with corners at the node, in the order of the cycle, closed: each the neighbour of the next over the edge
    /// its path leaves along.
    Corners(Vec<Corner<'w>>),
    /// One face without corners whose loop lies wholly on the ring.
    Inner(Inner<'w>),
}

impl Cycle<'_> {
    /// The faces of the cycle.
    fn faces(&self) -> usize {
        match self {
            Cycle::Corners(corners) => corners.len(),
            Cycle::Inner(_) => 1,
        }
    }
}

/// The faces of the skin around `node` (`index` by their IDs) as its split reads them ([`Around`]): its corners
/// ([`corners_at`]) followed from one face to the next over the edge between them, and its inner loops
/// ([`inner_loops_at`]).
///
/// | The corners and the inner loops | Around |
/// |---|---|
/// | one open fan of all corners, no inner loop | an open fan |
/// | one closed cycle of all corners, no inner loop | a closed fan |
/// | two closed cycles, no inner loop | an annulus of two cycles with corners |
/// | one closed cycle and one inner loop | an annulus of a cycle with corners and an inner face |
///
/// None for anything else: several open fans, an open fan beside a cycle or an inner loop, more than two cycles, an
/// edge with more than two faces.
///
/// # Cost
/// O(corners² + lanes of the faces that vanish into the node and of the loops across them).
pub(super) fn around<'w>(node: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Option<Around<'w>> {
    let corners = corners_at(node, index, gaps);
    let inner = inner_loops_at(node, index, gaps);
    let beside = |lane: LaneRef<'w>| {
        let mut others = lanes_of_new_edge(lane.edge(), index, gaps)
            .into_iter()
            .filter(|l| l.id() != lane.id());
        let other = others.next();
        others.next().is_none().then_some(other)
    };
    // The corner whose lane that arrives lies beside the lane `out`; none at the boundary of the faces.
    let next = |out: LaneRef<'w>| -> Option<Option<usize>> {
        let Some(lane) = beside(out)? else {
            return Some(None);
        };
        corners.iter().position(|c| c.into.id() == lane.id()).map(Some)
    };
    let mut open = None;
    for (k, corner) in corners.iter().enumerate() {
        if beside(corner.into)?.is_none() {
            match open {
                None => open = Some(k),
                Some(_) => return None,
            }
        }
    }
    if let Some(start) = open {
        let mut order = vec![corners[start]];
        while let Some(k) = next(order[order.len() - 1].out)? {
            if order.len() == corners.len() {
                return None;
            }
            order.push(corners[k]);
        }
        return (inner.is_empty() && order.len() == corners.len()).then_some(Around::Fan(order, false));
    }
    // The closed cycles of the corners.
    let mut cycles: Vec<Vec<Corner<'w>>> = Vec::new();
    let mut seen = vec![false; corners.len()];
    for first in 0..corners.len() {
        if seen[first] {
            continue;
        }
        seen[first] = true;
        let mut cycle = vec![corners[first]];
        loop {
            let k = next(cycle[cycle.len() - 1].out)??;
            if k == first {
                break;
            }
            if seen[k] {
                return None;
            }
            seen[k] = true;
            cycle.push(corners[k]);
        }
        cycles.push(cycle);
    }
    let mut inner = inner.into_iter();
    match (cycles.len(), inner.next(), inner.next()) {
        (1, None, None) => cycles.pop().map(|cycle| Around::Fan(cycle, true)),
        (2, None, None) => {
            let second = cycles.pop()?;
            let first = cycles.pop()?;
            Some(Around::Annulus([Cycle::Corners(first), Cycle::Corners(second)]))
        }
        (1, Some(loop_), None) => cycles
            .pop()
            .map(|cycle| Around::Annulus([Cycle::Corners(cycle), Cycle::Inner(loop_)])),
        _ => None,
    }
}

/// A face of a split, by its number: the face, the corner it has at the node, or its inner loop where it has none.
struct Member<'a, 'w> {
    face: FaceId,
    corner: Option<&'a Corner<'w>>,
    inner: Option<&'a Inner<'w>>,
}

/// The faces of a closed fan or of an annulus numbered for its split, and its sides, the edges at the node between two
/// faces of a cycle that follow each other.
///
/// Invariant: side s runs between `sides[s].0`, whose corner leaves the node along it, and `sides[s].1`, whose corner
/// arrives along it; every face with a corner is the first face of one side and the second of one; an inner face is
/// on no side. Established by [`Layout::of_fan`] and [`Layout::of_annulus`].
struct Layout<'a, 'w> {
    faces: Vec<Member<'a, 'w>>,
    sides: Vec<(usize, usize)>,
    /// Per cycle of an annulus: the number of its first face, its faces, the number of its first side and its sides.
    cycles: Vec<(usize, usize, usize, usize)>,
}

impl<'a, 'w> Layout<'a, 'w> {
    /// The closed fan of `corners`, in its order: face i and side i, between face i and face i + 1.
    fn of_fan(corners: &'a [Corner<'w>]) -> Layout<'a, 'w> {
        let k = corners.len();
        Layout {
            faces: corners
                .iter()
                .map(|corner| Member {
                    face: corner.face,
                    corner: Some(corner),
                    inner: None,
                })
                .collect(),
            sides: (0..k).map(|i| (i, (i + 1) % k)).collect(),
            cycles: vec![(0, k, 0, k)],
        }
    }

    /// The annulus of `cycles`: the faces of the first cycle, then those of the second, each in the order of its cycle;
    /// the sides of a cycle with corners likewise, side s between a face and the next one of its cycle.
    fn of_annulus(cycles: &'a [Cycle<'w>; 2]) -> Layout<'a, 'w> {
        let mut layout = Layout {
            faces: Vec::new(),
            sides: Vec::new(),
            cycles: Vec::with_capacity(cycles.len()),
        };
        for cycle in cycles {
            let (first, first_side) = (layout.faces.len(), layout.sides.len());
            match cycle {
                Cycle::Corners(corners) => {
                    let k = corners.len();
                    layout.faces.extend(corners.iter().map(|corner| Member {
                        face: corner.face,
                        corner: Some(corner),
                        inner: None,
                    }));
                    layout.sides.extend((0..k).map(|i| (first + i, first + (i + 1) % k)));
                }
                Cycle::Inner(loop_) => layout.faces.push(Member {
                    face: loop_.face,
                    corner: None,
                    inner: Some(loop_),
                }),
            }
            layout
                .cycles
                .push((first, cycle.faces(), first_side, layout.sides.len() - first_side));
        }
        layout
    }

    /// The member inside a closed fan whose entire Loop consists of two Lanes.
    /// Its two replacement Edges can interrupt a single diagonal of the outer fan.
    fn lens(&self) -> Option<usize> {
        let [(_, count, _, sides), (inner, 1, _, 0)] = self.cycles[..] else {
            return None;
        };
        let ring = self.faces[inner].inner?;
        (count == sides && count >= SPLIT_FAN_MIN && ring.lanes.len() == 2).then_some(inner)
    }

    /// The triangles of the triangulation of the closed fan of `self` given by `triples` of faces, ascending.
    fn fan_triangles(&self, triples: &[[usize; 3]]) -> Vec<Tri> {
        let k = self.sides.len();
        triples
            .iter()
            .map(|&faces| {
                let sides = pairs(&faces)
                    .into_iter()
                    .filter_map(|(i, j)| {
                        if j == i + 1 {
                            Some(i)
                        } else if i == 0 && j == k - 1 {
                            Some(j)
                        } else {
                            None
                        }
                    })
                    .collect();
                Tri {
                    key: Triangle::Of(faces),
                    faces,
                    sides,
                }
            })
            .collect()
    }

    /// The triangle of the side `side` of a cycle of an annulus and the face `apex` of the other cycle.
    fn at_side(&self, side: usize, apex: usize) -> Tri {
        let (a, b) = self.sides[side];
        Tri {
            key: Triangle::AtSide(side, apex),
            faces: [a, b, apex],
            sides: vec![side],
        }
    }

    /// The triangles at the sides of the annulus of `self` that can belong to a triangulation between its cycles: each
    /// side of one cycle with each face of the other.
    fn annulus_triangles(&self) -> Vec<Tri> {
        let mut all = Vec::new();
        for (c, &(_, _, first_side, sides)) in self.cycles.iter().enumerate() {
            let (other, faces, _, _) = self.cycles[1 - c];
            for side in first_side..first_side + sides {
                all.extend((other..other + faces).map(|apex| self.at_side(side, apex)));
            }
        }
        all
    }

    /// The triangulations between the two cycles of the annulus of `self` ([`between`]).
    fn interleavings(&self) -> Vec<Vec<Tri>> {
        let [(fa, na, sa, ka), (fb, nb, sb, kb)] = [self.cycles[0], self.cycles[1]];
        between((na, ka), (nb, kb))
            .into_iter()
            .map(|steps| {
                steps
                    .into_iter()
                    .map(|step| match step {
                        Step::First(side, apex) => self.at_side(sa + side, fb + apex),
                        Step::Second(side, apex) => self.at_side(sb + side, fa + apex),
                    })
                    .collect()
            })
            .collect()
    }

    /// Whether the layout is that of an annulus.
    fn is_annulus(&self) -> bool {
        self.cycles.len() == 2
    }

    /// The lanes of the face `i` along the ring of its cycle, in the order of its loop: those on edges of the gaps
    /// between the lane of its corner into the node and the one out of it, or the lanes of its inner loop.
    fn ring(&self, i: usize) -> Vec<LaneRef<'w>> {
        match (self.faces[i].corner, self.faces[i].inner) {
            (Some(corner), _) => {
                let lanes: Vec<LaneRef<'w>> = corner.into.r#loop().lanes().collect();
                let from = lanes
                    .iter()
                    .position(|lane| lane.id() == corner.into.id())
                    .expect("the lane of a corner lies on its loop");
                (1..lanes.len())
                    .map(|k| lanes[(from + k) % lanes.len()])
                    .take_while(|lane| lane.id() != corner.out.id())
                    .collect()
            }
            (None, Some(inner)) => inner.lanes.clone(),
            (None, None) => unreachable!("a face of a split has a corner or an inner loop"),
        }
    }

    /// (u, v) on the base surface of the face `i` (moving as `moving`) nearest to `position` among the ends of its
    /// lanes at the node: for a face with a corner the image of where its lane that arrives ends or, across a gap, of
    /// where the one that leaves starts; for an inner face the ends of the lanes of its loop.
    ///
    /// # Cost
    /// Per end an evaluation of the curve of its lane and of the surface.
    fn near(&self, i: usize, moving: &Moving, position: Vec3) -> Vec2 {
        let end = |lane: LaneRef<'_>, entering: bool| moving.carry.point(place_of(lane, entering));
        let ends: Vec<Vec2> = match (self.faces[i].corner, self.faces[i].inner) {
            (Some(corner), _) => vec![end(corner.into, true), end(corner.out, false)],
            (None, Some(inner)) => inner.lanes.iter().map(|&lane| end(lane, true)).collect(),
            (None, None) => unreachable!("a face of a split has a corner or an inner loop"),
        };
        let off = |uv: Vec2| moving.surface.eval(uv.x, uv.y).dist(position);
        ends.into_iter()
            .reduce(|best, uv| {
                match compare_exact(
                    off(uv),
                    off(best),
                    "distances of the ends of the lanes of a face from a point, the nearest of which is taken; a tie \
                     keeps the first",
                ) {
                    std::cmp::Ordering::Less => uv,
                    std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => best,
                }
            })
            .expect("a face of a split has the ends of a corner or of a loop")
    }

    /// The direction in which the ring of the face `i` ([`Layout::ring`]) runs beside `position`, in the order of the
    /// loop of the face: the unit tangent of the curve of its lane nearest to the point, at the place nearest to it,
    /// along the lane. None where it has no direction there.
    ///
    /// # Cost
    /// Per lane of the ring a projection onto its curve.
    fn ring_direction(&self, i: usize, position: Vec3) -> Option<Vec3> {
        let nearest = self
            .ring(i)
            .into_iter()
            .map(|lane| {
                let edge = lane.edge();
                let (t, off) = edge.curve().project(position, edge.t0(), edge.t1());
                (lane, t, off)
            })
            .reduce(|best, other| {
                match compare_exact(
                    other.2,
                    best.2,
                    "distances of the lanes of a ring from a point, the nearest of which is taken; a tie keeps the \
                     first",
                ) {
                    std::cmp::Ordering::Less => other,
                    std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => best,
                }
            })?;
        let (lane, t, _) = nearest;
        let tangent = lane.edge().curve().derivatives(t, 1).at(1).normalized()?;
        Some(match lane.direction() {
            Direction::Along => tangent,
            Direction::Against => -tangent,
        })
    }

    /// Where the new edges of the face `i` hang in its loops: after the lane of its corner into the node, or in the
    /// loop that replaces its inner loop.
    fn hang(&self, i: usize) -> Hang {
        match (self.faces[i].corner, self.faces[i].inner) {
            (Some(corner), _) => Hang::After(corner.into.id()),
            (None, Some(inner)) => Hang::Around(inner.id()),
            (None, None) => unreachable!("a face of a split has a corner or an inner loop"),
        }
    }
}

/// A step of a triangulation between the two cycles of an annulus: a triangle at a side of one cycle, by its number in
/// its cycle, and a face of the other cycle, by its number in its cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Step {
    /// A side of the first cycle and a face of the second.
    First(usize, usize),
    /// A side of the second cycle and a face of the first.
    Second(usize, usize),
}

/// The triangulations between the two cycles of an annulus, the first of `first.0` faces with `first.1` sides, the
/// second likewise; a cycle of one inner face has no side. Walking around the annulus, a new edge joins a face of each
/// cycle, and each triangle steps it on along one cycle over one side: from the faces (a, b) over the side a → a + 1 of
/// the first cycle to (a + 1, b), or over the side b − 1 → b of the second to (a, b − 1). The two cycles run around
/// their rings in opposite senses, each with the gap on the right of its faces' loops, so that walking around the
/// annulus steps forward along the first and backward along the second. A triangulation is one interleaving of all
/// sides of both from one first new edge; each is given once, as its steps sorted.
///
/// | The cycles | Triangulations |
/// |---|---|
/// | one with sides, the other an inner face | one: each side with the inner face |
/// | both with sides, m and n | the interleavings of m and n sides, from each first new edge |
/// | both inner faces | none: the band between two rings ([`super::gap`]) |
///
/// # Cost
/// For m and n sides, n · C(m + n, m) walks of m + n steps.
fn between(first: (usize, usize), second: (usize, usize)) -> Vec<Vec<Step>> {
    let ((na, ka), (nb, kb)) = (first, second);
    match (ka, kb) {
        (0, 0) => return Vec::new(),
        (0, _) => return vec![(0..kb).map(|side| Step::Second(side, 0)).collect()],
        (_, 0) => return vec![(0..ka).map(|side| Step::First(side, 0)).collect()],
        _ => {}
    }
    let mut found: BTreeSet<Vec<Step>> = BTreeSet::new();
    let steps = ka + kb;
    for start in 0..nb {
        // Each choice of the steps along the first cycle among all steps, as the bits of a number.
        for choice in 0..(1_u32 << steps) {
            if choice.count_ones() as usize != ka {
                continue;
            }
            let (mut a, mut b) = (0, start);
            let mut walk = Vec::with_capacity(steps);
            for k in 0..steps {
                if choice & (1 << k) != 0 {
                    walk.push(Step::First(a, b));
                    a = (a + 1) % na;
                } else {
                    let back = (b + nb - 1) % nb;
                    walk.push(Step::Second(back, a));
                    b = back;
                }
            }
            walk.sort();
            found.insert(walk);
        }
    }
    found.into_iter().collect()
}

/// What is known at a node before its points of three faces: the kind of each edge (`kinds`), the points of the sharp
/// edges beside their places (`places`), and the corners of the node ([`corners_at`]) with the points they end at
/// (`points`, in the order of `corners`).
pub(super) struct Known<'a, 'w> {
    pub(super) kinds: &'a BTreeMap<EdgeId, EdgeKind>,
    pub(super) places: &'a BTreeMap<EdgeId, Vec<Option<Beside>>>,
    pub(super) corners: &'a [Corner<'w>],
    pub(super) points: &'a [Option<CornerPoint>],
}

/// The points three faces around `vertex` meet in ([`Triples`]), from the old geometry alone, by how the faces lie
/// around it (`around`):
///
/// | Around | The triangles | Their points |
/// |---|---|---|
/// | a closed fan of four to [`SPLIT_FACES_MAX`] faces | every three faces of the fan | for three that follow each other the point the corner of the middle one ends at (`known.points`); for any other three, and where that corner has no point, the point at the distances of the three faces ([`MeetingPoint::at_distances`]), sought from the middle of the node ([`super::gap::Node::middle`]): the first step there is the point of the tangent planes of the three faces at their feet, which a vertex of a gap, where the faces beside it touch, does not give |
/// | an annulus of at most [`SPLIT_FACES_MAX`] faces | every side of a cycle with every face of the other | where the edge of the side meets the face ([`edge_meets`]) |
/// | anything else | none | |
///
/// A triangle without a point is left out.
///
/// # Cost
/// Per triangle one point problem and three feet.
pub(super) fn triples(
    vertex: &Node<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    around: &Around<'_>,
    known: &Known<'_, '_>,
) -> Triples {
    let mut found = Triples::new();
    let layout = match around {
        Around::Fan(fan, true) if (SPLIT_FAN_MIN..=SPLIT_FACES_MAX).contains(&fan.len()) => Layout::of_fan(fan),
        Around::Annulus(cycles) => Layout::of_annulus(cycles),
        Around::Fan(..) => return found,
    };
    if layout.faces.len() > SPLIT_FACES_MAX {
        return found;
    }
    let of = |i: usize| &moving[index[&layout.faces[i].face]];
    let near = |i: usize, position: Vec3| layout.near(i, of(i), position);
    let mut triangles = if layout.is_annulus() {
        layout.annulus_triangles()
    } else {
        Vec::new()
    };
    if !layout.is_annulus()
        || (layout.lens().is_some() && layout.faces.iter().all(|member| moving[index[&member.face]].identity))
    {
        let k = layout.sides.len();
        let all: Vec<[usize; 3]> = (0..k)
            .flat_map(|a| (a + 1..k).flat_map(move |b| (b + 1..k).map(move |c| [a, b, c])))
            .collect();
        triangles.extend(layout.fan_triangles(&all));
    }
    let corner_point = |i: usize| {
        let into = layout.faces[i].corner?.into.id();
        let at = known.corners.iter().position(|corner| corner.into.id() == into)?;
        known.points[at].as_ref()
    };
    // Where a point at distances is sought from: the middle of the node, where the first step of the search is the
    // point of the tangent planes of the three faces at their feet.
    let start = vertex.middle();
    for triangle in triangles {
        let met = match triangle.key {
            Triangle::AtSide(side, apex) => edge_meets(&layout, side, apex, gaps, index, moving, known, &near),
            Triangle::Of([a, b, c]) => {
                let k = layout.sides.len();
                // The middle of three faces that follow each other around the fan, if they do.
                let middle = [(a, b, c), (b, c, a), (c, a, b)]
                    .into_iter()
                    .find(|&(before, middle, after)| (before + 1) % k == middle && (middle + 1) % k == after)
                    .map(|(_, middle, _)| middle);
                // Where the corner of the middle one ends, with its parameters on the side before it and on its own,
                // and the feet it was found with.
                let of_corner = middle.and_then(|m| Some((m, corner_point(m)?))).map(|(m, point)| {
                    let before = (m + k - 1) % k;
                    let at = [(before, point.at[0]), ((m + 1) % k, point.at[1])]
                        .into_iter()
                        .filter_map(|(other, t)| Some(((m.min(other), m.max(other)), t?)))
                        .collect();
                    (point.position, at, point.feet.clone())
                });
                of_corner.or_else(|| {
                    let three = [a, b, c];
                    let sides = three.map(|i| of(i).side(near(i, start)));
                    // Two faces that are one face of the image meet the third along a curve: its point nearest the
                    // middle of the node, in the plane through the middle across the curve.
                    let one = [(0, 1, 2), (0, 2, 1), (1, 2, 0)]
                        .into_iter()
                        .find(|&(p, q, _)| of(three[p]).is_one_with(of(three[q])));
                    if let Some((p, _, r)) = one {
                        let normal = |i: usize| {
                            let uv = near(i, start);
                            of(i).surface.normal(uv.x, uv.y)
                        };
                        let along = normal(three[p]).cross(normal(three[r]));
                        let across = Surface::Plane(Plane::across(start, along, normal(three[p]))?);
                        let in_plane = AtDistance {
                            surface: &across,
                            distance: 0.0,
                            near: Vec2::ZERO,
                        };
                        let met = MeetingPoint::at_distances([sides[p], sides[r], in_plane], start).ok()?;
                        let feet = [(three[p], met.feet[0]), (three[r], met.feet[1])];
                        return Some((
                            met.position,
                            Vec::new(),
                            feet.map(|(i, uv)| (layout.faces[i].face, uv)).to_vec(),
                        ));
                    }
                    MeetingPoint::at_distances(sides, start).ok().map(|met| {
                        let feet = three
                            .into_iter()
                            .zip(met.feet)
                            .map(|(i, uv)| (layout.faces[i].face, uv));
                        (met.position, Vec::new(), feet.collect())
                    })
                })
            }
        };
        let Some((position, at, known_feet)) = met else {
            continue;
        };
        // The foot the point was found with, where it was found on that face; else its foot from the node.
        let feet: Option<Vec<(FaceId, Vec2)>> = triangle
            .faces
            .into_iter()
            .map(|i| {
                let face = layout.faces[i].face;
                if let Some(&foot) = known_feet.iter().find(|(of, _)| *of == face) {
                    return Some(foot);
                }
                let surface = &of(i).surface;
                let region = surface.domain(Box2::unbounded()).range;
                surface
                    .foot(position, near(i, position), region, PROJECTION_TARGET)
                    .ok()
                    .map(|uv| (face, uv))
            })
            .collect();
        if let Some(feet) = feet {
            found.insert(triangle.key, TriplePoint { position, feet, at });
        }
    }
    found
}

/// Where the edge of the side `side` of a cycle of the annulus `layout` meets the face `apex` of the other cycle: the
/// edge between the two faces of the side, grown on from the node along its curve until it meets the surface of the
/// third face (principle 1 of Delete and Patch), as a corner of a face ends where its image reaches the face beyond
/// its other edge ([`super::corner::corner_point`]):
///
/// | The edge | The point |
/// |---|---|
/// | keeps its image | where its image on the face before the side, from its end at the node, reaches the distance of the third face ([`LiftedCurve::reaching`]); its parameter there is that of the point on the side |
/// | sharp | the point at the distances of the three faces ([`MeetingPoint::at_distances`]), sought from the point of its new curve beside its end at the node (`known.places`) |
/// | a step | none |
///
/// The point with its parameters on the side and the feet it was found with; `near` gives (u, v) on the base surface
/// of a face near a point. None where it has none.
///
/// # Cost
/// One point problem.
#[expect(
    clippy::too_many_arguments,
    reason = "the layout, the side, the third face and what the skin knows of them"
)]
fn edge_meets(
    layout: &Layout<'_, '_>,
    side: usize,
    apex: usize,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    known: &Known<'_, '_>,
    near: &dyn Fn(usize, Vec3) -> Vec2,
) -> Option<Found> {
    let (before, after) = layout.sides[side];
    let lane = layout.faces[before].corner?.out;
    let of = |i: usize| &moving[index[&layout.faces[i].face]];
    let t = end_of(lane, false);
    let none = BTreeSet::new();
    let (image, at_end) = lane_end(lane, false, &none, gaps);
    let here = of(before).image_of(lane.pcurve().eval(t));
    match known.kinds[&image.edge()] {
        // A sliding contact needs a single shared end on the moving Face.
        EdgeKind::Slide(_) => None,
        EdgeKind::Image => {
            let image = of(before).lifted(lane.pcurve());
            let found = image.reaching(of(apex).side(near(apex, here)), t).ok()?;
            let foot = of(before).carry.point(lane.pcurve().eval(found.t));
            Some((
                found.position,
                vec![((before.min(after), before.max(after)), found.t)],
                vec![(layout.faces[before].face, foot), (layout.faces[apex].face, found.foot)],
            ))
        }
        EdgeKind::Bisector if known.places.get(&image.edge())?[at_end * EDGE_PLACES]?.open => {
            let other = lane_beyond(lane, index, gaps);
            let curve = Moving::bisector([of(before), of(after)], [lane.pcurve(), other.pcurve()]);
            let from = known.places.get(&image.edge())?[at_end * EDGE_PLACES]?;
            let found = curve.reaching(of(apex).side(near(apex, from.position)), t).ok()?;
            let feet = [(before, lane), (after, other)]
                .map(|(i, lane)| (layout.faces[i].face, of(i).carry.point(lane.pcurve().eval(found.t))));
            let feet = feet.into_iter().chain([(layout.faces[apex].face, found.foot)]);
            Some((found.position, Vec::new(), feet.collect()))
        }
        EdgeKind::Bisector | EdgeKind::Sharp => {
            let from = known.places.get(&image.edge())?[at_end * EDGE_PLACES]?;
            let sides = [before, after, apex].map(|i| of(i).side(near(i, from.position)));
            let met = MeetingPoint::at_distances(sides, from.position).ok()?;
            let feet = [before, after, apex]
                .into_iter()
                .zip(met.feet)
                .map(|(i, uv)| (layout.faces[i].face, uv));
            Some((met.position, Vec::new(), feet.collect()))
        }
        EdgeKind::Step => None,
    }
}

/// The places the faces around an annulus need their offsets over beyond their own boxes: each face of a cycle the
/// feet on its base surface of the places of the ring of the other cycle ([`Layout::ring`], [`EDGE_PLACES`] parts of
/// each lane with both ends, at their images under their own faces). The new edges between the faces of the two
/// cycles run between the rings, as the edge between the faces across a band runs between its rings, which hold the
/// points beside the other ring. Around a fan those of the faces joined to themselves across the gap ([`held_in_fan`]).
/// A place without a foot is not held.
///
/// # Cost
/// Per face and place of the lanes of the other ring one foot on its base surface; around a fan that of
/// [`held_in_fan`].
pub(super) fn held_across(
    node: &Node<'_>,
    gaps: &Gaps,
    around: &Around<'_>,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Vec<(FaceId, Vec2)> {
    let cycles = match around {
        Around::Annulus(cycles) => cycles,
        Around::Fan(corners, _) => return held_in_fan(node, gaps, corners, index, moving),
    };
    let layout = Layout::of_annulus(cycles);
    let of = |i: usize| &moving[index[&layout.faces[i].face]];
    // The places of the ring of each cycle, at their images.
    let places: Vec<Vec<Vec3>> = layout
        .cycles
        .iter()
        .map(|&(first, faces, _, _)| {
            (first..first + faces)
                .flat_map(|i| {
                    layout.ring(i).into_iter().flat_map(move |lane| {
                        let edge = lane.edge();
                        (0..=EDGE_PLACES).map(move |place| {
                            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place);
                            of(i).image_of(lane.pcurve().eval(t))
                        })
                    })
                })
                .collect()
        })
        .collect();
    let mut held = Vec::new();
    for (c, &(first, faces, _, _)) in layout.cycles.iter().enumerate() {
        for i in first..first + faces {
            let surface = &of(i).surface;
            let region = surface.domain(Box2::unbounded()).range;
            for &position in &places[1 - c] {
                if let Ok(uv) = surface.foot(position, layout.near(i, of(i), position), region, PROJECTION_TARGET) {
                    held.push((layout.faces[i].face, uv));
                }
            }
        }
    }
    held
}

/// The places the faces of the fan `corners` around the gap `node` need their offsets over beyond their own boxes: a
/// face with several corners there is joined to itself across the gap, and the new edges that run on into each other
/// run on it past the edges the gap draws to the node, which are none of its own. It holds the feet on its base surface
/// of the places of those edges ([`EDGE_PLACES`] parts of each, with both ends), each sought from the nearest end of
/// its lanes at the gap and taken in the turn of a periodic surface there. A place without a foot is not held. Every
/// other face has one of those edges or runs beside the gap, where the points of the node are held.
///
/// # Cost
/// Per face with several corners and place of the edges one foot on its base surface.
fn held_in_fan(
    node: &Node<'_>,
    gaps: &Gaps,
    corners: &[Corner<'_>],
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
) -> Vec<(FaceId, Vec2)> {
    if !node.is_drawn() {
        return Vec::new();
    }
    let mut ends: BTreeMap<FaceId, Vec<Vec2>> = BTreeMap::new();
    for corner in corners {
        let at = [corner.place(), place_of(corner.out, false)];
        ends.entry(corner.face).or_default().extend(at);
    }
    let twice: BTreeSet<FaceId> = ends
        .keys()
        .copied()
        .filter(|&face| corners.iter().filter(|c| c.face == face).count() > 1)
        .collect();
    if twice.is_empty() {
        return Vec::new();
    }
    let drawn: BTreeMap<EdgeId, EdgeRef<'_>> = node
        .vertices()
        .iter()
        .flat_map(|vertex| vertex.edges())
        .filter(|edge| gaps.holds_edge(edge.id()) && edge.vertices().all(|end| node.holds(end.id())))
        .map(|edge| (edge.id(), edge))
        .collect();
    let mut held = Vec::new();
    for face in twice {
        let of = &moving[index[&face]];
        let region = of.surface.domain(Box2::unbounded()).range;
        let ends: Vec<(Vec2, Vec3)> = ends[&face]
            .iter()
            .map(|&uv| of.carry.point(uv))
            .map(|uv| (uv, of.surface.eval(uv.x, uv.y)))
            .collect();
        for edge in drawn.values() {
            for place in 0..=EDGE_PLACES {
                let point = edge.curve().eval(part_bound(edge.t0(), edge.t1(), EDGE_PLACES, place));
                let nearest = ends.iter().min_by(|(_, a), (_, b)| {
                    compare_exact(
                        a.dist(point),
                        b.dist(point),
                        "distances of the ends of the lanes of a face at a gap from a place of it, the nearest of which \
                         a foot is sought from; a tie keeps the first",
                    )
                });
                let Some(&(near, _)) = nearest else { continue };
                if let Ok(foot) = of.surface.foot(point, near, region, PROJECTION_TARGET) {
                    held.push((face, of.surface.unrolled(foot, near)));
                }
            }
        }
    }
    held
}

/// Gives the points `triples` of the closed fan at `vertex` (`around`) their parameters on the sides of the fan that
/// keep an image (`kinds`): a point of three faces of which two are neighbours in the fan lies on the new edge between
/// them, and on an image its parameter is that of its foot on the image ([`LiftedCurve::foot_of`], sought from the end
/// of the edge at the vertex). A point farther from the image than the tolerance of the vertex lies on another
/// crossing of the three faces and gets none. Points that have the parameter from their corner keep it, and so do the
/// points of an annulus, each found on the edge of its side ([`edge_meets`]).
///
/// # Preconditions
/// `triples` are points of the faces `around` the vertex ([`triples`]), those that are kept.
///
/// # Cost
/// Per point and side of the fan between two of its faces that keeps an image, one foot on the image: Newton with a
/// point of the image per step.
pub(super) fn placed_on_images(
    triples: &mut Triples,
    vertex: &Node<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    kinds: &BTreeMap<EdgeId, EdgeKind>,
    around: &Around<'_>,
) {
    let Around::Fan(fan, true) = around else {
        return;
    };
    let k = fan.len();
    let of = |i: usize| &moving[index[&fan[i].face]];
    for (key, triple) in triples.iter_mut() {
        let &Triangle::Of([a, b, c]) = key else { continue };
        for (i, j) in [(a, b), (b, c), (c, a)] {
            let first = if (i + 1) % k == j {
                i
            } else if (j + 1) % k == i {
                j
            } else {
                continue;
            };
            let next = (first + 1) % k;
            let pair = (first.min(next), first.max(next));
            let lane = fan[first].out;
            if kinds[&gaps.kept_of(lane.edge().id())] != EdgeKind::Image
                || triple.at.iter().any(|(side, _)| *side == pair)
            {
                continue;
            }
            let image = of(first).lifted(lane.pcurve());
            if let Ok((t, foot)) = image.foot_of(triple.position, end_of(lane, false))
                && foot.coincides(triple.position, vertex.tolerance())
            {
                triple.at.push((pair, t));
            }
        }
    }
}

/// The new points of `vertex` where its corners end at different points ([`VertexPlan`]), by the rule of the module,
/// with the points its corners end at and those three of its faces meet in (`at`), the faces of the skin `faces`
/// (`index` by their IDs) and their new edges `edges`.
///
/// # Preconditions
/// No edge at the vertex is a step.
///
/// # Errors
/// [`SkinError::VertexSplits`] where the rule gives no split or several, and for an open fan.
///
/// # Cost
/// For a closed fan of k faces, per triangulation of a polygon of k corners k − 3 branches of intersections and a
/// closest approach per pair of pieces of the path of a face; for an annulus likewise per triangulation between its
/// cycles.
pub(super) fn split_vertex_plan(
    vertex: &Node<'_>,
    gaps: &Gaps,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
) -> Result<VertexPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex.id());
    let none = BTreeSet::new();
    let around = at.around.as_ref().ok_or(splits)?;
    let layout = match around {
        Around::Fan(_, false) => return Err(splits),
        Around::Fan(corners, true) => Layout::of_fan(corners),
        Around::Annulus(cycles) => Layout::of_annulus(cycles),
    };
    let closure = Closure {
        tolerance: vertex.tolerance(),
        plans: layout
            .faces
            .iter()
            .map(|member| &faces[index[&member.face]].1)
            .collect(),
        sides: layout
            .sides
            .iter()
            .map(|&(before, after)| {
                let (out, into) = (layout.faces[before].corner?.out, layout.faces[after].corner?.into);
                let key = lane_end(out, false, &none, gaps);
                side(key, edges, out, into, vertex, gaps)
            })
            .collect::<Option<_>>()
            .ok_or(splits)?,
        layout: &layout,
        triples: &at.triples,
        ones: &at.ones,
    };
    let alternatives = match around {
        Around::Fan(corners, _) if (SPLIT_FAN_MIN..=SPLIT_FACES_MAX).contains(&corners.len()) => {
            triangulations(0, corners.len() - 1)
                .iter()
                .map(|triples| layout.fan_triangles(triples))
                .collect()
        }
        Around::Annulus(_) if layout.faces.len() <= SPLIT_FACES_MAX => layout.interleavings(),
        _ => Vec::new(),
    };
    if let Some(plan) = closure.split(&alternatives) {
        return Ok(plan);
    }
    // An inner Loop can split the Edge between two opposite Faces without
    // reaching either of the other corners on the outside of the gap.
    if let Around::Annulus([Cycle::Corners(fan), Cycle::Inner(_)]) = around
        && let Some(inner) = layout.lens()
        && layout.faces.len() <= SPLIT_FACES_MAX
        && closure.plans.iter().all(|plan| plan.identity)
    {
        let outer = Layout::of_fan(fan);
        let choices: Vec<_> = triangulations(0, fan.len() - 1)
            .iter()
            .map(|t| outer.fan_triangles(t))
            .collect();
        let outside = Closure {
            layout: &outer,
            ..closure
        };
        let base = outside.split(&choices).ok_or(splits)?;
        let complete = Closure {
            layout: &layout,
            ..outside
        };
        return complete.cut_lens(base, inner).ok_or(splits);
    }
    Err(splits)
}

/// The curve of `edge` on the offset of the face of its lane `lane`.
fn lane_curve<'e>(edge: &'e EdgePlan, lane: LaneRef<'_>) -> Option<&'e PCurve> {
    edge.lanes
        .iter()
        .find(|(id, _)| *id == lane.id())
        .map(|(_, pcurve)| pcurve)
}

/// A side of a split: the new edge between a face and the next one of its cycle.
struct Side<'e> {
    /// The end of the edge at the vertex.
    key: (Image, usize),
    edge: &'e EdgePlan,
    /// The node of the other end of the edge; none for an edge that ends at the vertex with both ends.
    far: Option<VertexId>,
}

impl Side<'_> {
    /// The part of the curve of the edge from the place of its other end to the parameter `to`, its end at the vertex;
    /// from its middle for an edge that ends at the vertex with both ends, of which each end has its half. The range
    /// ascends, whichever of the two parameters is the larger; where they are one parameter within the resolution,
    /// the part has no length and is the point there.
    fn part(&self, to: f64) -> (f64, f64) {
        let from = match self.far {
            Some(_) => self.edge.at[1 - self.key.1],
            None => (self.edge.at[0] + self.edge.at[1]) / 2.0,
        };
        (
            smaller_exact(
                from,
                to,
                "the two ends of a range of one curve, the lower one as numbers",
            ),
            larger_exact(
                from,
                to,
                "the two ends of a range of one curve, the upper one as numbers",
            ),
        )
    }
}

/// The side of the edge end `key` at `vertex` between the lane `out` of a face and the lane `into` of the next: none
/// where the new edge has no curve on the offset of one of them.
fn side<'e>(
    key: (Image, usize),
    edges: &BTreeMap<Image, &'e EdgePlan>,
    out: LaneRef<'_>,
    into: LaneRef<'_>,
    vertex: &Node<'_>,
    gaps: &Gaps,
) -> Option<Side<'e>> {
    let edge = edges[&key.0];
    lane_curve(edge, out)?;
    lane_curve(edge, into)?;
    let old = out.edge().world().edge(key.0.edge());
    let far = [old.start(), old.end()][1 - key.1]
        .map(|other| gaps.node_of(other.id()))
        .filter(|&other| !vertex.holds(other));
    Some(Side { key, edge, far })
}

/// A new edge between two faces of a split that were no neighbours.
struct Diagonal {
    curve: Curve,
    /// Its curves on the offsets of the face named first and of the other.
    on: [PCurve; 2],
    range: (f64, f64),
    tol: f64,
}

/// A piece of the path of a face around a split vertex ([`Closure::path`]): a side or a new edge of it.
struct Piece<'e> {
    curve: &'e Curve,
    /// The part of the curve the piece runs over, ascending.
    range: (f64, f64),
    tol: f64,
    /// Whether the path runs along the curve towards larger parameters.
    ascends: bool,
}

impl Piece<'_> {
    /// The direction in which the path enters the piece or, with `leaves`, leaves it, of the length of the tangent of
    /// its curve there.
    fn direction(&self, leaves: bool) -> Vec3 {
        let t = if self.ascends == leaves {
            self.range.1
        } else {
            self.range.0
        };
        let tangent = self.curve.derivative(t);
        if self.ascends { tangent } else { -tangent }
    }

    /// By how much the path turns from this piece into `next`, which follows it: the angle between its directions, in
    /// [0, π].
    fn turn_into(&self, next: &Piece<'_>) -> f64 {
        self.direction(true).angle(next.direction(false))
    }
}

/// What a point of a triangle lies on: a side, by its number, or a new edge, by its two faces, the lower first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Along {
    Side(usize),
    New((usize, usize)),
}

/// A triangle of a triangulation: its key among the points of three faces, its three faces by their numbers, and the
/// sides it holds, each between two of them.
struct Tri {
    key: Triangle,
    faces: [usize; 3],
    sides: Vec<usize>,
}

impl Tri {
    /// The three pairs of faces of the triangle, each the lower first, with what it lies on: one of the sides of the
    /// triangle between the two (`sides` of the layout), or a new edge.
    fn pairs(&self, sides: &[(usize, usize)]) -> [((usize, usize), Along); 3] {
        let mut faces = self.faces;
        faces.sort_unstable();
        pairs(&faces).map(|pair| {
            let side = self.sides.iter().copied().find(|&s| {
                let (a, b) = sides[s];
                (a.min(b), a.max(b)) == pair
            });
            (pair, side.map_or(Along::New(pair), Along::Side))
        })
    }

    /// The two of [`Tri::pairs`] that hold the face `i`.
    fn of_face(&self, sides: &[(usize, usize)], i: usize) -> Vec<Along> {
        self.pairs(sides)
            .into_iter()
            .filter(|((a, b), _)| *a == i || *b == i)
            .map(|(_, along)| along)
            .collect()
    }

    /// Whether the triangle holds the new edge `pair`.
    fn holds_new(&self, sides: &[(usize, usize)], pair: (usize, usize)) -> bool {
        self.pairs(sides).iter().any(|&(_, along)| along == Along::New(pair))
    }
}

/// The place of a triple of faces: where its point lies and its parameters on the sides and on the new edges that
/// meet there.
struct Triple {
    point: Vec3,
    tol: f64,
    /// Per side or new edge the parameter of the point.
    at: BTreeMap<Along, f64>,
}

/// A closed fan or an annulus as it is split: its faces numbered by its layout.
struct Closure<'a> {
    /// The tolerance of the vertex.
    tolerance: f64,
    layout: &'a Layout<'a, 'a>,
    /// The offset of each face.
    plans: Vec<&'a FacePlan>,
    /// Per side of the layout, its edge.
    sides: Vec<Side<'a>>,
    /// The points its triples of faces meet in.
    triples: &'a Triples,
    /// The pairs of its faces that are one face of the image, the lower ID first.
    ones: &'a BTreeSet<(FaceId, FaceId)>,
}

impl Closure<'_> {
    /// Restore a two-sided Face where it cuts a single new Edge of the closed fan.
    /// The Curve must leave and reenter the material transversely at two distinct
    /// interior Points. Its outer intervals stay on both supports. Each support
    /// acquires a new interval along the inner Face between the same two Points.
    ///
    /// # Preconditions
    /// The fan is closed without the inner Face, all images are identities and
    /// `inner` is the index of the two-sided Face in this layout.
    ///
    /// # Returns
    /// None for other incidence, an unresolved intersection or a missing contact.
    ///
    /// # Cost
    /// One Curve against a Surface and two Surface intersections, then four projections.
    fn cut_lens(&self, mut plan: VertexPlan, inner: usize) -> Option<VertexPlan> {
        let p = self.plans[inner];
        let [across] = &plan.corners[..] else { return None };
        let [(fa, _, pa), (fb, _, pb)] = &across.faces[..] else {
            return None;
        };
        let index = |id| self.layout.faces.iter().position(|m| m.face == id);
        let pair = [index(*fa)?, index(*fb)?];
        let carriers = [
            Carrier {
                surface: &self.plans[pair[0]].surface,
                pcurve: pa.clone(),
            },
            Carrier {
                surface: &self.plans[pair[1]].surface,
                pcurve: pb.clone(),
            },
        ];
        let tol = across.tol + p.deviation;
        let x = across
            .curve
            .intersect_surface_knowing(&p.surface, across.range, p.region, tol, &carriers, &|| None)
            .ok()?;
        let [left, right] = &x.points[..] else {
            return None;
        };
        if !x.sections.is_empty()
            || compare_parameters(left.zone.lo(), across.range.0) != Comparison::Greater
            || compare_parameters(right.zone.hi(), across.range.1) != Comparison::Less
            || compare_parameters(left.zone.hi(), right.zone.lo()) != Comparison::Less
        {
            return None;
        }
        let length = left.position.dist(right.position);
        let mut points = Vec::with_capacity(2);
        let base = plan.points.len();
        for (hit, side) in [(left, Comparison::Greater), (right, Comparison::Less)] {
            let along = across.curve.derivatives(hit.t, 1).at(1).normalized()?;
            if hit.contact != Contact::Transversal || along.side_within(p.normal(hit.uv), length, tol) != side {
                return None;
            }
            let feet = vec![
                (*fa, pa.eval(hit.t) - self.plans[pair[0]].shift),
                (*fb, pb.eval(hit.t) - self.plans[pair[1]].shift),
                (self.face(inner), hit.uv - p.shift),
            ];
            points.push(TriplePoint {
                position: hit.position,
                feet,
                at: Vec::new(),
            });
            plan.points.push((hit.position, tol));
        }
        let ends = [&points[0], &points[1]];
        let mut first = plan.corners.pop()?;
        let second = CornerPlan {
            ends: [base + 1, first.ends[1]],
            curve: first.curve.clone(),
            range: (right.t, first.range.1),
            faces: first.faces.clone(),
            steps: Vec::new(),
            tol: first.tol,
        };
        first.ends[1] = base;
        first.range.1 = left.t;
        plan.corners.extend([first, second]);
        for i in pair {
            let d = self.diagonal((i, inner), ends, None)?;
            let [(a, d0), (b, d1)] = ends.map(|pt| d.curve.project(pt.position, d.range.0, d.range.1));
            let (ends, range) = match compare_parameters(a, b) {
                Comparison::Less => ([base, base + 1], (a, b)),
                Comparison::Greater => ([base + 1, base], (b, a)),
                Comparison::Within => return None,
            };
            for (k, gap) in [d0, d1].into_iter().enumerate() {
                if classify(gap, d.tol + tol) != Comparison::Within {
                    return None;
                }
                plan.points[base + k].1 = larger_tolerance(plan.points[base + k].1, gap);
            }
            plan.corners.push(CornerPlan {
                ends,
                range,
                curve: d.curve,
                tol: d.tol,
                faces: [i, inner]
                    .into_iter()
                    .zip(d.on)
                    .map(|(f, pc)| (self.face(f), self.layout.hang(f), pc))
                    .collect(),
                steps: Vec::new(),
            });
        }
        Some(plan)
    }

    /// The split of the vertex ([`split_vertex_plan`]): the one triangulation of `triangulations` that turns no face
    /// over and joins every two faces that are one face of the image. Of several of that kind the one in which the
    /// paths of the faces turn least, where each other one turns by [`FOLDED_TURN`] more: there a new edge runs back
    /// beside a side of a face, which leaves a sliver of that face between the two, as at the end of a crease between
    /// two nearly tangent faces that its offset moves along the edge it ends on. None where there is none, or several
    /// that turn alike.
    fn split(&self, triangulations: &[Vec<Tri>]) -> Option<VertexPlan> {
        let k = self.layout.faces.len();
        let mut found: Vec<Split> = Vec::new();
        for triangles in triangulations {
            let joined = |i: usize, j: usize| triangles.iter().any(|t| t.faces.contains(&i) && t.faces.contains(&j));
            if (0..k).any(|i| (i + 1..k).any(|j| self.is_one(i, j) && !joined(i, j))) {
                continue;
            }
            let Some(split) = self.by(triangles) else {
                continue;
            };
            // Triangulations that differ in edges of no length are one split.
            if found.iter().all(|other| other.joined != split.joined) {
                found.push(split);
            }
        }
        let folds_beside = |other: &Split, split: &Split| match classify(
            other.turning - split.turning - FOLDED_TURN,
            ANGULAR_RESOLUTION,
        ) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        let least = (0..found.len()).find(|&n| {
            let mut others = (0..found.len()).filter(|&m| m != n);
            others.all(|m| folds_beside(&found[m], &found[n]))
        })?;
        Some(found.swap_remove(least).plan)
    }

    /// The face `i`.
    fn face(&self, i: usize) -> FaceId {
        self.layout.faces[i].face
    }

    /// The loop of the face `i` at the node: that of its corner, or its inner loop.
    fn loop_of(&self, i: usize) -> Option<LoopId> {
        let member = &self.layout.faces[i];
        member
            .corner
            .map(|corner| corner.into.r#loop().id())
            .or_else(|| member.inner.map(Inner::id))
    }

    /// Whether the faces `i` and `j` of the split are one face of the image: one face that lies around the node twice,
    /// or two faces that are one ([`Closure::ones`]).
    fn is_one(&self, i: usize, j: usize) -> bool {
        let (a, b) = (self.face(i), self.face(j));
        a == b || self.ones.contains(&(a.min(b), a.max(b)))
    }

    /// The unit normal of the offset of the face `i` on the side its image faces, at (u, v).
    fn normal(&self, i: usize, uv: Vec2) -> Vec3 {
        self.plans[i].normal(uv)
    }

    /// Whether the region of the offset of the face `i` holds (u, v), up to whole periods
    /// ([`SurfaceEval::region_holds`]).
    fn holds(&self, i: usize, uv: Vec2) -> bool {
        let FacePlan { surface, region, .. } = self.plans[i];
        surface.region_holds(*region, uv)
    }

    /// (u, v) of the point `triple` on the offset of the face `i` of it.
    fn uv_on(&self, i: usize, triple: &TriplePoint) -> Option<Vec2> {
        let face = self.face(i);
        triple
            .feet
            .iter()
            .find(|(id, _)| *id == face)
            .map(|&(_, uv)| uv + self.plans[i].shift)
    }

    /// The split by the triangles `triangles`, with the pairs of its new neighbours whose edge has a length. None
    /// where a triangle has no point, two new neighbours no edge between their points, a side or a new edge does not
    /// run through a point of it, or a face is turned over.
    fn by(&self, triangles: &[Tri]) -> Option<Split> {
        let sides = &self.layout.sides;
        let points: Vec<&TriplePoint> = triangles
            .iter()
            .map(|triangle| self.triples.get(&triangle.key))
            .collect::<Option<_>>()?;
        // The new edges: between the points of the two triangles at each pair of new neighbours. Where the two points
        // are one within their tolerances, the new neighbours meet in that point only, and no edge lies between them.
        let mut diagonals: BTreeMap<(usize, usize), Diagonal> = BTreeMap::new();
        let mut in_a_point: BTreeSet<(usize, usize)> = BTreeSet::new();
        for (n, triangle) in triangles.iter().enumerate() {
            for (pair, along) in triangle.pairs(sides) {
                if along != Along::New(pair) || diagonals.contains_key(&pair) || in_a_point.contains(&pair) {
                    continue;
                }
                let other = (0..triangles.len()).find(|&m| m != n && triangles[m].holds_new(sides, pair))?;
                let ends = [points[n], points[other]];
                // Around an annulus the new edge runs along the ring of a face of it with a corner, from the point
                // its walk crosses the edge from.
                let along = match self.layout.is_annulus() {
                    true => {
                        let face = [pair.0, pair.1]
                            .into_iter()
                            .find(|&f| self.layout.faces[f].corner.is_some())?;
                        let steps = self.walk(face, triangles)?;
                        let (from, _) = steps.into_iter().find(|&(_, along)| along == Along::New(pair))?;
                        let first = if from == n { ends } else { [ends[1], ends[0]] };
                        Some((face, first))
                    }
                    false => None,
                };
                if ends[0]
                    .position
                    .coincides(ends[1].position, self.tolerance + self.tolerance)
                {
                    in_a_point.insert(pair);
                    continue;
                }
                diagonals.insert(pair, self.diagonal(pair, ends, along)?);
            }
        }
        // The parameters of every point on the sides and the new edges that meet in it.
        let mut triples = Vec::with_capacity(triangles.len());
        for (triangle, found) in triangles.iter().zip(&points) {
            let mut triple = Triple {
                point: found.position,
                tol: self.tolerance,
                at: BTreeMap::new(),
            };
            for (pair, along) in triangle.pairs(sides) {
                let (t, off, tol) = match along {
                    Along::Side(s) => {
                        let edge = self.sides[s].edge;
                        let known = found.at.iter().find(|(side, _)| *side == pair).map(|&(_, t)| t);
                        let (t, off) = at_point(edge, self.sides[s].key.1, triple.point, known)?;
                        (t, off, edge.tol)
                    }
                    Along::New(pair) if in_a_point.contains(&pair) => continue,
                    Along::New(pair) => {
                        let diagonal = &diagonals[&pair];
                        let t = diagonal
                            .curve
                            .project(triple.point, diagonal.range.0, diagonal.range.1)
                            .0;
                        (t, diagonal.curve.eval(t).dist(triple.point), diagonal.tol)
                    }
                };
                match classify(off, self.reach_across(pair, found, tol + triple.tol)?) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => return None,
                }
                triple.tol = larger_tolerance(triple.tol, off);
                triple.at.insert(along, t);
            }
            triples.push(triple);
        }
        self.assembled(triangles, triples, diagonals)
    }

    /// How far the point `at` of three faces may lie from the edge between the two faces `pair` of them, where the point
    /// and the edge are known to `tol` on the offsets of the two: as far as the offsets stay within `tol` of each other
    /// across the edge ([`first_order_reach`]), at most the largest local tolerance. Where they cross at a right angle
    /// that is `tol`; where they are nearly tangent, the point and the edge both lie on the two offsets and still apart
    /// from each other across the edge. None where the point has no foot on one of the two.
    ///
    /// # Cost
    /// Two normals.
    fn reach_across(&self, (i, j): (usize, usize), at: &TriplePoint, tol: f64) -> Option<f64> {
        let [a, b] = [(i, self.uv_on(i, at)?), (j, self.uv_on(j, at)?)].map(|(k, uv)| self.normal(k, uv));
        Some(smaller_exact(
            first_order_reach(a.cross(b).length(), tol),
            larger_tolerance(tol, MAX_LOCAL_TOL),
            "a reach and the bound it is held to, of which the smaller one applies",
        ))
    }

    /// The new edge between the faces `pair` through the points `ends` of the two triangles at its ends: the branch of
    /// the intersection of their offsets, followed from the one where they cut more steeply and straight through the
    /// one where they are tangent. The offsets are tangent at an end where their normals there are parallel within
    /// the tolerance of the edge over its length, the distance between its ends: over that extent a smaller angle
    /// moves no point of it by more than its tolerance. Where they are tangent at both ends no branch tells the edge:
    /// the two lie on each other between its points, beside a touch, and it runs straight from the one to the other
    /// ([`Closure::straight`]). Between two faces that are one face of the image
    /// ([`Closure::is_one`]), the curve on their offset straight in its parameter plane from the one point to the
    /// other, taken in the turn of a periodic surface nearest the first (the short way between them, where the two were
    /// found from either side of the gap): the two faces become one along it, and it goes; of one face that lies around
    /// the node twice, in one loop,
    /// it is a slit of that face, which splits that loop in two. None where a point lies beyond the region of an
    /// offset, or the offsets do not meet so; and for one face that lies around the node in two
    /// of its loops, which the face joined to itself would make one loop, and the build does not join. Around an
    /// annulus (`along`: a face of the pair with a corner, and the two points in the order of its walk) a closed branch
    /// has two arcs between the points, and the new edge is the one along the ring of that face ([`Closure::arc`]).
    fn diagonal(
        &self,
        pair: (usize, usize),
        ends: [&TriplePoint; 2],
        along: Option<(usize, [&TriplePoint; 2])>,
    ) -> Option<Diagonal> {
        let (i, j) = pair;
        if self.face(i) == self.face(j) && self.loop_of(i) != self.loop_of(j) {
            return None;
        }
        let (a, b) = (self.plans[i], self.plans[j]);
        if self.is_one(i, j) {
            let [first, second] = self.straight(pair, ends)?;
            return Some(Diagonal {
                curve: Curve::Surface(Arc::new(SurfaceCurve::new(a.surface.clone(), first.clone()))),
                on: [first, second],
                range: STRAIGHT_RANGE,
                tol: floored_tolerance(self.tolerance),
            });
        }
        let tol = floored_tolerance(larger_tolerance(
            self.tolerance,
            larger_tolerance(a.deviation, b.deviation),
        ));
        let length = ends[0].position.dist(ends[1].position);
        let mut start: Option<(BranchGuess, f64)> = None;
        let mut through = Vec::new();
        // Whether the offsets are tangent at both ends and face one side there.
        let mut touches = true;
        for end in ends {
            let (uv_a, uv_b) = (self.uv_on(i, end)?, self.uv_on(j, end)?);
            if !self.holds(i, uv_a) || !self.holds(j, uv_b) {
                return None;
            }
            let (na, nb) = (self.normal(i, uv_a), self.normal(j, uv_b));
            if na.is_parallel_within(nb, length, tol) {
                through.push(end.position);
                touches &= na.is_same_direction_within(nb, length, tol);
                continue;
            }
            touches = false;
            let across = na.cross(nb);
            let Some(along) = across.normalized() else {
                continue;
            };
            let guess = BranchGuess {
                point: end.position,
                along,
                uv_a,
                uv_b,
            };
            let steeper = start.is_none_or(|(_, most)| {
                compare_exact(
                    across.length(),
                    most,
                    "sines between normals at the two ends of an edge, the larger of which is taken",
                )
                .is_gt()
            });
            if steeper {
                start = Some((guess, across.length()));
            }
        }
        if touches {
            let [first, beside] = self.straight(pair, ends)?;
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(a.surface.clone(), first.clone())));
            let (second, off) = held_on(&curve, STRAIGHT_RANGE, false, b, beside)?;
            return match classify(off, tol) {
                Comparison::Less | Comparison::Within => Some(Diagonal {
                    curve,
                    on: [first, second],
                    range: STRAIGHT_RANGE,
                    tol: floored_tolerance(larger_tolerance(off, larger_tolerance(a.deviation, b.deviation))),
                }),
                Comparison::Greater => None,
            };
        }
        let (guess, _) = start?;
        // A new edge of an annulus runs along the rings, far from its points: as for a face of two edges.
        let mut region = match along {
            Some(_) => drawn_region(a, b)?,
            None => search_region(a, b)?,
        };
        // A lens restored between crossings can bow past its previous rim.
        // On unchanged supports allow a chord length of room about the two ends.
        if along.is_none() && self.layout.faces[j].inner.is_some() {
            region.uv_a = a.surface.grown_range(a.region, length);
            region.uv_b = b.surface.grown_range(b.region, length);
            region.space = region.space.expanded(length);
        }
        let found = a
            .surface
            .branch_near(&b.surface, &region, &guess, &through, tol)
            .ok()??;
        let branch = found.branch;
        let mut range = (branch.t0, branch.t1);
        if let (Some((face, ordered)), BranchEnds::Closed) = (along, branch.ends) {
            range = self.arc(face, &branch.curve, range, ordered, tol)?;
        }
        Some(Diagonal {
            on: [
                a.surface.unrolled_pcurve(&branch.pcurve_a, found.at, guess.uv_a),
                b.surface.unrolled_pcurve(&branch.pcurve_b, found.at, guess.uv_b),
            ],
            range,
            tol: floored_tolerance(larger_tolerance(tol, branch.tolerance())),
            curve: branch.curve,
        })
    }

    /// The straight lines in the parameter planes of the offsets of the two faces `pair` from the foot of the point
    /// `ends[0]` to that of `ends[1]`, over [`STRAIGHT_RANGE`]. The second foot is taken in the turn of a periodic
    /// surface nearest the first: the line runs the short way between them, through the gap, where one face lies around
    /// it twice and its two points were found from either side. None where a foot lies beyond the region of its offset
    /// or both are one.
    ///
    /// # Cost
    /// O(1).
    fn straight(&self, (i, j): (usize, usize), ends: [&TriplePoint; 2]) -> Option<[PCurve; 2]> {
        let on = |k: usize| {
            let from = self.uv_on(k, ends[0])?;
            let to = self.plans[k].surface.unrolled(self.uv_on(k, ends[1])?, from);
            if !self.holds(k, from) || !self.holds(k, to) {
                return None;
            }
            let along = to - from;
            along.normalized()?;
            Some(PCurve::Line2(Line2::new(from, along)))
        };
        Some([on(i)?, on(j)?])
    }

    /// The arc of the closed branch `curve`, over `range` one turn of it, from the point `ends[0]` to the point
    /// `ends[1]` that a new edge of the face `i` of an annulus runs along, in the order of the loop of the face: its
    /// new edges run beside its ring, so the arc leaves the first point in the direction in which the ring of the face
    /// runs beside it ([`Layout::ring_direction`]). The range from the parameter of the one point to that of the other
    /// in that direction, ascending, the far end a turn on where it lies before the near one. None where the ring runs
    /// across the branch there within `tol` over the distance between the points, or the two points have one parameter.
    ///
    /// # Cost
    /// Two projections onto the curve, and a projection per lane of the ring of the face.
    fn arc(&self, i: usize, curve: &Curve, range: (f64, f64), ends: [&TriplePoint; 2], tol: f64) -> Option<(f64, f64)> {
        let period = range.1 - range.0;
        let [from, to] = ends.map(|end| curve.project(end.position, range.0, range.1).0);
        let leaving = curve.derivatives(from, 1).at(1).normalized()?;
        let along = self.layout.ring_direction(i, ends[0].position)?;
        let size = ends[0].position.dist(ends[1].position);
        // The range from `lo` up to `hi`, a turn on where `hi` lies before it.
        let up = |lo: f64, hi: f64| match compare_parameters(hi, lo) {
            Comparison::Greater => Some((lo, hi)),
            Comparison::Less => Some((lo, hi + period)),
            Comparison::Within => None,
        };
        match leaving.side_within(along, size, tol) {
            Comparison::Greater => up(from, to),
            Comparison::Less => up(to, from),
            Comparison::Within => None,
        }
    }

    /// The split with the points `triples` of `triangles` and the new edges `diagonals`; none where a face is turned
    /// over.
    fn assembled(
        &self,
        triangles: &[Tri],
        triples: Vec<Triple>,
        diagonals: BTreeMap<(usize, usize), Diagonal>,
    ) -> Option<Split> {
        let sides = &self.layout.sides;
        let mut points = Vec::new();
        let place_of: Vec<usize> = triples.iter().map(|t| place(&mut points, t.point, t.tol)).collect();
        // Where every side ends, and the new edges of a length.
        let mut ends = Vec::with_capacity(self.sides.len());
        let mut on = BTreeMap::new();
        for (s, side) in self.sides.iter().enumerate() {
            let n = triangles.iter().position(|triangle| triangle.sides.contains(&s))?;
            let t = triples[n].at[&Along::Side(s)];
            ends.push(t);
            on.insert(side.key, (place_of[n], t));
        }
        let mut kept: Kept = BTreeMap::new();
        for &pair in diagonals.keys() {
            let met: Vec<(usize, f64)> = (0..triangles.len())
                .filter(|&n| triangles[n].holds_new(sides, pair))
                .map(|n| (place_of[n], triples[n].at[&Along::New(pair)]))
                .collect();
            let [first, second] = met[..] else {
                return None;
            };
            if first.0 == second.0 {
                continue;
            }
            let (lo, hi) = match compare_parameters(first.1, second.1) {
                Comparison::Less => (first, second),
                Comparison::Greater => (second, first),
                Comparison::Within => return None,
            };
            kept.insert(pair, ([lo.0, hi.0], (lo.1, hi.1)));
        }
        let mut turning = 0.0;
        for i in 0..self.layout.faces.len() {
            let path = self.path(i, triangles, &ends, &place_of, &kept, &diagonals)?;
            if self.turned_over(i, &path) {
                return None;
            }
            turning += path.windows(2).map(|pair| pair[0].turn_into(&pair[1])).sum::<f64>();
        }
        let joined = kept.keys().copied().collect();
        let corners = kept
            .into_iter()
            .map(|((i, j), (ends, range))| {
                let Diagonal { curve, on, tol, .. } = &diagonals[&(i, j)];
                let on_face = |k: usize, pcurve: &PCurve| (self.face(k), self.layout.hang(k), pcurve.clone());
                CornerPlan {
                    ends,
                    curve: curve.clone(),
                    range,
                    faces: vec![on_face(i, &on[0]), on_face(j, &on[1])],
                    steps: Vec::new(),
                    tol: *tol,
                }
            })
            .collect();
        let plan = VertexPlan {
            points,
            on,
            corners,
            mitres: Vec::new(),
            free_end: None,
        };
        Some(Split { joined, plan, turning })
    }

    /// The walk of the face `i` around the vertex through `triangles`: from the triangle at its side that arrives,
    /// entered by that side, from triangle to triangle over its new edges, to the one it leaves by its side that
    /// leaves; for an inner face from a triangle that holds it around back to that one. Per step the triangle and the
    /// pair it is left by, in the order of the loop of the face. None where the triangles do not lead so.
    ///
    /// # Cost
    /// O(triangles²).
    fn walk(&self, i: usize, triangles: &[Tri]) -> Option<Vec<(usize, Along)>> {
        let sides = &self.layout.sides;
        let arriving = sides.iter().position(|&(_, after)| after == i);
        let leaving = sides.iter().position(|&(before, _)| before == i);
        // The triangle the walk starts in and the pair of the face it enters it by.
        let (start, entered) = match arriving {
            Some(a) => (
                triangles.iter().position(|triangle| triangle.sides.contains(&a))?,
                Along::Side(a),
            ),
            None => {
                let n = triangles.iter().position(|triangle| triangle.faces.contains(&i))?;
                (n, *triangles[n].of_face(sides, i).first()?)
            }
        };
        let mut steps = Vec::new();
        let (mut at, mut came) = (start, entered);
        for _ in 0..=triangles.len() {
            let next = triangles[at]
                .of_face(sides, i)
                .into_iter()
                .find(|&along| along != came)?;
            steps.push((at, next));
            match next {
                Along::Side(l) => return (Some(l) == leaving).then_some(steps),
                Along::New(_) if arriving.is_none() && next == entered => return Some(steps),
                Along::New(pair) => {
                    let m = (0..triangles.len()).find(|&m| m != at && triangles[m].holds_new(sides, pair))?;
                    (at, came) = (m, next);
                }
            }
        }
        None
    }

    /// The path of the face `i` around the vertex: its edge that arrives, up to `ends` of it, the new edges `kept` of
    /// the face in the order of its walk ([`Closure::walk`]), and its edge that leaves; for an inner face, the closed
    /// path of its new edges. `place_of` is the place of the point of each triangle. None where the triangles do not
    /// lead around the face.
    fn path<'e>(
        &'e self,
        i: usize,
        triangles: &[Tri],
        ends: &[f64],
        place_of: &[usize],
        kept: &Kept,
        diagonals: &'e BTreeMap<(usize, usize), Diagonal>,
    ) -> Option<Vec<Piece<'e>>> {
        let of_side = |j: usize, arrives: bool| {
            let side = &self.sides[j];
            let range = side.part(ends[j]);
            let ends_above =
                compare_exact(range.1, ends[j], "the end of a range and one of the two it is made of").is_eq();
            Piece {
                curve: &side.edge.curve,
                range,
                tol: side.edge.tol,
                ascends: ends_above == arrives,
            }
        };
        let steps = self.walk(i, triangles)?;
        let mut path = Vec::with_capacity(steps.len() + 1);
        if let Some(a) = self.layout.sides.iter().position(|&(_, after)| after == i) {
            path.push(of_side(a, true));
        }
        for (from, along) in steps {
            match along {
                Along::Side(l) => path.push(of_side(l, false)),
                Along::New(pair) => {
                    if let Some(&([low, _], range)) = kept.get(&pair) {
                        let diagonal = &diagonals[&pair];
                        path.push(Piece {
                            curve: &diagonal.curve,
                            range,
                            tol: diagonal.tol,
                            ascends: low == place_of[from],
                        });
                    }
                }
            }
        }
        Some(path)
    }

    /// Whether the path `path` of the face `i` around the vertex ([`Closure::path`]) crosses itself. Two pieces that
    /// follow each other share a point, and so do the edge that arrives and the one that leaves where both come from
    /// one other vertex or are the two halves of one edge whose both ends lie at the vertex, and the last and the first
    /// new edge of an inner face; any other two that meet cross.
    fn turned_over(&self, i: usize, path: &[Piece<'_>]) -> bool {
        let sides = &self.layout.sides;
        let arriving = sides.iter().position(|&(_, after)| after == i);
        let leaving = sides.iter().position(|&(before, _)| before == i);
        // The two edges of a face with one other vertex follow each other there, so do the two halves of one edge whose
        // both ends lie at the vertex, at its middle, and the last and the first new edge of an inner face: the path is
        // the whole loop.
        let closes = match (arriving, leaving) {
            (Some(a), Some(l)) => match (self.sides[a].far, self.sides[l].far) {
                (Some(from), Some(to)) => from == to,
                (None, None) => self.sides[a].key.0 == self.sides[l].key.0,
                (Some(_), None) | (None, Some(_)) => false,
            },
            _ => true,
        };
        (0..path.len()).any(|m| {
            (m + 2..path.len()).any(|n| {
                if closes && m == 0 && n + 1 == path.len() {
                    return false;
                }
                let (a, b) = (&path[m], &path[n]);
                let met = a.curve.closest_approach(a.range, b.curve, b.range, a.tol + b.tol);
                !matches!(met, Ok(None))
            })
        })
    }
}

/// The sides of a triangle with ascending corners, each with its lower corner first.
fn pairs(t: &[usize; 3]) -> [(usize, usize); 3] {
    [(t[0], t[1]), (t[1], t[2]), (t[0], t[2])]
}

/// The triangulations of the polygon with the corners `lo` to `hi`, each as its triangles with their corners ascending.
///
/// # Cost
/// The Catalan number of hi − lo − 1, times as many triangles.
fn triangulations(lo: usize, hi: usize) -> Vec<Vec<[usize; 3]>> {
    if hi < lo + 2 {
        return vec![Vec::new()];
    }
    let mut all = Vec::new();
    for middle in lo + 1..hi {
        for left in triangulations(lo, middle) {
            for right in triangulations(middle, hi) {
                let mut triangles = vec![[lo, middle, hi]];
                triangles.extend(&left);
                triangles.extend(&right);
                all.push(triangles);
            }
        }
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_part_of_a_side_ascends_whichever_end_is_the_larger_and_is_a_point_where_they_are_one() {
        use pm_geometry::Line;
        use pm_numerics::LINEAR_RESOLUTION;
        use pm_topology::World;

        // Any edge and any vertex name a side: those of a block.
        let mut world = World::new();
        crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let (named, _) = world.edges().iter().next().expect("a block has edges");
        let (other, _) = world.vertices().iter().next().expect("a block has vertices");
        let edge = |at: [f64; 2]| EdgePlan {
            verify_trim: false,
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            at,
            lanes: Vec::new(),
            reversed: false,
            span: None,
            around: None,
            tol: LINEAR_RESOLUTION,
        };
        let key = |end: usize| (Image::Of(named), end);
        let far = Some(other);
        // The end at the vertex is the end 1 of the edge: the part runs from the place of its start.
        let plan = edge([2.0, 7.0]);
        let side = Side {
            key: key(1),
            edge: &plan,
            far,
        };
        assert_eq!(side.part(6.5), (2.0, 6.5));
        // The end at the vertex is the start: the part runs down from the place of its end, and ascends all the same.
        let side = Side {
            key: key(0),
            edge: &plan,
            far,
        };
        assert_eq!(side.part(2.5), (2.5, 7.0));
        // An edge that ends at the vertex with both ends has its half from its middle.
        let side = Side {
            key: key(1),
            edge: &plan,
            far: None,
        };
        assert_eq!(side.part(7.0), (4.5, 7.0));
        // The end at the vertex a rounding step before or after the place of the other end, one parameter within the
        // resolution: the part is the point there and its range ascends in both orders.
        let (below, above) = (33.36933031038074, 33.36933031038075);
        let plan = edge([above, 0.0]);
        let side = Side {
            key: key(1),
            edge: &plan,
            far,
        };
        assert_eq!(side.part(below), (below, above));
        let plan = edge([below, 0.0]);
        let side = Side {
            key: key(1),
            edge: &plan,
            far,
        };
        assert_eq!(side.part(above), (below, above));
    }

    #[test]
    fn a_path_turns_by_the_angle_between_its_pieces_whichever_way_their_curves_run() {
        use pm_geometry::Line;

        let along = |direction: Vec3| Curve::Line(Line::new(Vec3::ZERO, direction));
        let piece = |curve, ascends| Piece {
            curve,
            range: (1.0, 2.0),
            tol: 0.0,
            ascends,
        };
        let (x, y) = (along(Vec3::X), along(Vec3::Y));
        let turn = |a: bool, b: bool| piece(&x, a).turn_into(&piece(&y, b));
        for (a, b) in [(true, true), (true, false), (false, true), (false, false)] {
            assert!((turn(a, b) - PI / 2.0).abs() < 1e-15, "a right angle either way");
        }
        assert_eq!(piece(&x, true).turn_into(&piece(&x, true)), 0.0, "straight on");
        assert!(
            (piece(&x, true).turn_into(&piece(&x, false)) - PI).abs() < 1e-15,
            "straight back"
        );
    }

    #[test]
    fn a_polygon_has_as_many_triangulations_as_the_catalan_numbers() {
        for (corners, count) in [(3, 1), (4, 2), (5, 5), (6, 14), (7, 42), (8, 132)] {
            let all = triangulations(0, corners - 1);
            assert_eq!(all.len(), count, "{corners} corners");
            for triangles in all {
                assert_eq!(triangles.len(), corners - 2);
                assert!(triangles.iter().all(|t| t[0] < t[1] && t[1] < t[2]));
            }
        }
    }

    #[test]
    fn the_triangulations_between_two_cycles_hold_every_side_once() {
        // A cycle of one inner face has no side: one triangulation, each side of the other cycle with that face.
        assert_eq!(
            between((1, 0), (3, 3)),
            vec![vec![Step::Second(0, 0), Step::Second(1, 0), Step::Second(2, 0)]]
        );
        assert_eq!(
            between((2, 2), (1, 0)),
            vec![vec![Step::First(0, 0), Step::First(1, 0)]]
        );
        // Two inner faces: none, the band between two rings.
        assert!(between((1, 0), (1, 0)).is_empty());
        // Two cycles of two faces each: the six interleavings of their sides, counted by hand from each first new
        // edge, e.g. both sides of the first cycle with the face 0 of the second and both of the second with the face
        // 0 of the first.
        let all = between((2, 2), (2, 2));
        assert_eq!(all.len(), 6);
        assert!(all.contains(&vec![
            Step::First(0, 0),
            Step::First(1, 0),
            Step::Second(0, 0),
            Step::Second(1, 0)
        ]));
        for (first, second) in [((2, 2), (2, 2)), ((3, 3), (2, 2)), ((4, 4), (4, 4)), ((1, 0), (5, 5))] {
            for steps in between(first, second) {
                // Every side of each cycle once, with a face of the other cycle.
                let mut of_first: Vec<usize> = steps
                    .iter()
                    .filter_map(|step| match *step {
                        Step::First(side, apex) => Some((side, apex)),
                        Step::Second(..) => None,
                    })
                    .map(|(side, apex)| {
                        assert!(apex < second.0);
                        side
                    })
                    .collect();
                let mut of_second: Vec<usize> = steps
                    .iter()
                    .filter_map(|step| match *step {
                        Step::Second(side, apex) => Some((side, apex)),
                        Step::First(..) => None,
                    })
                    .map(|(side, apex)| {
                        assert!(apex < first.0);
                        side
                    })
                    .collect();
                of_first.sort_unstable();
                of_second.sort_unstable();
                assert_eq!(of_first, (0..first.1).collect::<Vec<_>>());
                assert_eq!(of_second, (0..second.1).collect::<Vec<_>>());
            }
        }
    }
}
