//! The vertices of a skin whose corners end at different points.
//!
//! A corner of a face ends where its two new edges meet on the offset of the face ([`super::corner_point`]). Where the
//! corners at a vertex end at different points, the vertex becomes those points, and what lies between two of them
//! belongs to the faces whose corners it separates. The faces around the vertex are its **fan**, each the neighbour of
//! the next over the edge between them; it is open where it runs from one boundary edge of the faces of the skin to
//! another, and closed where it runs around. The vertex is a node ([`super::gap`]): where a gap draws several vertices
//! together, the fan runs around the gap, which the rule for a closed fan then closes; an open fan around a gap is
//! not covered.
//!
//! | Fan | Its corners | The new vertex |
//! |---|---|---|
//! | open | the corners of two neighbours end at different points of their edge | their edge ends at the first of the two; from there to the other one the face that reaches further is bounded by a free edge on the same curve |
//! | closed, of four faces or more | end at different points | two faces apart in the fan become neighbours: three faces meet in a point each, and between two points lies a new edge on the intersection of the offsets of the two new neighbours; where the two points are one, the new neighbours meet in it only |
//! | closed, of three faces | end at different points | none: three faces have one common point, or the curves do not belong together |
//! | closed, with two faces that are one face of the image (one surface, one facing, one image) | end at different points | the triangulations that join the two: their new edge is a curve on their surface, straight in its parameter plane, and the two are merged along it once the body is built; a triple of them and a third face meets where their surface meets the third, nearest the middle of the node |
//!
//! **Which faces become neighbours.** A closed fan of k faces is a polygon with the faces for its corners and their
//! edges for its sides; a triangulation of it names the triples that meet in a point and, with its diagonals, the new
//! neighbours. The point of a triple is found before any new edge ([`triples`]): where its faces follow each other in the
//! fan it is the point the corner of the middle one ends at, otherwise the point at the distances of its three faces,
//! sought from the middle of the node ([`super::gap::Node::middle`]).
//! The triangulation taken is the one in which no face is turned over: the path of every face around the vertex, from
//! the edge that arrives over the new edges to the edge that leaves, each of the two from the place of its other end,
//! does not cross itself. A vertex with none of that
//! kind, or with several (faces that form a saddle), is not split.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, BranchGuess, LiftedCurve, MeetingPoint, PROJECTION_TARGET};
use pm_geometry::{Carrier, Curve, CurveEval, Line2, PCurve, PCurveEval, SurfaceCurve, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, Vec2, Vec3, classify, compare_exact, compare_parameters, floored_tolerance, larger_exact,
    larger_tolerance, smaller_exact,
};
use pm_topology::{EdgeId, FaceId, LaneRef, VertexId};

use super::{
    Corner, CornerPlan, CornerPoint, EdgeKind, EdgePlan, FacePlan, Gaps, Image, Moving, Node, SkinError, VertexPlan,
    VertexPoints, at_point, corners_at, lane_end, lanes_of_new_edge, own_end, passes, place, plane_across,
    search_region,
};

/// A split of a vertex: the pairs of new neighbours whose edge has a length, and the plan of the vertex.
type Split = (BTreeSet<(usize, usize)>, VertexPlan);

/// The new edges a face keeps at a split vertex, per pair of new neighbours: the places of the two points it runs
/// between, and its range between them.
type Kept = BTreeMap<(usize, usize), ([usize; 2], (f64, f64))>;

/// The most faces of a closed fan that is split: eight, whose polygon has 132 triangulations. More faces than that at
/// one vertex come from no operation on a part; the number of triangulations grows by a factor of about four per face.
const SPLIT_FACES_MAX: usize = 8;

/// The point three faces of a closed fan meet in, with (u, v) of its foot on the surface of each.
pub(super) struct TriplePoint {
    pub(super) position: Vec3,
    pub(super) feet: Vec<(FaceId, Vec2)>,
    /// The parameter of the point on a side of the polygon (its two faces, the lower first) that keeps an image, where
    /// the corner that found the point found it on that image.
    at: Vec<((usize, usize), f64)>,
}

impl TriplePoint {
    /// (u, v) of the foot of the point on the surface of each of its three faces.
    pub(super) fn feet(&self) -> &[(FaceId, Vec2)] {
        &self.feet
    }
}

/// The points three faces of a closed fan meet in, per triple of their numbers in the fan, ascending.
pub(super) type Triples = BTreeMap<[usize; 3], TriplePoint>;

/// The points every three faces of the closed fan at `vertex` meet in ([`Triples`]), from the old geometry alone: for
/// three faces that follow each other in the fan the point the corner of the middle one ends at (`points`, in the order
/// of `corners`); for any other three, and where that corner has no point, the point at the distances of the three
/// faces ([`MeetingPoint::at_distances`]), sought from the middle of the node ([`super::gap::Node::middle`]): the
/// first step there is the point of the tangent planes of the three faces at their feet, which a vertex of a gap, where
/// the faces beside it touch, does not give. A triple without a point is left out. Empty for an open fan and for a
/// closed one of fewer than four or more than [`SPLIT_FACES_MAX`] faces.
///
/// # Cost
/// Per triple of faces one point problem and three feet.
pub(super) fn triples(
    vertex: &Node<'_>,
    gaps: &Gaps,
    index: &BTreeMap<FaceId, usize>,
    moving: &[Moving],
    corners: &[Corner<'_>],
    points: &[Option<CornerPoint>],
) -> Triples {
    let mut found = Triples::new();
    let Some((fan, true)) = fan(vertex, index, gaps) else {
        return found;
    };
    let k = fan.len();
    if !(4..=SPLIT_FACES_MAX).contains(&k) {
        return found;
    }
    let of = |i: usize| &moving[index[&fan[i].face]];
    // (u, v) on the base surface of the face of a corner of the vertex nearest to `position`: the image of where its
    // lane that arrives ends or, across a gap, of where the one that leaves starts.
    let at_vertex = |i: usize, position: Vec3| {
        let end = |lane: LaneRef<'_>, entering: bool| {
            let edge = lane.edge();
            of(i)
                .carry
                .point(lane.pcurve().eval([edge.t0(), edge.t1()][own_end(lane, entering)]))
        };
        let (into, out) = (end(fan[i].into, true), end(fan[i].out, false));
        let off = |uv: Vec2| of(i).surface.eval(uv.x, uv.y).dist(position);
        match compare_exact(
            off(out),
            off(into),
            "distances of the two ends of a corner from a point, the nearer of which is taken; a tie keeps the first",
        ) {
            std::cmp::Ordering::Less => out,
            std::cmp::Ordering::Equal | std::cmp::Ordering::Greater => into,
        }
    };
    let corner_point = |i: usize| {
        let at = corners.iter().position(|corner| corner.into.id() == fan[i].into.id())?;
        points[at].as_ref()
    };
    // Where a point at distances is sought from: the middle of the node, where the first step of the search is the
    // point of the tangent planes of the three faces at their feet.
    let start = vertex.middle();
    for a in 0..k {
        for b in a + 1..k {
            for c in b + 1..k {
                // The middle of three faces that follow each other around the fan, if they do.
                let middle = [(a, b, c), (b, c, a), (c, a, b)]
                    .into_iter()
                    .find(|&(before, middle, after)| (before + 1) % k == middle && (middle + 1) % k == after)
                    .map(|(_, middle, _)| middle);
                // Where the corner of the middle one ends, with its parameters on the side before it and on its own, and
                // the feet it was found with.
                let of_corner = middle.and_then(|m| Some((m, corner_point(m)?))).map(|(m, point)| {
                    let before = (m + k - 1) % k;
                    let at = [(before, point.at[0]), ((m + 1) % k, point.at[1])]
                        .into_iter()
                        .filter_map(|(other, t)| Some(((m.min(other), m.max(other)), t?)))
                        .collect();
                    (point.position, at, point.feet.clone())
                });
                let met = of_corner.or_else(|| {
                    let three = [a, b, c];
                    let sides = three.map(|i| of(i).side(at_vertex(i, start)));
                    // Two faces that are one face of the image meet the third along a curve: its point nearest the
                    // middle of the node, in the plane through the middle across the curve.
                    let one = [(0, 1, 2), (0, 2, 1), (1, 2, 0)]
                        .into_iter()
                        .find(|&(p, q, _)| of(three[p]).is_one_with(of(three[q])));
                    if let Some((p, _, r)) = one {
                        let normal = |i: usize| {
                            let uv = at_vertex(i, start);
                            of(i).surface.normal(uv.x, uv.y)
                        };
                        let along = normal(three[p]).cross(normal(three[r]));
                        let across = plane_across(start, along, normal(three[p]))?;
                        let in_plane = AtDistance {
                            surface: &across,
                            distance: 0.0,
                            near: Vec2::ZERO,
                        };
                        let met = MeetingPoint::at_distances([sides[p], sides[r], in_plane], start).ok()?;
                        let feet = [(three[p], met.feet[0]), (three[r], met.feet[1])];
                        return Some((met.position, Vec::new(), feet.map(|(i, uv)| (fan[i].face, uv)).to_vec()));
                    }
                    MeetingPoint::at_distances(sides, start).ok().map(|met| {
                        let feet = three.into_iter().zip(met.feet).map(|(i, uv)| (fan[i].face, uv));
                        (met.position, Vec::new(), feet.collect())
                    })
                });
                let Some((position, at, known)) = met else { continue };
                // The foot the point was found with, where it was found on that face; else its foot from the vertex.
                let feet: Option<Vec<(FaceId, Vec2)>> = [a, b, c]
                    .into_iter()
                    .map(|i| {
                        let face = fan[i].face;
                        if let Some(&foot) = known.iter().find(|(of, _)| *of == face) {
                            return Some(foot);
                        }
                        let surface = &of(i).surface;
                        let region = surface.domain(Box2::unbounded()).range;
                        surface
                            .foot(position, at_vertex(i, position), region, PROJECTION_TARGET)
                            .ok()
                            .map(|uv| (face, uv))
                    })
                    .collect();
                if let Some(feet) = feet {
                    found.insert([a, b, c], TriplePoint { position, feet, at });
                }
            }
        }
    }
    found
}

/// Gives the points `triples` of the closed fan at `vertex` their parameters on the sides of the fan that keep an
/// image (`kinds`): a point of three faces of which two are neighbours in the fan lies on the new edge between them,
/// and on an image its parameter is that of its foot on the image ([`LiftedCurve::foot_of`], sought from the end of
/// the edge at the vertex). A point farther from the image than the tolerance of the vertex lies on another crossing
/// of the three faces and gets none. Points that have the parameter from their corner keep it.
///
/// # Preconditions
/// `triples` are points of the fan at `vertex` ([`triples`]), those that are kept.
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
) {
    let Some((fan, true)) = fan(vertex, index, gaps) else {
        return;
    };
    let k = fan.len();
    let of = |i: usize| &moving[index[&fan[i].face]];
    for (&[a, b, c], triple) in triples.iter_mut() {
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
            let edge = lane.edge();
            let image = LiftedCurve {
                carrier: Carrier {
                    surface: &of(first).surface,
                    pcurve: of(first).carry.pcurve(lane.pcurve()),
                },
                lift: of(first).signed,
            };
            let from = [edge.t0(), edge.t1()][own_end(lane, false)];
            if let Ok((t, foot)) = image.foot_of(triple.position, from)
                && foot.coincides(triple.position, vertex.tolerance())
            {
                triple.at.push((pair, t));
            }
        }
    }
}

/// The new points of `vertex` where its corners end at different points ([`VertexPlan`]), by the rule of the module,
/// with the points its corners end at and those every three faces of a closed fan meet in (`at`), the faces of the skin
/// `faces` (`index` by their IDs) and their new edges `edges`.
///
/// # Preconditions
/// No edge at the vertex is a step.
///
/// # Errors
/// [`SkinError::VertexSplits`] where the rule gives no split or several, and for an open fan around a gap.
///
/// # Cost
/// Per corner the parameters of its point on its two new edges; for a closed fan of k faces, per triangulation of a
/// polygon of k corners k − 3 branches of intersections and a closest approach per pair of pieces of the path of a face.
pub(super) fn split_vertex_plan(
    vertex: &Node<'_>,
    gaps: &Gaps,
    at: &VertexPoints<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
) -> Result<VertexPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex.id());
    let (corners, closed) = fan(vertex, index, gaps).ok_or(splits)?;
    let none = BTreeSet::new();
    let ends = |corner: &Corner<'_>| {
        (
            lane_end(corner.into, true, &none, gaps),
            lane_end(corner.out, false, &none, gaps),
        )
    };
    if closed {
        let fan = ClosedFan {
            tolerance: vertex.tolerance(),
            corners: &corners,
            plans: corners.iter().map(|c| &faces[index[&c.face]].1).collect(),
            sides: corners
                .iter()
                .enumerate()
                .map(|(i, corner)| {
                    let key = ends(corner).1;
                    let next = &corners[(i + 1) % corners.len()];
                    side(key, edges, corner.out, next.into, vertex, gaps)
                })
                .collect::<Option<_>>()
                .ok_or(splits)?,
            triples: &at.triples,
            ones: &at.ones,
        };
        return fan.split().ok_or(splits);
    }
    if vertex.is_drawn() {
        return Err(splits);
    }
    // Where every corner ends, with its parameters on the edge that arrives and on the one that leaves.
    let mut points = Vec::new();
    let mut met = Vec::with_capacity(corners.len());
    for corner in &corners {
        let found = at.of_corner(corner.into.id()).ok_or(splits)?;
        let (into, out) = ends(corner);
        let (t, off_into) = at_point(edges[&into.0], into.1, found.position, found.at[0]).ok_or(splits)?;
        let (s, off_out) = at_point(edges[&out.0], out.1, found.position, found.at[1]).ok_or(splits)?;
        if !passes(edges[&into.0], off_into, vertex.tolerance()) || !passes(edges[&out.0], off_out, vertex.tolerance())
        {
            return Err(splits);
        }
        let tol = larger_tolerance(vertex.tolerance(), larger_tolerance(off_into, off_out));
        let k = place(&mut points, found.position, tol);
        met.push((k, t, s));
    }
    let mut on = BTreeMap::new();
    let (first, last) = (0, corners.len() - 1);
    on.insert(ends(&corners[first]).0, (met[first].0, met[first].1));
    on.insert(ends(&corners[last]).1, (met[last].0, met[last].2));
    let mut free = Vec::new();
    for i in first..last {
        let key = ends(&corners[i]).1;
        let edge = edges[&key.0];
        let (before, after) = ((met[i].0, met[i].2), (met[i + 1].0, met[i + 1].1));
        if before.0 == after.0 {
            on.insert(key, before);
            continue;
        }
        // The new edge ends at the one its curve reaches first; the face of the other one goes on along it.
        let outwards = (key.1 == 1) != edge.reversed;
        let first_is_before = match compare_parameters(before.1, after.1) {
            Comparison::Less => outwards,
            Comparison::Greater => !outwards,
            Comparison::Within => return Err(splits),
        };
        let (near, far, reaching, lane) = if first_is_before {
            (before, after, &corners[i + 1], corners[i + 1].into)
        } else {
            (after, before, &corners[i], corners[i].out)
        };
        on.insert(key, near);
        let pcurve = lane_curve(edge, lane).ok_or(splits)?;
        let (lo, hi) = if outwards { (near, far) } else { (far, near) };
        free.push(CornerPlan {
            ends: [lo.0, hi.0],
            curve: edge.curve.clone(),
            range: (lo.1, hi.1),
            faces: vec![(reaching.face, reaching.into.id(), pcurve.clone())],
            steps: Vec::new(),
            tol: edge.tol,
        });
    }
    Ok(VertexPlan {
        points,
        on,
        corners: free,
    })
}

/// The corners of the faces of the skin at `vertex` in the order of its fan, each the neighbour of the next over the
/// edge its path leaves along, and whether the fan is closed. None where the faces form several fans or an edge has more
/// than two faces.
fn fan<'w>(vertex: &Node<'w>, index: &BTreeMap<FaceId, usize>, gaps: &Gaps) -> Option<(Vec<Corner<'w>>, bool)> {
    let corners = corners_at(vertex, index, gaps);
    let beside = |lane: LaneRef<'w>| {
        let mut others = lanes_of_new_edge(lane.edge(), index, gaps)
            .into_iter()
            .filter(|l| l.id() != lane.id());
        let other = others.next();
        others.next().is_none().then_some(other)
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
    let start = open.unwrap_or(0);
    let mut order = vec![*corners.get(start)?];
    loop {
        let last = order[order.len() - 1];
        let Some(next) = beside(last.out)? else {
            // The far boundary of an open fan.
            return (open.is_some() && order.len() == corners.len()).then_some((order, false));
        };
        let corner = corners.iter().find(|c| c.into.id() == next.id())?;
        if corner.into.id() == order[0].into.id() {
            return (order.len() == corners.len()).then_some((order, true));
        }
        if order.len() == corners.len() {
            return None;
        }
        order.push(*corner);
    }
}

/// The curve of `edge` on the offset of the face of its lane `lane`.
fn lane_curve<'e>(edge: &'e EdgePlan, lane: LaneRef<'_>) -> Option<&'e PCurve> {
    edge.lanes
        .iter()
        .find(|(id, _)| *id == lane.id())
        .map(|(_, pcurve)| pcurve)
}

/// A side of the polygon of a closed fan: the new edge between a face and the next one.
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

/// A new edge between two faces apart in a closed fan.
struct Diagonal {
    curve: Curve,
    /// Its curves on the offsets of the face named first and of the other.
    on: [PCurve; 2],
    range: (f64, f64),
    tol: f64,
}

/// The place of a triple of faces: where its point lies and its parameters on the sides of the polygon and on the
/// diagonals that meet there.
struct Triple {
    point: Vec3,
    tol: f64,
    /// Per side or diagonal (its two faces, the lower first) the parameter of the point.
    at: BTreeMap<(usize, usize), f64>,
}

/// A closed fan as it is split: its faces are the corners of a polygon, numbered in the order of the fan.
struct ClosedFan<'a> {
    /// The tolerance of the vertex.
    tolerance: f64,
    corners: &'a [Corner<'a>],
    plans: Vec<&'a FacePlan>,
    /// Side i lies between the faces i and i + 1.
    sides: Vec<Side<'a>>,
    /// The points its triples of faces meet in.
    triples: &'a Triples,
    /// The pairs of its faces that are one face of the image, the lower ID first.
    ones: &'a BTreeSet<(FaceId, FaceId)>,
}

impl ClosedFan<'_> {
    /// The split of the fan ([`split_vertex_plan`]): the one triangulation that turns no face over and joins every
    /// two faces that are one face of the image. None where there is none or more than one.
    fn split(&self) -> Option<VertexPlan> {
        let k = self.corners.len();
        if !(4..=SPLIT_FACES_MAX).contains(&k) {
            return None;
        }
        // Triangulations that differ in edges of no length are one split.
        let mut found: Option<Split> = None;
        for triangles in triangulations(0, k - 1) {
            let joined = |i: usize, j: usize| triangles.iter().any(|t| t.contains(&i) && t.contains(&j));
            if (0..k).any(|i| (i + 1..k).any(|j| self.is_one(i, j) && !joined(i, j))) {
                continue;
            }
            let Some((diagonals, plan)) = self.by(&triangles) else {
                continue;
            };
            match &found {
                Some((same, _)) if *same == diagonals => {}
                Some(_) => return None,
                None => found = Some((diagonals, plan)),
            }
        }
        found.map(|(_, plan)| plan)
    }

    /// Whether the faces `i` and `j` of the fan are one face of the image.
    fn is_one(&self, i: usize, j: usize) -> bool {
        let (a, b) = (self.corners[i].face, self.corners[j].face);
        self.ones.contains(&(a.min(b), a.max(b)))
    }

    /// The pair (i, j), i < j, as a side of the polygon: the number of the side, between it and the next face.
    fn side_of(&self, (i, j): (usize, usize)) -> Option<usize> {
        let k = self.corners.len();
        if j == i + 1 {
            Some(i)
        } else if i == 0 && j == k - 1 {
            Some(j)
        } else {
            None
        }
    }

    /// The unit normal of the offset of the face `i` on the side its image faces, at (u, v).
    fn normal(&self, i: usize, uv: Vec2) -> Vec3 {
        self.plans[i].normal(uv)
    }

    /// Whether the region of the offset of the face `i` holds (u, v), up to whole periods.
    fn holds(&self, i: usize, uv: Vec2) -> bool {
        let FacePlan { surface, region, .. } = self.plans[i];
        region.contains(surface.unrolled(uv, region.center()))
    }

    /// (u, v) of the point `triple` on the offset of the face `i` of it.
    fn uv_on(&self, i: usize, triple: &TriplePoint) -> Option<Vec2> {
        let face = self.corners[i].face;
        triple
            .feet
            .iter()
            .find(|(id, _)| *id == face)
            .map(|&(_, uv)| uv + self.plans[i].shift)
    }

    /// The split by the triangulation `triangles`, with the pairs of its new neighbours whose edge has a length. None
    /// where a triple has no point, two new neighbours no edge between their points, a side or a new edge does not run
    /// through a point of it, or a face is turned over.
    fn by(&self, triangles: &[[usize; 3]]) -> Option<Split> {
        let points: Vec<&TriplePoint> = triangles
            .iter()
            .map(|triangle| self.triples.get(triangle))
            .collect::<Option<_>>()?;
        // The new edges: between the points of the two triples at each pair of new neighbours. Where the two points
        // are one within their tolerances, the new neighbours meet in that point only, and no edge lies between them.
        let mut diagonals: BTreeMap<(usize, usize), Diagonal> = BTreeMap::new();
        let mut in_a_point: BTreeSet<(usize, usize)> = BTreeSet::new();
        for (n, triangle) in triangles.iter().enumerate() {
            for pair in pairs(triangle) {
                if self.side_of(pair).is_some() || diagonals.contains_key(&pair) || in_a_point.contains(&pair) {
                    continue;
                }
                let other = (0..triangles.len()).find(|&m| m != n && pairs(&triangles[m]).contains(&pair))?;
                let ends = [points[n], points[other]];
                if ends[0]
                    .position
                    .coincides(ends[1].position, self.tolerance + self.tolerance)
                {
                    in_a_point.insert(pair);
                    continue;
                }
                diagonals.insert(pair, self.diagonal(pair, ends)?);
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
            for pair in pairs(triangle).into_iter().filter(|pair| !in_a_point.contains(pair)) {
                let (t, off, tol) = match self.side_of(pair) {
                    Some(i) => {
                        let edge = self.sides[i].edge;
                        let known = found.at.iter().find(|(side, _)| *side == pair).map(|&(_, t)| t);
                        let (t, off) = at_point(edge, self.sides[i].key.1, triple.point, known)?;
                        (t, off, edge.tol)
                    }
                    None => {
                        let diagonal = &diagonals[&pair];
                        let t = diagonal
                            .curve
                            .project(triple.point, diagonal.range.0, diagonal.range.1)
                            .0;
                        (t, diagonal.curve.eval(t).dist(triple.point), diagonal.tol)
                    }
                };
                match classify(off, tol + triple.tol) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => return None,
                }
                triple.tol = larger_tolerance(triple.tol, off);
                triple.at.insert(pair, t);
            }
            triples.push(triple);
        }
        self.assembled(triangles, triples, diagonals)
    }

    /// The new edge between the faces `pair` through the points `ends` of the two triples at its ends: the branch of
    /// the intersection of their offsets, followed from the one where they cut more steeply and straight through the
    /// one where they are tangent. The offsets are tangent at an end where their normals there are parallel within
    /// the tolerance of the edge over its length, the distance between its ends: over that extent a smaller angle
    /// moves no point of it by more than its tolerance. Between two faces that are one face of the image, the curve
    /// on their offset straight in its parameter plane from the one point to the other: the two faces become one
    /// along it, and it goes. None where the faces are one, a point lies beyond the region of an offset, or the
    /// offsets are tangent at both or do not meet so.
    fn diagonal(&self, pair: (usize, usize), ends: [&TriplePoint; 2]) -> Option<Diagonal> {
        let (i, j) = pair;
        if self.corners[i].face == self.corners[j].face {
            return None;
        }
        let (a, b) = (self.plans[i], self.plans[j]);
        if self.is_one(i, j) {
            let tol = floored_tolerance(self.tolerance);
            let on = |k: usize| {
                let (from, to) = (self.uv_on(k, ends[0])?, self.uv_on(k, ends[1])?);
                if !self.holds(k, from) || !self.holds(k, to) {
                    return None;
                }
                let along = to - from;
                along.normalized()?;
                Some(PCurve::Line2(Line2::new(from, along)))
            };
            let (first, second) = (on(i)?, on(j)?);
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(a.surface.clone(), first.clone())));
            return Some(Diagonal {
                curve,
                on: [first, second],
                range: (0.0, 1.0),
                tol,
            });
        }
        let tol = floored_tolerance(larger_tolerance(
            self.tolerance,
            larger_tolerance(a.deviation, b.deviation),
        ));
        let length = ends[0].position.dist(ends[1].position);
        let mut start: Option<(BranchGuess, f64)> = None;
        let mut through = Vec::new();
        for end in ends {
            let (uv_a, uv_b) = (self.uv_on(i, end)?, self.uv_on(j, end)?);
            if !self.holds(i, uv_a) || !self.holds(j, uv_b) {
                return None;
            }
            let (na, nb) = (self.normal(i, uv_a), self.normal(j, uv_b));
            if na.is_parallel_within(nb, length, tol) {
                through.push(end.position);
                continue;
            }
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
        let (guess, _) = start?;
        let region = search_region(a, b)?;
        let found = a
            .surface
            .branch_near(&b.surface, &region, &guess, &through, tol)
            .ok()??;
        let branch = found.branch;
        let range = (branch.t0, branch.t1);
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

    /// The split with the points `triples` of `triangles` and the new edges `diagonals`; none where a face is turned over.
    fn assembled(
        &self,
        triangles: &[[usize; 3]],
        triples: Vec<Triple>,
        diagonals: BTreeMap<(usize, usize), Diagonal>,
    ) -> Option<(BTreeSet<(usize, usize)>, VertexPlan)> {
        let k = self.corners.len();
        let mut points = Vec::new();
        let place_of: Vec<usize> = triples.iter().map(|t| place(&mut points, t.point, t.tol)).collect();
        // The triangles at a side or a diagonal.
        let at = |pair: (usize, usize)| {
            (0..triangles.len()).filter(move |&n| triangles[n].contains(&pair.0) && triangles[n].contains(&pair.1))
        };
        // Where every side ends, and the new edges of a length.
        let mut ends = Vec::with_capacity(k);
        let mut on = BTreeMap::new();
        for (i, side) in self.sides.iter().enumerate() {
            let next = (i + 1) % k;
            let pair = (i.min(next), i.max(next));
            let n = at(pair).next()?;
            let t = triples[n].at[&pair];
            ends.push(t);
            on.insert(side.key, (place_of[n], t));
        }
        let mut kept: Kept = BTreeMap::new();
        for &pair in diagonals.keys() {
            let mut met = Vec::with_capacity(2);
            for n in at(pair) {
                met.push((place_of[n], triples[n].at[&pair]));
            }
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
        if (0..k).any(|i| self.turned_over(i, &ends, &kept, &diagonals)) {
            return None;
        }
        let pairs = kept.keys().copied().collect();
        let corners = kept
            .into_iter()
            .map(|((i, j), (ends, range))| {
                let Diagonal { curve, on, tol, .. } = &diagonals[&(i, j)];
                let on_face = |k: usize, pcurve: &PCurve| {
                    let corner = &self.corners[k];
                    (corner.face, corner.into.id(), pcurve.clone())
                };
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
        Some((pairs, VertexPlan { points, on, corners }))
    }

    /// Whether the path of the face `i` around the vertex crosses itself: its edge that arrives, up to `ends` of it, the
    /// new edges `kept` of the face and its edge that leaves. Two pieces that follow each other share a point, and so
    /// do the edge that arrives and the one that leaves where both come from one other vertex; any other two that meet
    /// cross.
    fn turned_over(&self, i: usize, ends: &[f64], kept: &Kept, diagonals: &BTreeMap<(usize, usize), Diagonal>) -> bool {
        let k = self.corners.len();
        let before = (i + k - 1) % k;
        let of_side = |j: usize| {
            let side = &self.sides[j];
            (&side.edge.curve, side.part(ends[j]), side.edge.tol)
        };
        // The neighbours of the face around the polygon, from the face before it to the one after.
        let mut path = vec![of_side(before)];
        for step in (2..k - 1).rev() {
            let j = (i + step) % k;
            let pair = (i.min(j), i.max(j));
            if let Some(&(_, range)) = kept.get(&pair) {
                let diagonal = &diagonals[&pair];
                path.push((&diagonal.curve, range, diagonal.tol));
            }
        }
        path.push(of_side(i));
        // The two edges of a face with one other vertex follow each other there: the path is the whole loop.
        let closes = self.sides[before].far.is_some() && self.sides[before].far == self.sides[i].far;
        (0..path.len()).any(|m| {
            (m + 2..path.len()).any(|n| {
                if closes && m == 0 && n + 1 == path.len() {
                    return false;
                }
                let ((a, over_a, tol_a), (b, over_b, tol_b)) = (path[m], path[n]);
                !matches!(a.closest_approach(over_a, b, over_b, tol_a + tol_b), Ok(None))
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
}
