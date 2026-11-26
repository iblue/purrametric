//! The vertices of a skin whose new edges do not meet in one point.
//!
//! A corner of a face ends where its two new edges meet on the offset of the face. Where the corners at a vertex end at
//! different points, the vertex becomes those points, and what lies between two of them belongs to the faces whose
//! corners it separates. The faces around the vertex are its **fan**, each the neighbour of the next over the edge
//! between them; it is open where it runs from one boundary edge of the faces of the skin to another, and closed where
//! it runs around.
//!
//! | Fan | Its corners | The new vertex |
//! |---|---|---|
//! | open | the corners of two neighbours end at different points of their edge | their edge ends at the first of the two; from there to the other one the face that reaches further is bounded by a free edge on the same curve |
//! | closed, of four faces or more | end at different points | two faces apart in the fan become neighbours: three faces meet in a point each, and between two points lies a new edge on the intersection of the offsets of the two new neighbours |
//! | closed, of three faces | end at different points | none: three faces have one common point, or the curves do not belong together |
//!
//! **Which faces become neighbours.** A closed fan of k faces is a polygon with the faces for its corners and their
//! edges for its sides; a triangulation of it names the triples that meet in a point and, with its diagonals, the new
//! neighbours. The one taken is the one in which no face is turned over: the path of every face around the vertex, from
//! the edge that arrives over the new edges to the edge that leaves, does not cross itself. A vertex with none of that
//! kind, or with several (faces that form a saddle), is not split.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::BranchGuess;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{
    Comparison, Vec2, Vec3, classify, compare_exact, compare_parameters, floored_tolerance, larger_tolerance,
};
use pm_topology::{FaceId, LaneRef, VertexRef};

use super::{
    Corner, CornerPlan, EdgePlan, FacePlan, Image, Searched, VertexPlan, agree, corners_at, facing_sign, lane_end,
    lanes_in, meet, nearest_around, place, search_region, searched,
};

/// A split of a vertex: the pairs of new neighbours whose edge has a length, and the plan of the vertex.
type Split = (BTreeSet<(usize, usize)>, VertexPlan);

/// The new edges a face keeps at a split vertex, per pair of new neighbours: the places of the two points it runs
/// between, and its range between them.
type Kept = BTreeMap<(usize, usize), ([usize; 2], (f64, f64))>;

/// The most faces of a closed fan that is split: eight, whose polygon has 132 triangulations. More faces than that at
/// one vertex come from no operation on a part; the number of triangulations grows by a factor of about four per face.
const SPLIT_FACES_MAX: usize = 8;

/// The new points of `vertex` where its new edges do not meet in one point ([`VertexPlan`]), by the rule of the module,
/// with the faces of the skin `faces` (`index` by their IDs) and their new edges `edges`; `reach` is how far an edge is
/// first searched for its neighbours.
///
/// # Preconditions
/// No edge at the vertex is a step.
///
/// # Errors
/// Where the rule gives no split or several, the faces over wider regions of which it may give one: those a triple of
/// the fan lies beyond the region of, and those of a curve that is cut short on its way to its neighbour.
///
/// # Cost
/// Per corner a closest approach of two curves; for a closed fan of k faces, per triangulation of a polygon of k corners
/// k − 3 branches of intersections and a closest approach per face.
pub(super) fn split_vertex_plan(
    vertex: VertexRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    reach: f64,
) -> Result<VertexPlan, Vec<FaceId>> {
    let (corners, closed) = fan(vertex, index).ok_or_else(Vec::new)?;
    let none = BTreeSet::new();
    let ends = |corner: &Corner<'_>| (lane_end(corner.into, true, &none), lane_end(corner.out, false, &none));
    if closed {
        let fan = ClosedFan {
            vertex,
            corners: &corners,
            plans: corners.iter().map(|c| &faces[index[&c.face]].1).collect(),
            sides: corners
                .iter()
                .enumerate()
                .map(|(i, corner)| {
                    let key = ends(corner).1;
                    let next = &corners[(i + 1) % corners.len()];
                    side(key, edges, corner.out, next.into)
                })
                .collect::<Option<_>>()
                .ok_or_else(Vec::new)?,
            reach,
        };
        return fan.split();
    }
    // Where every corner ends, with its parameters on the edge that arrives and on the one that leaves.
    let mut points = Vec::new();
    let mut met = Vec::with_capacity(corners.len());
    for corner in &corners {
        let (into, out) = ends(corner);
        let (t, s, gap) = meet(searched(into, edges), searched(out, edges), reach)?;
        let point = (edges[&into.0].curve.eval(t) + edges[&out.0].curve.eval(s)) * 0.5;
        let k = place(&mut points, point, larger_tolerance(vertex.tolerance(), gap));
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
            Comparison::Within => return Err(Vec::new()),
        };
        let (near, far, reaching, lane) = if first_is_before {
            (before, after, &corners[i + 1], corners[i + 1].into)
        } else {
            (after, before, &corners[i], corners[i].out)
        };
        on.insert(key, near);
        let pcurve = lane_curve(edge, lane).ok_or_else(Vec::new)?;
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
fn fan<'w>(vertex: VertexRef<'w>, index: &BTreeMap<FaceId, usize>) -> Option<(Vec<Corner<'w>>, bool)> {
    let corners = corners_at(vertex, index);
    let beside = |lane: LaneRef<'w>| {
        let mut others = lanes_in(lane.edge(), index).into_iter().filter(|l| l.id() != lane.id());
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
    /// Its curves on the offsets of the face and of the next one.
    on: [&'e PCurve; 2],
}

impl Side<'_> {
    /// The part of the curve of the edge from its middle to the parameter `to`, its end at the vertex.
    fn part(&self, to: f64) -> (f64, f64) {
        let middle = (self.edge.at[0] + self.edge.at[1]) / 2.0;
        match compare_parameters(middle, to) {
            Comparison::Less | Comparison::Within => (middle, to),
            Comparison::Greater => (to, middle),
        }
    }
}

/// The side of the edge end `key` between the lane `out` of a face and the lane `into` of the next.
fn side<'e>(
    key: (Image, usize),
    edges: &BTreeMap<Image, &'e EdgePlan>,
    out: LaneRef<'_>,
    into: LaneRef<'_>,
) -> Option<Side<'e>> {
    let edge = edges[&key.0];
    Some(Side {
        key,
        edge,
        on: [lane_curve(edge, out)?, lane_curve(edge, into)?],
    })
}

/// A new edge between two faces apart in a closed fan.
struct Diagonal {
    curve: Curve,
    /// Its curves on the offsets of the face named first and of the other.
    on: [PCurve; 2],
    range: (f64, f64),
    tol: f64,
    /// Its faces ([`EdgePlan::over`]).
    over: [FaceId; 2],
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
    vertex: VertexRef<'a>,
    corners: &'a [Corner<'a>],
    plans: Vec<&'a FacePlan>,
    /// Side i lies between the faces i and i + 1.
    sides: Vec<Side<'a>>,
    reach: f64,
}

impl ClosedFan<'_> {
    /// The split of the fan ([`split_vertex_plan`]): the one triangulation that turns no face over. Which one that is
    /// shows where the regions of the faces hold every triangulation.
    ///
    /// # Errors
    /// Those of [`split_vertex_plan`].
    fn split(&self) -> Result<VertexPlan, Vec<FaceId>> {
        let k = self.corners.len();
        if !(4..=SPLIT_FACES_MAX).contains(&k) {
            return Err(Vec::new());
        }
        let mut beyond = Vec::new();
        // Triangulations that differ in edges of no length are one split.
        let mut found: Option<(BTreeSet<(usize, usize)>, VertexPlan)> = None;
        for triangles in triangulations(0, k - 1) {
            let (diagonals, plan) = match self.by(&triangles) {
                Ok(Some(split)) => split,
                Ok(None) => continue,
                Err(faces) => {
                    beyond.extend(faces);
                    continue;
                }
            };
            match &found {
                Some((same, _)) if *same == diagonals => {}
                Some(_) => return Err(Vec::new()),
                None => found = Some((diagonals, plan)),
            }
        }
        match found {
            Some((_, plan)) if beyond.is_empty() => Ok(plan),
            _ => Err(beyond),
        }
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

    /// The unit normal of the offset of the face `i` on the side it faces, at (u, v).
    fn normal(&self, i: usize, uv: Vec2) -> Vec3 {
        self.plans[i].surface.normal(uv.x, uv.y) * facing_sign(self.corners[i].into.face())
    }

    /// Whether the region of the offset of the face `i` holds (u, v), up to whole periods.
    fn holds(&self, i: usize, uv: Vec2) -> bool {
        let FacePlan { surface, region, .. } = self.plans[i];
        region.contains(surface.unrolled(uv, region.center()))
    }

    /// The split by the triangulation `triangles`, with the pairs of its new neighbours whose edge has a length. None
    /// where a triple has no point, two new neighbours no edge, or a face is turned over.
    ///
    /// # Errors
    /// The faces beyond whose regions a point or an edge may lie.
    fn by(&self, triangles: &[[usize; 3]]) -> Result<Option<Split>, Vec<FaceId>> {
        let mut triples: Vec<Option<Triple>> = triangles.iter().map(|_| None).collect();
        let mut diagonals: BTreeMap<(usize, usize), Diagonal> = BTreeMap::new();
        // First the triples with two sides of the polygon, then those the diagonals from them give, and so on: in a
        // triangulation there is always a next one.
        while triples.iter().any(Option::is_none) {
            let mut further = false;
            for (n, triangle) in triangles.iter().enumerate() {
                if triples[n].is_some() {
                    continue;
                }
                let known: Vec<(usize, usize)> = pairs(triangle)
                    .into_iter()
                    .filter(|&pair| self.side_of(pair).is_some() || diagonals.contains_key(&pair))
                    .collect();
                if let [a, b, ..] = known[..] {
                    let Some(triple) = self.triple(a, b, &diagonals)? else {
                        return Ok(None);
                    };
                    triples[n] = Some(triple);
                    further = true;
                }
            }
            for (n, triangle) in triangles.iter().enumerate() {
                for pair in pairs(triangle) {
                    if self.side_of(pair).is_some() || diagonals.contains_key(&pair) {
                        continue;
                    }
                    let other = (0..triangles.len()).find(|&m| m != n && pairs(&triangles[m]).contains(&pair));
                    let ends = [Some(n), other].map(|m| m.and_then(|m| triples[m].as_ref()));
                    if let Some(diagonal) = self.diagonal(pair, ends, &diagonals)? {
                        diagonals.insert(pair, diagonal);
                        further = true;
                    }
                }
            }
            if !further {
                return Ok(None);
            }
        }
        let whole = triangles
            .iter()
            .flat_map(pairs)
            .all(|pair| self.side_of(pair).is_some() || diagonals.contains_key(&pair));
        if !whole {
            return Ok(None);
        }
        let mut refined = Vec::with_capacity(triples.len());
        for (triangle, near) in triangles.iter().zip(&triples) {
            let near = near.as_ref().expect("every triple has its estimate by now");
            match self.refined(triangle, near, &diagonals)? {
                Some(triple) => refined.push(triple),
                None => return Ok(None),
            }
        }
        Ok(self.assembled(triangles, refined, diagonals))
    }

    /// The curve of the side or diagonal `pair`, searched from where it lies near the vertex.
    fn curve_of<'d>(&'d self, pair: (usize, usize), diagonals: &'d BTreeMap<(usize, usize), Diagonal>) -> Searched<'d> {
        match self.side_of(pair) {
            Some(i) => {
                let side = &self.sides[i];
                Searched {
                    curve: &side.edge.curve,
                    at: side.edge.at[side.key.1],
                    tol: side.edge.tol,
                    over: &side.edge.over,
                }
            }
            None => {
                let diagonal = &diagonals[&pair];
                let near = self.vertex.point();
                Searched {
                    curve: &diagonal.curve,
                    at: diagonal.curve.project(near, diagonal.range.0, diagonal.range.1).0,
                    tol: diagonal.tol,
                    over: &diagonal.over,
                }
            }
        }
    }

    /// The triple whose point is where the sides or diagonals `a` and `b` meet.
    fn triple(
        &self,
        a: (usize, usize),
        b: (usize, usize),
        diagonals: &BTreeMap<(usize, usize), Diagonal>,
    ) -> Result<Option<Triple>, Vec<FaceId>> {
        self.met((a, self.curve_of(a, diagonals)), (b, self.curve_of(b, diagonals)))
    }

    /// The triple whose point is where two sides or diagonals meet, each with its curve.
    fn met(
        &self,
        (a, first): ((usize, usize), Searched<'_>),
        (b, second): ((usize, usize), Searched<'_>),
    ) -> Result<Option<Triple>, Vec<FaceId>> {
        match meet(first, second, self.reach) {
            Ok((t, s, gap)) => Ok(Some(Triple {
                point: (first.curve.eval(t) + second.curve.eval(s)) * 0.5,
                tol: larger_tolerance(self.vertex.tolerance(), gap),
                at: BTreeMap::from([(a, t), (b, s)]),
            })),
            Err(beyond) if beyond.is_empty() => Ok(None),
            Err(beyond) => Err(beyond),
        }
    }

    /// The triple of `triangle` near the estimate `near` of it, from all three of its curves: the point where the two that
    /// meet most steeply there meet, through which the third runs within the tolerances.
    fn refined(
        &self,
        triangle: &[usize; 3],
        near: &Triple,
        diagonals: &BTreeMap<(usize, usize), Diagonal>,
    ) -> Result<Option<Triple>, Vec<FaceId>> {
        let curves = pairs(triangle).map(|pair| {
            let curve = self.curve_of(pair, diagonals);
            let at = nearest_around(curve.curve, curve.at, near.point, self.reach).map_or(curve.at, |(t, _)| t);
            (pair, Searched { at, ..curve })
        });
        let tangent = |k: usize| curves[k].1.curve.derivatives(curves[k].1.at, 1).at(1).normalized();
        let mut steepest: Option<(usize, usize, f64)> = None;
        for (a, b) in [(0, 1), (0, 2), (1, 2)] {
            let (Some(along_a), Some(along_b)) = (tangent(a), tangent(b)) else {
                continue;
            };
            let sine = along_a.cross(along_b).length();
            let steeper = steepest.is_none_or(|(_, _, most)| {
                compare_exact(
                    sine,
                    most,
                    "sines between tangents, the largest of which is taken; a tie keeps the first",
                )
                .is_gt()
            });
            if steeper {
                steepest = Some((a, b, sine));
            }
        }
        let Some((a, b, _)) = steepest else {
            return Ok(None);
        };
        let Some(mut triple) = self.met(curves[a], curves[b])? else {
            return Ok(None);
        };
        let (pair, third) = curves[3 - a - b];
        let Some((t, off)) = nearest_around(third.curve, third.at, triple.point, self.reach) else {
            return Ok(None);
        };
        match classify(off, third.tol + curves[a].1.tol + curves[b].1.tol) {
            Comparison::Within => {}
            Comparison::Less | Comparison::Greater => return Ok(None),
        }
        triple.tol = larger_tolerance(triple.tol, off);
        triple.at.insert(pair, t);
        Ok(Some(triple))
    }

    /// (u, v) of the point of `triple` on the offset of the face `i`, from a side or diagonal of that face.
    fn uv_on(&self, i: usize, triple: &Triple, diagonals: &BTreeMap<(usize, usize), Diagonal>) -> Option<Vec2> {
        triple.at.iter().find_map(|(&pair, &t)| {
            let (first, second) = match self.side_of(pair) {
                // Side j is named by the faces j and j + 1, which the pair orders the other way where it closes.
                Some(j) => {
                    let (here, next) = (j, (j + 1) % self.corners.len());
                    let on = self.sides[j].on;
                    ((here, on[0]), (next, on[1]))
                }
                None => {
                    let on = &diagonals[&pair].on;
                    ((pair.0, &on[0]), (pair.1, &on[1]))
                }
            };
            [first, second]
                .into_iter()
                .find(|(face, _)| *face == i)
                .map(|(_, pcurve)| pcurve.eval(t))
        })
    }

    /// The new edge between the faces `pair` through the points of the triples `ends` at its ends, as far as they are
    /// known: the branch of the intersection of their offsets, followed from the one where they cut more steeply and
    /// straight through the one where they are tangent. None where neither is known, the faces are one, the offsets are
    /// tangent at both or do not meet so.
    ///
    /// # Errors
    /// The faces beyond whose regions a point lies.
    fn diagonal(
        &self,
        pair: (usize, usize),
        ends: [Option<&Triple>; 2],
        diagonals: &BTreeMap<(usize, usize), Diagonal>,
    ) -> Result<Option<Diagonal>, Vec<FaceId>> {
        let (i, j) = pair;
        if self.corners[i].face == self.corners[j].face {
            return Ok(None);
        }
        let (a, b) = (self.plans[i], self.plans[j]);
        let mut start: Option<(BranchGuess, f64)> = None;
        let mut through = Vec::new();
        for end in ends.into_iter().flatten() {
            let (Some(uv_a), Some(uv_b)) = (self.uv_on(i, end, diagonals), self.uv_on(j, end, diagonals)) else {
                return Ok(None);
            };
            let outside: Vec<FaceId> = [(i, uv_a), (j, uv_b)]
                .into_iter()
                .filter(|&(face, uv)| !self.holds(face, uv))
                .map(|(face, _)| self.corners[face].face)
                .collect();
            if !outside.is_empty() {
                return Err(outside);
            }
            let (na, nb) = (self.normal(i, uv_a), self.normal(j, uv_b));
            if agree(na, nb, self.reach) {
                through.push(end.point);
                continue;
            }
            let across = na.cross(nb);
            let Some(along) = across.normalized() else {
                continue;
            };
            let guess = BranchGuess {
                point: end.point,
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
        let (Some((guess, _)), Some(region)) = (start, search_region(a, b)) else {
            return Ok(None);
        };
        let tol = floored_tolerance(larger_tolerance(
            self.vertex.tolerance(),
            larger_tolerance(a.deviation, b.deviation),
        ));
        let Ok(Some(found)) = a.surface.branch_near(&b.surface, &region, &guess, &through, tol) else {
            return Ok(None);
        };
        let branch = found.branch;
        let range = (branch.t0, branch.t1);
        Ok(Some(Diagonal {
            on: [
                a.surface.unrolled_pcurve(&branch.pcurve_a, found.at, guess.uv_a),
                b.surface.unrolled_pcurve(&branch.pcurve_b, found.at, guess.uv_b),
            ],
            range,
            tol: floored_tolerance(larger_tolerance(tol, branch.tolerance())),
            over: [self.corners[i].face, self.corners[j].face],
            curve: branch.curve,
        }))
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
    /// new edges `kept` of the face and its edge that leaves. Two pieces that follow each other share a point; any other
    /// two that meet cross.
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
        (0..path.len()).any(|m| {
            (m + 2..path.len()).any(|n| {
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
