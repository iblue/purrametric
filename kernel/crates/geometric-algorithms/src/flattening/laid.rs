//! Meshes and polylines of the patches laid into the flat on the main turn, for drawing the flat: a triangle mesh of a
//! patch given in its parameters, and a polyline along it.
//!
//! **Ends of the main turn.** Every corner is mapped by Φ_f as its parameters continue ([`Flattening::continued`]): a
//! mesh of a patch that winds, whose parameters run over another period than the window of the layout, is mapped
//! without a jump. Its turn coordinate says on which turn it lies. A triangle whose corners lie on several turns is
//! cut where the main turn ends, at the coordinates n ± 1/2, and every piece is moved by R⁻ⁿ onto the main turn. A
//! corner where a side of the triangle meets an end is the point of that side whose coordinate is that of the end, a
//! root along the side in the parameters ([`Roots::find_in_from`]), so that it lies on the end in the flat and on the
//! side of the given triangle in the parameters: whoever holds more per corner (the point in space, the normal)
//! interpolates it between the two corners of that side at the same share. The sides along an end are where the main
//! turn ends, the same line or ray for every patch it runs through.
//!
//! **Pieces of a triangle.** A triangle is clipped to each turn it reaches (Sutherland–Hodgman against the ends of the
//! turn, which do not meet inside it), and the convex piece is split into a fan. Which side of an end a corner lies on
//! is decided by its coordinate, exactly: a corner within rounding of an end gives a sliver on one side or the other,
//! both a valid mesh; a corner made on an end lies on it.
//!
//! **Outline.** The sides of the laid triangles that no other triangle has the other way round, chained into closed
//! loops in the direction of the triangles: the region of the patch on the main turn, to be filled. Where the given
//! mesh closes on a periodic surface its corners lie there twice, so that both sides of that line are outline too,
//! one up and one down; they cancel when the loops are filled even-odd.
//!
//! **Region.** What a mesh covers of the main turn, as polygons ([`Flattening::laid_region`]): its outline without the
//! lines where it only closes on itself. The corners that lie twice there, and the points on a pole, are one in the
//! flat up to the rounding of the map; taken as one, the two sides of such a line run either way between the same
//! corners, so that neither is outline.
//!
//! **Cost** per corner one evaluation of the map and its derivatives; per triangle O(1) and per turn it reaches one
//! clip; per corner made on an end a root search; a corner on an end is made once per turn it bounds (an ordered map of
//! the corners made); the outline and the ends O(s log s) for s sides.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{Box2, Box3, BoxTree, LINEAR_RESOLUTION, Roots, Vec2, compare_exact, largest_exact, smallest_exact};

use super::{Continued, Flattening, PatchMap, Window, turn_of_coordinate};
use crate::Polygon;

/// A mesh of a patch laid into the flat on the main turn ([`Flattening::laid_mesh`]).
///
/// Invariant: `uvs`, `flat`, `turns` and `sources` have one entry per corner; every index of `triangles`, `outline` and
/// `ends` is below their length; `triangles` has three per triangle, in the order of the corners of the triangle they
/// come from, all on one turn; the corner c lies at R^turns[c] of Φ_f at uvs[c] as the parameters continue
/// ([`Flattening::continued`]). Established by [`Flattening::laid_mesh`].
#[derive(Clone, Debug, PartialEq)]
pub struct LaidMesh {
    /// The parameters of each corner, as the given mesh has them: on a side of a given triangle for a corner made
    /// there.
    pub uvs: Vec<Vec2>,
    /// The point of the flat of each corner, on the main turn.
    pub flat: Vec<Vec2>,
    /// Per corner the power k of R that takes Φ_f of its parameters, as they continue, onto its point of the flat: the
    /// turn the piece of its triangle lies on, negated.
    pub turns: Vec<i32>,
    /// Where each corner comes from: the corners a and b of the given mesh and the share w of b, the corner lying at
    /// (1 − w) · a + w · b in the parameters; (i, i, 0) for a corner of the given mesh.
    pub sources: Vec<(u32, u32, f64)>,
    /// Indices into the corners, three per triangle.
    pub triangles: Vec<u32>,
    /// The outline of the laid triangles (module doc): closed chains of corners, each ending at its first.
    pub outline: Vec<Vec<u32>>,
    /// Where the main turn ends: chains of corners along its ends.
    pub ends: Vec<Vec<u32>>,
}

/// Where a corner of a clipped triangle comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Source {
    /// The corner of the given mesh.
    Corner(u32),
    /// The point where the side between two corners of the given mesh (the smaller index first) meets the end between
    /// turn m − 1 and turn m, at the coordinate m − 1/2.
    OnSide(u32, u32, i32),
}

/// A corner of a clipped piece: its source, its turn coordinate, and for a corner made on a side its share along that
/// side from its smaller corner and the end it lies on.
#[derive(Clone, Copy, Debug)]
struct Corner {
    source: Source,
    coordinate: f64,
    share: f64,
    /// The end it lies on, if it lies on one exactly: m for the end at m − 1/2.
    end: Option<i32>,
}

/// The coordinate of the end between turn m − 1 and turn m.
fn end_coordinate(m: i32) -> f64 {
    f64::from(m) - 0.5
}

/// The end a corner whose turn coordinate is `coordinate` lies on exactly, if it lies on one: m for the end at m − 1/2.
fn end_at(coordinate: f64) -> Option<i32> {
    let m = turn_of_coordinate(coordinate);
    match compare_exact(
        coordinate,
        end_coordinate(m),
        "a coordinate against the end of its turn, computed alike",
    ) {
        Ordering::Equal => Some(m),
        Ordering::Less | Ordering::Greater => None,
    }
}

/// The parameters at the share `w` of the way from `a` to `b`.
fn between(a: Vec2, b: Vec2, w: f64) -> Vec2 {
    a + (b - a) * w
}

impl Flattening {
    /// The triangle mesh of patch `f` given by the parameters of its corners and its triangles, laid into the flat on
    /// the main turn (module doc): every corner mapped by Φ_f as its parameters continue, every triangle cut where the
    /// main turn ends, every piece moved onto the main turn.
    ///
    /// # Preconditions
    /// `f` names a patch; every index of `triangles` is below the number of corners; the corners lie in the domain of
    /// the development of the patch, and so does every triangle in its parameters.
    ///
    /// # Cost
    /// See the module; the lists are allocated.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{FlatLane, FlatOrigin, FlatPatch, Flattening};
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::Vec2;
    ///
    /// // The rectangle [0, 4] × [0, 3] of a plane, its sides from corner to corner.
    /// let corners = [Vec2::ZERO, Vec2::new(4.0, 0.0), Vec2::new(4.0, 3.0), Vec2::new(0.0, 3.0)];
    /// let side = |a: Vec2, b: Vec2| FlatLane {
    ///     pcurve: PCurve::Line2(Line2::new(a, b - a)),
    ///     range: (0.0, 1.0),
    ///     backwards: false,
    ///     join: None,
    /// };
    /// let patch = FlatPatch {
    ///     surface: Surface::Plane(Plane::new(Frame::WORLD)),
    ///     against: false,
    ///     loops: vec![(0..4).map(|i| side(corners[i], corners[(i + 1) % 4])).collect()],
    ///     winds: None,
    /// };
    /// let flattening = Flattening::new(vec![patch], Vec::new(), FlatOrigin { patch: 0, uv: Vec2::new(1.0, 1.0) })
    ///     .expect("a plane lies flat");
    /// // One triangle of the plane, which does not go around: laid as it is.
    /// let laid = flattening.laid_mesh(0, &[Vec2::ZERO, Vec2::new(4.0, 0.0), Vec2::new(4.0, 3.0)], &[0, 1, 2]);
    /// assert_eq!(laid.triangles, [0, 1, 2]);
    /// assert!(laid.ends.is_empty());
    /// ```
    pub fn laid_mesh(&self, f: usize, uvs: &[Vec2], triangles: &[u32]) -> LaidMesh {
        let continued: Vec<Continued> = uvs.iter().map(|&uv| self.continued(f, uv)).collect();
        let mut laid = LaidMesh {
            uvs: Vec::new(),
            flat: Vec::new(),
            turns: Vec::new(),
            sources: Vec::new(),
            triangles: Vec::with_capacity(triangles.len()),
            outline: Vec::new(),
            ends: Vec::new(),
        };
        // The pieces of every triangle, each on its turn: their corners one after the other in `pieced`.
        let mut pieces: Vec<(i32, std::ops::Range<usize>)> = Vec::with_capacity(triangles.len() / 3);
        let mut pieced: Vec<Corner> = Vec::with_capacity(triangles.len());
        // The corners made on sides, by side and end: their shares, the same for every triangle along the side.
        let mut shares: BTreeMap<Source, f64> = BTreeMap::new();
        for t in triangles.as_chunks::<3>().0 {
            let triangle: Vec<Corner> = t
                .iter()
                .map(|&i| {
                    let coordinate = continued[i as usize].coordinate;
                    Corner {
                        source: Source::Corner(i),
                        coordinate,
                        share: 0.0,
                        end: end_at(coordinate),
                    }
                })
                .collect();
            let coordinates = triangle.iter().map(|c| c.coordinate);
            let lowest = smallest_exact(
                coordinates.clone(),
                f64::INFINITY,
                "the coordinates of the corners of one triangle, the least taken",
            );
            let highest = largest_exact(
                coordinates,
                f64::NEG_INFINITY,
                "the coordinates of the corners of one triangle, the largest taken",
            );
            for n in turn_of_coordinate(lowest)..=turn_of_coordinate(highest) {
                let mut crossing =
                    |a: &Corner, b: &Corner, m: i32| self.crossing(f, uvs, &continued, &mut shares, a, b, m);
                let piece = clipped(&triangle, n, &mut crossing);
                if piece.len() >= 3 {
                    pieces.push((n, pieced.len()..pieced.len() + piece.len()));
                    pieced.extend(piece);
                }
            }
        }
        // Every corner of the given mesh keeps its index, on the first turn a piece takes it on (its own where none
        // does), so that a mesh that is not cut is laid as it is given; every other corner follows.
        let mut first_turn: Vec<Option<i32>> = vec![None; uvs.len()];
        for (n, range) in &pieces {
            for c in &pieced[range.clone()] {
                if let Source::Corner(i) = c.source {
                    first_turn[i as usize].get_or_insert(*n);
                }
            }
        }
        let mut made: BTreeMap<(Source, i32), u32> = BTreeMap::new();
        for (i, at) in continued.iter().enumerate() {
            let n = first_turn[i].unwrap_or_else(|| turn_of_coordinate(at.coordinate));
            made.insert((Source::Corner(i as u32), n), i as u32);
            laid.uvs.push(uvs[i]);
            laid.flat.push(self.turns.power(-n).apply(at.point));
            laid.turns.push(-n);
            laid.sources.push((i as u32, i as u32, 0.0));
        }
        let mut ends: Vec<[u32; 2]> = Vec::new();
        for (n, range) in pieces {
            let piece = &pieced[range];
            let corners: Vec<u32> = piece
                .iter()
                .map(|c| {
                    *made.entry((c.source, n)).or_insert_with(|| {
                        let (a, b, w, uv, at) = match c.source {
                            Source::Corner(i) => (i, i, 0.0, uvs[i as usize], continued[i as usize]),
                            Source::OnSide(a, b, _) => {
                                let uv = between(uvs[a as usize], uvs[b as usize], c.share);
                                (a, b, c.share, uv, self.continued(f, uv))
                            }
                        };
                        laid.uvs.push(uv);
                        laid.flat.push(self.turns.power(-n).apply(at.point));
                        laid.turns.push(-n);
                        laid.sources.push((a, b, w));
                        (laid.uvs.len() - 1) as u32
                    })
                })
                .collect();
            for k in 1..corners.len() - 1 {
                laid.triangles.extend([corners[0], corners[k], corners[k + 1]]);
            }
            for k in 0..piece.len() {
                let (a, b) = (&piece[k], &piece[(k + 1) % piece.len()]);
                if a.end.is_some() && a.end == b.end {
                    ends.push([corners[k], corners[(k + 1) % piece.len()]]);
                }
            }
        }
        laid.outline = chained(&outline_sides(&laid.triangles));
        laid.ends = chained(&ends);
        laid
    }

    /// The region the triangle mesh `uvs`, `triangles` of patch `f` covers on the main turn (module doc), as closed
    /// polygons: a point lies in it where it lies inside an odd number of them. Corners within [`LINEAR_RESOLUTION`] of
    /// each other in the flat are one. Only the boundary of the mesh tells the region, so that a triangulation of its
    /// boundary alone serves as well as a fine mesh.
    ///
    /// # Parameters
    /// - `f`: the patch.
    /// - `uvs`: the parameters of the corners of the mesh, as for [`Flattening::laid_mesh`].
    /// - `triangles`: its triangles, three indices into `uvs` each.
    ///
    /// # Returns
    /// The polygons, the region on the left of their sides where the triangles lie counterclockwise in the flat; none
    /// of their sides may be split.
    ///
    /// # Preconditions
    /// As for [`Flattening::laid_mesh`].
    ///
    /// # Cost
    /// That of [`Flattening::laid_mesh`], and O(c log c) for the c corners laid.
    pub fn laid_region(&self, f: usize, uvs: &[Vec2], triangles: &[u32]) -> Vec<Polygon> {
        let laid = self.laid_mesh(f, uvs, triangles);
        let at = |p: Vec2| Box3::from_points([p.with_z(0.0)]);
        let tree = BoxTree::new(laid.flat.iter().map(|&p| at(p).expanded(LINEAR_RESOLUTION)).collect());
        let mut near = Vec::new();
        let mut first: Vec<u32> = Vec::with_capacity(laid.flat.len());
        for (i, &p) in laid.flat.iter().enumerate() {
            tree.query_into(&at(p), &mut near);
            let earlier = near
                .iter()
                .find(|&&k| k < i && laid.flat[k].coincides(p, LINEAR_RESOLUTION));
            first.push(earlier.map_or(i as u32, |&k| first[k]));
        }
        let joined: Vec<u32> = laid.triangles.iter().map(|&c| first[c as usize]).collect();
        chained(&outline_sides(&joined))
            .into_iter()
            .map(|chain| {
                // A closed chain ends at its first corner, which the polygon has once.
                let points: Vec<Vec2> = chain[..chain.len() - 1]
                    .iter()
                    .map(|&c| laid.flat[c as usize])
                    .collect();
                Polygon {
                    splittable: vec![false; points.len()],
                    points,
                }
            })
            .collect()
    }

    /// The corner where the side of a piece from `a` to `b`, whose coordinates lie on either side of the end m (at
    /// m − 1/2), meets it: on the side of the given triangle the two lie on, at the share of it from its smaller corner
    /// where the coordinate of Φ_f along it, in the parameters, is that of the end. The share is found once per side
    /// and end and kept in `shares`, so that every triangle along the side has the same corner.
    #[allow(
        clippy::too_many_arguments,
        reason = "the patch, its corners mapped and the shares found are the state of one mesh laid"
    )]
    fn crossing(
        &self,
        f: usize,
        uvs: &[Vec2],
        continued: &[Continued],
        shares: &mut BTreeMap<Source, f64>,
        a: &Corner,
        b: &Corner,
        m: i32,
    ) -> Corner {
        // A side the first end cut runs on along the side of the triangle its corner made there lies on: the sides
        // along an end do not meet another end.
        let (x, y) = match (a.source, b.source) {
            (Source::Corner(i), Source::Corner(j)) => (i.min(j), i.max(j)),
            (Source::OnSide(i, j, _), _) | (_, Source::OnSide(i, j, _)) => (i, j),
        };
        let (from, to) = (uvs[x as usize], uvs[y as usize]);
        let end = end_coordinate(m);
        // The share of a corner along the side, and the value and the derivative there of the coordinate less the
        // end's; a corner made on another end has no slope at hand, which only costs the search a step.
        let bound = |c: &Corner| match c.source {
            Source::Corner(i) => {
                let share = if i == x { 0.0 } else { 1.0 };
                (share, (c.coordinate - end, continued[i as usize].slope.dot(to - from)))
            }
            Source::OnSide(..) => (c.share, (c.coordinate - end, 0.0)),
        };
        let source = Source::OnSide(x, y, m);
        let share = *shares.entry(source).or_insert_with(|| {
            let (lower, upper) = match compare_exact(bound(a).0, bound(b).0, "shares along one side, as made") {
                Ordering::Greater => (bound(b), bound(a)),
                Ordering::Less | Ordering::Equal => (bound(a), bound(b)),
            };
            let along = |w: f64| {
                let at = self.continued(f, between(from, to, w));
                (at.coordinate - end, at.slope.dot(to - from))
            };
            Roots::find_in_from(along, lower, upper, 0.0)
                .expect("the coordinate along a side within the domain of the map is finite")
        });
        Corner {
            source,
            coordinate: end_coordinate(m),
            share,
            end: Some(m),
        }
    }

    /// The polyline of patch `f` through the parameters `uvs`, laid into the flat on the main turn (module doc): every
    /// point mapped by Φ_f as its parameters continue, the polyline cut where it crosses an end of the main turn, each
    /// part moved onto the main turn. One part where it does not cross an end.
    ///
    /// # Preconditions
    /// `f` names a patch; the points, and the segments between them in the parameters, lie in the domain of the
    /// development of the patch.
    ///
    /// # Cost
    /// O(points) evaluations of the map; per crossing a root search; the parts are allocated.
    pub fn laid_polyline(&self, f: usize, uvs: &[Vec2]) -> Vec<Vec<Vec2>> {
        let mut parts: Vec<Vec<Vec2>> = Vec::new();
        let mut current: Vec<Vec2> = Vec::new();
        let mut before: Option<(Vec2, Continued, i32)> = None;
        for &uv in uvs {
            let at = self.continued(f, uv);
            let n = turn_of_coordinate(at.coordinate);
            if let Some((from, previous, m)) = before {
                // Every end the segment crosses ends a part and starts the next, at the point of the segment there.
                let step = if n > m { 1 } else { -1 };
                let mut turn = m;
                while turn != n {
                    let end = if step > 0 { turn + 1 } else { turn };
                    let e = end_coordinate(end);
                    let along = |w: f64| {
                        let c = self.continued(f, between(from, uv, w));
                        (c.coordinate - e, c.slope.dot(uv - from))
                    };
                    let w = Roots::find_in_from(
                        along,
                        (0.0, (previous.coordinate - e, 0.0)),
                        (1.0, (at.coordinate - e, 0.0)),
                        0.0,
                    )
                    .expect("the coordinate along a segment within the domain of the map is finite");
                    let crossing = self.continued(f, between(from, uv, w)).point;
                    current.push(self.turns.power(-turn).apply(crossing));
                    parts.push(std::mem::take(&mut current));
                    turn += step;
                    current.push(self.turns.power(-turn).apply(crossing));
                }
            }
            current.push(self.turns.power(-n).apply(at.point));
            before = Some((uv, at, n));
        }
        parts.push(current);
        parts
    }

    /// The box of the main turn: of the polylines of the loops of the patches laid onto it
    /// ([`Flattening::laid_polyline`]).
    pub(super) fn main_turn_extent(&self) -> Box2 {
        (0..self.patches.len())
            .flat_map(|f| {
                self.regions[f]
                    .loops()
                    .iter()
                    .flat_map(move |lp| self.laid_polyline(f, lp))
            })
            .map(Box2::from_points)
            .reduce(|a, b| a.union(&b))
            .expect("a flattening has a patch")
    }
}

/// The part of the convex polygon `polygon` on turn `n`: clipped against the end below it (keeping the coordinates from
/// n − 1/2 on) and the end above it (keeping those below n + 1/2), the corners where a side crosses an end made by
/// `crossing`.
fn clipped(polygon: &[Corner], n: i32, crossing: &mut impl FnMut(&Corner, &Corner, i32) -> Corner) -> Vec<Corner> {
    let low = clipped_at(polygon, n, Ordering::Greater, crossing);
    clipped_at(&low, n + 1, Ordering::Less, crossing)
}

/// The part of `polygon` on the side `keep` of the end m (at the coordinate m − 1/2), the end itself included
/// (Sutherland–Hodgman): a corner on the end belongs to both turns it bounds.
fn clipped_at(
    polygon: &[Corner],
    m: i32,
    keep: Ordering,
    crossing: &mut impl FnMut(&Corner, &Corner, i32) -> Corner,
) -> Vec<Corner> {
    let side = |c: &Corner| match c.end {
        Some(on) if on == m => Ordering::Equal,
        _ => compare_exact(
            c.coordinate,
            end_coordinate(m),
            "a corner against an end of the main turn: either side gives a valid clip",
        ),
    };
    let inside = |c: &Corner| side(c) != keep.reverse();
    let mut kept = Vec::with_capacity(polygon.len() + 1);
    for k in 0..polygon.len() {
        let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
        if inside(&a) {
            kept.push(a);
        }
        if inside(&a) != inside(&b) && side(&a) != Ordering::Equal && side(&b) != Ordering::Equal {
            kept.push(crossing(&a, &b, m));
        }
    }
    kept
}

impl PatchMap {
    /// The polyline through the parameters `uvs` of the patch of this map as it is laid out: cut where it crosses a
    /// line where windows meet for a patch that winds, each part moved into the window and mapped. One part for a patch
    /// that does not wind.
    pub(super) fn layout_polyline(&self, uvs: &[Vec2]) -> Vec<Vec<Vec2>> {
        let Some(window) = self.window else {
            return vec![uvs.iter().map(|&uv| self.point(uv)).collect()];
        };
        let mut parts: Vec<Vec<Vec2>> = Vec::new();
        let mut current: Vec<Vec2> = Vec::new();
        for (i, &uv) in uvs.iter().enumerate() {
            let m = window.copy_of(uv.component(window.axis));
            if i > 0 {
                let previous = uvs[i - 1];
                let from = window.copy_of(previous.component(window.axis));
                // Every line the segment crosses ends a part and starts the next, at the point of the segment there.
                let step: i64 = if m > from { 1 } else { -1 };
                let mut copy = from;
                while copy != m {
                    let line = if step > 0 { copy + 1 } else { copy };
                    let (ua, ub) = (along_uv(previous, &window), along_uv(uv, &window));
                    let at = previous + (uv - previous) * ((window.line(line) - ua) / (ub - ua));
                    let at = at.with_component(window.axis, window.line(line));
                    current.push(self.point(window.moved(at, copy)));
                    parts.push(std::mem::take(&mut current));
                    copy += step;
                    current.push(self.point(window.moved(at, copy)));
                }
            }
            current.push(self.point(window.moved(uv, m)));
        }
        parts.push(current);
        parts
    }
}

/// The sides of the triangles `triangles` (three corners each) that no triangle has the other way round, each in the
/// direction of its triangle, in the order of the triangles. A side that several triangles have is outline as often as
/// more of them have it one way than the other, so that as many sides of the outline leave every corner as reach it.
fn outline_sides(triangles: &[u32]) -> Vec<[u32; 2]> {
    let sides = |t: &[u32; 3]| [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]];
    let mut open: BTreeMap<[u32; 2], usize> = BTreeMap::new();
    for side in triangles.as_chunks::<3>().0.iter().flat_map(sides) {
        *open.entry(side).or_default() += 1;
    }
    let mut outline = Vec::new();
    for [a, b] in triangles.as_chunks::<3>().0.iter().flat_map(sides) {
        // A side between one corner and itself runs either way at once.
        let against = open.get(&[b, a]).copied().unwrap_or(0);
        let along = open.get_mut(&[a, b]).expect("every side was counted");
        if a != b && *along > against {
            *along -= 1;
            outline.push([a, b]);
        }
    }
    outline
}

/// The directed sides `sides` chained where one ends at the corner the next starts at, each side once: first the chains
/// that start at a corner no side ends at, then the closed ones, which end at their first corner. Where several sides
/// leave a corner, the first unused in the order given goes on.
///
/// # Cost
/// O(s log s) for s sides.
fn chained(sides: &[[u32; 2]]) -> Vec<Vec<u32>> {
    let mut leaving: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (s, side) in sides.iter().enumerate() {
        leaving.entry(side[0]).or_default().push(s);
    }
    let ends: BTreeSet<u32> = sides.iter().map(|side| side[1]).collect();
    let open = (0..sides.len()).filter(|&s| !ends.contains(&sides[s][0]));
    let mut used = vec![false; sides.len()];
    let mut chains = Vec::new();
    for first in open.chain(0..sides.len()) {
        if used[first] {
            continue;
        }
        let mut chain = vec![sides[first][0]];
        let mut at = first;
        loop {
            used[at] = true;
            let end = sides[at][1];
            chain.push(end);
            match leaving
                .get(&end)
                .and_then(|next| next.iter().copied().find(|&n| !used[n]))
            {
                Some(next) => at = next,
                None => break,
            }
        }
        chains.push(chain);
    }
    chains
}

/// The parameter of `uv` along the axis of the window.
fn along_uv(uv: Vec2, window: &Window) -> f64 {
    uv.component(window.axis)
}

impl Window {
    /// The line start + m · period.
    fn line(&self, m: i64) -> f64 {
        self.start + m as f64 * self.period
    }

    /// The copy of the window that holds the parameter `t` along the axis: m with start + m · period ≤ t <
    /// start + (m + 1) · period.
    fn copy_of(&self, t: f64) -> i64 {
        ((t - self.start) / self.period).floor() as i64
    }

    /// `uv` of the copy m of the window moved into the window.
    fn moved(&self, uv: Vec2, m: i64) -> Vec2 {
        uv.with_component(self.axis, uv.component(self.axis) - m as f64 * self.period)
    }
}
