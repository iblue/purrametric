//! Meshes and polylines of the patches laid into the flat on the main turn, for drawing the flat: a triangle mesh of a
//! patch given in its parameters, and a polyline along it, mapped by Φ_f.
//!
//! **The window.** A patch that winds lies on the main turn over one period, its window ([`Flattening::new`] chooses
//! it); one period on lies on the next turn. A mesh of such a patch, whose parameters run over another period (that
//! of its surface, where the mesh closes), is cut at the lines where windows meet, u = start + m · period (or v), and
//! every piece is moved by whole periods into the window before it is mapped. The cut runs through the mesh as a
//! straight line in the parameter plane; the sides along it are where the main turn ends and the next begins. A patch
//! that does not wind is mapped as it is.
//!
//! **Pieces of a triangle.** A triangle reaching over a line is clipped to each window it reaches (Sutherland–Hodgman
//! against the two lines of the window, which are parallel, so that every new corner lies on a side of the
//! triangle), and the convex piece is split into a fan. A new corner is the point of a side of the triangle at the
//! line, so that whoever holds more per corner (the point in space, the normal) interpolates it between the two
//! corners of that side. Which side of a line a corner lies on is decided exactly: a corner within rounding of the
//! line gives a sliver on one side or the other, both a valid mesh.
//!
//! **Outline.** The sides of the laid triangles that no other triangle has the other way round, chained into closed
//! loops in the direction of the triangles: the region of the patch on the main turn, to be filled. Where the given
//! mesh closes on a periodic surface its corners lie there twice, so that both sides of that line are outline too,
//! one up and one down; they cancel when the loops are filled even-odd.
//!
//! **Cost** per triangle O(1) and per window it reaches one clip; a corner on a line is made once per window it
//! bounds (an ordered map of the corners made); the outline and the cuts O(s log s) for s sides.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{Vec2, compare_exact};

use super::{Flattening, PatchMap, Window};

/// A mesh of a patch laid into the flat on the main turn ([`Flattening::laid_mesh`]).
///
/// Invariant: `uvs`, `flat` and `sources` have one entry per corner; every index of `triangles`, `outline` and `cuts`
/// is below their length; `triangles` has three per triangle, in the order of the corners of the triangle they come
/// from. Established by [`Flattening::laid_mesh`].
#[derive(Clone, Debug, PartialEq)]
pub struct LaidMesh {
    /// The parameters of each corner, within the window of a patch that winds.
    pub uvs: Vec<Vec2>,
    /// The point of the flat of each corner, on the main turn.
    pub flat: Vec<Vec2>,
    /// Where each corner comes from: the corners a and b of the given mesh and the share w of b, the corner lying at
    /// (1 − w) · a + w · b; (i, i, 0) for a corner of the given mesh.
    pub sources: Vec<(u32, u32, f64)>,
    /// Indices into the corners, three per triangle.
    pub triangles: Vec<u32>,
    /// The outline of the laid triangles (module doc): closed chains of corners, each ending at its first.
    pub outline: Vec<Vec<u32>>,
    /// Where the main turn ends at the window of a patch that winds: chains of corners along the lines.
    pub cuts: Vec<Vec<u32>>,
}

/// Where a corner of a clipped triangle comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Source {
    /// The corner of the given mesh.
    Corner(u32),
    /// The point where the side between two corners of the given mesh (the smaller index first) meets the line
    /// start + m · period.
    OnSide(u32, u32, i64),
}

/// A corner of a clipped piece: its parameters as given (before the move into the window) and its source.
#[derive(Clone, Copy, Debug)]
struct Corner {
    uv: Vec2,
    source: Source,
    /// The line it lies on, if it lies on one: m for start + m · period.
    line: Option<i64>,
}

impl Flattening {
    /// The triangle mesh of patch `f` given by the parameters of its corners and its triangles, laid into the flat on
    /// the main turn (module doc): cut where windows meet for a patch that winds, every piece moved into the window,
    /// each corner mapped by Φ_f.
    ///
    /// # Preconditions
    /// `f` names a patch; every index of `triangles` is below the number of corners; the corners lie in the domain of
    /// the development of the patch.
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
    /// // One triangle of the plane, which does not wind: laid as it is.
    /// let laid = flattening.laid_mesh(0, &[Vec2::ZERO, Vec2::new(4.0, 0.0), Vec2::new(4.0, 3.0)], &[0, 1, 2]);
    /// assert_eq!(laid.triangles, [0, 1, 2]);
    /// assert!(laid.cuts.is_empty());
    /// ```
    pub fn laid_mesh(&self, f: usize, uvs: &[Vec2], triangles: &[u32]) -> LaidMesh {
        let map = &self.maps[f];
        let mut laid = LaidMesh {
            uvs: Vec::new(),
            flat: Vec::new(),
            sources: Vec::new(),
            triangles: Vec::with_capacity(triangles.len()),
            outline: Vec::new(),
            cuts: Vec::new(),
        };
        let Some(window) = map.window else {
            laid.uvs = uvs.to_vec();
            laid.flat = uvs.iter().map(|&uv| map.point(uv)).collect();
            laid.sources = (0..uvs.len() as u32).map(|i| (i, i, 0.0)).collect();
            laid.triangles = triangles.to_vec();
            laid.outline = chained(&outline_sides(&laid.triangles));
            return laid;
        };
        let mut cuts: Vec<[u32; 2]> = Vec::new();
        let mut made: BTreeMap<(Source, i64), u32> = BTreeMap::new();
        for t in triangles.as_chunks::<3>().0 {
            let triangle: Vec<Corner> = t
                .iter()
                .map(|&i| Corner {
                    uv: uvs[i as usize],
                    source: Source::Corner(i),
                    line: window.line_of(uvs[i as usize]),
                })
                .collect();
            let along = |c: &Corner| c.uv.component(window.axis);
            let lowest = triangle.iter().map(along).fold(f64::INFINITY, |a, b| {
                pm_numerics::smaller_exact(a, b, "the parameters of the corners of one triangle, the least taken")
            });
            let highest = triangle.iter().map(along).fold(f64::NEG_INFINITY, |a, b| {
                pm_numerics::larger_exact(a, b, "the parameters of the corners of one triangle, the largest taken")
            });
            for m in window.copy_of(lowest)..=window.copy_of(highest) {
                let piece = window.clipped(&triangle, m);
                if piece.len() < 3 {
                    continue;
                }
                let mut index = |c: &Corner, laid: &mut LaidMesh| -> u32 {
                    *made.entry((c.source, m)).or_insert_with(|| {
                        let uv = window.moved(c.uv, m);
                        laid.uvs.push(uv);
                        laid.flat.push(map.point(uv));
                        laid.sources.push(match c.source {
                            Source::Corner(i) => (i, i, 0.0),
                            Source::OnSide(a, b, _) => {
                                let (ua, ub) = (along_uv(uvs[a as usize], &window), along_uv(uvs[b as usize], &window));
                                (
                                    a,
                                    b,
                                    (window.line(c.line.expect("a corner on a side lies on a line")) - ua) / (ub - ua),
                                )
                            }
                        });
                        (laid.uvs.len() - 1) as u32
                    })
                };
                let corners: Vec<u32> = piece.iter().map(|c| index(c, &mut laid)).collect();
                for k in 1..corners.len() - 1 {
                    laid.triangles.extend([corners[0], corners[k], corners[k + 1]]);
                }
                for k in 0..piece.len() {
                    let (a, b) = (&piece[k], &piece[(k + 1) % piece.len()]);
                    if a.line.is_some() && a.line == b.line {
                        cuts.push([corners[k], corners[(k + 1) % piece.len()]]);
                    }
                }
            }
        }
        laid.outline = chained(&outline_sides(&laid.triangles));
        laid.cuts = chained(&cuts);
        laid
    }

    /// The polyline of patch `f` through the parameters `uvs`, laid into the flat on the main turn: cut where it
    /// crosses a line where windows meet for a patch that winds (module doc), each part moved into the window and
    /// mapped by Φ_f. One part for a patch that does not wind.
    ///
    /// # Preconditions
    /// `f` names a patch; the points lie in the domain of the development of the patch.
    ///
    /// # Cost
    /// O(points); the parts are allocated.
    pub fn laid_polyline(&self, f: usize, uvs: &[Vec2]) -> Vec<Vec<Vec2>> {
        self.maps[f].laid_polyline(uvs)
    }
}

impl PatchMap {
    /// [`Flattening::laid_polyline`] on the patch of this map.
    pub(super) fn laid_polyline(&self, uvs: &[Vec2]) -> Vec<Vec<Vec2>> {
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
/// direction of its triangle, in the order of the triangles.
fn outline_sides(triangles: &[u32]) -> Vec<[u32; 2]> {
    let sides = |t: &[u32; 3]| [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]];
    let all: BTreeSet<[u32; 2]> = triangles.as_chunks::<3>().0.iter().flat_map(sides).collect();
    triangles
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(sides)
        .filter(|&[a, b]| !all.contains(&[b, a]))
        .collect()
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

    /// The line `uv` lies on exactly, if it lies on one.
    fn line_of(&self, uv: Vec2) -> Option<i64> {
        let t = uv.component(self.axis);
        let m = self.copy_of(t);
        match compare_exact(
            t,
            self.line(m),
            "a parameter against the start of its copy of the window, computed alike",
        ) {
            Ordering::Equal => Some(m),
            Ordering::Less | Ordering::Greater => None,
        }
    }

    /// `uv` of the copy m of the window moved into the window.
    fn moved(&self, uv: Vec2, m: i64) -> Vec2 {
        uv.with_component(self.axis, uv.component(self.axis) - m as f64 * self.period)
    }

    /// The part of the convex polygon `polygon` in the copy m of the window, clipped against its two lines.
    fn clipped(&self, polygon: &[Corner], m: i64) -> Vec<Corner> {
        let low = self.clipped_at(polygon, m, Ordering::Greater);
        self.clipped_at(&low, m + 1, Ordering::Less)
    }

    /// The part of `polygon` on the side `keep` of the line m, the line itself included (Sutherland–Hodgman).
    fn clipped_at(&self, polygon: &[Corner], m: i64, keep: Ordering) -> Vec<Corner> {
        let line = self.line(m);
        let side = |c: &Corner| match c.line {
            Some(on) if on == m => Ordering::Equal,
            _ => compare_exact(
                c.uv.component(self.axis),
                line,
                "a corner against a line of the windows: either side gives a valid clip",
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
                kept.push(self.crossing(&a, &b, m));
            }
        }
        kept
    }

    /// The point where the side from `a` to `b`, which lie on both sides of the line m, meets it. Both lie on one side
    /// of the given triangle, whose corners name the point.
    fn crossing(&self, a: &Corner, b: &Corner, m: i64) -> Corner {
        let (ua, ub) = (a.uv.component(self.axis), b.uv.component(self.axis));
        let line = self.line(m);
        let uv = (a.uv + (b.uv - a.uv) * ((line - ua) / (ub - ua))).with_component(self.axis, line);
        // A side that the first line cut runs on along the side of the triangle its corner made there lies on: the
        // sides along that line are parallel to the second and cross no line.
        let (x, y) = match (a.source, b.source) {
            (Source::Corner(i), Source::Corner(j)) => (i, j),
            (Source::OnSide(i, j, _), _) | (_, Source::OnSide(i, j, _)) => (i, j),
        };
        Corner {
            uv,
            source: Source::OnSide(x.min(y), x.max(y), m),
            line: Some(m),
        }
    }
}
