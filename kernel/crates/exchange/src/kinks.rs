//! B-spline surfaces that are only C1 where a file gives them a double knot: the kernel holds a NURBS as C2 at least,
//! and shows a tangent transition with a jump of curvature as an edge. A face on such a surface becomes one face per
//! strip between two kinks, with edges along the kinks, and the edges of its bounds get vertices where they cross a
//! kink. A file may write a chamfer so, a ruled surface linear across and cubic along.
//!
//! The division happens on the description of the solids, before the import. The strips keep the parameters of the
//! surface of the file, so that a point on two strips has the same (u, v) on both.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Curve, CurveEval, KnotVector, Line, NurbsCurve, NurbsError, NurbsSurface, Surface, SurfaceEval, insert_knot,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, classify, compare_exact, part_bound, smaller_exact,
    total_order_key,
};
use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySpec};
use pm_topology::{Direction, Facing};

use crate::step::{StepError, same_knot, same_weight};

/// How many samples of an edge per strip of a surface look for its crossings of the kinks. Eight, so that an edge
/// running across a strip once shows the sign change of its side at every kink, and an edge that wanders back and
/// forth across a kink within an eighth of a strip is the only one that goes unseen; no file of the library has one.
const SAMPLES_PER_STRIP: usize = 8;

/// How many halvings refine a crossing of a kink at most: enough to go from the sample interval to the parameter
/// resolution of a double.
const CROSSING_HALVINGS: usize = 64;

/// One B-spline surface of a file with kinks along v, in the coordinates of the kernel.
#[derive(Clone, Debug)]
pub(crate) struct KinkedSurface {
    /// The strips in the order of v. Invariant: more than one where the surface is closed.
    strips: Vec<Strip>,
    /// The kinks between them: where the surface is closed `kinks[j]` is the lower one of strip j, the last strip
    /// ending on `kinks[0]`; otherwise `kinks[j]` lies between the strips j and j + 1.
    kinks: Vec<Curve>,
    /// The curves of the edges along the kinks: a line where the surface is ruled, as the kernel holds a straight
    /// edge. Rising in the same direction as `kinks`, whose parameter is that of the surface and which [`Self::side`]
    /// needs for it.
    kink_edges: Vec<Curve>,
    /// Whether the surface is closed along v.
    closed: bool,
    /// How far an edge may pass beside each kink and still cross it: the narrower extent of the strips beside it. A
    /// bound, not a tolerance: the bounds of a face in a file may lie beside its surface by more than any tolerance,
    /// and the bound stays below the distance to the far side of a closed surface.
    reach: Vec<f64>,
}

/// A strip of a surface between two kinks, or between a kink and the end of the surface.
#[derive(Clone, Debug)]
struct Strip {
    /// The strip with the parameters of the surface of the file.
    surface: Surface,
    /// Its range in the parameter plane.
    range: Box2,
}

/// A shell of a boundary description, where the faces read from it go: the shell `shell` of the solid `solid`, or the
/// one shell of the sheet `sheet` (indices in [`BoundarySpec::solids`] and [`BoundarySpec::sheets`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShellPlace {
    /// A shell of a solid.
    Solid {
        /// The index of the solid.
        solid: usize,
        /// The index of the shell in the solid, 0 for the outer one.
        shell: usize,
    },
    /// The shell of a sheet.
    Sheet(usize),
}

impl ShellPlace {
    /// The faces of this shell in `spec`.
    ///
    /// # Preconditions
    /// The indices refer to a solid and its shell, or a sheet, of `spec`.
    pub(crate) fn faces(self, spec: &mut BoundarySpec) -> &mut Vec<BoundaryFace> {
        match self {
            ShellPlace::Solid { solid, shell } => &mut spec.solids[solid].shells[shell],
            ShellPlace::Sheet(sheet) => &mut spec.sheets[sheet],
        }
    }
}

/// A face on a surface with kinks, kept apart until the edges of the description are complete.
#[derive(Clone, Debug)]
pub(crate) struct KinkedFace {
    /// The instance of the face in the file, for the errors.
    pub number: u64,
    /// The shell the face belongs to.
    pub shell: ShellPlace,
    /// The surface.
    pub surface: KinkedSurface,
    /// Whether the normal of the surface points out of the material.
    pub facing: Facing,
    /// The loops, as in [`BoundaryFace::loops`].
    pub loops: Vec<Vec<(usize, Direction)>>,
    /// The points that bound the face, as in [`BoundaryFace::points`].
    pub points: Vec<Vec3>,
}

/// The net of a B-spline surface as a file gives it, after the removal of the knots that could go.
///
/// Invariant: `rows` are n lines of m points along v; `weights` empty or of the same shape; the knots have
/// n + `u_degree` + 1 and m + `v_degree` + 1 values. Established by the reader.
pub(crate) struct SplineNet<'a> {
    /// The degree across.
    pub u_degree: usize,
    /// The degree along.
    pub v_degree: usize,
    /// The knots across.
    pub u_knots: &'a [f64],
    /// The knots along.
    pub v_knots: &'a [f64],
    /// Whether the file calls the direction along closed.
    pub v_closed: bool,
    /// The control points.
    pub rows: &'a [Vec<Vec3>],
    /// The weights.
    pub weights: &'a [Vec<f64>],
}

/// The largest multiplicity the kernel allows an inner knot of a spline of `degree`, at least C2.
pub(crate) fn allowed_multiplicity(degree: usize) -> usize {
    degree.saturating_sub(2)
}

impl SplineNet<'_> {
    /// The range along v in which the spline is defined, and whether it is closed in the unclamped form of STEP, the
    /// last control points repeating the first: then the knots go on beyond both ends of the range.
    fn v_form(&self) -> ((usize, usize), bool) {
        let (p, m) = (self.v_degree, self.rows.first().map_or(0, Vec::len));
        let clamped = same_knot(self.v_knots[0], self.v_knots[p]);
        ((p, m), self.v_closed && !clamped)
    }

    /// The distinct knots along v that the kernel cannot hold: inner knots of too high a multiplicity, and both ends
    /// of a closed direction whose knots repeat there too often to be smooth around the closing.
    ///
    /// # Cost
    /// O(knots).
    fn v_kinks(&self) -> Vec<f64> {
        let ((first, end), closed) = self.v_form();
        let allowed = allowed_multiplicity(self.v_degree);
        let mut kinks = Vec::new();
        let mut i = 0;
        while i < self.v_knots.len() {
            let mut m = 1;
            while i + m < self.v_knots.len() && same_knot(self.v_knots[i + m], self.v_knots[i]) {
                m += 1;
            }
            let last = i + m - 1;
            let inner = last > first && i < end;
            let at_the_ends = closed && ((i..=last).contains(&first) || (i..=last).contains(&end));
            if (inner || at_the_ends) && m > allowed {
                kinks.push(self.v_knots[i]);
            }
            i += m;
        }
        kinks
    }

    /// Whether the kernel cannot hold this surface as one NURBS because of its knots along v.
    pub(crate) fn has_kinks(&self) -> bool {
        let ((first, end), closed) = self.v_form();
        if self.v_knots.len() != end + self.v_degree + 1 || end <= first {
            return false;
        }
        let kinks = self.v_kinks();
        if closed {
            // A closed direction with kinks only inside keeps failing in the reader, which names the reason.
            same_knot_in(&kinks, self.v_knots[first])
        } else {
            !kinks.is_empty()
        }
    }

    /// The strips of the surface and the kinks between them.
    ///
    /// # Preconditions
    /// [`SplineNet::has_kinks`].
    ///
    /// # Errors
    /// [`StepError::Unsupported`] for a closed direction with fewer than two kinks (a single strip would touch itself
    /// along an edge, which the kernel does not have) or whose ends do not agree; [`StepError::Nurbs`] for knots that
    /// break the rules of the kernel across.
    ///
    /// # Cost
    /// O(rows · m) per knot inserted, O(rows · m) per strip for its points.
    pub(crate) fn split(&self, number: u64) -> Result<KinkedSurface, StepError> {
        let ((first, end), closed) = self.v_form();
        let p = self.v_degree;
        let rational = !self.weights.is_empty();
        let mut lines: Vec<Vec<(Vec3, f64)>> = self
            .rows
            .iter()
            .enumerate()
            .map(|(r, row)| {
                row.iter()
                    .enumerate()
                    .map(|(c, &q)| {
                        let w = if rational { self.weights[r][c] } else { 1.0 };
                        (q * w, w)
                    })
                    .collect()
            })
            .collect();
        let kinks = self.v_kinks();
        let (domain_start, domain_end) = (self.v_knots[first], self.v_knots[end]);
        if closed && kinks.iter().filter(|&&k| !same_knot(k, domain_end)).count() < 2 {
            return Err(StepError::Unsupported(
                number,
                "a closed B-spline with fewer than two kinks".to_string(),
            ));
        }
        let mut knots = self.v_knots.to_vec();
        if closed {
            // Inserting at the end of the range takes control points beyond it: one more turn of p of them.
            let at = |value: f64| {
                knots
                    .iter()
                    .position(|&k| same_knot(k, value))
                    .expect("an end of the range is a knot")
            };
            let shift = at(domain_end) - at(domain_start);
            let period = domain_end - domain_start;
            let repeats = lines.iter().all(|line| {
                (0..line.len().saturating_sub(shift)).all(|i| {
                    line[i].0.coincides(line[i + shift].0, LINEAR_RESOLUTION)
                        && same_weight(line[i].1, line[i + shift].1)
                })
            });
            if !repeats {
                return Err(StepError::Unsupported(
                    number,
                    "a closed B-spline that does not repeat".to_string(),
                ));
            }
            for _ in 0..p {
                let next = knots[knots.len() - shift] + period;
                knots.push(next);
                for line in &mut lines {
                    line.push(line[line.len() - shift]);
                }
            }
        }
        for &kink in &kinks {
            while multiplicity(&knots, kink) < p {
                insert_knot(p, &mut knots, &mut lines, kink);
            }
        }
        let mut breaks: Vec<f64> = Vec::with_capacity(kinks.len() + 2);
        if !closed {
            breaks.push(domain_start);
        }
        breaks.extend(kinks.iter().copied());
        if !closed {
            breaks.push(domain_end);
        }
        let u_knots = Arc::new(
            KnotVector::new(self.u_degree, self.u_knots.to_vec(), false).map_err(|e| StepError::Nurbs(number, e))?,
        );
        let u_range = u_knots.range();
        let mut strips = Vec::with_capacity(breaks.len() - 1);
        let mut kink_curves = Vec::with_capacity(kinks.len());
        let mut kink_edges = Vec::with_capacity(kinks.len());
        for pair in breaks.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let last_a = knots
                .iter()
                .rposition(|&k| same_knot(k, a))
                .expect("a break is a knot of the vector");
            let first_b = knots
                .iter()
                .position(|&k| same_knot(k, b))
                .expect("a break is a knot of the vector");
            let columns = last_a - p..first_b;
            let mut v_knots = vec![a; p + 1];
            v_knots.extend_from_slice(&knots[last_a + 1..first_b]);
            v_knots.extend(std::iter::repeat_n(b, p + 1));
            let v_knots = KnotVector::new(p, v_knots, false).map_err(|e| StepError::Nurbs(number, e))?;
            let mut points = Vec::with_capacity(lines.len() * columns.len());
            let mut weights = Vec::new();
            for line in &lines {
                for &(q, w) in &line[columns.clone()] {
                    points.push(q * (1.0 / w));
                    if rational {
                        weights.push(w);
                    }
                }
            }
            if !same_knot(a, domain_start) || closed {
                let lower: Vec<(Vec3, f64)> = lines.iter().map(|line| line[last_a - p]).collect();
                kink_curves.push(row_curve(number, &u_knots, &lower, rational)?);
                kink_edges.push(edge_curve(&kink_curves[kink_curves.len() - 1], &lower, rational));
            }
            let surface = NurbsSurface::new(u_knots.clone(), Arc::new(v_knots), points, weights)
                .map_err(|e| StepError::Nurbs(number, e))?;
            strips.push(Strip {
                surface: Surface::Nurbs(Arc::new(surface)),
                range: Box2::new(Vec2::new(u_range.0, a), Vec2::new(u_range.1, b)),
            });
        }
        if closed {
            let start = strips.first().expect("a closed surface has strips");
            let finish = strips.last().expect("a closed surface has strips");
            let agree = (0..=SAMPLES_PER_STRIP).all(|k| {
                let u = part_bound(u_range.0, u_range.1, SAMPLES_PER_STRIP, k);
                start
                    .surface
                    .eval(u, domain_start)
                    .coincides(finish.surface.eval(u, domain_end), LINEAR_RESOLUTION)
            });
            if !agree {
                return Err(StepError::Unsupported(
                    number,
                    "a closed B-spline whose ends do not agree".to_string(),
                ));
            }
        }
        let reach = (0..kink_curves.len())
            .map(|k| {
                let above = if closed { k } else { k + 1 };
                let below = if closed {
                    (k + strips.len() - 1) % strips.len()
                } else {
                    k
                };
                smaller_exact(
                    strips[above].extent(),
                    strips[below].extent(),
                    "the extents of two strips, of which the narrower bounds the reach: a tie changes nothing",
                )
            })
            .collect();
        Ok(KinkedSurface {
            strips,
            kinks: kink_curves,
            kink_edges,
            closed,
            reach,
        })
    }
}

/// Whether the sorted `values` hold `knot`.
fn same_knot_in(values: &[f64], knot: f64) -> bool {
    values.iter().any(|&v| same_knot(v, knot))
}

/// How often `value` occurs among `knots`.
fn multiplicity(knots: &[f64], value: f64) -> usize {
    knots.iter().filter(|&&k| same_knot(k, value)).count()
}

/// The curve of a row of homogeneous control points with the knots across, with the parameter of the surface.
fn row_curve(number: u64, knots: &Arc<KnotVector>, row: &[(Vec3, f64)], rational: bool) -> Result<Curve, StepError> {
    let points = row.iter().map(|&(q, w)| q * (1.0 / w)).collect();
    let weights = if rational {
        row.iter().map(|&(_, w)| w).collect()
    } else {
        Vec::new()
    };
    let curve = NurbsCurve::new(knots.clone(), points, weights).map_err(|e: NurbsError| StepError::Nurbs(number, e))?;
    Ok(Curve::Nurbs(Arc::new(curve)))
}

/// The curve of an edge along a kink with the curve `kink` of a row: the line through a row of two points of equal
/// weight, the curve itself otherwise.
fn edge_curve(kink: &Curve, row: &[(Vec3, f64)], rational: bool) -> Curve {
    if let ([(p, _), (q, _)], false) = (row, rational)
        && let Some(direction) = (*q - *p).normalized()
    {
        return Curve::Line(Line::new(*p, direction));
    }
    kink.clone()
}

impl Strip {
    /// The distance between the two rims of the strip, at the start of the range across.
    fn extent(&self) -> f64 {
        let (u, range) = (self.range.min.x, self.range);
        (self.surface.eval(u, range.max.y) - self.surface.eval(u, range.min.y)).length()
    }
}

impl KinkedSurface {
    /// Whether a point at `distance` from kink `k` lies at it rather than a turn away.
    fn at_kink(&self, k: usize, distance: f64) -> bool {
        !matches!(
            classify(distance - self.reach[k], LINEAR_RESOLUTION),
            Comparison::Greater
        )
    }

    /// The lower kink of strip `j`, if there is one.
    fn lower(&self, j: usize) -> Option<usize> {
        if self.closed { Some(j) } else { j.checked_sub(1) }
    }

    /// The upper kink of strip `j`, if there is one.
    fn upper(&self, j: usize) -> Option<usize> {
        if self.closed {
            Some((j + 1) % self.strips.len())
        } else {
            (j < self.kinks.len()).then_some(j)
        }
    }

    /// The side of `p` of kink `k`, in mm along the surface in the direction of rising v, and the distance of `p` from
    /// the kink with the parameter of the nearest point on it: (side, distance, s).
    fn side(&self, k: usize, p: Vec3) -> (f64, f64, f64) {
        let curve = &self.kinks[k];
        let strip = &self.strips[if self.closed { k } else { k + 1 }];
        let (s, distance) = curve.project(p, strip.range.min.x, strip.range.max.x);
        let along = strip.surface.derivatives(s, strip.range.min.y, 1).at(0, 1);
        let side = along.normalized().map_or(0.0, |d| (p - curve.eval(s)).dot(d));
        (side, distance, s)
    }

    /// The index of the strip nearest to `p`.
    ///
    /// # Cost
    /// A projection per strip.
    fn strip_of(&self, p: Vec3) -> usize {
        let mut best = (0, f64::INFINITY);
        for (j, strip) in self.strips.iter().enumerate() {
            let (_, distance) = strip.surface.project(p, strip.range);
            if compare_exact(
                distance,
                best.1,
                "the nearest of a few strips: on a tie the one with the lowest index",
            ) == Ordering::Less
            {
                best = (j, distance);
            }
        }
        best.0
    }

    /// The parameters on edge `(t0, t1)` of `curve` where it crosses a kink, rising, each with the kink.
    ///
    /// # Cost
    /// [`SAMPLES_PER_STRIP`] projections onto every kink per strip, and the halvings per crossing.
    fn crossings(&self, curve: &Curve, (t0, t1): (f64, f64)) -> Vec<(f64, usize)> {
        let parts = SAMPLES_PER_STRIP * self.strips.len();
        let at = |k: usize, t: f64| {
            let (side, distance, _) = self.side(k, curve.eval(t));
            (classify(side, LINEAR_RESOLUTION), distance)
        };
        let mut found = Vec::new();
        for k in 0..self.kinks.len() {
            let mut before = at(k, t0).0;
            let mut a = t0;
            for i in 1..=parts {
                let b = part_bound(t0, t1, parts, i);
                let now = at(k, b).0;
                let crossed = matches!(
                    (before, now),
                    (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less)
                );
                if crossed {
                    let t = refine(&|t| at(k, t).0, a, b, before);
                    if self.at_kink(k, at(k, t).1) {
                        found.push((t, k));
                    }
                } else if matches!(now, Comparison::Within)
                    && !matches!(before, Comparison::Within)
                    && self.at_kink(k, at(k, b).1)
                {
                    found.push((b, k));
                }
                before = now;
                a = b;
            }
        }
        found.sort_by_key(|&(t, _)| total_order_key(t));
        found
    }
}

/// The parameter in (a, b) where `side`, which is `first` at a and the opposite at b, comes within its tolerance of
/// zero, by halving.
fn refine(side: &dyn Fn(f64) -> Comparison, mut a: f64, mut b: f64, first: Comparison) -> f64 {
    let same = |c: Comparison| {
        matches!(
            (c, first),
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater)
        )
    };
    let mut middle = (a + b) / 2.0;
    for _ in 0..CROSSING_HALVINGS {
        let now = side(middle);
        if matches!(now, Comparison::Within) {
            return middle;
        }
        if same(now) {
            a = middle;
        } else {
            b = middle;
        }
        middle = (a + b) / 2.0;
    }
    middle
}

/// Divides edge `e` at the given parameters on its curve into consecutive edges with new vertices at them, and replaces
/// it in every list of `loops`. The first piece keeps the index of the edge. Returns the new vertices.
///
/// # Cost
/// O(lanes of all faces) for the replacement.
fn divide_edge(spec: &mut BoundarySpec, pending: &mut [KinkedFace], e: usize, at: &[Vec3]) -> Vec<usize> {
    let end = spec.edges[e].end;
    let curve = spec.edges[e].curve.clone();
    let mut pieces = vec![e];
    let mut from = spec.edges[e].start;
    let mut vertices = Vec::with_capacity(at.len());
    for (i, &point) in at.iter().enumerate() {
        let vertex = spec.vertices.len();
        spec.vertices.push(point);
        vertices.push(vertex);
        if i == 0 {
            spec.edges[e].end = vertex;
        } else {
            pieces.push(spec.edges.len());
            spec.edges.push(BoundaryEdge {
                curve: curve.clone(),
                start: from,
                end: vertex,
            });
        }
        from = vertex;
    }
    pieces.push(spec.edges.len());
    spec.edges.push(BoundaryEdge {
        curve,
        start: from,
        end,
    });
    let replace = |lanes: &mut Vec<(usize, Direction)>| {
        if lanes.iter().any(|&(x, _)| x == e) {
            let mut new = Vec::with_capacity(lanes.len() + pieces.len());
            for &(x, direction) in lanes.iter() {
                if x != e {
                    new.push((x, direction));
                } else if direction == Direction::Along {
                    new.extend(pieces.iter().map(|&q| (q, Direction::Along)));
                } else {
                    new.extend(pieces.iter().rev().map(|&q| (q, Direction::Against)));
                }
            }
            *lanes = new;
        }
    };
    for solid in &mut spec.solids {
        for shell in &mut solid.shells {
            for face in shell {
                face.loops.iter_mut().for_each(replace);
            }
        }
    }
    for face in pending {
        face.loops.iter_mut().for_each(replace);
    }
    vertices
}

/// Divides every face on a surface with kinks into its strips, and adds them to their shells.
///
/// # Parameters
/// - `spec`: the description, complete but for the faces in `pending`; its edges gain vertices.
/// - `pending`: the faces to divide.
///
/// # Errors
/// [`StepError::Malformed`] for a bound that does not close over a kink; [`StepError::Unsupported`] for an edge along a
/// kink; [`StepError::Import`] for an edge whose range cannot be found.
///
/// # Cost
/// Per face [`KinkedSurface::crossings`] per edge of its bounds, and a projection per strip per piece of an edge.
pub(crate) fn split_faces(spec: &mut BoundarySpec, mut pending: Vec<KinkedFace>) -> Result<(), StepError> {
    for i in 0..pending.len() {
        let surface = pending[i].surface.clone();
        let edges: Vec<usize> = pending[i].loops.iter().flatten().map(|&(e, _)| e).collect();
        let mut on_kink: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); surface.kinks.len()];
        for e in edges {
            let ((t0, t1), _) = spec.edge_range(e).map_err(StepError::Import)?;
            let curve = spec.edges[e].curve.clone();
            let (first, last) = (spec.edges[e].start, spec.edges[e].end);
            for vertex in [first, last] {
                for (k, set) in on_kink.iter_mut().enumerate() {
                    let (side, distance, _) = surface.side(k, spec.vertices[vertex]);
                    if matches!(classify(side, LINEAR_RESOLUTION), Comparison::Within) && surface.at_kink(k, distance) {
                        set.insert(vertex);
                    }
                }
            }
            let mut at: Vec<Vec3> = Vec::new();
            let mut of_new: Vec<(usize, usize)> = Vec::new();
            for (t, k) in surface.crossings(&curve, (t0, t1)) {
                let p = curve.eval(t);
                let known = |q: Vec3| q.coincides(p, LINEAR_RESOLUTION);
                if known(spec.vertices[first]) {
                    on_kink[k].insert(first);
                } else if known(spec.vertices[last]) {
                    on_kink[k].insert(last);
                } else if let Some(index) = at.iter().position(|&q| known(q)) {
                    of_new.push((index, k));
                } else {
                    of_new.push((at.len(), k));
                    at.push(p);
                }
            }
            if !at.is_empty() {
                let vertices = divide_edge(spec, &mut pending, e, &at);
                for (index, k) in of_new {
                    on_kink[k].insert(vertices[index]);
                }
            }
        }
        let faces = strip_faces(spec, &pending[i], &on_kink)?;
        pending[i].shell.faces(spec).extend(faces);
    }
    Ok(())
}

/// The faces of a face on a surface with kinks, one per strip with lanes, after its edges are divided at the kinks:
/// the lanes of the strip, joined by edges along the kinks that the face crosses.
fn strip_faces(
    spec: &mut BoundarySpec,
    face: &KinkedFace,
    on_kink: &[BTreeSet<usize>],
) -> Result<Vec<BoundaryFace>, StepError> {
    let surface = &face.surface;
    let strips = surface.strips.len();
    let mut lanes: Vec<Vec<(usize, Direction)>> = vec![Vec::new(); strips];
    for &(e, direction) in face.loops.iter().flatten() {
        let edge = &spec.edges[e];
        let ((t0, t1), _) = spec.edge_range(e).map_err(StepError::Import)?;
        let middle = edge.curve.eval((t0 + t1) / 2.0);
        let along_a_kink = (0..surface.kinks.len()).any(|k| {
            let (start, end) = (spec.vertices[edge.start], spec.vertices[edge.end]);
            let near = |q: Vec3| {
                let (side, distance, _) = surface.side(k, q);
                matches!(classify(side, LINEAR_RESOLUTION), Comparison::Within) && surface.at_kink(k, distance)
            };
            edge.start != edge.end && near(start) && near(end) && near(middle)
        });
        if along_a_kink {
            return Err(StepError::Unsupported(
                face.number,
                "an edge along a kink of a B-spline".to_string(),
            ));
        }
        lanes[surface.strip_of(middle)].push((e, direction));
    }
    let start_of = |spec: &BoundarySpec, (e, direction): (usize, Direction)| match direction {
        Direction::Along => spec.edges[e].start,
        Direction::Against => spec.edges[e].end,
    };
    let end_of = |spec: &BoundarySpec, (e, direction): (usize, Direction)| match direction {
        Direction::Along => spec.edges[e].end,
        Direction::Against => spec.edges[e].start,
    };
    // Along each kink the edges between two vertices, the same for the strips on both sides.
    let mut along: BTreeMap<(usize, usize, usize), usize> = BTreeMap::new();
    let mut faces = Vec::with_capacity(strips);
    for (j, strip) in surface.strips.iter().enumerate() {
        let of_strip = &lanes[j];
        if of_strip.is_empty() {
            continue;
        }
        let starts: BTreeMap<usize, usize> = of_strip
            .iter()
            .enumerate()
            .map(|(i, &lane)| (start_of(spec, lane), i))
            .collect();
        let mut used = vec![false; of_strip.len()];
        let mut loops = Vec::new();
        for first in 0..of_strip.len() {
            if used[first] {
                continue;
            }
            let mut lp = Vec::new();
            let mut at = first;
            loop {
                used[at] = true;
                lp.push(of_strip[at]);
                let end = end_of(spec, of_strip[at]);
                let next = match starts.get(&end) {
                    Some(&next) => next,
                    None => {
                        let (next, lane) =
                            along_the_kink(spec, (surface, on_kink), j, end, &starts, face.facing, &mut along)
                                .ok_or(StepError::Malformed(face.number, "a bound that closes over a kink"))?;
                        lp.push(lane);
                        next
                    }
                };
                if next == first {
                    break;
                }
                if used[next] {
                    return Err(StepError::Malformed(face.number, "a bound that closes over a kink"));
                }
                at = next;
            }
            loops.push(lp);
        }
        let points = face
            .points
            .iter()
            .copied()
            .filter(|&p| surface.strip_of(p) == j)
            .collect();
        faces.push(BoundaryFace {
            surface: strip.surface.clone(),
            facing: face.facing,
            loops,
            points,
        });
    }
    Ok(faces)
}

/// From vertex `end` on a kink at the rim of strip `j`, the next vertex along the kink where a lane of the strip
/// starts, in the direction that keeps the face on the left of its loop: the index of that lane among `starts`, and the
/// lane along the kink that leads there, an edge created once for both strips beside it.
fn along_the_kink(
    spec: &mut BoundarySpec,
    (surface, on_kink): (&KinkedSurface, &[BTreeSet<usize>]),
    j: usize,
    end: usize,
    starts: &BTreeMap<usize, usize>,
    facing: Facing,
    along: &mut BTreeMap<(usize, usize, usize), usize>,
) -> Option<(usize, (usize, Direction))> {
    // Seen from the normal of the surface a loop runs counterclockwise in (u, v) around the face: back along u on the
    // upper rim of a strip, on along u on the lower one. Against the normal the other way.
    let outward = facing == Facing::Outward;
    let sides = [(surface.upper(j), !outward), (surface.lower(j), outward)];
    for (kink, rising) in sides {
        let Some(kink) = kink else { continue };
        if !on_kink[kink].contains(&end) {
            continue;
        }
        let (_, _, s) = surface.side(kink, spec.vertices[end]);
        let mut best: Option<(f64, usize)> = None;
        for &vertex in starts.keys() {
            if !on_kink[kink].contains(&vertex) {
                continue;
            }
            let (_, _, other) = surface.side(kink, spec.vertices[vertex]);
            let step = if rising { other - s } else { s - other };
            let ahead = compare_exact(
                step,
                0.0,
                "parameters on one kink, of vertices on it: equal is one vertex",
            );
            let closer = best.is_none_or(|(b, _)| {
                compare_exact(step, b, "steps along one kink: on a tie the first vertex found") == Ordering::Less
            });
            if ahead == Ordering::Greater && closer {
                best = Some((step, vertex));
            }
        }
        if let Some((_, vertex)) = best {
            let (low, high) = if rising { (end, vertex) } else { (vertex, end) };
            let edge = *along.entry((kink, low, high)).or_insert_with(|| {
                spec.edges.push(BoundaryEdge {
                    curve: surface.kink_edges[kink].clone(),
                    start: low,
                    end: high,
                });
                spec.edges.len() - 1
            });
            let direction = if rising { Direction::Along } else { Direction::Against };
            return Some((starts[&vertex], (edge, direction)));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::fmt::Write;

    use pm_analysis::prelude::*;
    use pm_naming::{Name, Token};
    use pm_numerics::{cos, sin, tan};
    use pm_operations::ImportCell;
    use pm_topology::{BodyId, World};

    use super::*;
    use crate::read_step;

    /// An exchange structure written entity by entity, numbering them.
    struct Writer {
        data: String,
        next: u64,
    }

    impl Writer {
        fn new() -> Writer {
            Writer {
                data: String::new(),
                next: 1,
            }
        }

        /// Adds an entity, returns its reference.
        fn add(&mut self, text: &str) -> String {
            let n = self.next;
            self.next += 1;
            writeln!(self.data, "#{n}={text};").expect("writes");
            format!("#{n}")
        }

        fn point(&mut self, p: Vec3) -> String {
            self.add(&format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", p.x, p.y, p.z))
        }

        fn direction(&mut self, p: Vec3) -> String {
            self.add(&format!("DIRECTION('',({:?},{:?},{:?}))", p.x, p.y, p.z))
        }

        fn frame(&mut self, at: Vec3, z: Vec3, x: Vec3) -> String {
            let (at, z, x) = (self.point(at), self.direction(z), self.direction(x));
            self.add(&format!("AXIS2_PLACEMENT_3D('',{at},{z},{x})"))
        }

        fn vertex(&mut self, p: Vec3) -> String {
            let p = self.point(p);
            self.add(&format!("VERTEX_POINT('',{p})"))
        }

        fn edge(&mut self, start: &str, end: &str, curve: &str) -> String {
            self.add(&format!("EDGE_CURVE('',{start},{end},{curve},.T.)"))
        }

        fn line_edge(&mut self, (start, p): (&str, Vec3), (end, q): (&str, Vec3)) -> String {
            let at = self.point(p);
            let direction = self.direction((q - p).normalized().expect("apart"));
            let vector = self.add(&format!("VECTOR('',{direction},1.)"));
            let line = self.add(&format!("LINE('',{at},{vector})"));
            self.edge(start, end, &line)
        }

        /// A bound of a face from edges with their directions, along if true.
        fn bound(&mut self, lanes: &[(&str, bool)]) -> String {
            let oriented: Vec<String> = lanes
                .iter()
                .map(|&(edge, along)| {
                    let flag = if along { ".T." } else { ".F." };
                    self.add(&format!("ORIENTED_EDGE('',*,*,{edge},{flag})"))
                })
                .collect();
            let lp = self.add(&format!("EDGE_LOOP('',({}))", oriented.join(",")));
            self.add(&format!("FACE_BOUND('',{lp},.T.)"))
        }

        fn face(&mut self, bounds: &[String], surface: &str, same_sense: bool) -> String {
            let flag = if same_sense { ".T." } else { ".F." };
            self.add(&format!("ADVANCED_FACE('',({}),{surface},{flag})", bounds.join(",")))
        }

        fn plane(&mut self, at: Vec3, z: Vec3, x: Vec3) -> String {
            let frame = self.frame(at, z, x);
            self.add(&format!("PLANE('',{frame})"))
        }

        /// A ruled surface between two lines of control points, linear across and cubic along.
        fn ruled(&mut self, rows: [&[Vec3]; 2], closed: bool, multiplicities: &str, knots: &str) -> String {
            let lines: Vec<String> = rows
                .iter()
                .map(|row| {
                    let refs: Vec<String> = row.iter().map(|&p| self.point(p)).collect();
                    format!("({})", refs.join(","))
                })
                .collect();
            let flag = if closed { ".T." } else { ".F." };
            self.add(&format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',1,3,({}),.RULED_SURF.,.F.,{flag},.F.,(2,2),({multiplicities}),(0.,1.),\
                 ({knots}),.UNSPECIFIED.)",
                lines.join(",")
            ))
        }

        /// Reads the structure as one solid of `faces`.
        fn read(mut self, faces: &[String]) -> Result<(World, Vec<BodyId>), StepError> {
            let shell = self.add(&format!("CLOSED_SHELL('',({}))", faces.join(",")));
            self.add(&format!("MANIFOLD_SOLID_BREP('',{shell})"));
            let text = format!(
                "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
                self.data
            );
            let mut world = World::new();
            let name = |cell: ImportCell| {
                Some(match cell {
                    ImportCell::Body(i) => Name::numbered(None, Token::Body, i32_of(i)),
                    ImportCell::Face(i) => Name::numbered(None, Token::Face, i32_of(i)),
                    ImportCell::Edge(i) => Name::numbered(None, Token::SideEdge, i32_of(i)),
                    ImportCell::Vertex(i) => Name::numbered(None, Token::Corner, i32_of(i)),
                })
            };
            let bodies = read_step(text.as_bytes(), &mut world, name)?;
            Ok((world, bodies))
        }
    }

    fn i32_of(i: usize) -> u32 {
        u32::try_from(i).expect("a small file")
    }

    fn volume(world: &World, body: BodyId) -> f64 {
        world.body(body).mass_properties(1e-7).expect("converges").volume
    }

    /// The control points of a closed cubic with a double knot at every one of `spans` joints, around the z axis at
    /// the height z with radius r: two per span, in the unclamped form, the last two repeating the first two.
    fn hermite_ring(spans: usize, r: f64, z: f64) -> Vec<Vec3> {
        let step = TAU / spans as f64;
        let h = 4.0 / 3.0 * tan(step / 4.0) * r;
        let at = |j: usize| {
            let a = step * j as f64;
            (Vec3::new(r * cos(a), r * sin(a), z), Vec3::new(-sin(a), cos(a), 0.0))
        };
        let mut inner = Vec::with_capacity(2 * spans);
        for j in 0..spans {
            let (p, d) = at(j);
            let (q, e) = at(j + 1);
            inner.push(p + d * h);
            inner.push(q - e * h);
        }
        let mut points = vec![inner[2 * spans - 1]];
        points.extend_from_slice(&inner);
        points.push(inner[0]);
        points
    }

    /// The double knots of a closed cubic with `spans` joints in its range, and one value beyond both ends.
    fn double_knots(spans: usize) -> (String, String) {
        let values: Vec<String> = (0..spans + 3).map(|j| format!("{:?}", j as f64)).collect();
        (vec!["2"; spans + 3].join(","), values.join(","))
    }

    /// A cone between the circles of r = 10 at z = 0 and r = 8 at z = 5, whose side a file gives as a closed ruled
    /// surface with a double knot at each of `spans` joints.
    fn frustum(spans: usize) -> Result<(World, Vec<BodyId>), StepError> {
        let mut w = Writer::new();
        let (low, high) = (w.vertex(Vec3::new(10.0, 0.0, 0.0)), w.vertex(Vec3::new(8.0, 0.0, 5.0)));
        let (lower, upper) = (Vec3::ZERO, Vec3::Z * 5.0);
        let frame = w.frame(lower, Vec3::Z, Vec3::X);
        let circle = w.add(&format!("CIRCLE('',{frame},10.)"));
        let bottom_rim = w.edge(&low, &low, &circle);
        let frame = w.frame(upper, Vec3::Z, Vec3::X);
        let circle = w.add(&format!("CIRCLE('',{frame},8.)"));
        let top_rim = w.edge(&high, &high, &circle);
        let (mults, knots) = double_knots(spans);
        let side = w.ruled(
            [&hermite_ring(spans, 10.0, 0.0), &hermite_ring(spans, 8.0, 5.0)],
            true,
            &mults,
            &knots,
        );
        let (b, t) = (w.bound(&[(&bottom_rim, true)]), w.bound(&[(&top_rim, false)]));
        let side = w.face(&[b, t], &side, false);
        let plane = w.plane(lower, Vec3::Z, Vec3::X);
        let b = w.bound(&[(&bottom_rim, false)]);
        let bottom = w.face(&[b], &plane, false);
        let plane = w.plane(upper, Vec3::Z, Vec3::X);
        let t = w.bound(&[(&top_rim, true)]);
        let top = w.face(&[t], &plane, true);
        w.read(&[side, bottom, top])
    }

    #[test]
    fn a_closed_ruled_surface_with_double_knots_becomes_one_face_per_span() {
        // The rims get a vertex at each kink, and an edge joins them along it: 16 + 16 + 16 edges. Its volume is that
        // of the cone, π · h / 3 · (R² + R · r + r²), up to the error of a cubic for an arc of 22.5°.
        let (world, bodies) = frustum(16).expect("the file reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(world.body(bodies[0]).faces().count(), 16 + 2);
        assert_eq!(world.body(bodies[0]).edges().count(), 48);
        let expected = std::f64::consts::PI * 5.0 / 3.0 * (100.0 + 80.0 + 64.0);
        let measured = volume(&world, bodies[0]);
        assert!((measured - expected).abs() < 1e-3, "{measured} against {expected}");
    }

    #[test]
    fn a_closed_ruled_surface_with_a_single_kink_is_refused() {
        // A single strip would touch itself along the kink, an edge with two lanes on one face.
        assert!(matches!(frustum(1), Err(StepError::Unsupported(_, _))));
    }

    #[test]
    fn an_open_ruled_surface_divides_at_the_vertices_on_its_kink() {
        // A prism of height 2 over a profile with a tangent joint at which the curvature jumps: two cubics from (0, 0)
        // over (3, 1) to (6, 2), and straight lines around (6, −1) and (0, −1). The bounds of the wall have their
        // vertices on the kink already. The area below the curve comes from ∮ x dy / 2 − y dx / 2 per cubic.
        let bezier = [
            [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (3.0, 1.0)],
            [(3.0, 1.0), (4.0, 1.0), (4.5, 2.0), (6.0, 2.0)],
        ];
        let green = |c: [(f64, f64); 4]| -> f64 {
            let parts = 4096;
            let at = |t: f64| {
                let s = 1.0 - t;
                let (a, b, e, f) = (s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t);
                (
                    a * c[0].0 + b * c[1].0 + e * c[2].0 + f * c[3].0,
                    a * c[0].1 + b * c[1].1 + e * c[2].1 + f * c[3].1,
                )
            };
            (0..parts)
                .map(|i| {
                    let (p, q) = (at(i as f64 / parts as f64), at((i + 1) as f64 / parts as f64));
                    (q.0 + p.0) * (q.1 - p.1) / 2.0
                })
                .sum()
        };
        // ∮ x dy clockwise around: the two cubics, x = 6 down to y = −1, then x = 0 up to y = 0.
        let area = -(green(bezier[0]) + green(bezier[1]) + 6.0 * (-1.0 - 2.0));
        let profile = [(0.0, 0.0), (3.0, 1.0), (6.0, 2.0), (6.0, -1.0), (0.0, -1.0)];
        let at = |i: usize, z: f64| Vec3::new(profile[i].0, profile[i].1, z);
        let mut w = Writer::new();
        let low: Vec<String> = (0..5).map(|i| w.vertex(at(i, 0.0))).collect();
        let high: Vec<String> = (0..5).map(|i| w.vertex(at(i, 2.0))).collect();
        let up: Vec<String> = (0..5)
            .map(|i| w.line_edge((&low[i], at(i, 0.0)), (&high[i], at(i, 2.0))))
            .collect();
        let mut rims: [Vec<String>; 2] = [Vec::new(), Vec::new()];
        for (level, z) in [0.0, 2.0].into_iter().enumerate() {
            let ends = if level == 0 { &low } else { &high };
            for (i, c) in bezier.iter().enumerate() {
                let refs: Vec<String> = c.iter().map(|&(x, y)| w.point(Vec3::new(x, y, z))).collect();
                let curve = w.add(&format!(
                    "B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.)",
                    refs.join(",")
                ));
                let edge = w.edge(&ends[i], &ends[i + 1], &curve);
                rims[level].push(edge);
            }
            for i in 2..5 {
                let (n, zed) = ((i + 1) % 5, z);
                let edge = w.line_edge((&ends[i], at(i, zed)), (&ends[n], at(n, zed)));
                rims[level].push(edge);
            }
        }
        let row = |z: f64| {
            [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (4.0, 1.0), (4.5, 2.0), (6.0, 2.0)].map(|(x, y)| Vec3::new(x, y, z))
        };
        let wall = w.ruled([&row(0.0), &row(2.0)], false, "4,2,4", "0.,1.,2.");
        let bound = w.bound(&[
            (&rims[0][1], false),
            (&rims[0][0], false),
            (&up[0], true),
            (&rims[1][0], true),
            (&rims[1][1], true),
            (&up[2], false),
        ]);
        let mut faces = vec![w.face(&[bound], &wall, true)];
        for i in 2..5 {
            let n = (i + 1) % 5;
            let along = at(n, 0.0) - at(i, 0.0);
            let x = along.normalized().expect("apart");
            let outward = Vec3::Z.cross(x);
            let plane = w.plane(at(i, 0.0), outward, x);
            let bound = w.bound(&[
                (&rims[0][i], false),
                (&up[i], true),
                (&rims[1][i], true),
                (&up[n], false),
            ]);
            faces.push(w.face(&[bound], &plane, true));
        }
        let lanes = |w: &mut Writer, level: usize, along: bool| {
            let mut order: Vec<(&str, bool)> = rims[level].iter().map(|e| (e.as_str(), along)).collect();
            if !along {
                order.reverse();
            }
            w.bound(&order)
        };
        let plane = w.plane(Vec3::ZERO, Vec3::Z, Vec3::X);
        let bound = lanes(&mut w, 0, true);
        faces.push(w.face(&[bound], &plane, false));
        let plane = w.plane(Vec3::Z * 2.0, Vec3::Z, Vec3::X);
        let bound = lanes(&mut w, 1, false);
        faces.push(w.face(&[bound], &plane, true));
        let (world, bodies) = w.read(&faces).expect("the file reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(world.body(bodies[0]).faces().count(), 2 + 3 + 2);
        let measured = volume(&world, bodies[0]);
        assert!(
            (measured - 2.0 * area).abs() < 1e-5,
            "{measured} against {}",
            2.0 * area
        );
    }

    #[test]
    fn a_strip_keeps_the_points_of_the_spline_it_comes_from() {
        // Cubics with a double knot at v = 1, as in the prism: the first strip is the first cubic, with its end at the
        // middle of the two inner points around the kink, and the kink is its upper row.
        let row = |z: f64| {
            vec![
                Vec3::new(0.0, 0.0, z),
                Vec3::new(1.0, 0.0, z),
                Vec3::new(2.0, 1.0, z),
                Vec3::new(4.0, 1.0, z),
                Vec3::new(4.5, 2.0, z),
                Vec3::new(6.0, 2.0, z),
            ]
        };
        let rows = [row(0.0), row(2.0)];
        let net = SplineNet {
            u_degree: 1,
            v_degree: 3,
            u_knots: &[0.0, 0.0, 1.0, 1.0],
            v_knots: &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            v_closed: false,
            rows: &rows,
            weights: &[],
        };
        assert!(net.has_kinks());
        let split = net.split(1).expect("two strips");
        assert_eq!((split.strips.len(), split.kinks.len()), (2, 1));
        let kink = split.strips[0].surface.eval(0.5, 1.0);
        assert!(kink.coincides(Vec3::new(3.0, 1.0, 1.0), 1e-12), "{kink:?}");
        assert!(split.strips[1].surface.eval(0.5, 1.0).coincides(kink, 1e-12));
        assert!(split.kinks[0].eval(0.5).coincides(kink, 1e-12));
        let middle = split.strips[0].surface.eval(0.5, 0.5);
        assert!(middle.coincides(Vec3::new(1.5, 0.5, 1.0), 1e-12), "{middle:?}");
    }

    #[test]
    fn a_spline_with_simple_knots_has_no_kinks() {
        let rows = [
            vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 3.0, Vec3::X * 4.0],
            vec![
                Vec3::Z,
                Vec3::Z + Vec3::X,
                Vec3::Z + Vec3::X * 2.0,
                Vec3::Z + Vec3::X * 3.0,
                Vec3::Z + Vec3::X * 4.0,
            ],
        ];
        let net = SplineNet {
            u_degree: 1,
            v_degree: 3,
            u_knots: &[0.0, 0.0, 1.0, 1.0],
            v_knots: &[0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            v_closed: false,
            rows: &rows,
            weights: &[],
        };
        assert!(!net.has_kinks());
    }
}
