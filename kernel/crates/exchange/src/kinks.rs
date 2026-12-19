//! B-splines of a file that the kernel holds only as pieces: the kernel holds a NURBS as C2 at least, so a knot whose
//! multiplicity is too high and that cannot go (a jump of curvature or a kink, see
//! [`pm_geometry::allowed_multiplicity`]) cuts the spline there, in every direction it has one.
//!
//! A curve is cut only at the kinks that are part of its shape: the joints a system leaves at the knots of a curve it
//! fitted go where one C2 curve follows it within the linear resolution. It becomes a chain of curves, and an edge on it
//! one edge per curve it runs through, with a vertex at each kink inside it.
//!
//! A surface becomes a grid of patches, and a face on it one face per patch it covers: the edges of its bounds get
//! vertices where they cross a kink, and edges along the kinks join them. A file may write a chamfer so (a ruled surface
//! linear across and cubic along), a profile of tangent arcs (a cubic with double knots) or a revolved one.
//!
//! The patches keep the parameters of the file, so that a point on two of them has the same parameters on both. A face
//! is divided one direction after the other on the description of the solids, before the import: into strips between
//! the kinks of the first direction, then every strip between those of the second. A closed direction goes first, so
//! that every kink line has ends; a kink line along a closed direction without kinks would be a loop without a vertex
//! and is refused.
//!
//! A vertex within the largest local tolerance ([`MAX_LOCAL_TOL`]) of a kink lies on it, and a cut within it of a
//! vertex is that vertex: the import gives a vertex of a file that lies so far from its edges and faces a tolerance of
//! its own, and two vertices closer than that would bound an edge shorter than any edge may be.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::PreparedCurve;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    ChainPiece, Curve, CurveChain, CurveEval, HomogeneousNet, KnotVector, Line, NurbsCurve, NurbsSurface,
    ParameterAxis, SplineCut, Surface, SurfaceEval, inner_kinks, over_range,
};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec2, Vec3, classify, compare_exact, compare_parameters,
    compare_with_tolerance, part_bounds, smaller_exact, total_order_key,
};
use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySpec};
use pm_topology::{Direction, Facing};

use crate::step::{StepError, transposed};

/// How many samples of an edge per strip of a surface look for its crossings of the kinks. Eight, so that an edge
/// running across a strip once shows the sign change of its side at every kink, and an edge that wanders back and
/// forth across a kink within an eighth of a strip is the only one that goes unseen; no file of the library has one.
const SAMPLES_PER_STRIP: usize = 8;

/// How many halvings refine a crossing of a kink at most: enough to go from the sample interval to the parameter
/// resolution of a double.
const CROSSING_HALVINGS: usize = 64;

/// The curve of a line of homogeneous control points with `knots`.
///
/// # Errors
/// [`StepError::Nurbs`] for knots or weights that break the rules of the kernel.
fn line_curve(
    number: u64,
    degree: usize,
    knots: Vec<f64>,
    line: &[(Vec3, f64)],
    rational: bool,
) -> Result<Curve, StepError> {
    let knots = KnotVector::new(degree, knots, false).map_err(|e| StepError::Nurbs(number, e))?;
    let points = line.iter().map(|&(q, w)| q * (1.0 / w)).collect();
    let weights = if rational {
        line.iter().map(|&(_, w)| w).collect()
    } else {
        Vec::new()
    };
    let curve = NurbsCurve::new(Arc::new(knots), points, weights).map_err(|e| StepError::Nurbs(number, e))?;
    Ok(Curve::Nurbs(Arc::new(curve)))
}

/// A B-spline curve of a file with kinks, as the chain of its curves between them.
///
/// Invariant: the chain runs along all its curves; it has more than one piece, or its ends meet and `ring` is true.
/// Established by [`KinkedCurve::of`].
#[derive(Clone, Debug)]
pub(crate) struct KinkedCurve {
    /// The curves, one after the other.
    chain: CurveChain,
    /// Whether the last curve ends where the first begins.
    ring: bool,
}

/// A B-spline curve of a file as the reader reads it.
#[derive(Clone, Debug)]
pub(crate) enum SplineCurve {
    /// One NURBS of the kernel.
    Whole(Curve),
    /// The pieces between its kinks.
    Kinked(KinkedCurve),
}

impl KinkedCurve {
    /// The curve of the one line of `cut`, with weights if `rational`, in as few curves as follow it within `tol`
    /// ([`GeometricAlgorithmsChain::smoothed`]): whole where one curve does, otherwise the curves between the kinks that
    /// stay. A ring whose only kink is at its seam stays a ring of one curve, so that an edge may run across the seam.
    ///
    /// # Errors
    /// [`StepError::Nurbs`] for a piece that breaks the rules of the kernel.
    ///
    /// # Cost
    /// As [`SplineCut`] per piece, a NURBS per piece, and the smoothing of their chain.
    pub(crate) fn of(number: u64, cut: &SplineCut, rational: bool, tol: f64) -> Result<SplineCurve, StepError> {
        let pieces = cut
            .pieces()
            .into_iter()
            .map(|piece| {
                let curve = line_curve(number, cut.degree(), piece.knots, &piece.lines[0], rational)?;
                Ok(ChainPiece::new(curve, piece.range.0, piece.range.1, false))
            })
            .collect::<Result<Vec<_>, StepError>>()?;
        let chain = CurveChain::new(pieces, cut.is_ring()).smoothed(tol);
        let ring = cut.is_ring();
        Ok(match chain.pieces() {
            [whole] if !ring || chain.is_closed() => SplineCurve::Whole(whole.curve.clone()),
            _ => SplineCurve::Kinked(KinkedCurve { chain, ring }),
        })
    }

    /// `s` on a ring brought into the range of the chain; `s` itself on an open curve.
    ///
    /// # Preconditions
    /// `s` lies below the end of the range plus one period.
    fn reduced(&self, s: f64) -> f64 {
        let (first, last) = self.chain.range();
        let beyond = compare_exact(
            s,
            last,
            "a parameter of the chain against the end of its range, where the ring begins again",
        );
        if self.ring && beyond != Ordering::Less {
            s - (last - first)
        } else {
            s
        }
    }

    /// The point at `s`.
    fn eval(&self, s: f64) -> Vec3 {
        self.chain.eval(self.reduced(s))
    }

    /// The parameter of the point of the chain nearest to `p`, by the nearest of its pieces.
    ///
    /// # Cost
    /// A projection per piece.
    fn parameter(&self, p: Vec3) -> f64 {
        let mut best = (self.chain.range().0, f64::INFINITY);
        for (k, piece) in self.chain.pieces().iter().enumerate() {
            let (t, distance) = piece.curve.project(p, piece.t0, piece.t1);
            if compare_exact(
                distance,
                best.1,
                "the nearest of a few pieces: on a tie the first, whose parameter at a shared end is the same",
            ) == Ordering::Less
            {
                best = (self.chain.chain_parameter(k, t), distance);
            }
        }
        best.0
    }

    /// Adds to `spec` the edges of an edge of the file from the vertex `start` to the vertex `end`, along the curve:
    /// one per piece it runs through, with a new vertex at each kink inside it; returns them in the order of the curve.
    /// A kink within the largest local tolerance of the foot of a vertex on the curve is that vertex. A closed edge (`start`
    /// = `end`) runs around a ring from its vertex, or over the whole of an open chain whose ends meet.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for distinct vertices whose order on an open chain is not that of the curve.
    ///
    /// # Cost
    /// Two projections onto every piece, a point per kink.
    pub(crate) fn edges(
        &self,
        spec: &mut BoundarySpec,
        (start, end): (usize, usize),
        number: u64,
    ) -> Result<Vec<usize>, StepError> {
        let (p, q) = (spec.vertices[start], spec.vertices[end]);
        let (first, last) = self.chain.range();
        let period = last - first;
        let (mut s0, mut s1) = (self.parameter(p), self.parameter(q));
        if start == end {
            if self.ring {
                s1 = s0 + period;
            } else {
                (s0, s1) = (first, last);
            }
        } else {
            match (compare_parameters(s1, s0), self.ring) {
                (Comparison::Greater, _) => {}
                (Comparison::Less | Comparison::Within, true) => s1 += period,
                (Comparison::Less | Comparison::Within, false) => {
                    return Err(StepError::Malformed(number, "an edge along its curve"));
                }
            }
        }
        // The joints of the chain and the seam; of a closed chain the seam is one of its joints.
        let mut candidates = self.chain.joints();
        if self.ring {
            if !self.chain.is_closed() {
                candidates.push(first);
            }
            let turned: Vec<f64> = candidates.iter().map(|&a| a + period).collect();
            candidates.extend(turned);
        }
        candidates.sort_by_key(|&a| total_order_key(a));
        let (from, to) = (self.eval(s0), self.eval(s1));
        let mut at = vec![(s0, start)];
        for a in candidates {
            let inside = matches!(
                (compare_parameters(a, s0), compare_parameters(a, s1)),
                (Comparison::Greater, Comparison::Less)
            );
            let point = self.eval(a);
            if inside && !point.coincides(from, MAX_LOCAL_TOL) && !point.coincides(to, MAX_LOCAL_TOL) {
                spec.vertices.push(point);
                at.push((a, spec.vertices.len() - 1));
            }
        }
        at.push((s1, end));
        let mut edges = Vec::with_capacity(at.len() - 1);
        for w in at.windows(2) {
            let (piece, _) = self.chain.piece_parameter(self.reduced((w[0].0 + w[1].0) / 2.0));
            spec.edges.push(BoundaryEdge {
                curve: self.chain.pieces()[piece].curve.clone(),
                start: w[0].1,
                end: w[1].1,
            });
            edges.push(spec.edges.len() - 1);
        }
        Ok(edges)
    }
}

/// One B-spline surface of a file with kinks, in the coordinates of the kernel, as strips between the kinks across
/// one axis.
#[derive(Clone, Debug)]
pub(crate) struct KinkedSurface {
    /// The axis across the kinks: the strips follow each other along it, the kinks run along the other one.
    across: ParameterAxis,
    /// The strips in their order. Invariant: more than one where the surface is closed.
    strips: Vec<Strip>,
    /// The kinks between them: where the surface is closed `kinks[j]` is the lower one of strip j, the last strip
    /// ending on `kinks[0]`; otherwise `kinks[j]` lies between the strips j and j + 1.
    kinks: Vec<Kink>,
    /// Whether the surface is closed across.
    closed: bool,
    /// How far an edge may pass beside each kink and still cross it: half the narrower extent of the strips beside it,
    /// so that a point at the kink lies nearer to it than to the middle of either strip. A bound, not a tolerance: the
    /// bounds of a face in a file may lie beside its surface by more than any tolerance, and the bound stays below the
    /// distance to the far side of a closed surface, also of one closed by two strips.
    reach: Vec<f64>,
}

/// A strip of a surface between two kinks, or between a kink and the end of the surface.
///
/// Invariant: at least one patch, each over the range of the strip across. Established by [`SplineNet::split`] and
/// [`KinkedSurface::of_cells`].
#[derive(Clone, Debug)]
struct Strip {
    /// Its patches, in their order along the kinks: one where the surface has no kinks along them.
    cells: Vec<Cell>,
    /// Its range in the parameter plane.
    range: Box2,
    /// The strip as strips between the kinks along, which divide it further; empty for a strip of one patch.
    further: Option<KinkedSurface>,
}

/// A patch of a surface with kinks, between kinks or ends in both directions.
#[derive(Clone, Debug)]
struct Cell {
    /// Encloses the patch over `range`, for the search for the nearest strip.
    bounds: Box3,
    /// The patch with the parameters of the surface of the file.
    surface: Surface,
    /// Its range in the parameter plane.
    range: Box2,
}

/// A kink of a surface: the parameter line at a kink across, as one piece per patch above it.
///
/// Invariant: at least one piece; each range begins where the one before ends. Established by [`SplineNet::split`] and
/// [`KinkedSurface::of_cells`].
#[derive(Clone, Debug)]
struct Kink {
    /// The value of the parameter across.
    at: f64,
    /// The pieces, in the order of the parameter along.
    pieces: Vec<KinkPiece>,
}

/// A piece of a kink, on the rim of one patch.
#[derive(Clone, Debug)]
struct KinkPiece {
    /// Encloses the Curve over `range`, for the searches for crossings and for the nearest piece.
    bounds: Box3,
    /// The same Curve prepared once for all the projections onto it.
    projection: PreparedCurve,
    /// The parameter line, with the parameter of the surface along.
    curve: Curve,
    /// The curve of an edge along it: a line where it is straight, as the kernel holds a straight edge; rising with
    /// `curve`.
    edge: Curve,
    /// Its range along.
    range: (f64, f64),
    /// The patch above it, whose derivative across points from the kink into the strip above.
    above: Surface,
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
    /// The degree in u.
    pub u_degree: usize,
    /// The degree in v.
    pub v_degree: usize,
    /// The knots in u.
    pub u_knots: &'a [f64],
    /// The knots in v.
    pub v_knots: &'a [f64],
    /// Whether the file calls u closed.
    pub u_closed: bool,
    /// Whether the file calls v closed.
    pub v_closed: bool,
    /// The control points.
    pub rows: &'a [Vec<Vec3>],
    /// The weights.
    pub weights: &'a [Vec<f64>],
}

/// The lines along `axis` of a net of homogeneous points, rows along v as [`SplineNet::rows`].
fn lines_along(net: &HomogeneousNet, axis: ParameterAxis) -> HomogeneousNet {
    match axis {
        ParameterAxis::U => transposed(net),
        ParameterAxis::V => net.clone(),
    }
}

impl SplineNet<'_> {
    /// The degree, the knots and the closed flag of the file for `axis`.
    fn direction(&self, axis: ParameterAxis) -> (usize, &[f64], bool) {
        match axis {
            ParameterAxis::U => (self.u_degree, self.u_knots, self.u_closed),
            ParameterAxis::V => (self.v_degree, self.v_knots, self.v_closed),
        }
    }

    /// The surface divided at its kinks, if it has kinks; empty otherwise.
    ///
    /// # Errors
    /// [`StepError::Unsupported`] for kinks along a closed direction without kinks or in two closed directions (a kink
    /// line would close on itself); [`StepError::Nurbs`] for a patch that breaks the rules of the kernel;
    /// [`StepError::Malformed`] for knots that do not fit the points.
    ///
    /// # Cost
    /// O(knots²) without kinks; otherwise O(rows · m) per piece of each direction, a NURBS per patch and the two rims of
    /// each strip.
    pub(crate) fn split(&self, number: u64) -> Result<Option<KinkedSurface>, StepError> {
        let counts = |axis: ParameterAxis| match axis {
            ParameterAxis::U => self.rows.len(),
            ParameterAxis::V => self.rows.first().map_or(0, Vec::len),
        };
        let kinked = |axis: ParameterAxis| {
            let (degree, knots, _) = self.direction(axis);
            !inner_kinks(degree, knots, counts(axis)).is_empty()
        };
        if !kinked(ParameterAxis::U) && !kinked(ParameterAxis::V) {
            return Ok(None);
        }
        let rational = !self.weights.is_empty();
        let net: HomogeneousNet = self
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
        let cut = |axis: ParameterAxis| {
            let (degree, knots, closed) = self.direction(axis);
            SplineCut::new(degree, closed, knots, lines_along(&net, axis))
        };
        let ring = |axis: ParameterAxis| {
            let (degree, knots, closed) = self.direction(axis);
            over_range(degree, closed, knots, lines_along(&net, axis)).is_some_and(|(_, _, ring)| ring)
        };
        let (first, first_cut, both) = match (cut(ParameterAxis::U), cut(ParameterAxis::V)) {
            (Some(u), Some(v)) if u.is_ring() && v.is_ring() => {
                return Err(StepError::Unsupported(
                    number,
                    "a B-spline surface with kinks in two closed directions".to_string(),
                ));
            }
            (Some(_), Some(v)) if v.is_ring() => (ParameterAxis::V, v, true),
            (Some(u), Some(_)) => (ParameterAxis::U, u, true),
            (Some(u), None) => (ParameterAxis::U, u, false),
            (None, Some(v)) => (ParameterAxis::V, v, false),
            (None, None) => return Ok(None),
        };
        let second = first.other();
        if !both && ring(second) {
            return Err(StepError::Unsupported(
                number,
                "kinks of a B-spline across a closed direction".to_string(),
            ));
        }
        let degrees = (self.u_degree, self.v_degree);
        let (second_degree, second_knots, second_closed) = self.direction(second);
        let mut strips = Vec::with_capacity(first_cut.starts().len());
        let mut rims: Vec<Vec<KinkPiece>> = Vec::with_capacity(first_cut.starts().len());
        for block in first_cut.pieces() {
            // The lines of the block along the second axis: the net of the block, its rows along v.
            let lines = match first {
                ParameterAxis::U => transposed(&block.lines),
                ParameterAxis::V => block.lines.clone(),
            };
            let along_second = lines_along(&lines, second);
            let second_cut = match SplineCut::new(second_degree, second_closed, second_knots, along_second.clone()) {
                Some(cut) => cut,
                None => SplineCut::whole(second_degree, second_knots, along_second)
                    .ok_or(StepError::Malformed(number, "n + p + 1 knots for n control points"))?,
            };
            let mut cells = Vec::with_capacity(second_cut.starts().len());
            let mut lower_rim = Vec::with_capacity(second_cut.starts().len());
            for piece in second_cut.pieces() {
                let (first_range, second_range) = (block.range, piece.range);
                let range = Box2::from_points([
                    Vec2::ZERO
                        .with_component(first.index(), first_range.0)
                        .with_component(second.index(), second_range.0),
                    Vec2::ZERO
                        .with_component(first.index(), first_range.1)
                        .with_component(second.index(), second_range.1),
                ]);
                let (u_knots, v_knots) = match first {
                    ParameterAxis::U => (block.knots.clone(), piece.knots),
                    ParameterAxis::V => (piece.knots, block.knots.clone()),
                };
                let rows = match second {
                    ParameterAxis::U => transposed(&piece.lines),
                    ParameterAxis::V => piece.lines,
                };
                let surface = patch(number, degrees, (u_knots, v_knots), &rows, rational)?;
                lower_rim.push(kink_piece(number, &surface, first, first_range.0, second_range)?);
                let bounds = surface.bounding_box(range);
                cells.push(Cell { surface, range, bounds });
            }
            let range = Box2::from_points(cells.iter().flat_map(|c| [c.range.min, c.range.max]));
            let further = if cells.len() > 1 {
                Some(KinkedSurface::of_cells(number, second, &cells, block.range)?)
            } else {
                None
            };
            strips.push(Strip { cells, range, further });
            rims.push(lower_rim);
        }
        let closed = first_cut.is_ring();
        let kinks: Vec<Kink> = first_cut
            .starts()
            .iter()
            .zip(rims)
            .skip(if closed { 0 } else { 1 })
            .map(|(&at, pieces)| Kink { at, pieces })
            .collect();
        Ok(Some(KinkedSurface::new(first, strips, kinks, closed)))
    }
}

/// A patch with the given degrees and knots and the homogeneous net `rows` (rows along v), weights if `rational`.
///
/// # Errors
/// [`StepError::Nurbs`] for knots or weights that break the rules of the kernel.
fn patch(
    number: u64,
    (u_degree, v_degree): (usize, usize),
    (u_knots, v_knots): (Vec<f64>, Vec<f64>),
    rows: &HomogeneousNet,
    rational: bool,
) -> Result<Surface, StepError> {
    let nurbs = |e| StepError::Nurbs(number, e);
    let u = KnotVector::new(u_degree, u_knots, false).map_err(nurbs)?;
    let v = KnotVector::new(v_degree, v_knots, false).map_err(nurbs)?;
    let points = rows.iter().flatten().map(|&(q, w)| q * (1.0 / w)).collect();
    let weights = if rational {
        rows.iter().flatten().map(|&(_, w)| w).collect()
    } else {
        Vec::new()
    };
    let surface = NurbsSurface::new(Arc::new(u), Arc::new(v), points, weights).map_err(nurbs)?;
    Ok(Surface::Nurbs(Arc::new(surface)))
}

/// The piece of a kink on the lower rim of `surface` across `across`: its parameter line where the parameter across
/// is `at`, over `range` along.
///
/// # Errors
/// [`StepError::Unsupported`] for a rim that contracts to a point.
fn kink_piece(
    number: u64,
    surface: &Surface,
    across: ParameterAxis,
    at: f64,
    range: (f64, f64),
) -> Result<KinkPiece, StepError> {
    let curve = surface
        .parameter_line(across.other(), at)
        .ok_or(StepError::Unsupported(
            number,
            "a kink of a B-spline that contracts to a point".to_string(),
        ))?;
    let edge = match &curve {
        Curve::Nurbs(nurbs) if nurbs.points().len() == 2 && !nurbs.is_rational() => {
            let (p, q) = (nurbs.points()[0], nurbs.points()[1]);
            (q - p)
                .normalized()
                .map_or(curve.clone(), |direction| Curve::Line(Line::new(p, direction)))
        }
        _ => curve.clone(),
    };
    Ok(KinkPiece {
        bounds: curve.bounding_box(range.0, range.1),
        projection: PreparedCurve::new(&curve, range.0, range.1),
        curve,
        edge,
        range,
        above: surface.clone(),
    })
}

impl Strip {
    /// The distance between the two rims of the strip, at the start of the range along.
    fn extent(&self, across: ParameterAxis) -> f64 {
        let (cell, along) = (&self.cells[0], across.other());
        let s = self.range.min.component(along.index());
        let at = |a: f64| {
            let uv = Vec2::ZERO
                .with_component(across.index(), a)
                .with_component(along.index(), s);
            cell.surface.eval(uv.x, uv.y)
        };
        (at(self.range.max.component(across.index())) - at(self.range.min.component(across.index()))).length()
    }
}

impl KinkedSurface {
    /// The surface of `strips` across `across` with the `kinks` between them.
    fn new(across: ParameterAxis, strips: Vec<Strip>, kinks: Vec<Kink>, closed: bool) -> KinkedSurface {
        let mut surface = KinkedSurface {
            across,
            strips,
            kinks,
            closed,
            reach: Vec::new(),
        };
        surface.reach = (0..surface.kinks.len())
            .map(|k| {
                smaller_exact(
                    surface.strips[surface.above(k)].extent(across),
                    surface.strips[surface.below(k)].extent(across),
                    "the extents of two strips, of which the narrower bounds the reach: a tie changes nothing",
                ) / 2.0
            })
            .collect();
        surface
    }

    /// The strip `range` of patches `cells` divided across `across` between them, one strip per patch.
    ///
    /// # Errors
    /// As [`kink_piece`].
    fn of_cells(
        number: u64,
        across: ParameterAxis,
        cells: &[Cell],
        range: (f64, f64),
    ) -> Result<KinkedSurface, StepError> {
        let mut kinks = Vec::with_capacity(cells.len() - 1);
        for cell in &cells[1..] {
            let at = cell.range.min.component(across.index());
            kinks.push(Kink {
                at,
                pieces: vec![kink_piece(number, &cell.surface, across, at, range)?],
            });
        }
        let strips = cells
            .iter()
            .map(|cell| Strip {
                cells: vec![cell.clone()],
                range: cell.range,
                further: None,
            })
            .collect();
        Ok(KinkedSurface::new(across, strips, kinks, false))
    }

    /// The strip above kink `k`.
    fn above(&self, k: usize) -> usize {
        if self.closed { k } else { k + 1 }
    }

    /// The strip below kink `k`.
    fn below(&self, k: usize) -> usize {
        if self.closed {
            (k + self.strips.len() - 1) % self.strips.len()
        } else {
            k
        }
    }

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

    /// The point of kink `k` nearest to `p`: the index of its piece, the parameter along and the distance.
    ///
    /// # Cost
    /// A box distance per piece. Only pieces whose boxes can improve or tie the best distance need a projection.
    fn nearest(&self, k: usize, p: Vec3) -> (usize, f64, f64) {
        let mut best = (0, 0.0, f64::INFINITY);
        for (i, piece) in self.kinks[k].pieces.iter().enumerate() {
            if beyond_best(piece.bounds.distance_to(p), best.2) {
                continue;
            }
            let (s, distance) = piece.projection.project(p);
            if compare_exact(
                distance,
                best.2,
                "the nearest of a few pieces of a kink: on a tie the first, whose parameter at a shared end is the same",
            ) == Ordering::Less
            {
                best = (i, s, distance);
            }
        }
        best
    }

    /// The derivatives of the patch above kink `k` at its piece `i` and the parameter `s` along.
    fn derivatives_at(&self, k: usize, i: usize, s: f64) -> pm_geometry::SurfaceDerivatives {
        let uv = Vec2::ZERO
            .with_component(self.across.index(), self.kinks[k].at)
            .with_component(self.across.other().index(), s);
        self.kinks[k].pieces[i].above.derivatives(uv.x, uv.y, 1)
    }

    /// The side of `p` of kink `k`, in mm along the surface in the direction of the rising parameter across, and the
    /// distance of `p` from the kink with the parameter of the nearest point on it: (side, distance, s).
    fn side(&self, k: usize, p: Vec3) -> (f64, f64, f64) {
        let (i, s, distance) = self.nearest(k, p);
        let across = self.derivatives_at(k, i, s).along(self.across).at(1);
        let foot = self.kinks[k].pieces[i].curve.eval(s);
        let side = across.normalized().map_or(0.0, |d| (p - foot).dot(d));
        (side, distance, s)
    }

    /// The index of the strip nearest to `p`.
    ///
    /// # Cost
    /// A box distance per patch and a projection for each that can improve or tie the best distance.
    fn strip_of(&self, p: Vec3) -> usize {
        let mut best = (0, f64::INFINITY);
        for (j, strip) in self.strips.iter().enumerate() {
            for cell in &strip.cells {
                if beyond_best(cell.bounds.distance_to(p), best.1) {
                    continue;
                }
                let (_, distance) = cell.surface.project(p, cell.range);
                if compare_exact(
                    distance,
                    best.1,
                    "the nearest of a few patches: on a tie the one with the lowest index",
                ) == Ordering::Less
                {
                    best = (j, distance);
                }
            }
        }
        best.0
    }

    /// The strip that the lane `(e, direction)` of a face with `facing` belongs to: the strip nearest its middle, and for
    /// a lane along a kink the strip on its left, where the face lies.
    ///
    /// # Errors
    /// [`StepError::Import`] for an edge whose range cannot be found; [`StepError::Malformed`] for a lane along a kink
    /// whose left side runs along it.
    fn strip_of_lane(
        &self,
        spec: &BoundarySpec,
        (e, direction): (usize, Direction),
        facing: Facing,
        number: u64,
    ) -> Result<usize, StepError> {
        let edge = &spec.edges[e];
        let ((t0, t1), _) = spec.edge_range(e).map_err(StepError::Import)?;
        let t = (t0 + t1) / 2.0;
        let middle = edge.curve.eval(t);
        // Test the Curve at the same resolution as a crossing. The tolerance for identifying a cut with a
        // Vertex also admits distinct points of the Curve on either side of the kink.
        let (start, end) = (edge.curve.eval(t0), edge.curve.eval(t1));
        let near = |k: usize, q: Vec3| {
            let (side, distance, _) = self.side(k, q);
            matches!(classify(side, LINEAR_RESOLUTION), Comparison::Within) && self.at_kink(k, distance)
        };
        let along = (0..self.kinks.len())
            .find(|&k| edge.start != edge.end && near(k, start) && near(k, end) && near(k, middle));
        let Some(k) = along else {
            return Ok(self.strip_of(middle));
        };
        let (i, s, _) = self.nearest(k, middle);
        let d = self.derivatives_at(k, i, s);
        let tangent = match direction {
            Direction::Along => edge.curve.derivatives(t, 1).at(1),
            Direction::Against => -edge.curve.derivatives(t, 1).at(1),
        };
        // Seen from the normal of the surface the face lies to the left of a loop that faces out, else to the right.
        let normal = d.at(1, 0).cross(d.at(0, 1));
        let left = match facing {
            Facing::Outward => normal.cross(tangent),
            Facing::Inward => tangent.cross(normal),
        };
        let malformed = StepError::Malformed(number, "an edge along a kink with the face beside it");
        let (Some(left), Some(across)) = (left.normalized(), d.along(self.across).at(1).normalized()) else {
            return Err(malformed);
        };
        match left.side_within(across, self.reach[k], LINEAR_RESOLUTION) {
            Comparison::Greater => Ok(self.above(k)),
            Comparison::Less => Ok(self.below(k)),
            Comparison::Within => Err(malformed),
        }
    }

    /// The parameters on edge `(t0, t1)` of `curve` where it crosses a kink, rising, each with the kink.
    ///
    /// Only samples on opposite sides bracket a crossing. Samples within resolution of the kink leave the last
    /// resolved side unchanged, including where the Curve reaches the kink at an end or touches it and turns back.
    ///
    /// # Cost
    /// One box test per piece, then at most [`SAMPLES_PER_STRIP`] projections per strip onto each kink within
    /// reach, plus the ends and the halvings per crossing.
    fn crossings(&self, curve: &Curve, (t0, t1): (f64, f64)) -> Vec<(f64, usize)> {
        let parts = SAMPLES_PER_STRIP * self.strips.len();
        let bounds = curve.bounding_box(t0, t1);
        let mut found = Vec::new();
        for (k, kink) in self.kinks.iter().enumerate() {
            if !kink
                .pieces
                .iter()
                .any(|piece| self.at_kink(k, bounds.distance_to_box(&piece.bounds)))
            {
                continue;
            }
            let side = |t| classify(self.side(k, curve.eval(t)).0, LINEAR_RESOLUTION);
            // The last sample that lay on a side of the kink, with that side: never within the resolution of it.
            let mut resolved: Option<(f64, Comparison)> = None;
            for b in part_bounds(t0, t1, parts) {
                let now = side(b);
                let crossed = match (resolved.map(|(_, before)| before), now) {
                    (_, Comparison::Within) => continue,
                    (None, _)
                    | (Some(Comparison::Less), Comparison::Less)
                    | (Some(Comparison::Greater), Comparison::Greater) => false,
                    (Some(Comparison::Less), Comparison::Greater) | (Some(Comparison::Greater), Comparison::Less) => {
                        true
                    }
                    (Some(Comparison::Within), _) => unreachable!("only a sample on a side of the kink is kept"),
                };
                if let Some((a, before)) = resolved
                    && crossed
                {
                    let t = refine(&side, a, b, before);
                    if self.at_kink(k, self.nearest(k, curve.eval(t)).2) {
                        found.push((t, k));
                    }
                }
                resolved = Some((b, now));
            }
        }
        found.sort_by_key(|&(t, _)| total_order_key(t));
        found
    }

    /// The edges along kink `k` from the vertex `low` to the vertex `high` further along it: one per piece of the kink
    /// between them, with new vertices where the pieces meet, except within the largest local tolerance of the foot of
    /// `low` or `high` on the kink; returns them in their order.
    ///
    /// # Cost
    /// Two projections onto every piece of the kink.
    fn edges_along(&self, spec: &mut BoundarySpec, k: usize, (low, high): (usize, usize)) -> Vec<usize> {
        let pieces = &self.kinks[k].pieces;
        let ((i, lo, _), (j, hi, _)) = (
            self.nearest(k, spec.vertices[low]),
            self.nearest(k, spec.vertices[high]),
        );
        let (p, q) = (pieces[i].curve.eval(lo), pieces[j].curve.eval(hi));
        let mut at = vec![(lo, low)];
        for piece in &pieces[1..] {
            let s = piece.range.0;
            let inside = matches!(
                (compare_parameters(s, lo), compare_parameters(s, hi)),
                (Comparison::Greater, Comparison::Less)
            );
            let corner = piece.curve.eval(s);
            if inside && !corner.coincides(p, MAX_LOCAL_TOL) && !corner.coincides(q, MAX_LOCAL_TOL) {
                spec.vertices.push(corner);
                at.push((s, spec.vertices.len() - 1));
            }
        }
        at.push((hi, high));
        let mut edges = Vec::with_capacity(at.len() - 1);
        for w in at.windows(2) {
            let s = (w[0].0 + w[1].0) / 2.0;
            let piece = pieces
                .iter()
                .rposition(|piece| {
                    compare_exact(
                        piece.range.0,
                        s,
                        "the starts of the pieces of a kink against a parameter between two of its vertices",
                    ) != Ordering::Greater
                })
                .unwrap_or(0);
            spec.edges.push(BoundaryEdge {
                curve: pieces[piece].edge.clone(),
                start: w[0].1,
                end: w[1].1,
            });
            edges.push(spec.edges.len() - 1);
        }
        edges
    }
}

/// Whether a candidate whose box lies `box_distance` from a point can be skipped in the search for the nearest one,
/// because it lies farther than the `best` distance found so far by more than the linear resolution. A box within
/// resolution of the best distance may hold a tie, which the searches settle by the order of the candidates.
fn beyond_best(box_distance: f64, best: f64) -> bool {
    match compare_with_tolerance(box_distance, best, LINEAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The parameter in (a, b) where `side`, which is `first` at a and the opposite at b, comes within its tolerance of
/// zero, by halving.
fn refine(side: &impl Fn(f64) -> Comparison, mut a: f64, mut b: f64, first: Comparison) -> f64 {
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
    let shells = spec.solids.iter_mut().flat_map(|solid| solid.shells.iter_mut());
    for face in shells.chain(spec.sheets.iter_mut()).flatten() {
        face.loops.iter_mut().for_each(replace);
    }
    for face in pending {
        face.loops.iter_mut().for_each(replace);
    }
    vertices
}

/// Divides every face on a surface with kinks into its patches, and adds them to their shells: first into the strips
/// between the kinks across one axis, then every strip that has kinks along into its patches in the same way.
///
/// # Parameters
/// - `spec`: the description, complete but for the faces in `pending`; its edges gain vertices.
/// - `pending`: the faces to divide.
///
/// # Errors
/// [`StepError::Malformed`] for a bound that does not close over a kink or a lane along a kink with the face beside
/// it; [`StepError::Import`] for an edge whose range cannot be found.
///
/// # Cost
/// Per face [`KinkedSurface::crossings`] per edge of its bounds, and a projection per patch per piece of an edge.
pub(crate) fn split_faces(spec: &mut BoundarySpec, mut pending: Vec<KinkedFace>) -> Result<(), StepError> {
    let mut i = 0;
    while i < pending.len() {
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
                    if matches!(classify(side, MAX_LOCAL_TOL), Comparison::Within) && surface.at_kink(k, distance) {
                        set.insert(vertex);
                    }
                }
            }
            let mut at: Vec<Vec3> = Vec::new();
            let mut of_new: Vec<(usize, usize)> = Vec::new();
            // A crossing within the largest local tolerance of the foot of a vertex on the curve is that vertex.
            let feet = (curve.eval(t0), curve.eval(t1));
            for (t, k) in surface.crossings(&curve, (t0, t1)) {
                let p = curve.eval(t);
                let known = |q: Vec3| q.coincides(p, MAX_LOCAL_TOL);
                if known(feet.0) {
                    on_kink[k].insert(first);
                } else if known(feet.1) {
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
        let (faces, further) = strip_faces(spec, &pending[i], &on_kink)?;
        pending[i].shell.faces(spec).extend(faces);
        pending.extend(further);
        i += 1;
    }
    Ok(())
}

/// The faces of a face on a surface with kinks, one per strip with lanes, after its edges are divided at the kinks:
/// the lanes of the strip, joined by edges along the kinks that the face crosses. A strip with kinks along becomes a
/// face to divide further, the others faces of the description.
fn strip_faces(
    spec: &mut BoundarySpec,
    face: &KinkedFace,
    on_kink: &[BTreeSet<usize>],
) -> Result<(Vec<BoundaryFace>, Vec<KinkedFace>), StepError> {
    let surface = &face.surface;
    let strips = surface.strips.len();
    let mut lanes: Vec<Vec<(usize, Direction)>> = vec![Vec::new(); strips];
    for &lane in face.loops.iter().flatten() {
        lanes[surface.strip_of_lane(spec, lane, face.facing, face.number)?].push(lane);
    }
    let ends = |spec: &BoundarySpec, (e, direction): (usize, Direction)| {
        let edge = &spec.edges[e];
        direction.ordered(edge.start, edge.end)
    };
    // Along each kink the edges between two vertices, the same for the strips on both sides.
    let mut along: BTreeMap<(usize, usize, usize), Vec<usize>> = BTreeMap::new();
    let mut faces = Vec::with_capacity(strips);
    let mut further = Vec::new();
    for (j, strip) in surface.strips.iter().enumerate() {
        let of_strip = &lanes[j];
        if of_strip.is_empty() {
            continue;
        }
        let starts: BTreeMap<usize, usize> = of_strip
            .iter()
            .enumerate()
            .map(|(i, &lane)| (ends(spec, lane).0, i))
            .collect();
        // A cut connects chains. A Vertex inside a chain already has its incoming Lane, even at a kink.
        let mut open = starts.clone();
        for &lane in of_strip {
            open.remove(&ends(spec, lane).1);
        }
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
                let end = ends(spec, of_strip[at]).1;
                let next = match starts.get(&end) {
                    Some(&next) => next,
                    None => {
                        let (next, kink_lanes) =
                            along_the_kink(spec, (surface, on_kink), j, end, &open, face.facing, &mut along)
                                .ok_or(StepError::Malformed(face.number, "a bound that closes over a kink"))?;
                        lp.extend(kink_lanes);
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
        match &strip.further {
            Some(divided) => further.push(KinkedFace {
                number: face.number,
                shell: face.shell,
                surface: divided.clone(),
                facing: face.facing,
                loops,
                points,
            }),
            None => faces.push(BoundaryFace {
                surface: strip.cells[0].surface.clone(),
                facing: face.facing,
                loops,
                points,
            }),
        }
    }
    Ok((faces, further))
}

/// From vertex `end` on a kink at the rim of strip `j`, the next vertex along the kink where a chain of the strip
/// starts, in the direction that keeps the face on the left of its loop: the index of that lane among `starts`, and the
/// lanes along the kink that lead there, edges created once for both strips beside it.
fn along_the_kink(
    spec: &mut BoundarySpec,
    (surface, on_kink): (&KinkedSurface, &[BTreeSet<usize>]),
    j: usize,
    end: usize,
    starts: &BTreeMap<usize, usize>,
    facing: Facing,
    along: &mut BTreeMap<(usize, usize, usize), Vec<usize>>,
) -> Option<(usize, Vec<(usize, Direction)>)> {
    // Seen from the normal of the surface a loop runs counterclockwise in (u, v) around the face: on the upper rim of a
    // strip across v back along u, on the upper rim of a strip across u on along v, and the other way on the lower
    // rims. Against the normal the other way.
    let outward = facing == Facing::Outward;
    let rising_above = match surface.across {
        ParameterAxis::U => outward,
        ParameterAxis::V => !outward,
    };
    let sides = [(surface.upper(j), rising_above), (surface.lower(j), !rising_above)];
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
            let edges = along
                .entry((kink, low, high))
                .or_insert_with(|| surface.edges_along(spec, kink, (low, high)));
            let lanes = if rising {
                edges.iter().map(|&e| (e, Direction::Along)).collect()
            } else {
                edges.iter().rev().map(|&e| (e, Direction::Against)).collect()
            };
            return Some((starts[&vertex], lanes));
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
    use pm_numerics::{cos, part_bound, sin, tan};
    use pm_operations::ImportCell;
    use pm_topology::{BodyId, World};

    use super::*;
    use crate::part21::Parameter::Real;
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
            self.add(&format!(
                "CARTESIAN_POINT('',({},{},{}))",
                Real(p.x),
                Real(p.y),
                Real(p.z)
            ))
        }

        fn direction(&mut self, p: Vec3) -> String {
            self.add(&format!("DIRECTION('',({},{},{}))", Real(p.x), Real(p.y), Real(p.z)))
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

        /// A ruled surface between two lines of control points written the other way round: cubic across, along the
        /// lines, and linear along.
        fn ruled_across(&mut self, rows: [&[Vec3]; 2], multiplicities: &str, knots: &str) -> String {
            let lines: Vec<String> = (0..rows[0].len())
                .map(|i| {
                    let (p, q) = (self.point(rows[0][i]), self.point(rows[1][i]));
                    format!("({p},{q})")
                })
                .collect();
            self.add(&format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',3,1,({}),.RULED_SURF.,.F.,.F.,.F.,({multiplicities}),(2,2),\
                 ({knots}),(0.,1.),.UNSPECIFIED.)",
                lines.join(",")
            ))
        }

        /// A cubic B-spline curve through `points` with knots.
        fn cubic(&mut self, points: &[Vec3], multiplicities: &str, knots: &str) -> String {
            let refs: Vec<String> = points.iter().map(|&p| self.point(p)).collect();
            self.add(&format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.F.,.F.,({multiplicities}),({knots}),.UNSPECIFIED.)",
                refs.join(",")
            ))
        }

        /// Reads the structure as one solid of `faces`.
        fn read(mut self, faces: &[String]) -> Result<(World, Vec<BodyId>), StepError> {
            let shell = self.add(&format!("CLOSED_SHELL('',({}))", faces.join(",")));
            self.add(&format!("MANIFOLD_SOLID_BREP('',{shell})"));
            self.finish()
        }

        /// Reads the structure as one sheet of `faces`.
        fn read_sheet(mut self, faces: &[String]) -> Result<(World, Vec<BodyId>), StepError> {
            let shell = self.add(&format!("OPEN_SHELL('',({}))", faces.join(",")));
            self.add(&format!("SHELL_BASED_SURFACE_MODEL('',({shell}))"));
            self.finish()
        }

        /// Reads the structure.
        fn finish(self) -> Result<(World, Vec<BodyId>), StepError> {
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
        assert!(frustum(1).is_err());
    }

    /// Reads a prism whose wall is a ruled surface with a kink, the wall written linear across and cubic along, or
    /// `transposed` the other way round, and checks it.
    fn prism(transposed: bool) {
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
        // Written the other way round, the normal of the wall turns, and the face is against it.
        let wall = if transposed {
            w.ruled_across([&row(0.0), &row(2.0)], "4,2,4", "0.,1.,2.")
        } else {
            w.ruled([&row(0.0), &row(2.0)], false, "4,2,4", "0.,1.,2.")
        };
        let bound = w.bound(&[
            (&rims[0][1], false),
            (&rims[0][0], false),
            (&up[0], true),
            (&rims[1][0], true),
            (&rims[1][1], true),
            (&up[2], false),
        ]);
        let mut faces = vec![w.face(&[bound], &wall, !transposed)];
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
    fn an_open_ruled_surface_divides_at_the_vertices_on_its_kink() {
        prism(false);
    }

    #[test]
    fn a_kink_across_u_divides_the_surface_as_one_across_v() {
        prism(true);
    }

    /// A planar sheet with a jump in the second derivative of x at x = 0. The polygon runs counterclockwise
    /// about +z. Reversing the Curves leaves the Lanes unchanged.
    fn trimmed_sheet(polygon: &[(f64, f64)], reverse: bool) -> (World, BodyId) {
        let mut w = Writer::new();
        let row = |y| [-3.0, -2.0, -1.0, 1.0, 3.0, 4.0].map(|x| Vec3::new(x, y, 0.0));
        let surface = w.ruled([&row(0.0), &row(1.0)], false, "4,2,4", "0.,1.,2.");
        let vertices: Vec<_> = polygon
            .iter()
            .map(|&(x, y)| {
                let p = Vec3::new(x, y, 0.0);
                (w.vertex(p), p)
            })
            .collect();
        let at = |i: usize| (vertices[i].0.as_str(), vertices[i].1);
        let edges: Vec<_> = (0..polygon.len())
            .map(|i| {
                let (a, b) = (at(i), at((i + 1) % polygon.len()));
                if reverse { w.line_edge(b, a) } else { w.line_edge(a, b) }
            })
            .collect();
        let lanes: Vec<_> = edges.iter().map(|e| (e.as_str(), !reverse)).collect();
        let bound = w.bound(&lanes);
        let face = w.face(&[bound], &surface, false);
        let (world, bodies) = w.read_sheet(&[face]).expect("the sheet reads");
        assert_eq!(world.deep_check(None), vec![]);
        (world, bodies[0])
    }

    #[test]
    fn leaving_a_kink_at_a_shallow_angle_keeps_the_lane_in_its_strip() {
        // The returning Lane of the narrow tip departs into x > 0. It has samples within resolution of the kink
        // and its other end can be within a Vertex tolerance, but it never crosses to the other side.
        for gap in [MAX_LOCAL_TOL * 2.0, LINEAR_RESOLUTION * SAMPLES_PER_STRIP as f64] {
            for reverse in [false, true] {
                let polygon = [(0.0, 1.0), (0.0, 0.0), (gap, 0.5), (1.0, 1.0)];
                let (world, body) = trimmed_sheet(&polygon, reverse);
                let body = world.body(body);
                assert_eq!(body.faces().count(), 1);
                assert_eq!(body.edges().count(), polygon.len());
            }
        }
    }

    #[test]
    fn a_cut_joins_only_open_ends_even_when_a_corner_lies_near_it() {
        // The strip at x < 0 has a notch. Its tip already has both Lanes and cannot end the cut from bottom to top.
        for gap in [MAX_LOCAL_TOL * 2.0, MAX_LOCAL_TOL / 2.0] {
            let polygon = [(-1.0, 0.0), (1.0, 0.0), (1.0, 1.0), (-1.0, 1.0), (-gap, 0.5)];
            let (world, body) = trimmed_sheet(&polygon, false);
            let body = world.body(body);
            assert_eq!(body.faces().count(), 2);
            // Each crossing divides an Edge and the two strips share one new Edge.
            assert_eq!(body.edges().count(), polygon.len() + 2 + 1);
        }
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
            u_closed: false,
            v_closed: false,
            rows: &rows,
            weights: &[],
        };
        let split = net.split(1).expect("reads").expect("two strips");
        assert_eq!((split.strips.len(), split.kinks.len()), (2, 1));
        let kink = split.strips[0].cells[0].surface.eval(0.5, 1.0);
        assert!(kink.coincides(Vec3::new(3.0, 1.0, 1.0), 1e-12), "{kink:?}");
        assert!(split.strips[1].cells[0].surface.eval(0.5, 1.0).coincides(kink, 1e-12));
        assert!(split.kinks[0].pieces[0].curve.eval(0.5).coincides(kink, 1e-12));
        let middle = split.strips[0].cells[0].surface.eval(0.5, 0.5);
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
            u_closed: false,
            v_closed: false,
            rows: &rows,
            weights: &[],
        };
        assert!(net.split(1).expect("reads").is_none());
    }

    /// The control points of the closed cubic of [`hermite_ring`] in the clamped form: from the joint at the angle 0
    /// around to it, with the double knots inside.
    fn clamped_hermite_ring(spans: usize, r: f64, z: f64) -> Vec<Vec3> {
        let ring = hermite_ring(spans, r, z);
        let joint = Vec3::new(r, 0.0, z);
        let mut points = vec![joint];
        points.extend_from_slice(&ring[1..ring.len() - 1]);
        points.push(joint);
        points
    }

    /// The multiplicities and the knots of a clamped cubic with a double knot at each of its `spans` − 1 joints.
    fn clamped_double_knots(spans: usize) -> (String, String) {
        let mut multiplicities = vec!["4"];
        multiplicities.extend(std::iter::repeat_n("2", spans - 1));
        multiplicities.push("4");
        let values: Vec<String> = (0..=spans).map(|j| format!("{:?}", j as f64)).collect();
        (multiplicities.join(","), values.join(","))
    }

    /// The cone of [`frustum`] with its side as a clamped ring: the file calls it closed, and its clamped ends meet at
    /// the angle 0. With `seam` the side is bounded by one loop over a seam edge there instead of by the two rims.
    fn clamped_frustum(spans: usize, seam: bool) -> Result<(World, Vec<BodyId>), StepError> {
        let mut w = Writer::new();
        let (p, q) = (Vec3::new(10.0, 0.0, 0.0), Vec3::new(8.0, 0.0, 5.0));
        let (low, high) = (w.vertex(p), w.vertex(q));
        let (lower, upper) = (Vec3::ZERO, Vec3::Z * 5.0);
        let frame = w.frame(lower, Vec3::Z, Vec3::X);
        let circle = w.add(&format!("CIRCLE('',{frame},10.)"));
        let bottom_rim = w.edge(&low, &low, &circle);
        let frame = w.frame(upper, Vec3::Z, Vec3::X);
        let circle = w.add(&format!("CIRCLE('',{frame},8.)"));
        let top_rim = w.edge(&high, &high, &circle);
        let (mults, knots) = clamped_double_knots(spans);
        let side = w.ruled(
            [
                &clamped_hermite_ring(spans, 10.0, 0.0),
                &clamped_hermite_ring(spans, 8.0, 5.0),
            ],
            true,
            &mults,
            &knots,
        );
        let bounds = if seam {
            let up = w.line_edge((&low, p), (&high, q));
            vec![w.bound(&[(&bottom_rim, true), (&up, true), (&top_rim, false), (&up, false)])]
        } else {
            vec![w.bound(&[(&bottom_rim, true)]), w.bound(&[(&top_rim, false)])]
        };
        let side = w.face(&bounds, &side, false);
        let plane = w.plane(lower, Vec3::Z, Vec3::X);
        let b = w.bound(&[(&bottom_rim, false)]);
        let bottom = w.face(&[b], &plane, false);
        let plane = w.plane(upper, Vec3::Z, Vec3::X);
        let t = w.bound(&[(&top_rim, true)]);
        let top = w.face(&[t], &plane, true);
        w.read(&[side, bottom, top])
    }

    #[test]
    fn a_clamped_ring_with_double_knots_is_cut_at_its_seam_too() {
        // The rims cross the 15 kinks inside and meet the seam at their vertices: 16 strips as from the unclamped form.
        // A seam edge of the file lies along the kink at the seam; each of its lanes goes to the strip on its left.
        for seam in [false, true] {
            let (world, bodies) = clamped_frustum(16, seam).expect("the file reads");
            assert_eq!(world.deep_check(None), vec![], "seam {seam}");
            assert_eq!(world.body(bodies[0]).faces().count(), 16 + 2, "seam {seam}");
            assert_eq!(world.body(bodies[0]).edges().count(), 48, "seam {seam}");
            let expected = std::f64::consts::PI * 5.0 / 3.0 * (100.0 + 80.0 + 64.0);
            let measured = volume(&world, bodies[0]);
            assert!((measured - expected).abs() < 1e-3, "{measured} against {expected}");
        }
    }

    /// The control points of the profile of the prism: two cubics with a tangent joint at which the curvature jumps,
    /// a double knot at 1 of the knots 0, 1, 2.
    const PROFILE: [(f64, f64); 6] = [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (4.0, 1.0), (4.5, 2.0), (6.0, 2.0)];

    /// The profile along x, rising in z.
    fn across_x(i: usize) -> Vec3 {
        Vec3::new(PROFILE[i].0, 0.0, PROFILE[i].1)
    }

    /// The profile along y, rising in z by half as much.
    fn across_y(j: usize) -> Vec3 {
        Vec3::new(0.0, PROFILE[j].0, PROFILE[j].1 / 2.0)
    }

    /// The derivative of the profile at u in 0 … 2, (x′, z′), from its two Bézier pieces.
    fn profile_derivative(u: f64) -> (f64, f64) {
        let mid = ((PROFILE[2].0 + PROFILE[3].0) / 2.0, (PROFILE[2].1 + PROFILE[3].1) / 2.0);
        let (b, t) = if u < 1.0 {
            ([PROFILE[0], PROFILE[1], PROFILE[2], mid], u)
        } else {
            ([mid, PROFILE[3], PROFILE[4], PROFILE[5]], u - 1.0)
        };
        let s = 1.0 - t;
        let d = |k: usize| (b[k + 1].0 - b[k].0, b[k + 1].1 - b[k].1);
        let (d0, d1, d2) = (d(0), d(1), d(2));
        let (a, c, e) = (3.0 * s * s, 6.0 * s * t, 3.0 * t * t);
        (a * d0.0 + c * d1.0 + e * d2.0, a * d0.1 + c * d1.1 + e * d2.1)
    }

    #[test]
    fn a_surface_with_kinks_in_both_directions_becomes_a_patch_per_cell() {
        // The translation surface S(u, v) = P(u) + Q(v) of the profile along x and along y, the net P_i + Q_j with the
        // double knot in u and in v, as a sheet bounded by its four rims. The rims are cubics with the kink, so each
        // becomes two edges; the kink across u is cut at the corner where it meets the kink across v: 4 patches, 12
        // edges, 9 vertices.
        let mut w = Writer::new();
        let net: Vec<String> = (0..6)
            .map(|i| {
                let refs: Vec<String> = (0..6).map(|j| w.point(across_x(i) + across_y(j))).collect();
                format!("({})", refs.join(","))
            })
            .collect();
        let surface = w.add(&format!(
            "B_SPLINE_SURFACE_WITH_KNOTS('',3,3,({}),.UNSPECIFIED.,.F.,.F.,.F.,(4,2,4),(4,2,4),(0.,1.,2.),(0.,1.,2.),\
             .UNSPECIFIED.)",
            net.join(",")
        ));
        let corner = |i: usize, j: usize| across_x(i) + across_y(j);
        let vertices: Vec<String> = [(0, 0), (5, 0), (5, 5), (0, 5)]
            .iter()
            .map(|&(i, j)| w.vertex(corner(i, j)))
            .collect();
        let rim_u = |w: &mut Writer, j: usize| {
            let points: Vec<Vec3> = (0..6).map(|i| corner(i, j)).collect();
            w.cubic(&points, "4,2,4", "0.,1.,2.")
        };
        let rim_v = |w: &mut Writer, i: usize| {
            let points: Vec<Vec3> = (0..6).map(|j| corner(i, j)).collect();
            w.cubic(&points, "4,2,4", "0.,1.,2.")
        };
        let (bottom, top) = (rim_u(&mut w, 0), rim_u(&mut w, 5));
        let (left, right) = (rim_v(&mut w, 0), rim_v(&mut w, 5));
        let edges = [
            w.edge(&vertices[0], &vertices[1], &bottom),
            w.edge(&vertices[1], &vertices[2], &right),
            w.edge(&vertices[3], &vertices[2], &top),
            w.edge(&vertices[0], &vertices[3], &left),
        ];
        let bound = w.bound(&[
            (&edges[0], true),
            (&edges[1], true),
            (&edges[2], false),
            (&edges[3], false),
        ]);
        let face = w.face(&[bound], &surface, true);
        let (world, bodies) = w.read_sheet(&[face]).expect("the file reads");
        assert_eq!(world.deep_check(None), vec![]);
        let sheet = world.body(bodies[0]);
        assert_eq!((sheet.faces().count(), sheet.edges().count()), (4, 12));
        assert_eq!(sheet.vertices().count(), 9);
        // |S_u × S_v| = |(−z′(u) y′(v), −x′(u) z′(v) / 2, x′(u) y′(v))| by Simpson's rule on each of the four cells,
        // where it is smooth.
        let parts = 64;
        let simpson = |k: usize| match k {
            0 => 1.0,
            k if k == parts => 1.0,
            k if k % 2 == 1 => 4.0,
            _ => 2.0,
        };
        let mut expected = 0.0;
        for (cu, cv) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            let h = 1.0 / parts as f64;
            for a in 0..=parts {
                for b in 0..=parts {
                    // At the joint of a cell the derivative of the piece of the cell, which the other piece shares.
                    let (x, z) = profile_derivative(cu + a as f64 * h);
                    let (y, zv) = profile_derivative(cv + b as f64 * h);
                    let normal = Vec3::new(-z * y, -x * zv / 2.0, x * y);
                    expected += simpson(a) * simpson(b) * normal.length() * h * h / 9.0;
                }
            }
        }
        let area = sheet.area(1e-9).expect("converges");
        assert!((area - expected).abs() < 1e-6, "{area} against {expected}");
    }

    /// The homogeneous line of `points` without weights.
    fn line_of(points: &[Vec3]) -> HomogeneousNet {
        vec![points.iter().map(|&p| (p, 1.0)).collect()]
    }

    /// Knots expanded from comma-separated multiplicities and values.
    fn expand(multiplicities: &str, values: &str) -> Vec<f64> {
        multiplicities
            .split(',')
            .zip(values.split(','))
            .flat_map(|(m, v)| {
                let m: usize = m.parse().expect("a multiplicity");
                std::iter::repeat_n(v.parse::<f64>().expect("a knot"), m)
            })
            .collect()
    }

    #[test]
    fn a_curve_is_cut_at_its_kinks_and_not_at_simple_knots() {
        let points: Vec<Vec3> = (0..6).map(across_x).collect();
        let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let cut = SplineCut::new(3, false, &knots, line_of(&points)).expect("a kink at 1");
        assert!(!cut.is_ring());
        let pieces = cut.pieces();
        assert_eq!(
            pieces.iter().map(|p| p.range).collect::<Vec<_>>(),
            [(0.0, 1.0), (1.0, 2.0)]
        );
        // The joint is the middle of the two points around the double knot: the end of the first piece and the start
        // of the second.
        let joint = (across_x(2) + across_x(3)) * 0.5;
        assert!(pieces[0].lines[0][3].0.coincides(joint, 1e-12));
        assert!(pieces[1].lines[0][0].0.coincides(joint, 1e-12));
        let simple = [0.0, 0.0, 0.0, 0.0, 1.0, 1.5, 2.0, 2.0, 2.0, 2.0];
        assert!(SplineCut::new(3, false, &simple, line_of(&points)).is_none());
    }

    #[test]
    fn a_clamped_ring_is_cut_at_its_seam_and_an_unclamped_one_at_its_kinks() {
        // The same circle of 4 Hermite spans in both forms: 4 pieces from joint to joint, a ring.
        let (spans, r) = (4, 10.0);
        let joints: Vec<Vec3> = (0..=spans)
            .map(|j| {
                let a = TAU * j as f64 / spans as f64;
                Vec3::new(r * cos(a), r * sin(a), 0.0)
            })
            .collect();
        let (mults, values) = clamped_double_knots(spans);
        let clamped_knots = expand(&mults, &values);
        let clamped = SplineCut::new(3, true, &clamped_knots, line_of(&clamped_hermite_ring(spans, r, 0.0)));
        let (mults, values) = double_knots(spans);
        let unclamped_knots = expand(&mults, &values);
        let unclamped = SplineCut::new(3, true, &unclamped_knots, line_of(&hermite_ring(spans, r, 0.0)));
        for cut in [clamped.expect("kinks"), unclamped.expect("kinks")] {
            assert!(cut.is_ring());
            let pieces = cut.pieces();
            assert_eq!(pieces.len(), spans);
            for (j, piece) in pieces.iter().enumerate() {
                let line = &piece.lines[0];
                assert!(line[0].0.coincides(joints[j], 1e-9), "{j}: {:?}", line[0].0);
                assert!(line[line.len() - 1].0.coincides(joints[j + 1], 1e-9), "{j}");
            }
        }
        // Called open, the clamped form is the open spline from the joint at 0 around to it.
        let open = SplineCut::new(3, false, &clamped_knots, line_of(&clamped_hermite_ring(spans, r, 0.0)));
        assert!(!open.expect("kinks").is_ring());
    }

    #[test]
    fn a_ring_with_a_smooth_seam_is_cut_at_its_seam_too() {
        // A uniform closed cubic of 12 points in the unclamped form (15 points, knots 0 … 18, the range 3 … 15) with the
        // knots 7.5 and 9.5 inserted twice: cut at them and at the seam at 3, where the ring closes. All pieces lie on
        // the closed cubic as the reader reads it without the inserted knots.
        let distinct: Vec<Vec3> = (0..12)
            .map(|i| {
                let a = TAU * i as f64 / 12.0;
                Vec3::new(10.0 * cos(a), 6.0 * sin(a), sin(3.0 * a))
            })
            .collect();
        let mut points = distinct.clone();
        points.extend_from_slice(&distinct[..3]);
        let knots: Vec<f64> = (0..19).map(|k| k as f64).collect();
        let mut reference_points = vec![points.clone()];
        let reference_knots =
            crate::step::spline_knots(1, 3, true, knots.clone(), &mut reference_points, &mut Vec::new())
                .expect("a periodic cubic");
        let reference = NurbsCurve::new(Arc::new(reference_knots), reference_points.remove(0), Vec::new())
            .expect("a periodic cubic");
        let (mut knots, mut lines) = (knots, line_of(&points));
        for u in [7.5, 7.5, 9.5, 9.5] {
            pm_geometry::insert_knot(3, &mut knots, &mut lines, u);
        }
        let cut = SplineCut::new(3, true, &knots, lines).expect("kinks at 7.5 and 9.5");
        assert!(cut.is_ring());
        let pieces = cut.pieces();
        let ranges = [(3.0, 7.5), (7.5, 9.5), (9.5, 15.0)];
        assert_eq!(pieces.iter().map(|p| p.range).collect::<Vec<_>>(), ranges);
        for piece in pieces {
            let curve = line_curve(1, 3, piece.knots, &piece.lines[0], false).expect("a piece");
            for k in 0..=8 {
                let t = part_bound(piece.range.0, piece.range.1, 8, k);
                let (got, want) = (curve.eval(t), reference.eval(t));
                assert!(got.coincides(want, 1e-9), "{t}: {got:?} against {want:?}");
            }
        }
    }

    #[test]
    fn an_edge_on_a_curve_with_a_kink_is_one_edge_per_piece_it_runs_through() {
        let points: Vec<Vec3> = (0..6).map(across_x).collect();
        let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let cut = SplineCut::new(3, false, &knots, line_of(&points)).expect("a kink at 1");
        let SplineCurve::Kinked(curve) = KinkedCurve::of(1, &cut, false, LINEAR_RESOLUTION).expect("pieces") else {
            panic!("two pieces");
        };
        let joint = (across_x(2) + across_x(3)) * 0.5;
        let piece = |k: usize| &curve.chain.pieces()[k].curve;
        let (inside, beyond) = (piece(0).eval(0.5), piece(1).eval(1.5));
        let mut spec = BoundarySpec {
            vertices: vec![inside, beyond, joint],
            ..BoundarySpec::default()
        };
        // Across the kink: two edges with a new vertex at it.
        let edges = curve.edges(&mut spec, (0, 1), 1).expect("along the curve");
        assert_eq!(edges.len(), 2);
        assert!(spec.vertices[spec.edges[edges[0]].end].coincides(joint, 1e-12));
        assert_eq!((spec.edges[edges[0]].start, spec.edges[edges[1]].end), (0, 1));
        // Up to the kink, where a vertex is already: one edge.
        assert_eq!(curve.edges(&mut spec, (0, 2), 1).expect("along the curve").len(), 1);
        // Against the curve.
        assert!(matches!(
            curve.edges(&mut spec, (1, 0), 1),
            Err(StepError::Malformed(1, _))
        ));
        // To a vertex a little beyond the kink, within the largest local tolerance: the vertex stands for the kink.
        spec.vertices.push(joint + Vec3::X * (MAX_LOCAL_TOL / 2.0));
        let near = spec.vertices.len() - 1;
        assert_eq!(curve.edges(&mut spec, (0, near), 1).expect("along the curve").len(), 1);
    }

    #[test]
    fn an_edge_runs_across_the_seam_of_a_ring_whose_only_kink_is_there() {
        // A closed cubic of 128 spans after Hermite along a drop, whose corner is its seam: one curve from the corner
        // around to it. An edge between two vertices beside the corner gets a vertex there; a closed edge at the corner
        // is one edge.
        let spans = 128;
        let drop = |t: f64| {
            let a = TAU * t / spans as f64;
            Vec3::new(10.0 * sin(a / 2.0), 6.0 * sin(a), 0.0)
        };
        let slope = |t: f64| {
            let a = TAU * t / spans as f64;
            Vec3::new(5.0 * cos(a / 2.0), 6.0 * cos(a), 0.0) * (TAU / spans as f64)
        };
        let (mut points, mut knots) = (vec![drop(0.0)], vec![0.0; 4]);
        for i in 0..spans {
            let (a, b) = (i as f64, (i + 1) as f64);
            points.extend([drop(a) + slope(a) * (1.0 / 3.0), drop(b) - slope(b) * (1.0 / 3.0)]);
            knots.extend(std::iter::repeat_n(b, if i + 1 == spans { 4 } else { 2 }));
        }
        points.push(drop(spans as f64));
        let cut = SplineCut::new(3, true, &knots, line_of(&points)).expect("kinks");
        assert!(cut.is_ring());
        let SplineCurve::Kinked(curve) = KinkedCurve::of(1, &cut, false, LINEAR_RESOLUTION).expect("reads") else {
            panic!("a corner at the seam stays");
        };
        assert_eq!(curve.chain.pieces().len(), 1);
        let mut spec = BoundarySpec {
            vertices: vec![drop(121.5), drop(6.5), drop(0.0)],
            ..BoundarySpec::default()
        };
        let across = curve.edges(&mut spec, (0, 1), 1).expect("across the seam");
        assert_eq!(across.len(), 2);
        assert!(spec.vertices[spec.edges[across[0]].end].coincides(Vec3::ZERO, 1e-9));
        assert_eq!(curve.edges(&mut spec, (1, 0), 1).expect("along the curve").len(), 1);
        assert_eq!(curve.edges(&mut spec, (2, 2), 1).expect("around the curve").len(), 1);
    }

    #[test]
    fn a_ring_of_two_strips_divides_its_rims_at_both_kinks() {
        // A frustum whose side is a closed ruled surface of two cubics, each over half the turn, and whose rims are its
        // closed cubics with the same double knots: a vertex on one kink lies a strip away from the other one, across
        // the diameter, and must not count as on it. Each rim becomes two edges, and two edges join them along the
        // kinks.
        let spans = 2;
        let (mults, knots) = double_knots(spans);
        let mut w = Writer::new();
        let (bottom_ring, top_ring) = (hermite_ring(spans, 10.0, 0.0), hermite_ring(spans, 8.0, 5.0));
        let (low, high) = (w.vertex(Vec3::new(10.0, 0.0, 0.0)), w.vertex(Vec3::new(8.0, 0.0, 5.0)));
        let rim = |w: &mut Writer, points: &[Vec3]| {
            let refs: Vec<String> = points.iter().map(|&p| w.point(p)).collect();
            w.add(&format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.T.,.F.,({mults}),({knots}),.UNSPECIFIED.)",
                refs.join(",")
            ))
        };
        let (bottom_curve, top_curve) = (rim(&mut w, &bottom_ring), rim(&mut w, &top_ring));
        let bottom_rim = w.edge(&low, &low, &bottom_curve);
        let top_rim = w.edge(&high, &high, &top_curve);
        let side = w.ruled([&bottom_ring, &top_ring], true, &mults, &knots);
        let (b, t) = (w.bound(&[(&bottom_rim, true)]), w.bound(&[(&top_rim, false)]));
        let side = w.face(&[b, t], &side, false);
        let plane = w.plane(Vec3::ZERO, Vec3::Z, Vec3::X);
        let b = w.bound(&[(&bottom_rim, false)]);
        let bottom = w.face(&[b], &plane, false);
        let plane = w.plane(Vec3::Z * 5.0, Vec3::Z, Vec3::X);
        let t = w.bound(&[(&top_rim, true)]);
        let top = w.face(&[t], &plane, true);
        let (world, bodies) = w.read(&[side, bottom, top]).expect("the file reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(world.body(bodies[0]).faces().count(), 2 + 2);
        assert_eq!(world.body(bodies[0]).edges().count(), 6);
    }
}
