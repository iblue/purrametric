//! The region of a face in the parameter plane of its surface as the columns between its boundary and a line across it:
//! how the integrals over a face are taken wherever they can.
//!
//! By Green's theorem the integral of a density f over the region D of a face is one along the boundary of D, run with
//! D on its left:
//!
//! > ∬ f du dv = −∮ F(u, v) du, F(u, v) = ∫ f(u, w) dw from the base v₀ to v.
//!
//! F(u, v) is the integral of the column at u between the line v = v₀ and the boundary. A piece of the boundary with its
//! columns is the image of a rectangle, (t, σ) ↦ (u(t), v₀ + σ (v(t) − v₀)), on which the density times
//! −u′(t) (v(t) − v₀) is integrated by the adaptive rule for columns ([`Quadrature::integrate_columns`]), all pieces of a
//! face together. Where D does not reach from a piece down to the base, other pieces of the boundary take what lies
//! between away again.
//!
//! So there is a cell per piece of the boundary and none for the inside: no triangulation, and no region between a curve
//! and its chord. The nodes of a cell lie on lines of one u and are evaluated on a grid
//! ([`SurfaceEval::derivatives_on_grid`]), and on a surface that is straight along v ([`area_degree_along_v`]) the
//! density is a polynomial along a column, which two or three nodes integrate exactly.
//!
//! **Smooth cells.** The rule converges where the curve and the surface are smooth. The boundary is cut between the spans
//! of the curve of a lane in the parameter plane, where it crosses a joint of the surface, and where the curve of the
//! edge has turned by an angle; a column is cut at the joints between the base and the boundary, each part a cell of its
//! own.
//!
//! **The base** lies in the middle of the range of the face, so that the columns of a face that is a band along u, as most
//! are, stay in it: beyond its boundary a surface may fold, close to a contact curve of a blend for one, and a density of
//! the area has a kink there. On a surface straight along v nothing happens beyond the boundary; there the base is the
//! lower end of the range, on which half of the boundary lies in most faces, without columns.
//!
//! **Which integrals.** Those of a polynomial in the point and the area vector, which is smooth where the surface is. A
//! density with a kink along a line of the surface (the length of a curvature that changes its sign) has it at one place
//! of all the nodes of a column, and where the surface repeats itself, of every cell: the estimate of the error, which
//! for a kink is of the size of the error only on average, can then vanish while the error stays.
//!
//! **Which faces.** Around a period of v there is no F: a face that closes along v (a band around the tube of a torus, a
//! whole torus) has no columns. It is integrated by triangles ([`crate::tessellate::PlaneRegion`]), as is a face whose
//! columns do not converge.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Line2, PCurve, PCurveEval, Singularity, Surface, SurfaceDerivatives, SurfaceEval, periods_between};
use pm_numerics::{
    BLOCK_NODES, Box2, Integrand, Quadrature, QuadratureTarget, SolveError, Vec2, compare_exact, same_parameter,
};
use pm_topology::{FaceRef, LaneRef};

use crate::tessellate::{Outline, RimSide, same_uv};

/// The most cells made by subdividing the cells of a face, per cell it starts with, before its columns are given up for
/// its triangles. A smooth density reaches its target in a few; where a column runs over a fold of the surface beyond
/// the face, the cells along the fold would go into the thousands, and the triangles, which keep to the face, are the
/// shorter way. Depends on nothing else.
const COLUMNS_MOST_CELLS: usize = 64;

/// The highest order of the joints of a surface at which columns are cut: every order. Across a joint a derivative of the
/// surface jumps, and the rule for columns converges fast and estimates its error reliably only where the density is
/// smooth.
const EVERY_JOINT_ORDER: usize = usize::MAX;

/// The degree in v of the area vector S_u × S_v of a surface that is straight along v, i.e. S(u, v) = A(u) + v B(u):
/// none for a surface that is not.
fn area_degree_along_v(surface: &Surface) -> Option<usize> {
    match surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Extrusion(_) => Some(0),
        // S_u grows with the radius, which grows along v.
        Surface::Cone(_) => Some(1),
        Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => None,
    }
}

/// A piece of the boundary of a face, along which its curve and the surface are smooth, with one cell of its columns.
#[derive(Clone, Copy, Debug)]
struct Strip {
    /// The curve the piece lies on, as its place in [`Columns::curves`].
    curve: usize,
    /// The range of the parameter of the curve, ascending.
    t: (f64, f64),
    /// 1 where the face lies left of the curve in the direction of its parameter, −1 where it lies right.
    sign: f64,
    /// Where the columns of the cell begin.
    from: f64,
    /// Where they end, at a joint of the surface; none where they end on the curve.
    to: Option<f64>,
}

/// The columns of a face (see the module).
///
/// Invariant: the strips are the pieces of the boundary of the face in the parameter plane, each with every cell of its
/// columns from the base to the boundary, without those that add nothing (a piece along a column, a piece on the base).
/// Established by [`Columns::new`].
pub(crate) struct Columns<'w> {
    face: FaceRef<'w>,
    /// The curves of the boundary, each with the whole periods that move it to its place beside the others.
    curves: Vec<(PCurve, Vec2)>,
    strips: Vec<Strip>,
    /// The degree of [`area_degree_along_v`] of the surface.
    straight: Option<usize>,
}

impl<'w> Columns<'w> {
    /// The columns of `face`, its edges cut where they deviate from a chord by more than `chord` or have turned by more
    /// than `angle`; none where the face closes along v.
    ///
    /// # Preconditions
    /// The face is bounded: where no loop closes it, its surface ends.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the places at which the curve of a lane crosses a joint of the surface are not
    /// found.
    ///
    /// # Cost
    /// The outline of the face and a sampling of its edges; per lane the joints of the surface over the box of its
    /// columns and an intersection of its curve with each.
    pub(crate) fn new(face: FaceRef<'w>, chord: f64, angle: f64) -> Result<Option<Columns<'w>>, SolveError> {
        let outline = Outline::new(face);
        if outline.closes()[1] {
            return Ok(None);
        }
        let surface = face.surface();
        let straight = area_degree_along_v(surface);
        let base = match straight {
            Some(_) => outline.region().min.y,
            None => outline.region().center().y,
        };
        let samples = |lane: LaneRef<'w>| {
            let edge = lane.edge();
            edge.curve().sample_runs(edge.t0(), edge.t1(), chord, Some(angle))
        };
        let rim = outline.rim(samples, false);
        let (pu, pv) = surface.periods();
        let placed = |(uv, sheet): (Vec2, [i32; 2])| {
            let by = |k: usize, period: Option<f64>| period.map_or(0.0, |p| f64::from(sheet[k]) * p);
            uv + Vec2::new(by(0, pu), by(1, pv))
        };
        let mut columns = Columns {
            face,
            curves: Vec::with_capacity(rim.lanes.len()),
            strips: Vec::new(),
            straight,
        };
        for (l, lane) in rim.lanes.iter().enumerate() {
            let pcurve = lane.lane.pcurve();
            let (first, last) = (lane.ts[0], lane.ts[lane.ts.len() - 1]);
            let (start, end) = (
                placed(rim.sample_point(l, 0)),
                placed(rim.sample_point(l, lane.ts.len() - 1)),
            );
            let whole = |d: f64, period: Option<f64>| period.map_or(0.0, |p| periods_between(0.0, d, p) * p);
            let off = start - pcurve.eval(first);
            let shift = Vec2::new(whole(off.x, pu), whole(off.y, pv));
            // The curves of two lanes meet at their vertex up to its tolerance: a straight side closes the gap.
            columns.add_straight(start, pcurve.eval(first) + shift, base)?;
            columns.add_curve(pcurve, shift, &lane.ts, base)?;
            columns.add_straight(pcurve.eval(last) + shift, end, base)?;
        }
        for chain in &rim.chains {
            let count = chain.points.len();
            for (k, point) in chain.points.iter().enumerate() {
                if point.side != RimSide::Mesh {
                    continue;
                }
                let next = chain.points[(k + 1) % count];
                let turns = if k + 1 == count { chain.turns } else { [0, 0] };
                let sheet = [next.sheet[0] + turns[0], next.sheet[1] + turns[1]];
                columns.add_straight(placed((point.uv, point.sheet)), placed((next.uv, sheet)), base)?;
            }
        }
        Ok(Some(columns))
    }

    /// Adds the strips of the straight side from `from` to `to`, which has the face on its left; none where its ends are
    /// one place.
    fn add_straight(&mut self, from: Vec2, to: Vec2, base: f64) -> Result<(), SolveError> {
        if same_uv(from, to) {
            return Ok(());
        }
        self.add_curve(
            &PCurve::Line2(Line2::new(from, to - from)),
            Vec2::ZERO,
            &[0.0, 1.0],
            base,
        )
    }

    /// Adds the strips of `pcurve` moved by `shift` over the parameters `ts`, its ends and the places at which it is cut
    /// at least, in the direction in which the face lies left.
    fn add_curve(&mut self, pcurve: &PCurve, shift: Vec2, ts: &[f64], base: f64) -> Result<(), SolveError> {
        let (first, last) = (ts[0], ts[ts.len() - 1]);
        let ascends = compare_exact(
            first,
            last,
            "the ends of a side on one curve, ordered as given: distinct, as an edge has a length",
        ) != Ordering::Greater;
        let (lo, hi, sign) = if ascends {
            (first, last, 1.0)
        } else {
            (last, first, -1.0)
        };
        if let PCurve::Line2(_) = pcurve {
            let (a, b) = (pcurve.eval(lo) + shift, pcurve.eval(hi) + shift);
            // Along a column no column is passed; on the base every one is empty.
            if same_parameter(a.x, b.x) || (same_parameter(a.y, base) && same_parameter(b.y, base)) {
                return Ok(());
            }
        }
        let curve = pcurve.bounding_box(lo, hi);
        let region = Box2::new(curve.min + shift, curve.max + shift);
        let region = region.union(&Box2::from_point(Vec2::new(region.min.x, base)));
        let mut joints = self.face.surface().joints_in(region, EVERY_JOINT_ORDER);
        joints.retain(|joint| joint.is_inside(region));
        let mut cuts = pcurve.spans(lo, hi);
        cuts.extend(pcurve.parameter_crossings((lo, hi), shift, &joints)?);
        cuts.extend_from_slice(ts);
        cuts.sort_by(|a, b| {
            compare_exact(
                *a,
                *b,
                "places on one curve, sorted exactly: a tolerance would not be transitive",
            )
        });
        cuts.dedup_by(|a, b| {
            compare_exact(*a, *b, "places on one curve: an equal one bounds no piece of its own") == Ordering::Equal
        });
        let rows = across_v(&joints);
        let curve = self.curves.len();
        for piece in cuts.windows(2) {
            let t = (piece[0], piece[1]);
            let end = pcurve.eval(t.0 + (t.1 - t.0) * 0.5).y + shift.y;
            let mut from = base;
            for row in passed(&rows, base, end) {
                self.strips.push(Strip {
                    curve,
                    t,
                    sign,
                    from,
                    to: Some(row),
                });
                from = row;
            }
            self.strips.push(Strip {
                curve,
                t,
                sign,
                from,
                to: None,
            });
        }
        self.curves.push((pcurve.clone(), shift));
        Ok(())
    }

    /// The integral over the face of `density`, given the first derivatives of the surface at a point and the length of
    /// the area vector there, per area of the parameter plane.
    ///
    /// # Preconditions
    /// `density` is a polynomial of at most the degree `degree` in the point and linear in the area vector.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the cells do not reach the target within [`COLUMNS_MOST_CELLS`] of them per
    /// cell to start with.
    ///
    /// # Cost
    /// Per strip and cell 7 columns of 7 nodes, or of the few of an exact rule on a surface straight along v; about
    /// four times as many nodes for a cell taken on by the Kronrod rule.
    pub(crate) fn integral<T: Integrand>(
        &self,
        degree: usize,
        target: QuadratureTarget,
        density: &impl Fn(&SurfaceDerivatives, f64) -> T,
    ) -> Result<T, SolveError> {
        let surface = self.face.surface();
        let cells: Vec<Box2> = self
            .strips
            .iter()
            .map(|strip| Box2::new(Vec2::new(strip.t.0, 0.0), Vec2::new(strip.t.1, 1.0)))
            .collect();
        let block = |k: usize, ts: &[f64], sigmas: &[f64], values: &mut [T]| {
            let strip = &self.strips[k];
            let (pcurve, shift) = &self.curves[strip.curve];
            let rows = sigmas.len();
            let (mut us, mut vs) = ([0.0; BLOCK_NODES], [0.0; BLOCK_NODES]);
            // The values of the columns at `us`, which end at `to` and are passed at `rates`.
            let mut fill = |us: &[f64], rates: &[f64], to: f64, values: &mut [T]| {
                let height = to - strip.from;
                for (v, sigma) in vs.iter_mut().zip(sigmas) {
                    *v = strip.from + height * sigma;
                }
                surface.derivatives_on_grid(us, &vs[..rows], 1, |i, j, d| {
                    let area = d.at(1, 0).cross(d.at(0, 1)).length();
                    values[i * rows + j] = density(&d, area).times(-strip.sign * rates[i] * height);
                });
            };
            match strip.to {
                // Between two lines the nodes of all columns lie at the same places.
                Some(to) => {
                    let mut rates = [0.0; BLOCK_NODES];
                    for ((u, rate), &t) in us.iter_mut().zip(&mut rates).zip(ts) {
                        let d = pcurve.derivatives(t, 1);
                        (*u, *rate) = (d.at(0).x + shift.x, d.at(1).x);
                    }
                    fill(&us[..ts.len()], &rates, to, values);
                }
                None => {
                    for (column, &t) in values.chunks_mut(rows).zip(ts) {
                        let d = pcurve.derivatives(t, 1);
                        let at = d.at(0) + *shift;
                        fill(&[at.x], &[d.at(1).x], at.y, column);
                    }
                }
            }
        };
        // Along a column the point is linear in v.
        let across = self.straight.map(|area_vector| area_vector + degree);
        Quadrature::integrate_columns(block, &cells, across, COLUMNS_MOST_CELLS, target)
    }
}

/// The values of v on which the lines of `joints` along u lie, ascending.
fn across_v(joints: &[Singularity]) -> Vec<f64> {
    let mut rows: Vec<f64> = joints
        .iter()
        .filter(|joint| joint.across() == 1)
        .map(|joint| joint.at)
        .collect();
    rows.sort_by(|a, b| compare_exact(*a, *b, "joints of one surface, put in order"));
    rows
}

/// Those of the ascending `rows` that lie strictly between `from` and `to`, in the order in which they are passed.
fn passed(rows: &[f64], from: f64, to: f64) -> Vec<f64> {
    let upwards = compare_exact(
        from,
        to,
        "the direction of a column: one without a length passes nothing",
    ) == Ordering::Less;
    let (lo, hi) = if upwards { (from, to) } else { (to, from) };
    let between = |row: &&f64| {
        compare_exact(
            **row,
            lo,
            "a joint against the end of a column, which is no node of a rule",
        ) == Ordering::Greater
            && compare_exact(
                **row,
                hi,
                "a joint against the end of a column, which is no node of a rule",
            ) == Ordering::Less
    };
    let mut found: Vec<f64> = rows.iter().filter(between).copied().collect();
    if !upwards {
        found.reverse();
    }
    found
}
