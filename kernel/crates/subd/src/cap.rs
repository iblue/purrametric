//! Caps: around a vertex whose surface is not a finite spline, the family of biquintic patches, one per cell of its
//! fan, that is nearest to the frames of the fan in curvature and joins G1 across its smooth spokes.
//!
//! The cap of a fan is the family P₀ … P_{k−1} of patches of degree 5 × 5 that minimizes
//! Σᵢ ∫∫ |δ_uu|² + 2 |δ_uv|² + |δ_vv|² over the unit squares, δ = Pᵢ − Tᵢ the difference from the frame Tᵢ of cell i raised
//! to degree 5 (the squared norm of the second derivatives of the difference), subject to
//!
//! 1. the two outer layers of control points (the indices 4 and 5 in either direction) of every patch are those of
//!    its raised frame, so the cap joins its surroundings C1;
//! 2. every patch has V at the limit point of V;
//! 3. every spoke is a curve of degree 4 that both patches beside it share; a sharp spoke of an open fan is the
//!    boundary curve of its frame, a cubic, and is not changed;
//! 4. across every smooth spoke, with P the patch for which the spoke runs along u at v = 0 and P⁻ the one for which
//!    it runs along v at u = 0,
//!
//!    ∂ᵥP(u, 0) + ∂ᵤP⁻(0, u) = 2 c (1 − u)² ∂ᵤP(u, 0),   c = cos φ,
//!
//!    φ the angle of the fan; at the sharp spoke of a dart only the value at u = 0.
//!
//! Both sides of the identity have degree 5 in u. In Bernstein form, with b for the control points of P, b⁻ for those
//! of P⁻, q₀ … q₄ for the control points of the spoke as a quartic and s_j = (j / 5) q_{j−1} + (1 − j / 5) q_j for
//! the spoke as a quintic (b_{j,0} = b⁻_{0,j} = s_j), the coefficient of the Bernstein function B⁵_j is
//!
//! (b_{j,1} − s_j) + (b⁻_{1,j} − s_j) = (2 c · 4 / 5) w_j (q_{j+1} − q_j),   w_j = binom(3, j) / binom(5, j),
//!
//! for j = 0 … 3, because the product of (1 − u)² = B²₀ with the cubic derivative of the spoke has only these four
//! Bernstein functions of degree 5. For j = 4 and 5 the left side vanishes already by the opposite cross differences of
//! the frames along a smooth spoke at the indices 2 and 3.
//!
//! The control points of a cap are linear in the points of the frames, so the minimizer is a **table**: a matrix that
//! maps the points of the frames to the 36 control points per cell. The unknowns are, per free spoke, the control
//! points q₁ and q₂ of its quartic (q₀ is the limit point, q₃ and q₄ come from the outer layers) and, per cell, the
//! nine control points b_{j,l} with j and l from 1 to 3. The constraints are linear equations C x = D t in the unknowns
//! x and the points t of the frames; the objective is a quadratic form in the control points.
//! The table is computed by the null-space method: a particular solution and the null space of C from the QR
//! decomposition, then the reduced normal equations by Cholesky.
//!
//! The points of the frames are not independent: all cells hold the limit point at V, two cells beside a spoke hold the
//! same points along it, and in a crease sector the limit point is the midpoint of the first control points of its
//! two sharp spokes (the crease curve is C1 through V). The table reads only independent entries ([`FrameEntry`]): the
//! spoke points from the cell that owns the spoke, the limit point from the first cell, and in a crease sector the
//! midpoint instead of the limit point. The frames made by [`crate::Frames::new`] satisfy these relations.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_cache::KeyedCache;
use pm_numerics::{
    Comparison, Matrix, SINGULAR_PIVOT, Vector, bernstein_elevation_matrix, binomial, classify, equal_exact, max_abs,
};
use pm_trace::Trace;

use crate::fan::FanShape;
use crate::frame::{
    CAP_DEGREE, CAP_ORDER, CapNet, FRAME_DEGREE, FRAME_ORDER, FrameNet, Frames, OUTER_LAYERS, PATCH_POINTS,
};
use crate::kinds::VertexKind;
use crate::objective::minimize;
use crate::stencil::RefinePoint;

/// The degree of a spoke: the curve along which two patches of a cap meet, one degree below the patches so that the
/// identity of the G1 join has the degree of the patches on both sides.
const SPOKE_DEGREE: usize = CAP_DEGREE - 1;

/// The control points of a patch per direction that are neither on a spoke nor in the outer layers: the indices 1
/// to 3, which a cap computes.
const INTERIOR_COUNT: usize = CAP_ORDER - OUTER_LAYERS - 1;

/// The control points of a free spoke that are unknown: q₁ and q₂ of its quartic (q₀ is the limit point, the others
/// come from the outer layers).
const SPOKE_UNKNOWNS: usize = SPOKE_DEGREE - OUTER_LAYERS;

/// The equations of the identity of a G1 join across a smooth spoke: one per Bernstein function of degree 5 that the
/// product of the reparametrization (1 − u)² with the derivative of the spoke has, j from 0 to 3.
const JOIN_EQUATIONS: usize = SPOKE_DEGREE;

/// The equations of the identity of a G1 join across the sharp spoke of a dart: only the value at the centre, the
/// first of the four, because the surface goes on smoothly beyond the end of the crease, but not along it.
const SHARP_JOIN_EQUATIONS: usize = 1;

/// The degree of the factor (1 − u)² of the identity of a G1 join, which is B²₀ in Bernstein form. Times the cubic
/// derivative of a spoke it makes the degree of a patch.
const REPARAMETRIZATION_DEGREE: usize = 2;

const _: () = assert!(SPOKE_DEGREE - 1 + REPARAMETRIZATION_DEGREE == CAP_DEGREE);

/// A process-wide cache of the cap tables, one per fan. A table depends only on the fan. Built unrecorded
/// ([`Trace::unrecorded`]): the build is work of the process, not of the feature that happens to ask first.
static TABLES: KeyedCache<FanShape, Arc<CapTable>> = KeyedCache::new();

/// One entry of a frame: the Bézier point (`row`, `column`) of the frame of cell `cell`, the row along u.
///
/// Invariant: `row` and `column` are below [`FRAME_ORDER`]. Established by the table, which only names entries of
/// frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FrameEntry {
    /// The cell whose frame holds the entry.
    pub cell: usize,
    /// The index along u of the Bézier point.
    pub row: usize,
    /// The index along v of the Bézier point.
    pub column: usize,
}

/// A variable of a linear form: an unknown control point of the cap or an entry of a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Var {
    Unknown(usize),
    Input(FrameEntry),
}

/// A linear form in the unknowns and the entries of the frames: Σ weight · variable, with terms in the order they were
/// added (equal variables are summed when the form is read).
#[derive(Clone, Debug, Default)]
struct Form {
    terms: Vec<(Var, f64)>,
}

impl Form {
    fn of(var: Var) -> Form {
        Form {
            terms: vec![(var, 1.0)],
        }
    }

    /// self += factor · other.
    fn add(&mut self, other: &Form, factor: f64) {
        self.terms
            .extend(other.terms.iter().map(|&(var, weight)| (var, weight * factor)));
    }

    /// The form Σ weights[i] · forms[i], leaving out the weights that are exactly zero.
    fn combination(weights: impl Iterator<Item = f64>, forms: &[Form]) -> Form {
        let mut sum = Form::default();
        for (weight, form) in weights.zip(forms) {
            if !equal_exact(&weight, &0.0, "a structural zero of an elevation matrix") {
                sum.add(form, weight);
            }
        }
        sum
    }

    /// The coefficients of the unknowns, summed per unknown, by the index of the unknown.
    fn unknown_part(&self) -> Vec<(usize, f64)> {
        let mut sums = BTreeMap::new();
        for &(var, weight) in &self.terms {
            if let Var::Unknown(index) = var {
                *sums.entry(index).or_insert(0.0) += weight;
            }
        }
        sums.into_iter().collect()
    }

    /// The coefficients of the entries of the frames, summed per entry, in the order of the entries.
    fn input_part(&self) -> BTreeMap<FrameEntry, f64> {
        let mut sums = BTreeMap::new();
        for &(var, weight) in &self.terms {
            if let Var::Input(entry) = var {
                *sums.entry(entry).or_insert(0.0) += weight;
            }
        }
        sums
    }
}

/// The lift of forms through a matrix of weights: form j of the result is Σᵢ matrix(j, i) · forms[i].
fn lift(matrix: &Matrix, forms: &[Form]) -> Vec<Form> {
    (0..matrix.rows())
        .map(|j| Form::combination(matrix.row(j).iter().copied(), forms))
        .collect()
}

/// The constraints and the control points of a cap as linear forms in its unknowns and the entries of the frames of a
/// fan: the definition of the cap, from which the matrices of the solve are read.
struct Construction {
    fan: FanShape,
    /// The spokes that have unknown control points q₁ and q₂, in the order of the spokes: every spoke but the fixed
    /// sharp ones.
    free_spokes: Vec<usize>,
    /// Per spoke its control points as a quartic.
    quartics: Vec<Vec<Form>>,
    /// Per spoke its control points as a quintic.
    quintics: Vec<Vec<Form>>,
    /// The rise of a cubic by two degrees.
    raise_frame: Matrix,
}

impl Construction {
    fn new(fan: FanShape) -> Construction {
        let free_spokes: Vec<usize> = (0..fan.spokes()).filter(|&spoke| !fan.is_fixed(spoke)).collect();
        let mut construction = Construction {
            fan,
            free_spokes,
            quartics: Vec::new(),
            quintics: Vec::new(),
            raise_frame: bernstein_elevation_matrix(FRAME_DEGREE, CAP_DEGREE),
        };
        let to_quintic = bernstein_elevation_matrix(SPOKE_DEGREE, CAP_DEGREE);
        for spoke in 0..fan.spokes() {
            let quartic = construction.quartic(spoke);
            construction.quintics.push(lift(&to_quintic, &quartic));
            construction.quartics.push(quartic);
        }
        construction
    }

    /// The number of unknowns: nine control points per cell and q₁ and q₂ per free spoke.
    fn unknowns(&self) -> usize {
        self.fan.cells() * INTERIOR_COUNT * INTERIOR_COUNT + self.free_spokes.len() * SPOKE_UNKNOWNS
    }

    /// The unknown control point (j, l) of cell `cell`, j and l from 1 to [`INTERIOR_COUNT`].
    fn interior(&self, cell: usize, j: usize, l: usize) -> Form {
        Form::of(Var::Unknown(
            (cell * INTERIOR_COUNT + (j - 1)) * INTERIOR_COUNT + (l - 1),
        ))
    }

    /// The unknown control point q_`index` of the free spoke `spoke`, `index` from 1 to [`SPOKE_UNKNOWNS`].
    fn spoke_unknown(&self, spoke: usize, index: usize) -> Form {
        let slot = self
            .free_spokes
            .iter()
            .position(|&s| s == spoke)
            .expect("an unknown control point of a spoke belongs to a free spoke");
        Form::of(Var::Unknown(
            self.fan.cells() * INTERIOR_COUNT * INTERIOR_COUNT + slot * SPOKE_UNKNOWNS + (index - 1),
        ))
    }

    /// The cell that owns `spoke` and whether the spoke runs along its u axis: the cell of the same number along u,
    /// except for the last spoke of an open fan, which runs along the v axis of the last cell.
    fn owner(&self, spoke: usize) -> (usize, bool) {
        if spoke < self.fan.cells() {
            (spoke, true)
        } else {
            (self.fan.cells() - 1, false)
        }
    }

    /// The entry of a frame at the index `index` ≥ 1 along `spoke`, read from the cell that owns the spoke.
    fn spoke_entry(&self, spoke: usize, index: usize) -> Form {
        let (cell, along_u) = self.owner(spoke);
        let (row, column) = if along_u { (index, 0) } else { (0, index) };
        Form::of(Var::Input(FrameEntry { cell, row, column }))
    }

    /// The limit point of V: the entry at V of the first frame; in a crease sector the midpoint of the first control
    /// points of its two sharp spokes, which the limit point of a crease vertex is.
    fn centre(&self) -> Form {
        if self.fan.kind() == VertexKind::Crease {
            let mut midpoint = Form::default();
            midpoint.add(&self.spoke_entry(0, 1), 0.5);
            midpoint.add(&self.spoke_entry(self.fan.cells(), 1), 0.5);
            midpoint
        } else {
            Form::of(Var::Input(FrameEntry {
                cell: 0,
                row: 0,
                column: 0,
            }))
        }
    }

    /// The Bézier point (`a`, `b`) of the frame of cell `cell`, as the independent entry that stands for it.
    fn frame_point(&self, cell: usize, a: usize, b: usize) -> Form {
        if a == 0 && b == 0 {
            self.centre()
        } else if b == 0 {
            self.spoke_entry(self.fan.u_spoke(cell), a)
        } else if a == 0 {
            self.spoke_entry(self.fan.v_spoke(cell), b)
        } else {
            Form::of(Var::Input(FrameEntry {
                cell,
                row: a,
                column: b,
            }))
        }
    }

    /// The Bézier point (`j`, `l`) of the frame of cell `cell` raised to degree 5 × 5.
    fn raised_frame_point(&self, cell: usize, j: usize, l: usize) -> Form {
        let mut raised = Form::default();
        for a in 0..FRAME_ORDER {
            for b in 0..FRAME_ORDER {
                let weight = self.raise_frame[(j, a)] * self.raise_frame[(l, b)];
                if !equal_exact(&weight, &0.0, "a structural zero of an elevation matrix") {
                    raised.add(&self.frame_point(cell, a, b), weight);
                }
            }
        }
        raised
    }

    /// The control points q₀ … q₄ of the quartic of `spoke`. A fixed sharp spoke is the boundary curve of its frame
    /// raised to degree 4. A free spoke has the limit point as q₀ and the points of that curve as q₃ and q₄, the two
    /// outer layers; q₁ and q₂ are unknowns.
    fn quartic(&self, spoke: usize) -> Vec<Form> {
        let mut cubic = vec![self.centre()];
        cubic.extend((1..FRAME_ORDER).map(|index| self.spoke_entry(spoke, index)));
        let raised = lift(&bernstein_elevation_matrix(FRAME_DEGREE, SPOKE_DEGREE), &cubic);
        if self.fan.is_fixed(spoke) {
            return raised;
        }
        (0..=SPOKE_DEGREE)
            .map(|index| {
                if index == 0 || index > SPOKE_UNKNOWNS {
                    raised[index].clone()
                } else {
                    self.spoke_unknown(spoke, index)
                }
            })
            .collect()
    }

    /// The control point (`j`, `l`) of the patch of cell `cell`: on a spoke from the quintic of the spoke, in the
    /// outer layers from the raised frame, otherwise an unknown.
    fn point(&self, cell: usize, j: usize, l: usize) -> Form {
        if l == 0 {
            self.quintics[self.fan.u_spoke(cell)][j].clone()
        } else if j == 0 {
            self.quintics[self.fan.v_spoke(cell)][l].clone()
        } else if j > INTERIOR_COUNT || l > INTERIOR_COUNT {
            self.raised_frame_point(cell, j, l)
        } else {
            self.interior(cell, j, l)
        }
    }

    /// The equation j of the identity of the G1 join across the smooth spoke `spoke`, as a form that is zero:
    /// (b_{j,1} − s_j) + (b⁻_{1,j} − s_j) − (2 c · 4 / 5) w_j (q_{j+1} − q_j).
    ///
    /// # Preconditions
    /// `spoke` is not sharp, or j = 0; the fan has an angle.
    fn join_equation(&self, spoke: usize, j: usize) -> Form {
        let fan = self.fan;
        let (cell, previous) = (spoke % fan.cells(), (spoke + fan.cells() - 1) % fan.cells());
        debug_assert_eq!(fan.u_spoke(cell), spoke);
        debug_assert_eq!(fan.v_spoke(previous), spoke);
        let cosine = fan.cosine().expect("a fan with a cap has an angle");
        let weight = binomial(SPOKE_DEGREE - 1, j) / binomial(SPOKE_DEGREE - 1 + REPARAMETRIZATION_DEGREE, j);
        let factor = 2.0 * cosine * SPOKE_DEGREE as f64 / CAP_DEGREE as f64 * weight;
        let mut equation = self.point(cell, j, 1);
        equation.add(&self.point(previous, 1, j), 1.0);
        equation.add(&self.quintics[spoke][j], -2.0);
        equation.add(&self.quartics[spoke][j + 1], -factor);
        equation.add(&self.quartics[spoke][j], factor);
        equation
    }

    /// The equations of all the G1 joins of the fan: j = 0 … 3 across every smooth spoke, only j = 0 across the sharp
    /// spoke of a dart; none across a fixed sharp spoke.
    fn join_equations(&self) -> Vec<Form> {
        let mut equations = Vec::new();
        for spoke in 0..self.fan.spokes() {
            if self.fan.is_fixed(spoke) {
                continue;
            }
            let count = if self.fan.is_sharp(spoke) {
                SHARP_JOIN_EQUATIONS
            } else {
                JOIN_EQUATIONS
            };
            equations.extend((0..count).map(|j| self.join_equation(spoke, j)));
        }
        equations
    }

    /// The entries of the frames the cap reads: those that occur in a form of the cap or of a frame raised.
    fn inputs(&self) -> Vec<FrameEntry> {
        let mut entries = BTreeSet::new();
        for cell in 0..self.fan.cells() {
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    entries.extend(self.point(cell, j, l).input_part().into_keys());
                    entries.extend(self.raised_frame_point(cell, j, l).input_part().into_keys());
                }
            }
        }
        entries.into_iter().collect()
    }
}

/// The rows `rows` (each a sparse combination of the rows of `dense`) times `dense`: Σ weight · row of `dense`.
fn sparse_times(rows: &[Vec<(usize, f64)>], dense: &Matrix) -> Matrix {
    let mut product = Matrix::zeros(rows.len(), dense.columns());
    for (p, terms) in rows.iter().enumerate() {
        for &(index, weight) in terms {
            for (c, &value) in dense.row(index).iter().enumerate() {
                product[(p, c)] += weight * value;
            }
        }
    }
    product
}

/// The constraints of the cap of a fan, solved: the control points of all its patches as an affine function of the free
/// unknowns that remain after the constraints and of the entries of the frames, over which the objective of the cap is
/// minimized.
///
/// The unknowns x of the construction meet C x = D t for the entries t of the frames. With x = x₀ + N z for a particular
/// solution x₀ (linear in t) and an orthonormal basis N of the null space of C, the control points of the cells are
/// `given` · t + `free` · z, and those of the raised frames `raised` · t.
///
/// Invariants: `free`, `given` and `raised` have [`FanShape::cells`] · 36 rows; `given` and `raised` have one column per
/// entry of `inputs`; `rank` ≤ `equations`. Established by [`Projection::new`].
///
/// # Cost
/// 36 k rows of about 12 k + 1 entries for `given` and `raised`, and of about 7 k free unknowns for `free`: for k = 32
/// about 4 MB and 2 MB; built in O(k³) operations, those of the QR decomposition of the 4 k × 11 k constraints.
pub(crate) struct Projection {
    fan: FanShape,
    inputs: Vec<FrameEntry>,
    equations: usize,
    rank: usize,
    free: Matrix,
    given: Matrix,
    raised: Matrix,
}

impl Projection {
    /// The constraints of the cap of `fan`, solved.
    ///
    /// # Preconditions
    /// The fan has a cap ([`FanShape::has_cap`]).
    ///
    /// # Cost
    /// O(k³).
    pub(crate) fn new(fan: FanShape) -> Projection {
        assert!(fan.has_cap(), "the fan {fan:?} has no cap, only frames");
        let construction = Construction::new(fan);
        let cells = fan.cells();
        let unknowns = construction.unknowns();
        let inputs = construction.inputs();
        let column_of = |entry: &FrameEntry| {
            inputs
                .binary_search(entry)
                .expect("every entry of a form is among the inputs")
        };

        // The constraints C x = D t.
        let equations = construction.join_equations();
        let mut c = Matrix::zeros(equations.len(), unknowns);
        let mut d = Matrix::zeros(equations.len(), inputs.len());
        for (row, equation) in equations.iter().enumerate() {
            for (index, weight) in equation.unknown_part() {
                c[(row, index)] = weight;
            }
            for (entry, weight) in equation.input_part() {
                d[(row, column_of(&entry))] = -weight;
            }
        }

        // The control points y = M x + F t, and those of the raised frames T t, per point.
        let points = cells * PATCH_POINTS;
        let mut m: Vec<Vec<(usize, f64)>> = Vec::with_capacity(points);
        let mut f = Matrix::zeros(points, inputs.len());
        let mut raised = Matrix::zeros(points, inputs.len());
        for cell in 0..cells {
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    let row = cell * PATCH_POINTS + j * CAP_ORDER + l;
                    let point = construction.point(cell, j, l);
                    m.push(point.unknown_part());
                    for (entry, weight) in point.input_part() {
                        f[(row, column_of(&entry))] = weight;
                    }
                    for (entry, weight) in construction.raised_frame_point(cell, j, l).input_part() {
                        raised[(row, column_of(&entry))] += weight;
                    }
                }
            }
        }

        // A particular solution of every column of D, and the null space of C.
        let qr = c.qr();
        let rank = qr.rank(SINGULAR_PIVOT * qr.largest_pivot());
        let null_space = c.orthonormal_null_space();
        assert_eq!(
            rank + null_space.columns(),
            unknowns,
            "the rank of the constraints of the cap of {fan:?} is decided alike from their rows and their columns"
        );
        let mut particular = Matrix::zeros(unknowns, inputs.len());
        for column in 0..inputs.len() {
            let rhs = Vector::from_values((0..d.rows()).map(|row| d[(row, column)]).collect());
            let solution = qr.solve(&rhs);
            for row in 0..unknowns {
                particular[(row, column)] = solution[row];
            }
        }
        let residual = {
            let product = c.times(&particular);
            let differences: Vec<f64> = product.values().iter().zip(d.values()).map(|(a, b)| a - b).collect();
            max_abs(&differences)
        };
        let scale = max_abs(c.values()) + max_abs(d.values());
        assert_eq!(
            classify(residual, SINGULAR_PIVOT * scale),
            Comparison::Within,
            "the constraints of the cap of {fan:?} are inconsistent: the frames of a fan must share the points along \
             their spokes, and a crease sector its limit point (residual {residual:e})"
        );

        Projection {
            fan,
            inputs,
            equations: c.rows(),
            rank,
            free: sparse_times(&m, &null_space),
            given: sparse_times(&m, &particular).plus(&f, 1.0),
            raised,
        }
    }

    /// The table of the cap: the minimizer of the objective of a cap ([`minimize`]) under the constraints.
    ///
    /// # Cost
    /// As for [`minimize`].
    pub(crate) fn table(&self) -> CapTable {
        self.table_of(&minimize(&self.free, &self.given, &self.raised))
    }

    /// The table of the cap whose free unknowns are `coefficients` · t for the entries t of the frames: the control
    /// points `given` · t + `free` · `coefficients` · t.
    ///
    /// # Parameters
    /// - `coefficients`: one row per free unknown ([`Projection::free`] has that many columns), one column per entry of
    ///   the frames.
    ///
    /// # Cost
    /// O(points · unknowns · entries) for the product.
    pub(crate) fn table_of(&self, coefficients: &Matrix) -> CapTable {
        CapTable {
            fan: self.fan,
            inputs: self.inputs.clone(),
            weights: self.given.plus(&self.free.times(coefficients), 1.0),
            equations: self.equations,
            rank: self.rank,
        }
    }
}

#[cfg(test)]
impl Projection {
    /// The control points per unit of every free unknown: the matrix A of the control points r = A z + B t of all cells,
    /// 36 rows per cell, one column per direction of the null space of the constraints.
    pub(crate) fn free(&self) -> &Matrix {
        &self.free
    }

    /// The control points of every cell at z = 0 as a function of the entries of the frames: B.
    pub(crate) fn given(&self) -> &Matrix {
        &self.given
    }

    /// The control points of the raised frames as a function of the entries of the frames.
    pub(crate) fn raised(&self) -> &Matrix {
        &self.raised
    }
}

/// The table of a fan: a matrix from the independent entries of its frames to the 36 control points of every cell of
/// its cap.
///
/// Row `cell · 36 + j · 6 + l` holds the weights of the entries [`CapTable::inputs`] in the control point (j, l) of the
/// patch of cell `cell`. The weights of a row sum to 1 (the cap is affine in the frames), the outer layers and the
/// spokes of a fixed sharp spoke are those of the raised frames, and every constraint of the cap holds for any frames
/// that meet the relations the entries presuppose.
///
/// Invariants: `weights` has [`FanShape::cells`] · 36 rows and one column per entry of `inputs`; `inputs` is sorted and
/// without duplicates; `rank` ≤ `equations`. Established by [`Projection::table_of`], through which [`CapTable::of`] builds it.
///
/// # Cost
/// 8 bytes per weight: 36 k rows of about 12 k + 1 entries, for k = 32 about 4 MB; built once per fan and process, in
/// O(k³) operations (the QR decomposition of the 4 k × 11 k constraints and the Cholesky decomposition of the
/// reduced normal equations of about 7 k unknowns).
#[derive(Clone, Debug)]
pub struct CapTable {
    fan: FanShape,
    inputs: Vec<FrameEntry>,
    weights: Matrix,
    equations: usize,
    rank: usize,
}

impl CapTable {
    /// The table of the fan `fan`, built on first use and kept for the process.
    ///
    /// # Parameters
    /// - `fan`: the fan; its kind and number of cells are all the table depends on.
    ///
    /// # Returns
    /// The shared table. Two calls with the same fan return the same table.
    ///
    /// # Preconditions
    /// The fan has a cap ([`FanShape::has_cap`]).
    ///
    /// # Cost
    /// A lookup when the table exists; otherwise O(k³), a few milliseconds for k ≤ 8, and the table takes 8 bytes
    /// per weight until the process ends.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_subd::{CapTable, FanShape, VertexKind};
    ///
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// let table = CapTable::of(fan);
    /// // 36 control points per cell, from the 12 k + 1 independent entries of the frames of k cells.
    /// assert_eq!(table.weights().rows(), 5 * 36);
    /// assert_eq!(table.inputs().len(), 12 * 5 + 1);
    /// assert!(Arc::ptr_eq(&table, &CapTable::of(fan)));
    /// ```
    pub fn of(fan: FanShape) -> Arc<CapTable> {
        assert!(fan.has_cap(), "the fan {fan:?} has no cap, only frames");
        TABLES.get_or_build(fan, || Trace::unrecorded(|| Arc::new(Projection::new(fan).table())))
    }

    /// The fan of the table.
    pub fn fan(&self) -> FanShape {
        self.fan
    }

    /// The entries of the frames the table reads, in the order of its columns: sorted by cell, then row, then column.
    pub fn inputs(&self) -> &[FrameEntry] {
        &self.inputs
    }

    /// The matrix of the table: row `cell · 36 + j · 6 + l`, one column per entry of [`CapTable::inputs`].
    pub fn weights(&self) -> &Matrix {
        &self.weights
    }

    /// The number of equations of the constraints of the cap: four per smooth spoke (the identity of the G1 join at
    /// its four Bernstein functions), one for the sharp spoke of a dart.
    pub fn equations(&self) -> usize {
        self.equations
    }

    /// The rank of the equations: fewer than their number where some depend on others. They do so consistently for
    /// every frames of a fan: the equations of the identity at V alone, which say that the first control points of the
    /// spokes are an affine image of a regular fan, are two short of independent around a closed fan, one short in a
    /// crease sector.
    pub fn rank(&self) -> usize {
        self.rank
    }

    /// The cap of the frames: per cell the control net of its patch of degree 5 × 5.
    ///
    /// # Parameters
    /// - `frames`: the frames of the fan of the table; any [`RefinePoint`], e.g. positions in space or the stencils
    ///   that say which cage vertices a point is a weighted sum of.
    ///
    /// # Returns
    /// One net per cell, in the order of the cells. Its outer layers are those of the raised frames; the patches have
    /// the limit point at V and are G1 across every smooth spoke.
    ///
    /// # Preconditions
    /// The frames belong to the fan of the table and satisfy the relations of their entries, which
    /// [`Frames::new`] guarantees for the points of a fan of which a crease sector's limit point is that of a crease.
    ///
    /// # Cost
    /// 36 k weighted sums of the 12 k + 1 entries, one allocation of the references to the entries read and one of the
    /// result.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CapTable, CellPoints, FanShape, VertexKind, FanPoints, Frames, SpokePoints};
    ///
    /// // A valence-5 fan of equal points has a cap of that point: the weights of a control point sum to 1.
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// let spoke = SpokePoints { first: 3.0, second: 3.0 };
    /// let cell = CellPoints { p11: 3.0, p21: 3.0, p12: 3.0, p22: 3.0 };
    /// let frames = Frames::new(&FanPoints::new(fan, 3.0, 3.0, vec![spoke; 5], vec![cell; 5]));
    /// let cap = CapTable::of(fan).apply(&frames);
    /// assert!(cap.iter().flatten().flatten().all(|&b| (b - 3.0).abs() < 1e-12));
    /// ```
    pub fn apply<P: RefinePoint>(&self, frames: &Frames<P>) -> Vec<CapNet<P>> {
        assert_eq!(
            frames.fan(),
            self.fan,
            "the frames of {:?} are not those of the table of {:?}",
            frames.fan(),
            self.fan
        );
        let inputs: Vec<&P> = self
            .inputs
            .iter()
            .map(|entry| &frames.cell(entry.cell)[entry.row][entry.column])
            .collect();
        (0..self.fan.cells())
            .map(|cell| {
                std::array::from_fn(|j| {
                    std::array::from_fn(|l| {
                        let row = self.weights.row(cell * PATCH_POINTS + j * CAP_ORDER + l);
                        P::combination(row.iter().copied().zip(inputs.iter().copied()))
                    })
                })
            })
            .collect()
    }
}

/// The patches that cover a fan: a cap of degree 5 × 5, or, for a fan without an angle, its frames of degree 3 × 3.
///
/// Invariant: one net per cell of the fan, in the order of the cells; `Quintic` only for a fan with an angle. Established
/// by [`Cap::of`].
#[derive(Clone, Debug, PartialEq)]
pub enum Cap<P> {
    /// The frames themselves: a corner sector of two faces or of four and more, whose spokes are all sharp over the
    /// cell.
    Frames(Vec<FrameNet<P>>),
    /// The patches of the cap, G1 across the smooth spokes.
    Quintic(Vec<CapNet<P>>),
}

impl<P: RefinePoint> Cap<P> {
    /// The patches over the fan of `frames`: its cap by the table of the fan if the fan has an angle, else the frames.
    ///
    /// # Cost
    /// That of [`CapTable::apply`] with the table built on first use, or a copy of the frames.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Cap, CellPoints, FanShape, VertexKind, FanPoints, Frames, SpokePoints};
    ///
    /// // The sector of two faces at a corner has no angle: its patches are its frames.
    /// let fan = FanShape::new(VertexKind::Corner, 2);
    /// let spoke = SpokePoints { first: 1.0, second: 2.0 };
    /// let cell = CellPoints { p11: 1.5, p21: 2.5, p12: 2.5, p22: 3.5 };
    /// let frames = Frames::new(&FanPoints::new(fan, 0.0, 0.0, vec![spoke; 3], vec![cell; 2]));
    /// assert!(matches!(Cap::of(&frames), Cap::Frames(_)));
    /// ```
    pub fn of(frames: &Frames<P>) -> Cap<P> {
        let fan = frames.fan();
        if fan.has_cap() {
            Cap::Quintic(CapTable::of(fan).apply(frames))
        } else {
            Cap::Frames(frames.nets().to_vec())
        }
    }

    /// The degree of the patches in each direction.
    pub fn degree(&self) -> usize {
        match self {
            Cap::Frames(_) => FRAME_DEGREE,
            Cap::Quintic(_) => CAP_DEGREE,
        }
    }
}
