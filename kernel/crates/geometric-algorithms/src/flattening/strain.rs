//! The maps of least strain of the patches that cannot be unrolled (the flattening of a Surface Sketch on Faces of
//! double curvature), solved together with the developable patches they are joined to: Φ minimizes
//! E(Φ) = Σ ∫∫ tr(ε²) dA over the patches that cannot be unrolled, ε = (g⁻¹ JᵀJ − I) / 2 the Green–Lagrange strain, g
//! the first fundamental form of the surface and J the Jacobian of Φ, both in the parameters, dA the element of area,
//! under the joins and the turns (sections 2 to 4 of the plan of the Surface Sketch).
//!
//! **The unknowns.** A patch that cannot be unrolled, a *bent* patch, is a bicubic B-spline ([`SplineMap`]) over the
//! box of its region, its control points the unknowns; the flat takes it as the Hermite map on its knot lines
//! ([`GridMap`]), which it is exactly. A bent patch that winds around its surface is R^s ∘ Ψ ([`Winding`]): Ψ a spline
//! periodic over its window, s = (t − start) / P along it, so that it goes around by R and is C2 across the end of its
//! window as everywhere, and the turn of the flat along the band is exact in R instead of being followed by the control
//! points. A component of developable patches joined to each other is *rigid*: its patches keep their developments laid
//! out among themselves, and its motion is unknown. R, the motion once around a band, is taken as its twist ξ = (ω, v)
//! with R^s = exp(sξ) ([`Twist2`]), on the branch of the angle the flat turns by once around: none, fixed by the
//! developable patches, a whole turn about the image of a pole a patch reaches, or unknown ([`Holonomy`]). Where a bent patch winds,
//! JᵀJ does not see the turn by sω: the strain sees A = Ψ_t + (ω ⊥Ψ + v) / P along the period and Ψ's derivative
//! across, polynomial in the unknowns.
//!
//! **Poles.** Where the box of a bent patch ends on a pole of its surface, a line of parameters that is one point of it
//! (the top of a dome), the map takes that line to one point too: the control points on its first or last line there
//! are one unknown point ([`PoleRow`]), the image of the pole, and the derivatives of the residuals by each of them
//! add. A patch that winds around its pole goes around it in the flat by a whole turn about the image of the pole, the
//! centre of R, which every R^s keeps: its pole row starts there and is held, and the gauge then fixes only the turn
//! about it. Along a pole line det J vanishes by the coordinates; the proof against folds divides that factor out.
//!
//! 1. **Residuals of the strain.** At the points of a quadrature of the knot spans on a bent patch, with g = L Lᵀ (its
//!    Cholesky factor), S = (L⁻¹ JᵀJ L⁻ᵀ − I) / 2 is the strain in an orthonormal frame of the tangent plane, with
//!    tr(S²) = tr(ε²). The residuals are √w · (S₁₁, √2 S₁₂, S₂₂), w the weight of the point times √det g: quadratic in
//!    the control points (J is linear in them, [`SplineMap::weights`]), their squares summing to E within the
//!    quadrature. Beyond the patch the surface does not shape the flat, also where it is no surface of the Face but its
//!    extrapolation: the map continues the patch as smoothly as it can, the residuals at a point there its second
//!    derivatives scaled by the extent (Δu, Δv) of the patch to lengths, (Δu² P_uu, √2 Δu Δv P_uv, Δv² P_vv),
//!    weighted by [`STRAIN_BEYOND_WEIGHT`] times the share of the point's weight in the area of the patch.
//!
//!    **The quadrature** integrates over the patch the same at every grid: a knot span the boundary of the patch does
//!    not pass through ([`PatchRegion::crosses`]) takes the Gauss–Legendre rule of [`STRAIN_RULE_POINTS`] points per
//!    direction; one it passes through is halved, and its parts the boundary does not pass through take the rule of
//!    [`PART_RULE_POINTS`], down to parts [`BOUNDARY_HALVINGS`] halvings below the spans of the first grid. Such a
//!    smallest part counts by the piece of the patch in it, at its centroid with its area ([`PatchRegion::clipped`]),
//!    and by the rest beyond. These parts lie on one lattice at every grid, so every grid minimizes the same E, until
//!    the spans come near the lattice: a span is cut into at least [`SPAN_HALVINGS`] halvings, so that it keeps as many
//!    points as a whole span has, and the lattice follows the spans from there.
//! 2. **Ties.** A join between two pieces holds the two sides together C1, as the flat is across joins: at the Gauss
//!    points along it, the points of the two sides agree, Φ_a = Rᵏ Φ_b, and so do their derivatives across it, along
//!    the direction m that is tangent to both surfaces there and across the edge (d_s the direction of m in the
//!    parameters of side s). Where a side winds, Φ = exp(sξ) ∘ Ψ̃ with Ψ̃ its Ψ in the flat, so the tie compares Ψ̃_a
//!    with exp(σξ) of Ψ̃_b, σ = k + s_b − s_a, and the derivatives across turned alike. The derivatives count times the
//!    size of the flat as the lever of their angle, which turns everything beyond the tie. They hold within a tenth of
//!    [`LINEAR_RESOLUTION`] by an augmented Lagrangian: residuals √(W ω) (c + λ / W) with ω the weight of the point
//!    along the tie and W = [`TIE_STIFFNESS`] / ℓ, ℓ the length of the tie, the multipliers λ raised by W c after every
//!    solve, until they do.
//! 3. **The solve.** Newton's method damped as Levenberg and Marquardt damp it: H = JᵀJ + Σ rₖ ∇²rₖ, exact, since the
//!    residuals of the strain are polynomial in the unknowns and those of the ties nonlinear only in the angles, in the
//!    envelope the residuals couple, in unknowns scaled to a unit diagonal of JᵀJ, with every diagonal entry raised by
//!    μ. Where H + μ I is not positive, μ grows by [`POSITIVE_GROWTH`]; a step is kept where E falls, and μ follows its
//!    gain ratio ρ, the fall of E against the one its model predicts (Nielsen's update, falling by at most
//!    [`DAMPING_FALL`]). The step holds the ties to first order. Where a tie is not linear in the unknowns, through an
//!    angle (of R, which a tie across a turn compares by exp(σξ), or of a rigid component), it misses by its terms of
//!    higher order, which a stiff tie weighs far above the strain: along a soft direction, such as the opening of a ring
//!    whose R is solved, they would hold every step to a small turn. So each step takes its second-order correction:
//!    what the ties miss after it beyond their linear prediction, taken back through the same factored equations; E is
//!    compared at the corrected state, and ρ may exceed 1 where the correction lowers E beyond the model. E does not
//!    change under rigid motions of the plane: the first rigid piece keeps its motion, or without one the control point
//!    nearest the middle of the first bent patch keeps its place and its neighbour across the period it winds around
//!    (along u where it does not wind) the coordinate across the direction between them; a rigid motion turns about the
//!    middle of its extent. The solve ends where a step, corrected, moves the maps by less than a tenth of
//!    [`LINEAR_RESOLUTION`], taken where it lowers E and left where it does not, since at the least E changes within
//!    its rounding.
//! 4. **Refinement.** Each bent patch starts from its start's points at the Greville abscissae of its grid coarsened to
//!    about [`DEVELOPMENT_START_CELLS`] cells per direction, keeping the spans of the surface ([`GridMap::coarsened`],
//!    [`SplineMap::on_lines`]); where it winds, turned back by the twist of the start once around, which makes Ψ
//!    periodic. The spans are halved, which keeps the map, and solved again: first every span, then at every node on
//!    the patch where the map (R^s ∘ Ψ where it winds, as solved) changed by more than [`LINEAR_RESOLUTION`], after the
//!    motion of the plane that brings the new flat best onto the old (E does not see it, and the gauge fixes it by
//!    control points, which change with the grid; the rigid components count by the corners of their extents), the two
//!    spans about it in the direction the map resolves worse there ([`SplineMap::refined_lines`]): where its third
//!    derivative jumps more across the knot line, times the cube of the span, the bound of what a cubic leaves of the
//!    fourth derivative; along a period the spans about the end of the window are its last and its first. This goes on
//!    until the maps change by less at every node on their patches. The flat takes a map that winds on the knot lines
//!    of Ψ with its spans along the period halved until its Hermite cells follow the turn ([`flat_maps`]).
//! 5. **Folds.** On every cell of a bent patch that meets it, det J is a polynomial of degree 5 in u and in v. Its
//!    Bernstein coefficients prove it positive; where they do not, the cell is halved, down to [`FOLD_HALVINGS`] times,
//!    and a part whose corner has det J ≤ 0 on the patch folds the flat there.
//! 6. **The largest strain**: the largest |λ − 1| over the points of the quadrature on the bent patches, λ the
//!    principal stretches (the square roots of the eigenvalues of L⁻¹ JᵀJ L⁻ᵀ).

use std::cmp::Ordering;

use pm_geometry::{
    DEVELOPMENT_START_CELLS, GridMap, GridNode, PCurve, PCurveEval, SplineMap, SplineWeights, Surface, SurfaceEval,
    SymmetricForm2,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, Motion2, SymmetricEnvelope, TENTH, Twist2, Vec2, Vector,
    bernstein_product_over, bernstein_split_left, bernstein_split_right, classify, compare_exact, gauss_legendre,
    larger_exact, same_parameter, sqrt,
};

use super::region::PatchRegion;
use super::{LargestChange, PatchMap};

/// The points per direction of the Gauss–Legendre rule per knot span: 3 · 4² = 48 residuals per span, more than the 32
/// coordinates of the control points that act on it, so that the strain determines the map on a span the patch only
/// touches; the rule is exact for polynomials of degree 7 in each direction. Also the points per part of a tie.
/// Depends on nothing else.
pub const STRAIN_RULE_POINTS: usize = 4;

/// The points per direction of the Gauss–Legendre rule on a part of a span crossed by the boundary of the patch: the
/// span has many parts, which determine its control points together, and a part is small against the variation of the
/// strain, which a rule exact for cubics in each direction integrates within the rounding. Depends on nothing else.
pub const PART_RULE_POINTS: usize = 2;

/// The halvings of the spans of the first grid down to which the quadrature follows the boundary of the patch (module
/// doc): its smallest parts lie on one lattice 1/64 of a span of the first grid wide at every grid, which takes the
/// patch to within that share of a span. Depends on nothing else.
pub const BOUNDARY_HALVINGS: u32 = 6;

/// The halvings of a span crossed by the boundary at least, also where its spans have reached the lattice of
/// [`BOUNDARY_HALVINGS`]: into 4 by 4 parts, whose rules give the piece of the patch in the span as many points as a whole
/// span has, so that they determine its control points. Depends on nothing else.
pub const SPAN_HALVINGS: u32 = 2;

/// The most a column or row of spans of the first grid is halved by the refinement: to 1/64 of its width. A map that
/// still changes by more than the accuracy there does not converge by refinement. Depends on nothing else.
pub const STRAIN_MAX_HALVINGS: u32 = 6;

/// The Gauss–Newton steps per solve at most. From a start one refinement away, a few steps converge; from the
/// quasi-interpolated start, tens. Depends on nothing else.
pub const STRAIN_MAX_STEPS: usize = 60;

/// The most control points of the maps of least strain together: 160 by 160, whose normal equations (two unknowns per
/// control point, banded by three rows of them) factor in seconds. Patches that need more are not smooth enough to be
/// flattened within the accuracy.
pub const STRAIN_MAX_POINTS: usize = 160 * 160;

/// The halvings of a cell at most where the Bernstein coefficients of det J do not prove it positive: a part 1/64 of a
/// cell wide, far below the curvature a grid of the accuracy resolves. Depends on nothing else.
pub const FOLD_HALVINGS: u32 = 6;

/// The weight of the continuation beyond the patch against the strain on it (module doc): small enough that it does not
/// shape the flat on the patch within the accuracy, the bending of the flat of a patch costing about as much as its
/// strain; the unknowns it alone determines are scaled to a unit diagonal in the solve, so their smallness costs
/// nothing there. Depends on nothing else.
pub const STRAIN_BEYOND_WEIGHT: f64 = 1e-12;

/// How much a tie weighs against the strain per unit of its length (module doc): stiff enough that each round of the
/// augmented Lagrangian shrinks what it misses by about as much, a few rounds taking it from the start to the
/// accuracy, and soft enough that the scaled normal equations keep their digits. Depends on nothing else.
pub const TIE_STIFFNESS: f64 = 1e4;

/// The rounds of the augmented Lagrangian at most: from a start that misses a tie by a fraction of the size of the
/// flat, each round shrinks it by about [`TIE_STIFFNESS`], so a handful reach the accuracy; ties that do not hold by
/// then cannot hold together.
pub const TIE_ROUNDS: usize = 12;

/// The first damping μ of a solve, against the unit diagonal of the scaled normal equations: small, so that the first
/// steps are nearly those of Gauss–Newton. Depends on nothing else.
const DAMPING_START: f64 = 1e-6;

/// The factor by which μ grows after the first step that does not lower E; it doubles after each further one, so that
/// failing steps reach a step that lowers E in few trials (Nielsen's update of the damping).
const DAMPING_GROWTH: f64 = 2.0;

/// The factor by which μ grows while H + μ I is not positive, the Newton terms of large residuals making H indefinite:
/// constant, so that the damping found exceeds the least one that makes it positive by at most this factor, from which
/// steps that lower E as their model predicts take it down by a third each. Depends on nothing else.
const POSITIVE_GROWTH: f64 = 4.0;

/// The most μ falls after a step that lowers E as its model predicts (Nielsen's update of the damping, with the fall of
/// Marquardt's): a tenth, so that the soft directions of a long patch, which a damped step moves by λ / (λ + μ) of the
/// way only, are released within a few steps once the model holds. Depends on nothing else.
const DAMPING_FALL: f64 = 1.0 / 10.0;

/// The largest damping before a solve gives up: μ this large takes steps of nearly nothing, so that a solve reaching it
/// without a step that lowers E or one within the accuracy does not converge.
const DAMPING_LIMIT: f64 = 1e12;

/// A patch that cannot be unrolled: its map is solved.
pub(super) struct Bent<'a> {
    /// Its surface.
    pub(super) surface: &'a Surface,
    /// Its region, over which its strain counts.
    pub(super) region: &'a PatchRegion,
    /// True if the flat mirrors its map, a patch against its surface: the flat is (x, −y) of the map.
    pub(super) mirrored: bool,
    /// The start: a map of the box of its region (of its window where it winds) that keeps its orientation, e.g. its
    /// development integrated along the parameter lines; no period.
    pub(super) start: GridMap,
    /// The motion that takes the start, mirrored where the flat mirrors it, to its place in the flat.
    pub(super) place: Motion2,
    /// How it winds around its surface, if it does: its map is then R^s ∘ Ψ with Ψ periodic (module doc).
    pub(super) window: Option<Winding>,
}

/// How a bent patch winds around its surface: along `axis` over the window from `start` through one `period`. Its map is
/// R^s ∘ Ψ, Ψ periodic over the window and s = (t − `start`) / `period` for the parameter t along the axis, so that it
/// goes around by R and is C2 across the end of the window as everywhere on its surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Winding {
    /// The axis it winds along: 0 for u, 1 for v.
    pub(super) axis: usize,
    /// The start of the window along the axis; the start of the patch covers the window from there.
    pub(super) start: f64,
    /// The period of the surface along the axis.
    pub(super) period: f64,
    /// The twist of the start once around, in the flat, on the branch of the angle by which the start turns along the
    /// window ([`GridMap::turning`]): Ψ starts as the start turned back by it, periodic.
    pub(super) twist: Twist2,
}

/// A component of developable patches laid out among themselves: its motion is solved.
pub(super) struct Rigid {
    /// The motion that takes it to its place in the flat at the start.
    pub(super) place: Motion2,
    /// The box of its patches in the flat at the start: what a change of its motion moves.
    pub(super) extent: Box2,
}

/// One side of a tie: a bent patch, or a patch of a rigid component with its map among the patches of the component.
#[derive(Clone, Copy)]
pub(super) enum Side<'a> {
    /// The bent patch of this index.
    Bent(usize),
    /// A patch of the rigid component `piece`, `map` its map in the component.
    Rigid {
        /// The component.
        piece: usize,
        /// The map of the patch, in the component.
        map: &'a PatchMap,
    },
}

/// A join between two pieces (module doc): the two sides, each with its surface and its curve in its parameter plane over
/// the common range of the tie; the side of index 0 lies on the copy k = `turn` turns on of the other.
pub(super) struct Tie<'a> {
    /// The sides.
    pub(super) sides: [(Side<'a>, &'a Surface, PCurve); 2],
    /// The range of the parameter of both curves.
    pub(super) range: (f64, f64),
    /// The power of R from the side of index 1 to the side of index 0: −1, 0 or 1.
    pub(super) turn: i32,
}

/// R, the motion once around a band, as the strain takes it: as the twist whose exp it is, on the branch of the angle
/// by which the flat turns once around ([`Twist2`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Holonomy {
    /// No way around: no bent patch winds, and no ring of pieces goes around.
    Identity,
    /// Fixed: by the developable patches that go around, or around a hole a whole turn about a point, which is the
    /// identity once around.
    Fixed(Twist2),
    /// Solved with the maps, from this start.
    Free(Twist2),
}

/// The patches and ties of a flattening with bent patches ([`solve`]).
pub(super) struct Problem<'a> {
    /// The bent patches.
    pub(super) bent: Vec<Bent<'a>>,
    /// The rigid components.
    pub(super) rigid: Vec<Rigid>,
    /// The ties.
    pub(super) ties: Vec<Tie<'a>>,
    /// R.
    pub(super) holonomy: Holonomy,
    /// The size of the flat at the start, the diagonal of the box of its pieces: the lever of an angle at a tie, which
    /// turns everything beyond it.
    pub(super) size: f64,
}

/// The solution of a [`Problem`].
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Solution {
    /// Per bent patch its map in the plane before it is mirrored, as the Hermite map on its knot lines; one that winds
    /// with its period and the motion once around in its own plane.
    pub(super) maps: Vec<GridMap>,
    /// Per rigid component its motion.
    pub(super) places: Vec<Motion2>,
    /// R as solved.
    pub(super) turn: Motion2,
    /// The largest change of lengths and angles from the bent patches to the flat.
    pub(super) largest: LargestChange,
}

/// Why the bent patches have no flat.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum StrainError {
    /// A surface is not regular on its patch, or the solve or its refinement does not converge within its limits.
    NotComputed,
    /// The map folds the bent patch of this index: det J is not positive somewhere on it.
    Folds(usize),
    /// These ties do not hold together: the pieces they join cannot lie in one flat with R as it is.
    TiesDoNotHold(Vec<usize>),
}

/// The halvings since the first grid of every column (in u) and row (in v) of knot spans of a bent patch.
#[derive(Clone, Debug)]
struct Levels {
    columns: Vec<u32>,
    rows: Vec<u32>,
}

impl Levels {
    /// The levels after the columns `columns` and the rows `rows` are halved ([`SplineMap::refined_lines`]): each halved
    /// one becomes two one level deeper.
    fn refined(&self, columns: &[bool], rows: &[bool]) -> Levels {
        let split = |levels: &[u32], flags: &[bool]| -> Vec<u32> {
            levels
                .iter()
                .zip(flags)
                .flat_map(|(&level, &halved)| if halved { vec![level + 1; 2] } else { vec![level] })
                .collect()
        };
        Levels {
            columns: split(&self.columns, columns),
            rows: split(&self.rows, rows),
        }
    }
}

/// A motion of the plane as the solve varies it: by an angle about a fixed pivot and a shift, x ↦ Rot(angle) (x −
/// pivot) + pivot + shift. With the pivot near what the motion moves, a change of the angle moves it by little, so that
/// the residuals stay nearly linear in the angle over the steps of the solve.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pivoted {
    angle: f64,
    shift: Vec2,
    pivot: Vec2,
}

impl Pivoted {
    /// The motion `m` about `pivot`.
    fn of(m: Motion2, pivot: Vec2) -> Pivoted {
        Pivoted {
            angle: m.angle(),
            shift: m.apply(pivot) - pivot,
            pivot,
        }
    }

    /// The motion as a [`Motion2`].
    fn motion(&self) -> Motion2 {
        Motion2::translation(-self.pivot)
            .then(&Motion2::new(self.angle, Vec2::ZERO))
            .then(&Motion2::translation(self.pivot + self.shift))
    }

    /// The image of the point `x`, and its derivative by the angle.
    fn apply(&self, x: Vec2) -> (Vec2, Vec2) {
        let turn = Motion2::new(self.angle, Vec2::ZERO);
        let from = x - self.pivot;
        (
            turn.apply(from) + self.pivot + self.shift,
            turn.apply(from.perpendicular()),
        )
    }

    /// The image of the vector `v`, and its derivative by the angle.
    fn apply_vector(&self, v: Vec2) -> (Vec2, Vec2) {
        let turn = Motion2::new(self.angle, Vec2::ZERO);
        (turn.apply(v), turn.apply(v.perpendicular()))
    }

    /// The motion moved by the step `angle`, `x`, `y` of its unknowns.
    fn stepped(&self, angle: f64, x: f64, y: f64) -> Pivoted {
        Pivoted {
            angle: self.angle + angle,
            shift: self.shift + Vec2::new(x, y),
            pivot: self.pivot,
        }
    }
}

/// The state of a solve: the splines of the bent patches (Ψ for one that winds), the motions of the rigid components
/// and R as its twist in the flat.
#[derive(Clone, Debug)]
struct State {
    splines: Vec<SplineMap>,
    places: Vec<Pivoted>,
    turn: Twist2,
}

/// A line of the grid of a bent patch on a pole of its surface: its first or its last line (`last`) across the lines
/// along `axis` (0: a u line). The map takes the line to one point, so its control points are one: the first of them
/// stands for all, its image of the pole.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct PoleRow {
    axis: usize,
    last: bool,
}

impl PoleRow {
    /// True if the control point (i, j) of a spline with `count` control points lies on the row.
    fn holds(&self, (i, j): (usize, usize), count: (usize, usize)) -> bool {
        let (index, n) = if self.axis == 0 { (j, count.1) } else { (i, count.0) };
        index == if self.last { n - 1 } else { 0 }
    }

    /// The control point that stands for the row: its first along the line.
    fn representative(&self, (i, j): (usize, usize)) -> (usize, usize) {
        if self.axis == 0 { (0, j) } else { (i, 0) }
    }
}

/// The pole rows of the spline `spline` of the bent patch `bent`: its first and last line across the lines along an
/// axis where they lie on a pole of its surface ([`pm_geometry::SingularityKind::Pole`]).
fn pole_rows(bent: &Bent<'_>, spline: &SplineMap) -> Vec<PoleRow> {
    let mut rows = Vec::new();
    for pole in bent.surface.poles() {
        let axis = pole.axis.index();
        let across = if axis == 0 { spline.vs() } else { spline.us() };
        for (last, line) in [(false, across[0]), (true, across[across.len() - 1])] {
            if same_parameter(line, pole.at) {
                rows.push(PoleRow { axis, last });
            }
        }
    }
    rows
}

/// The order of the unknowns: per bent patch its control points, in rows along the direction it winds around, or else
/// along the shorter one, each with its x and y coordinate; then per rigid component its angle and shift; then, where R
/// is solved, its twist: the angle ω and the velocity v. A row of a patch that winds runs around its period, so that
/// its last control points, which act with its first, lie within a row of them.
struct Unknowns {
    /// Per bent patch: the first unknown, the control points in u and v, and whether v runs inner.
    bent: Vec<(usize, usize, usize, bool)>,
    /// Per bent patch its pole rows, whose control points share the unknowns of their first.
    poles: Vec<Vec<PoleRow>>,
    rigid: usize,
    turn: Option<usize>,
    count: usize,
}

impl Unknowns {
    fn of(problem: &Problem<'_>, state: &State, free_turn: bool) -> Unknowns {
        let mut count = 0;
        let bent = state
            .splines
            .iter()
            .zip(&problem.bent)
            .map(|(spline, bent)| {
                let (nu, nv) = spline.count();
                let first = count;
                count += 2 * nu * nv;
                let by_v = match bent.window {
                    Some(winding) => winding.axis == 1,
                    None => nv <= nu,
                };
                (first, nu, nv, by_v)
            })
            .collect();
        let rigid = count;
        count += 3 * state.places.len();
        let turn = free_turn.then_some(count);
        if free_turn {
            count += 3;
        }
        let poles = state
            .splines
            .iter()
            .zip(&problem.bent)
            .map(|(spline, bent)| pole_rows(bent, spline))
            .collect();
        Unknowns {
            bent,
            poles,
            rigid,
            turn,
            count,
        }
    }

    /// The unknown of coordinate `component` of the control point of index k ([`SplineMap::index`]) of bent patch p;
    /// on a pole row that of its first control point ([`PoleRow`]), whose own unknowns no residual names.
    fn of_point(&self, p: usize, k: usize, component: usize) -> usize {
        let (first, nu, nv, by_v) = self.bent[p];
        let mut at = (k / nv, k % nv);
        if let Some(row) = self.poles[p].iter().find(|row| row.holds(at, (nu, nv))) {
            at = row.representative(at);
        }
        let (i, j) = at;
        first + 2 * if by_v { i * nv + j } else { j * nu + i } + component
    }

    /// The unknowns of rigid component r: its angle and the two coordinates of its shift.
    fn of_rigid(&self, r: usize) -> [usize; 3] {
        let first = self.rigid + 3 * r;
        [first, first + 1, first + 2]
    }
}

/// A point of the quadrature of a bent patch: how the map at it depends on the control points, its weight in the
/// parameters, the factor of its residuals, and on the patch L⁻¹ = [[p, 0], [q, r]] of the first fundamental form
/// there, none beyond it.
#[derive(Clone, Copy, Debug)]
struct Sample {
    patch: usize,
    weights: SplineWeights,
    area: f64,
    scale: f64,
    linv: Option<[f64; 3]>,
}

/// A point of a tie: per side its place in its parameters, the direction across the tie there in them, and how a bent
/// side's map depends on its control points; σ = k + s₁ − s₀, the time of R from side 1 to side 0 there (s the time of
/// a side that winds, else 0); the weight of the point along the tie, and the multipliers of its four conditions.
#[derive(Clone, Debug)]
struct TiePoint {
    tie: usize,
    sides: [(Vec2, Vec2, Option<SplineWeights>); 2],
    sigma: f64,
    weight: f64,
    lever: f64,
    stiffness: f64,
    multipliers: [f64; 4],
}

/// The residuals of a point: three of the strain on a bent patch, three per component of the continuation beyond it, or
/// four of a tie; unused places are zero.
type Residuals = [f64; 6];

/// The ties linearized at a state, for the second-order correction of a step from it (step 3 of the module doc): per
/// tie point its residuals and the end of its derivatives in `rows`, which hold those of every point by the unknowns
/// that act on it and are not held, point after point.
///
/// Invariant: one entry of `points` per tie point, in their order, the ends rising to the length of `rows`.
/// Established by [`assembled`].
///
/// # Cost
/// 56 bytes per tie point and per unknown that acts on it, two allocations per step of the solve.
struct TieLinearization {
    points: Vec<(Residuals, usize)>,
    rows: Vec<(usize, Residuals)>,
}

/// The maps of least strain of `problem` (module doc).
///
/// # Errors
/// [`StrainError::NotComputed`] where a surface is not regular at a point of the quadrature, or the solve or the
/// refinement does not converge within [`STRAIN_MAX_STEPS`], [`STRAIN_MAX_POINTS`] and [`STRAIN_MAX_HALVINGS`];
/// [`StrainError::TiesDoNotHold`] for ties that do not hold after [`TIE_ROUNDS`]; [`StrainError::Folds`] where a map
/// folds its patch.
///
/// # Preconditions
/// At least one bent patch; each start covers its patch and keeps the orientation of its parameter plane, without a
/// period; the ties join pieces of the problem, at the same parameters on both sides.
///
/// # Cost
/// Per grid and step the normal equations, O(unknowns · envelope) to factor them; per grid an evaluation of the first
/// derivatives of the surfaces per point of the quadrature on the patches, and a test of the boundary per part of a
/// span it crosses; per round of the ties a solve; per cell on a patch a proof of det J.
pub(super) fn solve(problem: &Problem<'_>) -> Result<Solution, StrainError> {
    assert!(!problem.bent.is_empty(), "a problem of least strain has a bent patch");
    let mut levels = Vec::with_capacity(problem.bent.len());
    let mut splines = Vec::with_capacity(problem.bent.len());
    for bent in &problem.bent {
        assert!(bent.start.period().is_none(), "a start of least strain has no period");
        // The lines of the first grid: those of the start with every other one left out while more than
        // DEVELOPMENT_START_CELLS cells remain in an even number, which keeps the spans of the surface it follows.
        let mut lines = bent.start.clone();
        loop {
            let fewer = lines.coarsened(DEVELOPMENT_START_CELLS);
            if fewer.nodes().len() == lines.nodes().len() {
                break;
            }
            lines = fewer;
        }
        // The control points in the plane of the map: the start placed, mirrored back where the flat mirrors it; where
        // the patch winds, turned back by the twist of the start once around, which makes Ψ periodic.
        let to_map = |p: Vec2| mirror(bent.mirrored, bent.place.apply(mirror(bent.mirrored, p)));
        splines.push(match bent.window {
            None => SplineMap::on_lines(lines.us(), lines.vs(), None, |uv| to_map(bent.start.point(uv))),
            Some(winding) => {
                let along = if winding.axis == 0 { lines.us() } else { lines.vs() };
                assert!(
                    same_parameter(along[0], winding.start)
                        && same_parameter(along[along.len() - 1], winding.start + winding.period),
                    "the start of a patch that winds covers its window once"
                );
                let back = in_map(winding.twist, bent.mirrored);
                SplineMap::on_lines(lines.us(), lines.vs(), Some(winding.axis), |uv| {
                    let s = (uv.component(winding.axis) - winding.start) / winding.period;
                    back.exp(-s).apply(to_map(bent.start.point(uv)))
                })
            }
        });
        levels.push(Levels {
            columns: vec![0; lines.us().len() - 1],
            rows: vec![0; lines.vs().len() - 1],
        });
    }
    let turn = match problem.holonomy {
        Holonomy::Identity => {
            assert!(
                problem.bent.iter().all(|bent| bent.window.is_none()),
                "a patch that winds goes around by a twist"
            );
            Twist2::ZERO
        }
        Holonomy::Fixed(twist) | Holonomy::Free(twist) => twist,
    };
    // A pole row starts as one point: where the patch winds the centre of R in the plane of its map, which every time
    // of R keeps, else the mean of the row.
    for (p, bent) in problem.bent.iter().enumerate() {
        let spline = &splines[p];
        let (nu, nv) = spline.count();
        let mut points = spline.points().to_vec();
        for row in pole_rows(bent, spline) {
            let members: Vec<usize> = (0..nu)
                .flat_map(|i| (0..nv).map(move |j| (i, j)))
                .filter(|&at| row.holds(at, (nu, nv)))
                .map(|(i, j)| spline.index(i, j))
                .collect();
            let point = match bent.window {
                Some(_) => in_map(turn, bent.mirrored)
                    .center()
                    .expect("a patch that winds around its pole turns about it"),
                None => {
                    members.iter().map(|&k| points[k]).fold(Vec2::ZERO, |a, b| a + b) * (1.0 / members.len() as f64)
                }
            };
            for k in members {
                points[k] = point;
            }
        }
        splines[p] = spline.with_points(points);
    }
    let mut state = State {
        splines,
        places: problem
            .rigid
            .iter()
            .map(|r| Pivoted::of(r.place, r.place.apply(r.extent.center())))
            .collect(),
        turn,
    };
    state = solved(problem, state, &levels)?;
    // The first refinement halves every span; each further one the columns and rows where a map still changed.
    let mut marked: Vec<(Vec<bool>, Vec<bool>)> = levels
        .iter()
        .map(|l| (vec![true; l.columns.len()], vec![true; l.rows.len()]))
        .collect();
    loop {
        let mut finer = state.clone();
        for (p, spline) in finer.splines.iter_mut().enumerate() {
            *spline = spline.refined_lines(&marked[p].0, &marked[p].1);
            levels[p] = levels[p].refined(&marked[p].0, &marked[p].1);
        }
        let points: usize = finer.splines.iter().map(|s| s.points().len()).sum();
        let deepest = levels
            .iter()
            .flat_map(|l| l.columns.iter().chain(&l.rows))
            .copied()
            .max()
            .unwrap_or(0);
        if points > STRAIN_MAX_POINTS || deepest > STRAIN_MAX_HALVINGS {
            return Err(StrainError::NotComputed);
        }
        let finer = solved(problem, finer, &levels)?;
        // The flat as solved before and after, at the knot nodes of the finer splines on the patches (R^s ∘ Ψ where a
        // patch winds) and at the corners of the extents of the rigid components, compared after the motion of the
        // plane that brings the new flat best onto the old: E does not see it, and the gauge fixes it through the
        // grid, by control points that change with it.
        let mut nodes: Vec<(usize, usize, usize)> = Vec::new();
        let (mut before, mut after): (Vec<Vec2>, Vec<Vec2>) = (Vec::new(), Vec::new());
        for (p, spline) in finer.splines.iter().enumerate() {
            for (a, &u) in spline.us().iter().enumerate() {
                for (b, &v) in spline.vs().iter().enumerate() {
                    let uv = Vec2::new(u, v);
                    if problem.bent[p].region.holds(uv) {
                        nodes.push((p, a, b));
                        before.push(flat_derivatives(problem, &state, p, uv)[0]);
                        after.push(flat_derivatives(problem, &finer, p, uv)[0]);
                    }
                }
            }
        }
        for (r, rigid) in problem.rigid.iter().enumerate() {
            for corner in rigid.extent.corners() {
                before.push(state.places[r].motion().apply(corner));
                after.push(finer.places[r].motion().apply(corner));
            }
        }
        // Points that span no direction (a single node) fix no turn: compared as they are.
        let onto = Motion2::fitted(&after, &before).unwrap_or(Motion2::IDENTITY);
        let mut converged = true;
        for (p, levels) in levels.iter().enumerate() {
            marked[p] = (vec![false; levels.columns.len()], vec![false; levels.rows.len()]);
        }
        for (k, &(p, a, b)) in nodes.iter().enumerate() {
            let moved = (onto.apply(after[k]) - before[k]).length();
            if compare_with(moved, LINEAR_RESOLUTION) == Comparison::Greater {
                converged = false;
                mark(&finer.splines[p], a, b, &mut marked[p]);
            }
        }
        state = finer;
        if converged {
            break;
        }
    }
    let maps = flat_maps(problem, &state);
    let unknowns = Unknowns::of(problem, &state, false);
    let mut largest = LargestChange::NONE;
    for (p, bent) in problem.bent.iter().enumerate() {
        if folds(&maps[p], bent.region, &unknowns.poles[p]) {
            return Err(StrainError::Folds(p));
        }
        let samples = samples(p, bent, &state.splines[p], &levels[p])?;
        largest = largest.with(largest_change(problem, &state, &unknowns, &samples));
    }
    Ok(Solution {
        maps,
        places: state.places.iter().map(Pivoted::motion).collect(),
        turn: state.turn.exp(1.0),
        largest,
    })
}

/// The point and the derivatives by u, by v and by u and v of the map of bent patch `p` of `state` at `uv`, in the plane
/// before the flat mirrors it: its spline, or where it winds R^s ∘ Ψ by the rule of the product, the turn by sω and the
/// term of the twist (ω ⊥Ψ + v) / P along the period, s = (t − start) / P.
fn flat_derivatives(problem: &Problem<'_>, state: &State, p: usize, uv: Vec2) -> [Vec2; 4] {
    let (spline, bent) = (&state.splines[p], &problem.bent[p]);
    let [psi, du, dv, duv] = spline.derivatives(uv);
    let Some(winding) = bent.window else {
        return [psi, du, dv, duv];
    };
    let twist = in_map(state.turn, bent.mirrored);
    let (axis, period) = (winding.axis, winding.period);
    let turn = twist.exp((uv.component(axis) - winding.start) / period);
    let mut d = [du, dv];
    d[axis] = d[axis] + (psi.perpendicular() * twist.angle() + twist.velocity()) * (1.0 / period);
    let other = if axis == 0 { dv } else { du };
    [
        turn.apply(psi),
        turn.apply_vector(d[0]),
        turn.apply_vector(d[1]),
        turn.apply_vector(duv + other.perpendicular() * (twist.angle() / period)),
    ]
}

/// The maps of the bent patches of `state` in the plane before the flat mirrors them, as Hermite maps
/// ([`flat_derivatives`] at their nodes). A patch that does not wind is its spline on its knot lines, which it is
/// exactly. One that winds is R^s ∘ Ψ with its period and R in its plane once around, on the knot lines of Ψ with its
/// spans along the period halved until the Hermite map leaves the turn at the middle of every cell within a tenth of
/// [`LINEAR_RESOLUTION`]: on a halved span Ψ stays one bicubic, and what a cubic leaves of a turn by the angle φ over a
/// cell of the radius ρ falls as φ⁴ ρ.
fn flat_maps(problem: &Problem<'_>, state: &State) -> Vec<GridMap> {
    (0..problem.bent.len())
        .map(|p| {
            let (spline, bent) = (&state.splines[p], &problem.bent[p]);
            let Some(winding) = bent.window else {
                return spline.grid_map();
            };
            let axis = winding.axis;
            let mut along = if axis == 0 { spline.us() } else { spline.vs() };
            let across = if axis == 0 { spline.vs() } else { spline.us() };
            let at = |t: f64, c: f64| Vec2::ZERO.with_component(axis, t).with_component(1 - axis, c);
            let derivative = 1 + axis;
            loop {
                let mut finer = Vec::with_capacity(2 * along.len());
                for pair in along.windows(2) {
                    finer.push(pair[0]);
                    let (t0, t1) = (pair[0], pair[1]);
                    let h = t1 - t0;
                    let middle = (t0 + t1) / 2.0;
                    // The cubic of Hermite along the cell at its middle: the mean of the ends and h/8 of the difference
                    // of their derivatives.
                    let leaves = across.iter().any(|&c| {
                        let (a, b) = (
                            flat_derivatives(problem, state, p, at(t0, c)),
                            flat_derivatives(problem, state, p, at(t1, c)),
                        );
                        let hermite = (a[0] + b[0]) * 0.5 + (a[derivative] - b[derivative]) * (h / 8.0);
                        let exact = flat_derivatives(problem, state, p, at(middle, c))[0];
                        compare_with((hermite - exact).length(), LINEAR_RESOLUTION / TENTH) == Comparison::Greater
                    });
                    if leaves {
                        finer.push(middle);
                    }
                }
                finer.push(along[along.len() - 1]);
                if finer.len() == along.len() {
                    break;
                }
                along = finer;
            }
            let (us, vs) = if axis == 0 { (along, across) } else { (across, along) };
            let nodes = us
                .iter()
                .flat_map(|&u| vs.iter().map(move |&v| Vec2::new(u, v)))
                .map(|uv| GridNode::of(flat_derivatives(problem, state, p, uv)))
                .collect();
            let around = in_map(state.turn, bent.mirrored).exp(1.0);
            GridMap::new(us, vs, nodes, Some((axis, winding.period, around)))
        })
        .collect()
}

/// (x, −y) of `p` where `mirrored`, else `p`.
fn mirror(mirrored: bool, p: Vec2) -> Vec2 {
    if mirrored { Vec2::new(p.x, -p.y) } else { p }
}

/// Marks in `marked` the two spans of `spline` about its knot node (a, b) in the direction the map resolves worse there
/// ([`unresolved`]), both directions where neither is worse; along a periodic direction the spans about its first line
/// are the last and the first.
fn mark(spline: &SplineMap, a: usize, b: usize, marked: &mut (Vec<bool>, Vec<bool>)) {
    let periodic = spline.periodic();
    let spans = |k: usize, n: usize, axis: usize| -> [usize; 2] {
        if periodic == Some(axis) {
            [(k + n - 1) % n, k % n]
        } else {
            [k.saturating_sub(1), k.min(n - 1)]
        }
    };
    let (in_u, in_v) = (spans(a, marked.0.len(), 0), spans(b, marked.1.len(), 1));
    let direction = unresolved(spline, a, b);
    if direction != Some(1) {
        for k in in_u {
            marked.0[k] = true;
        }
    }
    if direction != Some(0) {
        for k in in_v {
            marked.1[k] = true;
        }
    }
}

/// The spans on either side of the knot line `a` among `lines`, as (lower end, upper end): along a periodic direction
/// around its period, its last line the first; none at an end line of an open direction.
fn spans_about(lines: &[f64], a: usize, periodic: bool) -> Option<[(f64, f64); 2]> {
    let n = lines.len() - 1;
    if periodic {
        let (a, period) = (a % n, lines[n] - lines[0]);
        let before = if a == 0 {
            (lines[n - 1] - period, lines[0])
        } else {
            (lines[a - 1], lines[a])
        };
        Some([before, (lines[a], lines[a + 1])])
    } else if a == 0 || a == n {
        None
    } else {
        Some([(lines[a - 1], lines[a]), (lines[a], lines[a + 1])])
    }
}

/// The direction (0 for u, 1 for v) in which `spline` resolves the map worse at the knot node (a, b): the larger of the
/// jumps of its third derivatives by u across the knot line u_a and by v across v_b, each times the cube of the wider
/// span beside the line, which bounds what a cubic leaves of the fourth derivative (step 4 of the module doc). None at a
/// node on an edge of the grid that does not close, which has a span on one side only, and where both are equal.
fn unresolved(spline: &SplineMap, a: usize, b: usize) -> Option<usize> {
    let periodic = spline.periodic();
    let (us, vs) = (spline.us(), spline.vs());
    let su = spans_about(&us, a, periodic == Some(0))?;
    let sv = spans_about(&vs, b, periodic == Some(1))?;
    let (u, v) = (su[1].0, sv[1].0);
    // The third derivative by u is constant along u within a span: taken at the middles of the spans on either side.
    let middle = |(lo, hi): (f64, f64)| (lo + hi) / 2.0;
    let jump_u = (spline.third_derivatives(Vec2::new(middle(su[1]), v)).0
        - spline.third_derivatives(Vec2::new(middle(su[0]), v)).0)
        .length();
    let jump_v = (spline.third_derivatives(Vec2::new(u, middle(sv[1]))).1
        - spline.third_derivatives(Vec2::new(u, middle(sv[0]))).1)
        .length();
    let wider = |s: [(f64, f64); 2]| {
        larger_exact(
            s[0].1 - s[0].0,
            s[1].1 - s[1].0,
            "widths of two spans, the wider of which bounds the error",
        )
    };
    let (hu, hv) = (wider(su), wider(sv));
    match compare_exact(
        jump_u * hu * hu * hu,
        jump_v * hv * hv * hv,
        "two bounds of the error, the larger of which picks the direction",
    ) {
        Ordering::Greater => Some(0),
        Ordering::Less => Some(1),
        Ordering::Equal => None,
    }
}

/// `value` against zero within `tol`.
fn compare_with(value: f64, tol: f64) -> Comparison {
    classify(value, tol)
}

/// The rule of `points` Gauss–Legendre points on [0, 1]: (point, weight).
fn rule(points: usize) -> Vec<(f64, f64)> {
    let (xs, ws) = gauss_legendre(points);
    xs.iter().zip(&ws).map(|(x, w)| ((x + 1.0) / 2.0, w / 2.0)).collect()
}

/// The points of the quadrature of the knot spans of `spline`, the map of bent patch `p`, over its region (module doc),
/// a span crossed by the boundary halved in each direction down to the lattice [`BOUNDARY_HALVINGS`] halvings below the
/// first grid, at least [`SPAN_HALVINGS`] times; `levels` the halvings of its columns and rows since the first grid.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at one of them on the patch.
fn samples(p: usize, bent: &Bent<'_>, spline: &SplineMap, levels: &Levels) -> Result<Vec<Sample>, StrainError> {
    let region = bent.region;
    let (cell_rule, part_rule) = (rule(STRAIN_RULE_POINTS), rule(PART_RULE_POINTS));
    let (us, vs) = (spline.us(), spline.vs());
    let mut found = Vec::new();
    // Parts with the halvings still allowed in u and in v, and whether a part is a whole span.
    let mut parts: Vec<(Box2, u32, u32, bool)> = Vec::new();
    for i in 0..us.len() - 1 {
        for j in 0..vs.len() - 1 {
            let span = Box2::new(Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            let halvings = |level: u32| BOUNDARY_HALVINGS.saturating_sub(level).max(SPAN_HALVINGS);
            parts.push((span, halvings(levels.columns[i]), halvings(levels.rows[j]), true));
            while let Some((part, in_u, in_v, whole)) = parts.pop() {
                let size = part.max - part.min;
                if region.crosses(&part) {
                    let middle = part.center();
                    match (in_u > 0, in_v > 0) {
                        (true, true) => parts.extend(part.quarters().map(|q| (q, in_u - 1, in_v - 1, false))),
                        (true, false) => {
                            let (a, b) = part.split(0, middle.x);
                            parts.extend([(a, in_u - 1, 0, false), (b, in_u - 1, 0, false)]);
                        }
                        (false, true) => {
                            let (a, b) = part.split(1, middle.y);
                            parts.extend([(a, 0, in_v - 1, false), (b, 0, in_v - 1, false)]);
                        }
                        (false, false) => {
                            // The piece of the patch in the part at its centroid, the rest beyond it at its own.
                            let all = size.x * size.y;
                            let (on, centroid) = region.clipped(&part);
                            let beyond = all - on;
                            let positive = |area: f64| {
                                compare_exact(area, 0.0, "an area of a piece of a part, zero where it is empty")
                                    == Ordering::Greater
                            };
                            // A centroid of a piece of the part lies in it; one computed beyond is rounding, most
                            // of all that of a remnant whose area is a difference of nearly equal ones.
                            if positive(on) {
                                found.push(on_patch(p, bent.surface, spline, part.held(centroid), on)?);
                            }
                            if positive(beyond) {
                                let rest = (middle * all - centroid * on) * (1.0 / beyond);
                                found.push(continued(p, spline, part.held(rest), beyond));
                            }
                        }
                    }
                    continue;
                }
                let inside = region.holds(part.center());
                let points = if whole { &cell_rule } else { &part_rule };
                for &(a, wa) in points {
                    for &(b, wb) in points {
                        let (uv, area) = (part.min + Vec2::new(a * size.x, b * size.y), wa * wb * size.x * size.y);
                        found.push(if inside {
                            on_patch(p, bent.surface, spline, uv, area)?
                        } else {
                            continued(p, spline, uv, area)
                        });
                    }
                }
            }
        }
    }
    // The continuation beyond the patch weighs [`STRAIN_BEYOND_WEIGHT`] per share of the area of the patch.
    let patch_area: f64 = found.iter().filter(|s| s.linv.is_some()).map(|s| s.area).sum();
    assert!(
        compare_exact(patch_area, 0.0, "a sum of areas, positive where the patch has any") == Ordering::Greater,
        "a patch of least strain has an area"
    );
    for beyond in found.iter_mut().filter(|s| s.linv.is_none()) {
        beyond.scale = sqrt(STRAIN_BEYOND_WEIGHT * beyond.area / patch_area);
    }
    Ok(found)
}

/// The point of the quadrature of bent patch `p` at `uv` on the patch, with the weight `area` in the parameters: its
/// strain counts.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at `uv`: S_u or S_v vanishes, or the angle between
/// them is within [`ANGULAR_RESOLUTION`] of zero.
fn on_patch(p: usize, surface: &Surface, spline: &SplineMap, uv: Vec2, area: f64) -> Result<Sample, StrainError> {
    let d = surface.derivatives(uv.x, uv.y, 1);
    let (su, sv) = (d.at(1, 0), d.at(0, 1));
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = e * g - f * f;
    let (lu, lv) = (sqrt(e), sqrt(g));
    let moving =
        |speed: f64| compare_exact(speed, 0.0, "a speed of a surface, zero exactly at a pole") == Ordering::Greater;
    if !moving(lu) || !moving(lv) || classify(sqrt(det) / (lu * lv), ANGULAR_RESOLUTION) != Comparison::Greater {
        return Err(StrainError::NotComputed);
    }
    let (l11, l22) = (lu, sqrt(det / e));
    let l21 = f / l11;
    Ok(Sample {
        patch: p,
        weights: spline.weights(uv),
        area,
        scale: sqrt(area * sqrt(det)),
        linv: Some([1.0 / l11, -l21 / (l11 * l22), 1.0 / l22]),
    })
}

/// The point of the quadrature of bent patch `p` at `uv` beyond the patch, with the weight `area` in the parameters:
/// the continuation of the map counts there, its factor set once the area of the patch is known ([`samples`]).
fn continued(p: usize, spline: &SplineMap, uv: Vec2, area: f64) -> Sample {
    Sample {
        patch: p,
        weights: spline.weights(uv),
        area,
        scale: 0.0,
        linv: None,
    }
}

/// The control points of `spline` that act through the weights `w`, by their offset in u and v, with their index.
fn acting(spline: &SplineMap, w: &SplineWeights) -> impl Iterator<Item = (usize, usize, usize)> {
    let (i0, j0) = w.first;
    let indices: Vec<(usize, usize, usize)> = (0..4)
        .flat_map(|a| (0..4).map(move |b| (a, b)))
        .map(|(a, b)| (a, b, spline.index(i0 + a, j0 + b)))
        .collect();
    indices.into_iter()
}

/// The point and the derivatives by u and v of `spline` through the weights `w`.
fn evaluated(spline: &SplineMap, w: &SplineWeights) -> [Vec2; 3] {
    let mut found = [Vec2::ZERO; 3];
    for (a, b, at) in acting(spline, w) {
        let (p, weights) = (spline.points()[at], w.values[a][b]);
        for (slot, weight) in found.iter_mut().zip(weights) {
            *slot = *slot + p * weight;
        }
    }
    found
}

/// L⁻¹ C L⁻ᵀ as (₁₁, ₁₂, ₂₂) for L⁻¹ = [[p, 0], [q, r]] (`linv`) and a symmetric C = (C₁₁, C₁₂, C₂₂), linear in C:
/// with C = JᵀJ = (A·A, A·B, B·B) it is M of the module doc, and of the derivatives of C those of M.
fn metric(linv: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let [p, q, r] = linv;
    let [c11, c12, c22] = c;
    [
        p * p * c11,
        p * (q * c11 + r * c12),
        q * q * c11 + 2.0 * q * r * c12 + r * r * c22,
    ]
}

/// C = (A·A, A·B, B·B) of the derivatives `along` = (A, B).
fn products(along: [Vec2; 2]) -> [f64; 3] {
    let [a, b] = along;
    [a.dot(a), a.dot(b), b.dot(b)]
}

/// R as the map of a bent patch sees it, in its plane before the flat mirrors it: `turn` mirrored where `mirrored`.
fn in_map(turn: Twist2, mirrored: bool) -> Twist2 {
    if mirrored { turn.mirrored() } else { turn }
}

/// The derivatives of the map of a bent patch at a point of its quadrature: A along u and B along v, in the plane of the
/// map before R^s turns them (which JᵀJ does not see), and how they depend on the unknowns. They are linear in the
/// control points; where the patch winds, the one along its period has the term (ω ⊥Ψ + v) / P of the twist, which
/// with R solved is linear in its velocity and bilinear in its angle and the control points.
#[derive(Default)]
struct Derivatives {
    /// A and B.
    along: [Vec2; 2],
    /// Per unknown that acts: its index, ∂A and ∂B; the coordinates of the control points first, x and y in turn.
    first: Vec<(usize, Vec2, Vec2)>,
    /// With R solved on a patch that winds: the index of the angle of R and the axis of the period.
    angle: Option<(usize, usize)>,
    /// With R solved on a patch that winds: per coordinate of a control point its index and the second derivative by the
    /// angle of R and it of the derivative along the period.
    mixed: Vec<(usize, Vec2)>,
}

/// A and B of bent patch `sample.patch` at the point `sample` for `state` ([`Derivatives`]), with their derivatives by
/// the unknowns where `tracked`, in `found`, whose lists it clears first and so reuses.
fn derivatives_at(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    sample: &Sample,
    tracked: bool,
    found: &mut Derivatives,
) {
    let p = sample.patch;
    let (spline, bent) = (&state.splines[p], &problem.bent[p]);
    let [psi, du, dv] = evaluated(spline, &sample.weights);
    let mut along = [du, dv];
    // The twist in the plane of the map, and its term along the period with the share of each control point in it.
    let winding = bent.window.map(|w| (w, in_map(state.turn, bent.mirrored)));
    if let Some((w, twist)) = winding {
        along[w.axis] = along[w.axis] + (psi.perpendicular() * twist.angle() + twist.velocity()) * (1.0 / w.period);
    }
    found.along = along;
    found.first.clear();
    found.mixed.clear();
    found.angle = None;
    if !tracked {
        return;
    }
    let free = unknowns.turn.filter(|_| winding.is_some());
    for (a, b, k) in acting(spline, &sample.weights) {
        let w = &sample.weights.values[a][b];
        for (component, unit) in [Vec2::X, Vec2::Y].into_iter().enumerate() {
            let index = unknowns.of_point(p, k, component);
            let mut d = [unit * w[1], unit * w[2]];
            if let Some((winding, twist)) = winding {
                let share = unit.perpendicular() * (w[0] / winding.period);
                d[winding.axis] = d[winding.axis] + share * twist.angle();
                if free.is_some() {
                    found.mixed.push((index, share));
                }
            }
            // On a pole row several control points are one unknown: their derivatives add.
            match found.first.iter_mut().find(|(u, _, _)| *u == index) {
                Some((_, a, b)) => {
                    *a = *a + d[0];
                    *b = *b + d[1];
                }
                None => found.first.push((index, d[0], d[1])),
            }
        }
    }
    if let (Some(t), Some((winding, _))) = (free, winding) {
        // The twist of the flat: mirrored in the map, its angle and the y of its velocity change their sign.
        let sign = if bent.mirrored { -1.0 } else { 1.0 };
        for (offset, by) in [psi.perpendicular() * sign, Vec2::X, Vec2::Y * sign]
            .into_iter()
            .enumerate()
        {
            let mut d = [Vec2::ZERO; 2];
            d[winding.axis] = by * (1.0 / winding.period);
            found.first.push((t + offset, d[0], d[1]));
        }
        for (_, share) in &mut found.mixed {
            *share = *share * sign;
        }
        found.angle = Some((t, winding.axis));
    }
}

/// The weights of a control point in the second derivatives of the map scaled by the extent of the patch `extent` =
/// (Δu, Δv) to lengths, (Δu² P_uu, √2 Δu Δv P_uv, Δv² P_vv), from its weights `w` in the derivatives.
fn bending_weights(w: &[f64; 6], extent: Vec2) -> [f64; 3] {
    [
        w[4] * extent.x * extent.x,
        std::f64::consts::SQRT_2 * w[3] * extent.x * extent.y,
        w[5] * extent.y * extent.y,
    ]
}

/// The extent (Δu, Δv) of the region of a bent patch.
fn extent_of(bent: &Bent<'_>) -> Vec2 {
    let bounds = bent.region.bounds();
    bounds.max - bounds.min
}

/// The residuals of the point `sample` of a bent patch for `state` (step 1 of the module doc), and with `rows` the
/// derivatives of them by every unknown that acts, appended there. On the patch they are s/2 (M₁₁ − 1, √2 M₁₂,
/// M₂₂ − 1) of the derivatives A and B ([`derivatives_at`]); beyond it the second derivatives of the spline, linear in
/// its control points.
fn sample_residuals(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    sample: &Sample,
    rows: Option<&mut Vec<(usize, Residuals)>>,
) -> Residuals {
    let Some(linv) = sample.linv else {
        return continuation(problem, state, unknowns, sample, rows);
    };
    let mut derivatives = Derivatives::default();
    derivatives_at(problem, state, unknowns, sample, rows.is_some(), &mut derivatives);
    strain_residuals(linv, sample.scale, &derivatives, rows)
}

/// The residuals s/2 (M₁₁ − 1, √2 M₁₂, M₂₂ − 1) of a point of a bent patch with L⁻¹ `linv`, the factor s = `scale` and
/// the derivatives `derivatives`, and with `rows` their derivatives by the unknowns that act, appended there.
fn strain_residuals(
    linv: [f64; 3],
    scale: f64,
    derivatives: &Derivatives,
    rows: Option<&mut Vec<(usize, Residuals)>>,
) -> Residuals {
    let [a, b] = derivatives.along;
    let m = metric(linv, products(derivatives.along));
    let half = scale / 2.0;
    let root = std::f64::consts::SQRT_2;
    if let Some(rows) = rows {
        for &(index, da, db) in &derivatives.first {
            // C is quadratic in A and B: its derivative 2 A·∂A, A·∂B + B·∂A, 2 B·∂B.
            let dm = metric(linv, [2.0 * a.dot(da), a.dot(db) + b.dot(da), 2.0 * b.dot(db)]);
            rows.push((index, [half * dm[0], half * root * dm[1], half * dm[2], 0.0, 0.0, 0.0]));
        }
    }
    [
        half * (m[0] - 1.0),
        half * root * m[1],
        half * (m[2] - 1.0),
        0.0,
        0.0,
        0.0,
    ]
}

/// The residuals of the point `sample` beyond a bent patch (step 1 of the module doc): the second derivatives of its
/// spline scaled to lengths, per component; with `rows` their derivatives by the control points, appended there.
fn continuation(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    sample: &Sample,
    rows: Option<&mut Vec<(usize, Residuals)>>,
) -> Residuals {
    let p = sample.patch;
    let spline = &state.splines[p];
    let extent = extent_of(&problem.bent[p]);
    let s = sample.scale;
    let mut bend = [Vec2::ZERO; 3];
    for (a, b, at) in acting(spline, &sample.weights) {
        let point = spline.points()[at];
        for (slot, w) in bend
            .iter_mut()
            .zip(bending_weights(&sample.weights.values[a][b], extent))
        {
            *slot = *slot + point * w;
        }
    }
    if let Some(rows) = rows {
        for (a, b, at) in acting(spline, &sample.weights) {
            let w = bending_weights(&sample.weights.values[a][b], extent).map(|x| s * x);
            for (component, row) in [[w[0], w[1], w[2], 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, w[0], w[1], w[2]]]
                .into_iter()
                .enumerate()
            {
                let index = unknowns.of_point(p, at, component);
                // On a pole row several control points are one unknown: their derivatives add.
                match rows.iter_mut().find(|(u, _)| *u == index) {
                    Some((_, sum)) => {
                        for (s, r) in sum.iter_mut().zip(row) {
                            *s += r;
                        }
                    }
                    None => rows.push((index, row)),
                }
            }
        }
    }
    [
        s * bend[0].x,
        s * bend[1].x,
        s * bend[2].x,
        s * bend[0].y,
        s * bend[1].y,
        s * bend[2].y,
    ]
}

/// The points of the ties of `problem` for `state` (step 2 of the module doc): per tie, the parts of its range between
/// the knot lines of the bent splines of its sides that it crosses, at least two, each with [`STRAIN_RULE_POINTS`]
/// Gauss points; their weights the length along the tie in space, their lever the size of the flat.
fn tie_points(problem: &Problem<'_>, state: &State) -> Vec<TiePoint> {
    let gauss = rule(STRAIN_RULE_POINTS);
    let mut found = Vec::new();
    for (index, tie) in problem.ties.iter().enumerate() {
        let (t0, t1) = tie.range;
        // The parts: as many as the lines of the bent sides' splines the curves cross, which is how finely the maps
        // vary along the tie.
        let crossed = |k: usize| -> usize {
            let (side, _, pcurve) = &tie.sides[k];
            let Side::Bent(p) = side else {
                return 0;
            };
            let spline = &state.splines[*p];
            let reach = pcurve.bounding_box(t0, t1);
            let inside = |lines: &[f64], lo: f64, hi: f64| {
                lines
                    .iter()
                    .filter(|&&l| {
                        compare_exact(l, lo, "a knot line against the box of a curve") != Ordering::Less
                            && compare_exact(l, hi, "a knot line against the box of a curve") != Ordering::Greater
                    })
                    .count()
            };
            inside(&spline.us(), reach.min.x, reach.max.x) + inside(&spline.vs(), reach.min.y, reach.max.y)
        };
        let parts = (crossed(0) + crossed(1) + 1).max(2);
        let mut points = Vec::with_capacity(parts * gauss.len());
        let mut length = 0.0;
        for part in 0..parts {
            let (a, b) = (
                t0 + (t1 - t0) * part as f64 / parts as f64,
                t0 + (t1 - t0) * (part + 1) as f64 / parts as f64,
            );
            for &(x, w) in &gauss {
                let t = a + (b - a) * x;
                let (_, surface, pcurve) = &tie.sides[0];
                let uv = pcurve.eval(t);
                let d = surface.derivatives(uv.x, uv.y, 1);
                let step = pcurve.derivative(t);
                let along = d.at(1, 0) * step.x + d.at(0, 1) * step.y;
                let ds = along.length() * w * (b - a);
                length += ds;
                // The direction across the tie, tangent to the surface: the normal of side 0 crossed with the edge.
                let normal = d.at(1, 0).cross(d.at(0, 1));
                let across = normal.cross(along).normalized();
                let sides = [0, 1].map(|k| {
                    let (side, surface, pcurve) = &tie.sides[k];
                    let uv = pcurve.eval(t);
                    let d = surface.derivatives(uv.x, uv.y, 1);
                    let (su, sv) = (d.at(1, 0), d.at(0, 1));
                    // The direction in the parameters whose image is `across`: g d = (S_u · m, S_v · m).
                    let direction = across.map_or(Vec2::ZERO, |m| {
                        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
                        let (a, b) = (su.dot(m), sv.dot(m));
                        let det = e * g - f * f;
                        Vec2::new((g * a - f * b) / det, (e * b - f * a) / det)
                    });
                    let weights = match side {
                        Side::Bent(p) => Some(state.splines[*p].weights(uv)),
                        Side::Rigid { .. } => None,
                    };
                    (uv, direction, weights)
                });
                // The time of R of each side: along the period of a bent side that winds, else none.
                let time = |k: usize| match tie.sides[k].0 {
                    Side::Bent(p) => problem.bent[p].window.map_or(0.0, |winding| {
                        (sides[k].0.component(winding.axis) - winding.start) / winding.period
                    }),
                    Side::Rigid { .. } => 0.0,
                };
                points.push(TiePoint {
                    tie: index,
                    sides,
                    sigma: f64::from(tie.turn) + time(1) - time(0),
                    weight: ds,
                    lever: problem.size,
                    stiffness: 0.0,
                    multipliers: [0.0; 4],
                });
            }
        }
        // The length of the tie sets its stiffness; the size of the flat is the lever of its angles.
        for point in &mut points {
            point.stiffness =
                TIE_STIFFNESS / larger_exact(length, LINEAR_RESOLUTION, "a length, at least the resolution");
        }
        found.extend(points);
    }
    found
}

/// A point or a vector of the flat with how it depends on the unknowns: its derivatives by those that act, and its
/// second derivatives where they do not vanish, a pair of two unknowns once in either order (sums of entries of one
/// unknown or pair count as their sum).
#[derive(Clone, Debug)]
struct Tracked {
    value: Vec2,
    first: Vec<(usize, Vec2)>,
    second: Vec<(usize, usize, Vec2)>,
}

impl Tracked {
    /// `self` − `other`.
    fn minus(mut self, other: Tracked) -> Tracked {
        self.value = self.value - other.value;
        self.first.extend(other.first.into_iter().map(|(u, d)| (u, -d)));
        self.second.extend(other.second.into_iter().map(|(u, v, d)| (u, v, -d)));
        self
    }

    /// exp(σξ) of the point (`point`) or the vector, ξ = `twist`, σ = `sigma`, with the twist's unknowns from `free`
    /// on where it is solved: by the rule of the chain, its derivatives turned, those by the twist added, and as second
    /// derivatives the turned ones, those by the twist twice, and by the twist and every unknown it acts on, the
    /// derivative of the turn by the twist of that unknown's derivative (twice where that unknown is the same one of
    /// the twist, since both orders of the pair meet in it).
    fn moved(&self, twist: &Twist2, sigma: f64, point: bool, free: Option<usize>) -> Tracked {
        let image = |x: Vec2| {
            if point {
                twist.moved_point(sigma, x)
            } else {
                twist.moved_vector(sigma, x)
            }
        };
        let linear = |d: Vec2| twist.moved_vector(sigma, d);
        let at = image(self.value);
        let mut first: Vec<(usize, Vec2)> = self.first.iter().map(|&(u, d)| (u, linear(d).value)).collect();
        let mut second: Vec<(usize, usize, Vec2)> =
            self.second.iter().map(|&(u, v, d)| (u, v, linear(d).value)).collect();
        if let Some(t) = free {
            for i in 0..3 {
                first.push((t + i, at.first[i]));
                for j in i..3 {
                    second.push((t + i, t + j, at.second[i][j]));
                }
            }
            // Only the angle of the twist turns a derivative.
            for &(u, d) in &self.first {
                let both = if u == t { 2.0 } else { 1.0 };
                second.push((t, u, linear(d).first[0] * both));
            }
        }
        Tracked {
            value: at.value,
            first,
            second,
        }
    }
}

/// One side of a tie at a tie point, `at` its place, the direction across the tie in its parameters and the weights of
/// a bent side's spline there: the point and the derivative across of its map in the flat, before R^s turns a side that
/// winds (Ψ mirrored where the flat mirrors it, and its derivative with the term of the twist along the period), with
/// their dependence on the unknowns ([`Tracked`]); and its time s, 0 for a side that does not wind.
fn side_value(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    side: &Side<'_>,
    at: &(Vec2, Vec2, Option<SplineWeights>),
) -> (Tracked, Tracked, f64) {
    let (uv, direction, weights) = at;
    match side {
        Side::Bent(p) => {
            let bent = &problem.bent[*p];
            let spline = &state.splines[*p];
            let w = weights.as_ref().expect("a bent side has the weights of its spline");
            let flat = |v: Vec2| mirror(bent.mirrored, v);
            let [psi, du, dv] = evaluated(spline, w);
            let (psi, across) = (flat(psi), flat(du * direction.x + dv * direction.y));
            // Along the period: the term of the twist in the flat, (ω ⊥Ψ + v) / P times the part of the direction there.
            let twisted = bent.window.map(|winding| {
                let part = direction.component(winding.axis) / winding.period;
                (winding, part)
            });
            let free = unknowns.turn.filter(|_| twisted.is_some());
            let mut point = Tracked {
                value: psi,
                first: Vec::new(),
                second: Vec::new(),
            };
            let mut vector = Tracked {
                value: across,
                first: Vec::new(),
                second: Vec::new(),
            };
            for (a, b, k) in acting(spline, w) {
                let v = &w.values[a][b];
                let along = v[1] * direction.x + v[2] * direction.y;
                for (component, unit) in [Vec2::X, Vec2::Y].into_iter().enumerate() {
                    let (index, unit) = (unknowns.of_point(*p, k, component), flat(unit));
                    point.first.push((index, unit * v[0]));
                    let mut d = unit * along;
                    if let Some((_, part)) = twisted {
                        let share = unit.perpendicular() * (v[0] * part);
                        d = d + share * state.turn.angle();
                        if let Some(t) = free {
                            vector.second.push((t, index, share));
                        }
                    }
                    vector.first.push((index, d));
                }
            }
            let Some((winding, part)) = twisted else {
                return (point, vector, 0.0);
            };
            vector.value = vector.value + (psi.perpendicular() * state.turn.angle() + state.turn.velocity()) * part;
            if let Some(t) = free {
                for (offset, by) in [psi.perpendicular(), Vec2::X, Vec2::Y].into_iter().enumerate() {
                    vector.first.push((t + offset, by * part));
                }
            }
            (
                point,
                vector,
                (uv.component(winding.axis) - winding.start) / winding.period,
            )
        }
        Side::Rigid { piece, map } => {
            let motion = state.places[*piece];
            let (p, [ju, jv]) = (map.point(*uv), map.jacobian(*uv));
            let along = ju * direction.x + jv * direction.y;
            let ((value, by_angle), (vector, vector_by_angle)) = (motion.apply(p), motion.apply_vector(along));
            let [angle, x, y] = unknowns.of_rigid(*piece);
            // A turn about the pivot: its second derivative by the angle turns back what it turns, a quarter twice.
            let point = Tracked {
                value,
                first: vec![(angle, by_angle), (x, Vec2::X), (y, Vec2::Y)],
                second: vec![(angle, angle, -(value - motion.pivot - motion.shift))],
            };
            let vector = Tracked {
                value: vector,
                first: vec![(angle, vector_by_angle)],
                second: vec![(angle, angle, -vector)],
            };
            (point, vector, 0.0)
        }
    }
}

/// The second derivatives of residuals by pairs of unknowns (i, j), each pair once: those that are not zero.
type Curvatures = Vec<(usize, usize, Residuals)>;

/// The residuals of the tie point `point` for `state` (step 2 of the module doc): √(W ω) (c + λ / W) for the four
/// conditions, the points (x, y) then the derivatives across times the lever (x, y), of side 0 against side 1 moved by
/// exp(σξ) ([`TiePoint`]); with `rows` their derivatives by every unknown that acts, each unknown once, appended there,
/// and with `second` their second derivatives. These come from the angles alone, of R and of the rigid components; the
/// rest acts linearly.
fn tie_residuals(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    point: &TiePoint,
    rows: Option<&mut Vec<(usize, Residuals)>>,
    second: Option<&mut Curvatures>,
) -> Residuals {
    let tie = &problem.ties[point.tie];
    let (pa, va, _) = side_value(problem, state, unknowns, &tie.sides[0].0, &point.sides[0]);
    let (pb, vb, _) = side_value(problem, state, unknowns, &tie.sides[1].0, &point.sides[1]);
    // Within one turn between sides that do not wind, side 1 is not moved.
    let (pb, vb) = match compare_exact(point.sigma, 0.0, "a time of R, none exactly between untwisted sides") {
        Ordering::Equal => (pb, vb),
        Ordering::Less | Ordering::Greater => (
            pb.moved(&state.turn, point.sigma, true, unknowns.turn),
            vb.moved(&state.turn, point.sigma, false, unknowns.turn),
        ),
    };
    let (c_point, c_vector) = (pa.minus(pb), va.minus(vb));
    let factor = sqrt(point.stiffness * point.weight);
    let lever = point.lever;
    let as_row = |dp: Vec2, dv: Vec2| -> Residuals {
        [
            factor * dp.x,
            factor * dp.y,
            factor * lever * dv.x,
            factor * lever * dv.y,
            0.0,
            0.0,
        ]
    };
    let c = as_row(c_point.value, c_vector.value);
    let mut residuals = [0.0; 6];
    for k in 0..4 {
        residuals[k] = c[k] + factor * point.multipliers[k] / point.stiffness;
    }
    if let Some(second) = second {
        second.extend(c_point.second.iter().map(|&(u, v, d)| (u, v, as_row(d, Vec2::ZERO))));
        second.extend(c_vector.second.iter().map(|&(u, v, d)| (u, v, as_row(Vec2::ZERO, d))));
    }
    if let Some(rows) = rows {
        let mut merged: Vec<(usize, Residuals)> = Vec::new();
        let mut add = |unknown: usize, row: Residuals| match merged.iter_mut().find(|(u, _)| *u == unknown) {
            Some((_, sum)) => {
                for (s, r) in sum.iter_mut().zip(row) {
                    *s += r;
                }
            }
            None => merged.push((unknown, row)),
        };
        for &(unknown, d) in &c_point.first {
            add(unknown, as_row(d, Vec2::ZERO));
        }
        for &(unknown, d) in &c_vector.first {
            add(unknown, as_row(Vec2::ZERO, d));
        }
        rows.extend(merged);
    }
    residuals
}

/// What the tie point `point` misses for `state`: the four conditions c, the points and the derivatives times the
/// lever, without the multipliers.
fn tie_misses(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, point: &TiePoint) -> [f64; 4] {
    let residuals = tie_residuals(problem, state, unknowns, point, None, None);
    let factor = sqrt(point.stiffness * point.weight);
    [0, 1, 2, 3].map(|k| residuals[k] / factor - point.multipliers[k] / point.stiffness)
}

/// E of `state` over `samples` and `ties`: the sum of the squares of the residuals.
fn energy(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, samples: &[Sample], ties: &[TiePoint]) -> f64 {
    let squares = |r: Residuals| r.iter().map(|x| x * x).sum::<f64>();
    let strain: f64 = samples
        .iter()
        .map(|s| squares(sample_residuals(problem, state, unknowns, s, None)))
        .sum();
    let held: f64 = ties
        .iter()
        .map(|t| squares(tie_residuals(problem, state, unknowns, t, None, None)))
        .sum();
    strain + held
}

/// `state` solved for least strain under the ties of `problem`, the levels of the spans of its bent patches `levels`
/// (steps 2 and 3 of the module doc).
///
/// # Errors
/// [`StrainError::NotComputed`] where a surface is not regular at a point of the quadrature on its patch, or a solve
/// does not converge; [`StrainError::TiesDoNotHold`] for the ties that do not hold after [`TIE_ROUNDS`].
fn solved(problem: &Problem<'_>, mut state: State, levels: &[Levels]) -> Result<State, StrainError> {
    let mut samples = Vec::new();
    for (p, bent) in problem.bent.iter().enumerate() {
        samples.extend(self::samples(p, bent, &state.splines[p], &levels[p])?);
    }
    let mut ties = tie_points(problem, &state);
    let free = matches!(problem.holonomy, Holonomy::Free(_));
    let unknowns = Unknowns::of(problem, &state, free);
    let n = unknowns.count;
    // The gauge: the first rigid component keeps its motion; without one, the control point nearest the middle of the
    // first bent patch, and its neighbour across the period the patch winds around (along u where it does not wind)
    // across the direction between them. Along a period the control points can lie nearly on each other, as Ψ of a ring
    // of revolution hardly changes along it, and would fix no direction.
    // A pole row of a patch that winds keeps the centre of R: held, and the gauge then the turn about it only.
    let mut poles_held: Vec<usize> = Vec::new();
    for (p, bent) in problem.bent.iter().enumerate() {
        if bent.window.is_none() {
            continue;
        }
        let (nu, nv) = state.splines[p].count();
        for row in &unknowns.poles[p] {
            let at = match (row.axis, row.last) {
                (0, last) => (0, if last { nv - 1 } else { 0 }),
                (_, last) => (if last { nu - 1 } else { 0 }, 0),
            };
            let k = state.splines[p].index(at.0, at.1);
            poles_held.extend([0, 1].map(|c| unknowns.of_point(p, k, c)));
        }
    }
    let gauge: Vec<usize> = if !poles_held.is_empty() && state.places.is_empty() {
        let spline = &state.splines[0];
        let (nu, nv) = spline.count();
        let middle = spline.index(nu / 2, nv / 2);
        let pole = in_map(state.turn, problem.bent[0].mirrored)
            .center()
            .expect("a patch that winds turns");
        let between = spline.points()[middle] - pole;
        let across = match compare_exact(between.x.abs(), between.y.abs(), "the larger coordinate of a vector") {
            Ordering::Less => 0,
            Ordering::Greater | Ordering::Equal => 1,
        };
        let mut gauge = poles_held.clone();
        gauge.push(unknowns.of_point(0, middle, across));
        gauge
    } else if state.places.is_empty() {
        let spline = &state.splines[0];
        let (nu, nv) = spline.count();
        let (di, dj) = match problem.bent[0].window {
            Some(winding) if winding.axis == 0 => (0, 1),
            Some(_) | None => (1, 0),
        };
        let (middle, beside) = (spline.index(nu / 2, nv / 2), spline.index(nu / 2 + di, nv / 2 + dj));
        let between = spline.points()[beside] - spline.points()[middle];
        let across = match compare_exact(between.x.abs(), between.y.abs(), "the larger coordinate of a vector") {
            Ordering::Less => 0,
            Ordering::Greater | Ordering::Equal => 1,
        };
        vec![
            unknowns.of_point(0, middle, 0),
            unknowns.of_point(0, middle, 1),
            unknowns.of_point(0, beside, across),
        ]
    } else {
        let mut gauge = unknowns.of_rigid(0).to_vec();
        gauge.extend(&poles_held);
        gauge
    };
    let held = |unknown: usize| gauge.contains(&unknown);
    // The envelope: each row reaches back to the first unknown any residual couples it with.
    let mut first: Vec<usize> = (0..n).collect();
    let mut rows: Vec<(usize, Residuals)> = Vec::new();
    let couple = |rows: &[(usize, Residuals)], first: &mut Vec<usize>| {
        if let Some(lowest) = rows.iter().map(|(u, _)| *u).min() {
            for (u, _) in rows {
                first[*u] = first[*u].min(lowest);
            }
        }
    };
    for sample in &samples {
        rows.clear();
        sample_residuals(problem, &state, &unknowns, sample, Some(&mut rows));
        couple(&rows, &mut first);
    }
    for point in &ties {
        rows.clear();
        tie_residuals(problem, &state, &unknowns, point, Some(&mut rows), None);
        couple(&rows, &mut first);
    }
    // The ties hold within a tenth of the resolution.
    let tol = LINEAR_RESOLUTION / TENTH;
    for _ in 0..TIE_ROUNDS {
        state = minimized(problem, state, &unknowns, &samples, &ties, &first, &held)?;
        // The ties as they hold now; where one misses by more than that, its multipliers move.
        let mut holding = true;
        for point in &mut ties {
            let misses = tie_misses(problem, &state, &unknowns, point);
            let miss = larger_exact(
                Vec2::new(misses[0], misses[1]).length(),
                Vec2::new(misses[2], misses[3]).length(),
                "two misses, the larger of which counts",
            );
            if compare_with(miss, tol) == Comparison::Greater {
                holding = false;
            }
            for (multiplier, c) in point.multipliers.iter_mut().zip(misses) {
                *multiplier += point.stiffness * c;
            }
        }
        if holding {
            return Ok(state);
        }
    }
    let mut missing: Vec<usize> = ties
        .iter()
        .filter(|point| {
            let misses = tie_misses(problem, &state, &unknowns, point);
            let miss = larger_exact(
                Vec2::new(misses[0], misses[1]).length(),
                Vec2::new(misses[2], misses[3]).length(),
                "two misses, the larger of which counts",
            );
            compare_with(miss, tol) == Comparison::Greater
        })
        .map(|point| point.tie)
        .collect();
    missing.dedup();
    Err(StrainError::TiesDoNotHold(missing))
}

/// `state` at the least of the residuals of `samples` and `ties`, by Newton's method damped as Levenberg and Marquardt
/// damp it, each step with its second-order correction of the ties (step 3 of the module doc), the unknowns `held`
/// kept.
///
/// # Errors
/// [`StrainError::NotComputed`] where the solve does not converge.
///
/// # Cost
/// Per step one assembly and per damping tried one factorization of the envelope, two solves with it where there are
/// ties (one without), the residuals of the ties at the step and E at the corrected step.
fn minimized(
    problem: &Problem<'_>,
    mut state: State,
    unknowns: &Unknowns,
    samples: &[Sample],
    ties: &[TiePoint],
    first: &[usize],
    held: &dyn Fn(usize) -> bool,
) -> Result<State, StrainError> {
    let n = unknowns.count;
    let mut current = energy(problem, &state, unknowns, samples, ties);
    let mut damping = DAMPING_START;
    let mut growth = DAMPING_GROWTH;
    for _ in 0..STRAIN_MAX_STEPS {
        let (normal, gradient, squares, linear) = assembled(problem, &state, unknowns, samples, ties, first, held);
        // Solved in unknowns scaled to a unit diagonal: those beyond the patches weigh many orders less than those on
        // them, and the decomposition judges a pivot against the largest. An unknown nothing depends on, and the gauge,
        // keep their value.
        let scale: Vec<f64> = (0..n)
            .map(|i| {
                match compare_exact(
                    squares[i],
                    0.0,
                    "a sum of squares, zero only where nothing depends on it",
                ) {
                    Ordering::Greater if !held(i) => sqrt(squares[i]),
                    Ordering::Greater | Ordering::Less | Ordering::Equal => 1.0,
                }
            })
            .collect();
        let mut scaled = SymmetricEnvelope::zeros(first.to_vec());
        for i in 0..n {
            for j in normal.first(i)..=i {
                scaled.add(i, j, normal.at(i, j) / (scale[i] * scale[j]));
            }
            if compare_exact(scaled.at(i, i), 0.0, "a scaled diagonal, one or zero") == Ordering::Equal {
                scaled.add(i, i, 1.0);
            }
        }
        let rhs = Vector::from_values((0..n).map(|i| -gradient[i] / scale[i]).collect());
        loop {
            let mut damped = scaled.clone();
            for i in 0..n {
                damped.add(i, i, damping);
            }
            // Where H is not positive, the damping grows by a constant factor until it is, which finds the least
            // damping that makes it positive within that factor.
            let Ok(factor) = damped.cholesky() else {
                damping *= POSITIVE_GROWTH;
                match compare_exact(damping, DAMPING_LIMIT, "a damping against its limit") {
                    Ordering::Greater => return Err(StrainError::NotComputed),
                    Ordering::Less | Ordering::Equal => continue,
                }
            };
            let solution = factor.solve(&rhs);
            let newton = |i: usize| solution.values()[i] / scale[i];
            // The step with its second-order correction of the ties, solved by the same factor.
            let unscaled = |b: &[f64]| -> Vec<f64> {
                let x = factor.solve(&Vector::from_values((0..n).map(|i| b[i] / scale[i]).collect()));
                (0..n).map(|i| x.values()[i] / scale[i]).collect()
            };
            let correction = tie_correction(problem, &state, unknowns, ties, &linear, &newton, &unscaled);
            let full = |i: usize| newton(i) + correction.as_ref().map_or(0.0, |c| c[i]);
            // How far the step moves the maps: at the points of the quadrature on the bent patches, linear in the
            // step, and over the extent of each rigid component.
            let mut moved: f64 = 0.0;
            for sample in samples.iter().filter(|sample| sample.linv.is_some()) {
                let spline = &state.splines[sample.patch];
                let mut shift = Vec2::ZERO;
                for (a, b, at) in acting(spline, &sample.weights) {
                    let d = Vec2::new(
                        full(unknowns.of_point(sample.patch, at, 0)),
                        full(unknowns.of_point(sample.patch, at, 1)),
                    );
                    shift = shift + d * sample.weights.values[a][b][0];
                }
                moved = larger_exact(moved, shift.length(), "moves, the largest of which bounds the step");
            }
            let trial = stepped(&state, unknowns, &full);
            for (r, rigid) in problem.rigid.iter().enumerate() {
                let deviation = state.places[r]
                    .motion()
                    .deviation_over(&trial.places[r].motion(), &rigid.extent);
                moved = larger_exact(moved, deviation, "moves, the largest of which bounds the step");
            }
            // A step of the twist moves a point of the flat by at most its angle times the size of the flat, which lies
            // within it of the origin, and its velocity.
            if let Some(t) = unknowns.turn {
                let twist = full(t).abs() * problem.size + Vec2::new(full(t + 1), full(t + 2)).length();
                moved = larger_exact(moved, twist, "moves, the largest of which bounds the step");
            }
            let trial_energy = energy(problem, &trial, unknowns, samples, ties);
            let lower = compare_exact(
                trial_energy,
                current,
                "energies of one rule, the lower of which is kept",
            ) == Ordering::Less;
            // A step that moves the maps by less than the accuracy ends the solve, taken where it lowers E and left
            // where it does not: at the least, E changes within its rounding.
            if compare_with(moved, LINEAR_RESOLUTION / TENTH) != Comparison::Greater {
                return Ok(if lower { trial } else { state });
            }
            if !lower {
                grow(&mut damping, &mut growth)?;
                continue;
            }
            // The gain ratio ρ: the decrease of E against the one the damped model predicts for the Newton step,
            // 2 (−gᵀδ − ½ δᵀHδ) = δ̂ᵀr̂ + μ |δ̂|² in the scaled unknowns δ̂ with the scaled right side r̂. μ falls, to
            // DAMPING_FALL of itself at most, where the model holds (ρ near 1, or above it where the correction gains
            // more) and grows where it does not (ρ near 0).
            let values = solution.values();
            let predicted: f64 = (0..n)
                .map(|i| rhs.values()[i] * values[i] + damping * values[i] * values[i])
                .sum();
            let ratio = (current - trial_energy) / predicted;
            let bent = 2.0 * ratio - 1.0;
            damping *= larger_exact(
                DAMPING_FALL,
                1.0 - bent * bent * bent,
                "factors of μ, the larger of which counts",
            );
            growth = DAMPING_GROWTH;
            state = trial;
            current = trial_energy;
            break;
        }
    }
    Err(StrainError::NotComputed)
}

/// Newton's equations of E at `state` with the unknowns `unknowns`, the points `samples` and `ties`: H, of the envelope
/// `first`, Jᵀr and the diagonal of JᵀJ, leaving out the unknowns `held`; and the ties linearized there.
fn assembled(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    samples: &[Sample],
    ties: &[TiePoint],
    first: &[usize],
    held: &dyn Fn(usize) -> bool,
) -> (SymmetricEnvelope, Vec<f64>, Vec<f64>, TieLinearization) {
    // Newton's equations H δ = −Jᵀr: H = JᵀJ and, of the strain, Σ rₖ ∇²rₖ, which Gauss–Newton leaves out and
    // which in a soft direction (a narrow band bent in the plane) is as large as JᵀJ, so that Gauss–Newton would
    // only converge linearly there. The strain is quadratic in the control points: its second derivatives are
    // constant. The damping keeps H positive where it is not.
    let n = unknowns.count;
    let mut rows: Vec<(usize, Residuals)> = Vec::with_capacity(64);
    let mut normal = SymmetricEnvelope::zeros(first.to_vec());
    let mut gradient = vec![0.0; n];
    // The diagonal of JᵀJ, which sets the scale of the unknowns.
    let mut squares = vec![0.0; n];
    let mut derivatives = Derivatives::default();
    for sample in samples {
        rows.clear();
        let Some(linv) = sample.linv else {
            let residuals = continuation(problem, state, unknowns, sample, Some(&mut rows));
            accumulate(&mut normal, &mut gradient, &mut squares, residuals, &mut rows, held);
            continue;
        };
        derivatives_at(problem, state, unknowns, sample, true, &mut derivatives);
        let residuals = strain_residuals(linv, sample.scale, &derivatives, Some(&mut rows));
        accumulate(&mut normal, &mut gradient, &mut squares, residuals, &mut rows, held);
        // Σ rₖ ∇²rₖ: each residual is s/2 times an entry of M (√2 s/2 for the mixed one), M linear in C = (A·A, A·B,
        // B·B); the second derivative of C by two unknowns is 2 ∂A·∂A′, ∂A·∂B′ + ∂A′·∂B, 2 ∂B·∂B′, and where R's angle
        // acts bilinearly on the derivative along the period D, also 2 D·∂²D or the other derivative times ∂²D.
        let [a, b] = derivatives.along;
        let s = sample.scale;
        let factors = [
            residuals[0] * s / 2.0,
            residuals[1] * std::f64::consts::SQRT_2 * s / 2.0,
            residuals[2] * s / 2.0,
        ];
        let value = |c: [f64; 3]| {
            let m = metric(linv, c);
            factors[0] * m[0] + factors[1] * m[1] + factors[2] * m[2]
        };
        let mut add = |x: usize, y: usize, v: f64| {
            if !held(x) && !held(y) {
                let (hi, lo) = if x >= y { (x, y) } else { (y, x) };
                normal.add(hi, lo, v);
            }
        };
        // On a patch that does not wind, ∂A and ∂B of an x coordinate lie along x and those of a y coordinate along y:
        // their products vanish, and of the coordinates of the control points, which alternate, only pairs of one
        // parity remain. Where it winds, the term of the twist, ω ⊥Ψ / P, couples them.
        let first = &derivatives.first;
        let coupled = problem.bent[sample.patch].window.is_some();
        for (x, &(ix, dax, dbx)) in first.iter().enumerate() {
            for (y, &(iy, day, dby)) in first[..=x].iter().enumerate() {
                if !coupled && (x + y) % 2 == 1 {
                    continue;
                }
                add(
                    ix,
                    iy,
                    value([2.0 * dax.dot(day), dax.dot(dby) + day.dot(dbx), 2.0 * dbx.dot(dby)]),
                );
            }
        }
        if let Some((angle, axis)) = derivatives.angle {
            for &(index, d) in &derivatives.mixed {
                let c = if axis == 0 {
                    [2.0 * a.dot(d), b.dot(d), 0.0]
                } else {
                    [0.0, a.dot(d), 2.0 * b.dot(d)]
                };
                add(angle, index, value(c));
            }
        }
    }
    let mut second: Curvatures = Vec::new();
    let dot = |a: &Residuals, b: &Residuals| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let mut linear = TieLinearization {
        points: Vec::with_capacity(ties.len()),
        rows: Vec::new(),
    };
    for point in ties {
        rows.clear();
        second.clear();
        let residuals = tie_residuals(problem, state, unknowns, point, Some(&mut rows), Some(&mut second));
        accumulate(&mut normal, &mut gradient, &mut squares, residuals, &mut rows, held);
        linear.rows.extend_from_slice(&rows);
        linear.points.push((residuals, linear.rows.len()));
        // Σ rₖ ∇²rₖ of the tie: under a stiff tie, W c is its force, as large as the strain it holds.
        for (i, j, curvature) in &second {
            if held(*i) || held(*j) {
                continue;
            }
            let (hi, lo) = if i >= j { (*i, *j) } else { (*j, *i) };
            normal.add(hi, lo, dot(&residuals, curvature));
        }
    }
    (normal, gradient, squares, linear)
}

/// The second-order correction of the step `step` from `state` (step 3 of the module doc): the residuals of the ties
/// `ties` after the step, less those at `state` and their linear change, `linear` their linearization there, taken
/// back by `solve`, the damped Newton equations of the step (a right side to its solution); none without ties. Where
/// the ties are linear in the unknowns, they miss nothing beyond the rounding, and the correction vanishes.
///
/// # Cost
/// The residuals of the ties at the step, their rows times the step, and one solve.
fn tie_correction(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    ties: &[TiePoint],
    linear: &TieLinearization,
    step: &dyn Fn(usize) -> f64,
    solve: &dyn Fn(&[f64]) -> Vec<f64>,
) -> Option<Vec<f64>> {
    if ties.is_empty() {
        return None;
    }
    let after = stepped(state, unknowns, step);
    let mut rhs = vec![0.0; unknowns.count];
    let mut start = 0;
    for (point, &(before, end)) in ties.iter().zip(&linear.points) {
        let rows = &linear.rows[start..end];
        start = end;
        let reached = tie_residuals(problem, &after, unknowns, point, None, None);
        let mut miss = [0.0; 6];
        for (k, m) in miss.iter_mut().enumerate() {
            let change: f64 = rows.iter().map(|(u, d)| d[k] * step(*u)).sum();
            *m = reached[k] - before[k] - change;
        }
        // The force of the miss, −Jᵀ m, on the unknowns that act.
        for (u, d) in rows {
            rhs[*u] -= d.iter().zip(&miss).map(|(a, b)| a * b).sum::<f64>();
        }
    }
    Some(solve(&rhs))
}

/// μ grown by `growth` after a step that does not lower E, and `growth` doubled for the next one.
///
/// # Errors
/// [`StrainError::NotComputed`] when μ exceeds [`DAMPING_LIMIT`]: no step lowers E.
fn grow(damping: &mut f64, growth: &mut f64) -> Result<(), StrainError> {
    *damping *= *growth;
    *growth *= 2.0;
    match compare_exact(*damping, DAMPING_LIMIT, "a damping against its limit") {
        Ordering::Greater => Err(StrainError::NotComputed),
        Ordering::Less | Ordering::Equal => Ok(()),
    }
}

/// Adds the residuals `residuals` with their derivatives `rows` by the unknowns that act to JᵀJ in `normal`, to Jᵀr
/// in `gradient` and to the diagonal of JᵀJ in `squares`, leaving out the unknowns `held`.
fn accumulate(
    normal: &mut SymmetricEnvelope,
    gradient: &mut [f64],
    squares: &mut [f64],
    residuals: Residuals,
    rows: &mut Vec<(usize, Residuals)>,
    held: &dyn Fn(usize) -> bool,
) {
    let dot = |a: &Residuals, b: &Residuals| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    rows.retain(|&(unknown, _)| !held(unknown));
    for (x, &(ix, dx)) in rows.iter().enumerate() {
        gradient[ix] += dot(&dx, &residuals);
        squares[ix] += dot(&dx, &dx);
        for &(iy, dy) in &rows[..=x] {
            // Every unknown occurs once among the rows: each pair, and the diagonal, once.
            let (hi, lo) = if ix >= iy { (ix, iy) } else { (iy, ix) };
            normal.add(hi, lo, dot(&dx, &dy));
        }
    }
}

/// `state` moved by the step `step` of the unknowns `unknowns`: the control points, the angles and shifts of the rigid
/// components and of R.
fn stepped(state: &State, unknowns: &Unknowns, step: &dyn Fn(usize) -> f64) -> State {
    let splines = state
        .splines
        .iter()
        .enumerate()
        .map(|(p, spline)| {
            spline.with_points(
                spline
                    .points()
                    .iter()
                    .enumerate()
                    .map(|(k, &point)| {
                        point + Vec2::new(step(unknowns.of_point(p, k, 0)), step(unknowns.of_point(p, k, 1)))
                    })
                    .collect(),
            )
        })
        .collect();
    let places = state
        .places
        .iter()
        .enumerate()
        .map(|(r, m)| {
            let [angle, x, y] = unknowns.of_rigid(r);
            m.stepped(step(angle), step(x), step(y))
        })
        .collect();
    let turn = match unknowns.turn {
        Some(t) => state.turn.moved(step(t), Vec2::new(step(t + 1), step(t + 2))),
        None => state.turn,
    };
    State { splines, places, turn }
}

/// The largest change of lengths and angles over `samples` on the patch, from the principal stretches of its map there
/// ([`LargestChange::of_stretches`]): M = L⁻¹ JᵀJ L⁻ᵀ against the identity.
fn largest_change(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, samples: &[Sample]) -> LargestChange {
    let mut derivatives = Derivatives::default();
    samples
        .iter()
        .filter_map(|sample| sample.linv.map(|linv| (sample, linv)))
        .map(|(sample, linv)| {
            derivatives_at(problem, state, unknowns, sample, false, &mut derivatives);
            let [xx, xy, yy] = metric(linv, products(derivatives.along));
            LargestChange::of_stretches(SymmetricForm2 { xx, xy, yy }.stretches(&SymmetricForm2::IDENTITY))
        })
        .fold(LargestChange::NONE, LargestChange::with)
}

/// The Bézier control points of the cell (i, j) of `map`, 4 by 4, row by row in u: from the Hermite data of its
/// corners, a point and its neighbours along u and v at a third of the scaled derivatives, and the twist.
fn bezier_net(map: &GridMap, i: usize, j: usize) -> [Vec2; 16] {
    let hu = map.us()[i + 1] - map.us()[i];
    let hv = map.vs()[j + 1] - map.vs()[j];
    let mut net = [Vec2::ZERO; 16];
    for a in 0..2 {
        for b in 0..2 {
            let node = map.nodes()[map.index(i + a, j + b)];
            let (su, sv) = (if a == 0 { 1.0 } else { -1.0 }, if b == 0 { 1.0 } else { -1.0 });
            let (du, dv, duv) = (node.du * (hu / 3.0), node.dv * (hv / 3.0), node.duv * (hu * hv / 9.0));
            let (ia, jb) = (3 * a, 3 * b);
            let (inner_u, inner_v) = ((ia as f64 + su) as usize, (jb as f64 + sv) as usize);
            net[4 * ia + jb] = node.point;
            net[4 * inner_u + jb] = node.point + du * su;
            net[4 * ia + inner_v] = node.point + dv * sv;
            net[4 * inner_u + inner_v] = node.point + du * su + dv * sv + duv * (su * sv);
        }
    }
    net
}

/// The Bernstein coefficients of det J of `map` over the cell (i, j), 6 by 6, row by row in u, in the parameters of
/// the cell (times hu · hv, which does not change the sign).
fn det_coefficients(map: &GridMap, i: usize, j: usize) -> [f64; 36] {
    let net = bezier_net(map, i, j);
    // The nets of the derivatives by the cell's coordinates: by s 3 rows of 4, by t 4 rows of 3.
    let mut by_s = [[0.0; 12]; 2];
    let mut by_t = [[0.0; 12]; 2];
    for r in 0..3 {
        for c in 0..4 {
            let d = (net[4 * (r + 1) + c] - net[4 * r + c]) * 3.0;
            by_s[0][4 * r + c] = d.x;
            by_s[1][4 * r + c] = d.y;
        }
    }
    for r in 0..4 {
        for c in 0..3 {
            let d = (net[4 * r + c + 1] - net[4 * r + c]) * 3.0;
            by_t[0][3 * r + c] = d.x;
            by_t[1][3 * r + c] = d.y;
        }
    }
    let (mut xy, mut yx) = ([0.0; 36], [0.0; 36]);
    bernstein_product_over(&by_s[0], 4, &by_t[1], 3, &mut xy);
    bernstein_product_over(&by_s[1], 4, &by_t[0], 3, &mut yx);
    let mut det = [0.0; 36];
    for (k, d) in det.iter_mut().enumerate() {
        *d = xy[k] - yx[k];
    }
    det
}

/// True if `map` folds the patch: on a cell that meets it, det J is not positive at a point of the patch, or its
/// Bernstein coefficients do not prove it positive after [`FOLD_HALVINGS`] halvings (step 4 of the module doc). On a
/// side of a cell on a pole row of `poles` the map is one point, so det J vanishes there by the coordinates: its linear
/// factor is divided out ([`without_pole`]), and the quotient proved positive keeps the orientation up to the pole.
pub(super) fn folds(map: &GridMap, region: &PatchRegion, poles: &[PoleRow]) -> bool {
    let (us, vs) = (map.us(), map.vs());
    let (last_u, last_v) = (us.len() - 2, vs.len() - 2);
    for i in 0..us.len() - 1 {
        for j in 0..vs.len() - 1 {
            let cell = (Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            if !meets(cell, region) {
                continue;
            }
            let mut c = det_coefficients(map, i, j);
            for row in poles {
                let (index, last_cell) = if row.axis == 0 { (j, last_v) } else { (i, last_u) };
                if index == if row.last { last_cell } else { 0 } {
                    c = without_pole(c, row.axis == 0, row.last);
                }
            }
            if !positive(c, cell, region, FOLD_HALVINGS) {
                return true;
            }
        }
    }
    false
}

/// The Bernstein coefficients of det J over a cell with a side on a pole line (6 by 6, row by row in u) divided by the
/// linear factor that vanishes there, raised back to degree 5: along v where `along_v`, else along u; the factor 1 − t
/// at the upper side (`upper`), t at the lower. With B = (1 − t) Q, Q has the coefficients q_k = 5 b_k / (5 − k) for
/// k < 5; with B = t Q, q_(k−1) = 5 b_k / k for k > 0; the coefficient of B on the side, which vanishes but for
/// rounding, is dropped. Raised: e_k = k/5 q_(k−1) + (5 − k)/5 q_k.
fn without_pole(c: [f64; 36], along_v: bool, upper: bool) -> [f64; 36] {
    let degree = 5.0;
    let divided = |b: [f64; 6]| -> [f64; 6] {
        let q: [f64; 5] = std::array::from_fn(|k| {
            if upper {
                b[k] * degree / (degree - k as f64)
            } else {
                b[k + 1] * degree / (k + 1) as f64
            }
        });
        std::array::from_fn(|k| {
            let before = if k == 0 { 0.0 } else { q[k - 1] * k as f64 / degree };
            let here = if k == 5 {
                0.0
            } else {
                q[k] * (degree - k as f64) / degree
            };
            before + here
        })
    };
    let mut out = c;
    for line in 0..6 {
        let at = |k: usize| if along_v { 6 * line + k } else { 6 * k + line };
        let b: [f64; 6] = std::array::from_fn(|k| c[at(k)]);
        for (k, value) in divided(b).into_iter().enumerate() {
            out[at(k)] = value;
        }
    }
    out
}

/// True if the part `part` (its corners in the parameters) meets the patch `region`: the boundary crosses it, or it
/// lies wholly on the patch.
fn meets(part: (Vec2, Vec2), region: &PatchRegion) -> bool {
    let part = Box2::new(part.0, part.1);
    region.crosses(&part) || region.holds(part.center())
}

/// True if the polynomial with the Bernstein coefficients `c` (6 by 6, row by row in u) over `part` is positive where
/// the part meets the patch: all coefficients positive, or after halving in both directions each quarter that meets
/// the patch is; false where a corner of a part on the patch is not positive, or `halvings` run out.
fn positive(c: [f64; 36], part: (Vec2, Vec2), region: &PatchRegion, halvings: u32) -> bool {
    let sign = |value: f64| compare_exact(value, 0.0, "a coefficient of det J, whose sign proves orientation");
    if c.iter().all(|&value| sign(value) == Ordering::Greater) {
        return true;
    }
    let (lo, hi) = part;
    // A corner coefficient is the value there.
    for (k, corner) in [
        (0, lo),
        (5, Vec2::new(lo.x, hi.y)),
        (30, Vec2::new(hi.x, lo.y)),
        (35, hi),
    ] {
        if sign(c[k]) != Ordering::Greater && region.holds(corner) {
            return false;
        }
    }
    if halvings == 0 {
        return false;
    }
    let middle = (lo + hi) * 0.5;
    let quarters = [
        (lo, middle, false, false),
        (Vec2::new(middle.x, lo.y), Vec2::new(hi.x, middle.y), true, false),
        (Vec2::new(lo.x, middle.y), Vec2::new(middle.x, hi.y), false, true),
        (middle, hi, true, true),
    ];
    quarters.into_iter().all(|(qlo, qhi, upper_u, upper_v)| {
        if !meets((qlo, qhi), region) {
            return true;
        }
        positive(half(c, upper_u, upper_v), (qlo, qhi), region, halvings - 1)
    })
}

/// The Bernstein coefficients of the quarter of `c` (6 by 6, row by row in u) on the upper half in u where `upper_u`
/// and in v where `upper_v`.
fn half(c: [f64; 36], upper_u: bool, upper_v: bool) -> [f64; 36] {
    let mut out = c;
    // Along v: each row.
    for row in out.as_chunks_mut::<6>().0 {
        if upper_v {
            bernstein_split_right(row, 0.5);
        } else {
            bernstein_split_left(row, 0.5);
        }
    }
    // Along u: each column.
    for col in 0..6 {
        let mut column: [f64; 6] = std::array::from_fn(|r| out[6 * r + col]);
        if upper_u {
            bernstein_split_right(&mut column, 0.5);
        } else {
            bernstein_split_left(&mut column, 0.5);
        }
        for (r, value) in column.into_iter().enumerate() {
            out[6 * r + col] = value;
        }
    }
    out
}
