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
//!    not pass through ([`RegionNear::crosses`]) takes the Gauss–Legendre rule of [`STRAIN_RULE_POINTS`] points per
//!    direction, on the patch or beyond it as the patch covers it ([`RegionNear::covers`]); one it passes through is
//!    halved, and its parts the boundary does not pass through take the rule of [`PART_RULE_POINTS`], down to the
//!    lattice of the quadrature: each span of the first grid halved until it is no wider than the extent of the patch
//!    in its direction over [`STRAIN_QUADRATURE_CELLS`] ([`Levels`]). Such a smallest part counts by the piece of the
//!    patch in it, at its centroid with its area ([`RegionNear::clipped`]), and by the rest beyond. Each span, and each part
//!    of it the boundary passes through, is told by the region near it ([`PatchRegion::near`]), the boundary near its
//!    column narrowed to it, so that the boundary far from a part costs it nothing. These parts lie on one lattice at
//!    every grid, so every grid minimizes the same E, until the spans come near the lattice: a span is cut into at
//!    least [`SPAN_HALVINGS`] halvings, so that it keeps as many points as a whole span has, and the lattice follows
//!    the spans from there. The lattice is a share of the patch, not of its first grid, whose spans follow the knots of
//!    its surface.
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
//!    μ. H is assembled span by span: the points of the quadrature in a knot span depend on the same unknowns, and their
//!    parts add into one dense block over them, which is added to the equations once ([`element_equations`]). The
//!    points of the quadrature, the blocks, the gradient and E are computed in items of whole spans in parallel, and
//!    their results join in the order of the items ([`map_slots`]), so that the solve is the same on any number of
//!    threads. Where H + μ I is not positive, μ grows by [`POSITIVE_GROWTH`]; a step is kept where E falls, and μ follows its
//!    gain ratio ρ, the fall of E against the one its model predicts (Nielsen's update, falling by at most
//!    [`DAMPING_FALL`]). After a step that lowers E follows a chord step, the gradient through the factor of the step
//!    before, which near the least is the Newton step to first order and costs a fraction of it: without ties it is
//!    taken where it lowers E, and where it shows that the maps lie within a tenth of their accuracy (below) of the
//!    least, the solve ends there without assembling H anew ([`Factored::is_near`]). The step holds the ties to first
//!    order. Where a tie is not linear in the unknowns, through an angle (of R, which a tie across a turn compares by
//!    exp(σξ), or of a rigid component), it misses by its terms of higher order, which a stiff tie weighs far above the
//!    strain: along a soft direction, such as the opening of a ring whose R is solved, they would hold every step to a
//!    small turn. So each step takes its second-order correction: what the ties miss after it beyond their linear
//!    prediction, taken back through the same factored equations; E is compared at the corrected state, and ρ may
//!    exceed 1 where the correction lowers E beyond the model. E does not change under rigid motions of the plane: the
//!    first rigid piece keeps its motion, or without one the first bent patch is held at two of its control points
//!    ([`gauge`]), as far from each other as the patch allows, so that a turn of the whole flat is no soft direction,
//!    which the damping would let through only little by little; a rigid motion turns about the middle of its extent.
//!    The solve ends at the latest where a step, corrected, moves the maps by less than a tenth of
//!    [`LINEAR_RESOLUTION`], taken where it lowers E and left where it does not, since at the least E changes within
//!    its rounding.
//! 4. **Refinement.** Each bent patch starts as the bicubic spline through the points of its start
//!    ([`SplineMap::through`]): placed, with every pole line of its grid one point, and where it winds turned back by
//!    the twist of the start once around, which makes Ψ periodic. The initial spline uses the lines of the start
//!    that leave room for the first refinement ([`Levels::initial_lines`]). The solve then leaves every
//!    other line of a direction left out, in u and in v in turns, while the direction has more than
//!    [`DEVELOPMENT_START_CELLS`] cells and the spline without them holds the start: at the middle of every cell of the
//!    start on the patch, the strain between its map and that of the initial spline, the length of the
//!    difference of their derivatives in an orthonormal frame of the tangent plane, is at most [`START_STRAIN`] (beyond
//!    the patch the surface does not shape the flat). So the first grid is as
//!    coarse as the start allows, and the solve finds the least on few unknowns before it refines it; and a start that
//!    turns in the flat, as that of a strip that curls, keeps the lines its turn needs: a spline on fewer would cut the
//!    turn short and start the solve compressed, far from the least. The spans are halved, which keeps the map, and
//!    solved again: first every span, then at every node on the patch where the map (R^s ∘ Ψ where it winds, as solved)
//!    changed by more than their **accuracy**, [`STRAIN_ACCURACY_SHARE`] of the size of the flat and at least
//!    [`LINEAR_RESOLUTION`], after the motion of the plane that brings the new flat best onto the old (E does not see
//!    it, and the gauge fixes it by control points, which change with the grid; the rigid components count by the
//!    corners of their extents), the two spans about it in the direction the map resolves worse
//!    there ([`SplineMap::refined_lines`]): where its third derivative jumps more across the knot line, times the cube
//!    of the span, the bound of what a cubic leaves of the fourth derivative; along a period the spans about the end of
//!    the window are its last and its first. This goes on until the maps change by less at every node on their patches;
//!    a span is halved no finer than the extent of its patch over [`STRAIN_FINEST_CELLS`] ([`Levels`]). The flat takes
//!    a map that winds on the knot lines of Ψ with its spans along the period halved until its Hermite cells follow the
//!    turn within a tenth of the accuracy ([`flat_maps`]).
//! 5. **Folds.** On every cell of a bent patch that meets it, det J is a polynomial of degree 5 in u and in v. Its
//!    Bernstein coefficients prove it positive; where they do not, the cell is halved, down to [`FOLD_HALVINGS`] times,
//!    and a part whose corner has det J ≤ 0 on the patch folds the flat there. The map of every grid is proven so
//!    before it is refined, and the solve ends at the first that folds: where a patch is curved so strongly that
//!    turning over strains it less than lying flat, the least strain has a crease, along which no grid resolves it,
//!    so the refinement would not end.
//! 6. **The largest strain**: the largest |λ − 1| over the points of the quadrature on the bent patches, λ the
//!    principal stretches (the square roots of the eigenvalues of L⁻¹ JᵀJ L⁻ᵀ).

use std::cmp::Ordering;
use std::rc::Rc;

use pm_geometry::{
    DEVELOPMENT_START_CELLS, GridMap, GridNode, PCurve, PCurveEval, SPLINE_MAP_SUPPORT, SplineMap, SplineWeights,
    Surface, SurfaceEval, SymmetricForm2,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Cholesky, Comparison, LINEAR_RESOLUTION, Motion2, SymmetricEnvelope, TENTH, Twist2, Vec2,
    Vector, bernstein_product_over, bernstein_split_left, bernstein_split_right, classify, compare_exact,
    gauss_legendre, larger_exact, larger_tolerance, parameter_resolution_at, same_parameter, sqrt,
};

use pm_trace::{Counter, Module, Trace, map_slots};

use super::region::{PatchRegion, RegionNear};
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

/// The finest spans of a map of least strain, per direction the extent of its patch over this many (module doc): the
/// refinement halves a span no further than to that width or the first below it. About a thousandth of the patch: a
/// map that still changes by more than the accuracy at spans that fine does not converge by refinement. A power of
/// two, so that a first grid of equal cells in a power of two reaches it exactly. Depends on nothing else.
pub const STRAIN_FINEST_CELLS: u32 = 1024;

/// The parts down to which the quadrature follows the boundary of a patch, per direction the extent of the patch over
/// this many (module doc), one lattice at every grid. The rule of a part the boundary passes through takes its area
/// and centroid exactly, so its error is of the second order in its width: about (1/128)², 6·10⁻⁵ of the patch, well
/// below [`STRAIN_ACCURACY_SHARE`], the accuracy it integrates for. A power of two that divides
/// [`STRAIN_FINEST_CELLS`]. Depends on [`STRAIN_ACCURACY_SHARE`].
pub const STRAIN_QUADRATURE_CELLS: u32 = 128;

/// The halvings from the lattice of the quadrature to that of the finest spans.
const QUADRATURE_COARSER: u32 = (STRAIN_FINEST_CELLS / STRAIN_QUADRATURE_CELLS).ilog2();

/// The halvings of a span crossed by the boundary at least, also where its spans have reached the lattice of
/// [`STRAIN_QUADRATURE_CELLS`]: into 4 by 4 parts, whose rules give the piece of the patch in the span as many points as a
/// whole span has, so that they determine its control points. Depends on nothing else.
pub const SPAN_HALVINGS: u32 = 2;

/// The steps of Newton per solve at most, which end a solve that does not converge. From a start one refinement away, a
/// few steps converge; from the first grid about ten; pieces tied into a ring whose R is solved, whose least lies
/// along a narrow curved valley, take some sixty, by which path depends on small things. Three times as many, so that a
/// solve on its way is not cut off. Depends on [`TIE_STIFFNESS`], which makes the valley narrow.
pub const STRAIN_MAX_STEPS: usize = 200;

/// The strain a first grid of a bent patch may add to its start (step 4 of the module doc): the most by which the
/// derivatives of the map of the spline through the start on the first grid differ from those of the initial spline,
/// taken in an orthonormal frame of the tangent plane. A hundredth: far below the compression at which E
/// stops being convex (its second variation along a shear at the stretch λ in every direction is 2λ² − 1, negative
/// below 1 / √2), which a grid that cuts short the turns of its start reaches, and small against the strain a solve
/// takes away. The value matters little: the derivative of a cubic spline through a smooth map is of the third order,
/// so the strain falls to an eighth where the cells are halved, and a tenth of this value asks for at most one halving
/// more. Depends on nothing else.
pub const START_STRAIN: f64 = 0.01;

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

/// The accuracy of a map of least strain, as a share of the size of the flat: a thousandth, about a pixel of a view that
/// shows the whole flat. The accuracy decides only the shape of the flat: lengths are measured on the patches and
/// images of curves lie on their surfaces whatever the map. Depends on the width of a view in pixels.
pub const STRAIN_ACCURACY_SHARE: f64 = 1e-3;

impl Problem<'_> {
    /// The accuracy of the maps of least strain: [`STRAIN_ACCURACY_SHARE`] of the size of the flat, at least the linear
    /// resolution.
    fn accuracy(&self) -> f64 {
        larger_exact(
            self.size * STRAIN_ACCURACY_SHARE,
            LINEAR_RESOLUTION,
            "an accuracy, at least the linear resolution",
        )
    }

    /// How near to the least a solve has to bring the maps: a tenth of their accuracy, so that the change of the maps
    /// from one grid to the next, which the accuracy judges, is that of the grids and not of what the solves left.
    fn solve_accuracy(&self) -> f64 {
        self.accuracy() / TENTH
    }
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

/// The halvings still allowed to every column (in u) and row (in v) of knot spans of a bent patch: down to the finest
/// spans, as limited by [`Levels::finest`].
///
/// Invariant: a column's halvings are those of the span of the first grid it lies in ([`Levels::first`]) less the
/// halvings since; established by [`Levels::first`] and kept by [`Levels::refined`].
#[derive(Clone, Debug)]
struct Levels {
    columns: Vec<u32>,
    rows: Vec<u32>,
}

impl Levels {
    /// Width at which a span has no halving left along this axis.
    fn finest(lines: &[f64]) -> f64 {
        let first = lines[0];
        let last = lines[lines.len() - 1];
        // Spans can reach half this width on the last halving. Leave two parameter resolutions
        // there so that even a rounded midpoint gives distinct knots anywhere along this axis.
        let resolution = larger_tolerance(parameter_resolution_at(first), parameter_resolution_at(last));
        larger_tolerance(
            (last - first) / f64::from(STRAIN_FINEST_CELLS),
            2.0 * (2.0 * resolution),
        )
    }

    /// The halving budget stops at the first width at most as fine as the chosen grid.
    fn can_halve(width: f64, finest: f64) -> bool {
        compare_exact(
            width,
            finest,
            "width in the parameter lattice against its inclusive stopping width",
        ) == Ordering::Greater
    }

    /// The lines of the integrated development that can carry the initial spline. A short span
    /// between a Surface break and a patch boundary can be narrower than a single knot interval.
    /// Keep both endpoints and leave out interior lines that would exhaust the first refinement.
    /// The integration itself still covers every Surface span.
    fn initial_lines(lines: &[f64], periodic: bool) -> Result<Vec<f64>, StrainError> {
        let first = lines[0];
        let last = lines[lines.len() - 1];
        let finest = Self::finest(lines);
        let mut kept = Vec::with_capacity(lines.len());
        kept.push(first);
        let mut previous = first;
        for &line in &lines[1..lines.len() - 1] {
            if Self::can_halve(line - previous, finest) && Self::can_halve(last - line, finest) {
                kept.push(line);
                previous = line;
            }
        }
        kept.push(last);
        if !Self::can_halve(last - first, finest) || (periodic && kept.len() <= SPLINE_MAP_SUPPORT) {
            return Err(StrainError::NotComputed);
        }
        Ok(kept)
    }

    /// The halvings allowed to the spans between the lines `lines` of one direction of a first grid: per span the
    /// fewest that bring it to no more than [`Levels::finest`].
    ///
    /// # Preconditions
    /// At least two lines, ascending.
    fn first(lines: &[f64]) -> Vec<u32> {
        let finest = Self::finest(lines);
        lines
            .windows(2)
            .map(|pair| {
                let (mut width, mut halvings) = (pair[1] - pair[0], 0);
                while Self::can_halve(width, finest) {
                    width /= 2.0;
                    halvings += 1;
                }
                halvings
            })
            .collect()
    }

    /// The halvings allowed after the columns `columns` and the rows `rows` are halved ([`SplineMap::refined_lines`]):
    /// each halved one becomes two with one halving fewer. None where a halved one had none left: its spans are as fine
    /// as a map of least strain gets.
    fn refined(&self, columns: &[bool], rows: &[bool]) -> Option<Levels> {
        let split = |left: &[u32], flags: &[bool]| -> Option<Vec<u32>> {
            let mut found = Vec::with_capacity(left.len());
            for (&halvings, &halved) in left.iter().zip(flags) {
                if halved {
                    let fewer = halvings.checked_sub(1)?;
                    found.extend([fewer; 2]);
                } else {
                    found.push(halvings);
                }
            }
            Some(found)
        };
        Some(Levels {
            columns: split(&self.columns, columns)?,
            rows: split(&self.rows, rows)?,
        })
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
    pole_rows_on(bent.surface, &spline.us(), &spline.vs())
}

/// The pole rows of a grid on the lines `us` and `vs` over `surface`: its first and last line across the lines along
/// an axis where they lie on a pole of the surface.
fn pole_rows_on(surface: &Surface, us: &[f64], vs: &[f64]) -> Vec<PoleRow> {
    let mut rows = Vec::new();
    for pole in surface.poles() {
        let axis = pole.axis.index();
        let across = if axis == 0 { vs } else { us };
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

/// The points of the quadrature that one item of a parallel phase of the solve takes at least, in whole elements: about
/// a millisecond of work at about a microsecond per point and step, far above the cost of starting a thread for it,
/// and few enough that the points of a grid make dozens of items that share the work evenly. Depends on the cost of a
/// point and that of a thread.
pub const STRAIN_ITEM_POINTS: usize = 1024;

/// The points of the quadrature of the bent patches with their elements, the spans they lie in, and the items of the
/// parallel phases: runs of whole elements.
///
/// Invariant: `elements` cover `samples` in their order, each sample once ([`elements`]); `items` cover `elements` in
/// their order, each with at least [`STRAIN_ITEM_POINTS`] points but the last. Established by [`Quadrature::new`].
struct Quadrature {
    samples: Vec<Sample>,
    elements: Vec<Element>,
    items: Vec<std::ops::Range<usize>>,
}

impl Quadrature {
    /// The quadrature of the points `samples` (made by [`samples`]) with the unknowns `unknowns` of `state`.
    ///
    /// # Cost
    /// That of [`elements`].
    fn new(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, samples: Vec<Sample>) -> Quadrature {
        let elements = elements(problem, state, unknowns, &samples);
        let mut items = Vec::new();
        let mut start = 0;
        for (e, element) in elements.iter().enumerate() {
            if element.samples.end - elements[start].samples.start >= STRAIN_ITEM_POINTS {
                items.push(start..e + 1);
                start = e + 1;
            }
        }
        if start < elements.len() {
            items.push(start..elements.len());
        }
        Quadrature {
            samples,
            elements,
            items,
        }
    }

    /// `f` of every item, in parallel ([`map_slots`]), in the order of the items: of its elements and their points.
    fn map<R: Send>(&self, f: impl Fn(&[Element]) -> R + Sync) -> Vec<R> {
        map_slots(Module::GeometricAlgorithms, &self.items, |range| {
            f(&self.elements[range.clone()])
        })
    }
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
/// refinement does not converge within [`STRAIN_MAX_STEPS`], [`STRAIN_MAX_POINTS`] and [`STRAIN_FINEST_CELLS`];
/// [`StrainError::TiesDoNotHold`] for ties that do not hold after [`TIE_ROUNDS`]; [`StrainError::Folds`] where the
/// map of a grid folds its patch.
///
/// # Preconditions
/// At least one bent patch; each start covers its patch and keeps the orientation of its parameter plane, without a
/// period; the ties join pieces of the problem, at the same parameters on both sides.
///
/// # Cost
/// Per grid and step the normal equations, O(unknowns · envelope) to factor them; per grid an evaluation of the first
/// derivatives of the surfaces per point of the quadrature on the patches, and a test of the boundary per part of a
/// span it crosses; per round of the ties a solve; per grid and cell on a patch a proof of det J.
pub(super) fn solve(problem: &Problem<'_>) -> Result<Solution, StrainError> {
    let (state, mut levels) = started(problem)?;
    let (mut state, _) = solved(problem, state, &levels)?;
    unfolded(problem, &state)?;
    // The first refinement halves every span; each further one the columns and rows where a map still changed.
    let mut marked: Vec<(Vec<bool>, Vec<bool>)> = levels
        .iter()
        .map(|l| (vec![true; l.columns.len()], vec![true; l.rows.len()]))
        .collect();
    // The points of the last grid, over which the largest change is taken, and its maps.
    let (quadrature, maps) = loop {
        let mut finer = state.clone();
        for (p, spline) in finer.splines.iter_mut().enumerate() {
            levels[p] = levels[p]
                .refined(&marked[p].0, &marked[p].1)
                .ok_or(StrainError::NotComputed)?;
            *spline = spline.refined_lines(&marked[p].0, &marked[p].1);
        }
        let points: usize = finer.splines.iter().map(|s| s.points().len()).sum();
        if points > STRAIN_MAX_POINTS {
            return Err(StrainError::NotComputed);
        }
        let (finer, finer_quadrature) = solved(problem, finer, &levels)?;
        let maps = unfolded(problem, &finer)?;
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
            if compare_with(moved, problem.accuracy()) == Comparison::Greater {
                converged = false;
                mark(&finer.splines[p], a, b, &mut marked[p]);
            }
        }
        state = finer;
        if converged {
            break (finer_quadrature, maps);
        }
    };
    Ok(Solution {
        maps,
        places: state.places.iter().map(Pivoted::motion).collect(),
        turn: state.turn.exp(1.0),
        largest: largest_change(problem, &state, &quadrature),
    })
}

/// The maps of the bent patches of `state` in the flat ([`flat_maps`]), proven against folds (step 5 of the module
/// doc).
///
/// # Errors
/// [`StrainError::Folds`] naming the first bent patch whose map folds it.
///
/// # Cost
/// The maps, and per cell of them on a patch a proof of det J.
fn unfolded(problem: &Problem<'_>, state: &State) -> Result<Vec<GridMap>, StrainError> {
    let maps = flat_maps(problem, state);
    let unknowns = Unknowns::of(problem, state, false);
    match (0..problem.bent.len()).find(|&p| folds(&maps[p], problem.bent[p].region, &unknowns.poles[p])) {
        Some(p) => Err(StrainError::Folds(p)),
        None => Ok(maps),
    }
}

/// The start of the solve of `problem` (step 4 of the module doc): per bent patch the spline through its start
/// ([`start_spline`]) on its first grid, the refinable lines of its start of which every other one of a direction
/// is left out, in u and in v in turns, while the direction has more than [`DEVELOPMENT_START_CELLS`] cells and the
/// spline without them holds the start ([`holds_start`]); the rigid components at their places and R at its start;
/// and per bent patch the halvings its first grid allows ([`Levels::first`]).
///
/// # Preconditions
/// Those of [`solve`].
///
/// # Errors
/// [`StrainError::NotComputed`] if a patch cannot support a refinable spline.
///
/// # Cost
/// Per bent patch and grid tried, at most the halvings of the cells of its start in u and in v together, a spline
/// through the start on it and its derivatives at the middle of every cell of the start; once an evaluation of the
/// surface there.
fn started(problem: &Problem<'_>) -> Result<(State, Vec<Levels>), StrainError> {
    assert!(!problem.bent.is_empty(), "a problem of least strain has a bent patch");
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
    let mut levels = Vec::with_capacity(problem.bent.len());
    let mut splines = Vec::with_capacity(problem.bent.len());
    for bent in &problem.bent {
        assert!(bent.start.period().is_none(), "a start of least strain has no period");
        if let Some(winding) = bent.window {
            let along = if winding.axis == 0 {
                bent.start.us()
            } else {
                bent.start.vs()
            };
            assert!(
                same_parameter(along[0], winding.start)
                    && same_parameter(along[along.len() - 1], winding.start + winding.period),
                "the start of a patch that winds covers its window once"
            );
        }
        let poles = pole_lines(bent, turn);
        let periodic = bent.window.map(|w| w.axis);
        let mut lines = [
            Levels::initial_lines(bent.start.us(), periodic == Some(0))?,
            Levels::initial_lines(bent.start.vs(), periodic == Some(1))?,
        ];
        let mut spline = start_spline(bent, &poles, &lines);
        let held = held_of(bent, turn, &spline);
        loop {
            let mut coarser = false;
            for axis in 0..2 {
                if lines[axis].len() - 1 <= DEVELOPMENT_START_CELLS {
                    continue;
                }
                let mut fewer = lines.clone();
                fewer[axis] = every_other(&lines[axis]);
                let candidate = start_spline(bent, &poles, &fewer);
                if holds_start(bent, turn, &held, &candidate) {
                    (lines, spline, coarser) = (fewer, candidate, true);
                }
            }
            if !coarser {
                break;
            }
        }
        splines.push(spline);
        levels.push(Levels {
            columns: Levels::first(&lines[0]),
            rows: Levels::first(&lines[1]),
        });
    }
    let state = State {
        splines,
        places: problem
            .rigid
            .iter()
            .map(|r| Pivoted::of(r.place, r.place.apply(r.extent.center())))
            .collect(),
        turn,
    };
    Ok((state, levels))
}

/// A line of the grid of the start of a bent patch on a pole of its surface, as the solve takes it: one point.
#[derive(Clone, Copy, Debug)]
struct PoleLine {
    /// The row of control points on the line.
    row: PoleRow,
    /// The parameter of the line, across its direction.
    at: f64,
    /// The point the map takes the line to, the image of the pole.
    point: Vec2,
}

/// The pole lines of the grid of the start of `bent` ([`pole_rows_on`]), each with the point the solve takes it to:
/// where the patch winds the centre of R, the exp of `turn`, in the plane of its map, which every time of R keeps;
/// else the mean of the points of the start on the nodes of the line, which a start that does not unroll its surface
/// spreads.
///
/// # Cost
/// An evaluation of the start per node of a pole line.
fn pole_lines(bent: &Bent<'_>, turn: Twist2) -> Vec<PoleLine> {
    let (us, vs) = (bent.start.us(), bent.start.vs());
    pole_rows_on(bent.surface, us, vs)
        .into_iter()
        .map(|row| {
            let (along, across) = if row.axis == 0 { (us, vs) } else { (vs, us) };
            let at = across[if row.last { across.len() - 1 } else { 0 }];
            let point = match bent.window {
                Some(_) => in_map(turn, bent.mirrored)
                    .center()
                    .expect("a patch that winds around its pole turns about it"),
                None => {
                    let node = |t: f64| {
                        if row.axis == 0 {
                            Vec2::new(t, at)
                        } else {
                            Vec2::new(at, t)
                        }
                    };
                    let sum = along
                        .iter()
                        .fold(Vec2::ZERO, |sum, &t| sum + start_at(bent, &[], node(t)));
                    sum * (1.0 / along.len() as f64)
                }
            };
            PoleLine { row, at, point }
        })
        .collect()
}

/// The spline of the map of `bent` through its start on `lines`, lines of the grid of its start in u and in v
/// ([`SplineMap::through`] of [`start_at`] with the pole lines `poles`), periodic along its window where it winds;
/// the control points of a pole row, which the spline through the one point of its line leaves at that point within
/// the rounding, are that point.
///
/// # Preconditions
/// `lines` hold the first and the last line of the start in each direction; along the window at least five.
///
/// # Cost
/// An evaluation of the start per node of the lines, and a cubic spline through every line of them.
fn start_spline(bent: &Bent<'_>, poles: &[PoleLine], lines: &[Vec<f64>; 2]) -> SplineMap {
    let periodic = bent.window.map(|winding| winding.axis);
    let spline = SplineMap::through(&lines[0], &lines[1], periodic, |uv| start_at(bent, poles, uv));
    if poles.is_empty() {
        return spline;
    }
    let count = spline.count();
    let mut points = spline.points().to_vec();
    for i in 0..count.0 {
        for j in 0..count.1 {
            if let Some(pole) = poles.iter().find(|pole| pole.row.holds((i, j), count)) {
                points[spline.index(i, j)] = pole.point;
            }
        }
    }
    spline.with_points(points)
}

/// The point of the start of `bent` at `uv` as the spline of its map takes it (step 4 of the module doc): on one of
/// the pole lines `poles` its point; else the point of its start placed, in the plane of its map, before the flat
/// mirrors it; where it winds, turned back by the twist ξ of the start along its window, exp(−sξ) of it with
/// s = (t − start) / P for the parameter t along the window, which is periodic over it.
///
/// # Preconditions
/// `uv` lies on the grid of the start.
fn start_at(bent: &Bent<'_>, poles: &[PoleLine], uv: Vec2) -> Vec2 {
    if let Some(pole) = poles
        .iter()
        .find(|pole| same_parameter(uv.component(1 - pole.row.axis), pole.at))
    {
        return pole.point;
    }
    let placed = mirror(
        bent.mirrored,
        bent.place.apply(mirror(bent.mirrored, bent.start.point(uv))),
    );
    match bent.window {
        None => placed,
        Some(winding) => {
            let s = (uv.component(winding.axis) - winding.start) / winding.period;
            in_map(winding.twist, bent.mirrored).exp(-s).apply(placed)
        }
    }
}

/// Every other line of `lines`, and the last: the lines of a grid of half as many cells, the last cell of an odd
/// number as it was.
///
/// # Preconditions
/// At least two lines.
fn every_other(lines: &[f64]) -> Vec<f64> {
    let last = lines.len() - 1;
    lines
        .iter()
        .enumerate()
        .filter(|&(k, _)| k.is_multiple_of(2) || k == last)
        .map(|(_, &line)| line)
        .collect()
}

/// A place at which a first grid of a bent patch is held against its start ([`holds_start`]).
#[derive(Clone, Copy, Debug)]
struct Held {
    /// The place, in the parameters of the patch.
    uv: Vec2,
    /// L⁻¹ of the surface there ([`frame_at`]).
    linv: [f64; 3],
    /// The derivatives by u and by v there of the map of the spline through the start on all the lines of its grid.
    along: [Vec2; 2],
}

/// The places at which a first grid of `bent` is held against `whole`, the spline through its start on all the lines
/// of its grid ([`holds_start`]): the middles of the cells of the grid of the start that lie on the patch and at which
/// the surface is regular, with the derivatives of the map of `whole` there, R the exp of `turn` ([`flat_of`]). Beyond
/// the patch the surface does not shape the flat, also where it is no surface of the Face but its extrapolation, which
/// must not hold the grid fine. The middle of a cell lies
/// between the lines of every grid tried, where the derivatives of the splines through them differ, and never on a
/// pole line, where the surface has no frame.
///
/// # Cost
/// Per cell of the start an evaluation of the first derivatives of the surface and one of the spline.
fn held_of(bent: &Bent<'_>, turn: Twist2, whole: &SplineMap) -> Vec<Held> {
    let middles = |lines: &[f64]| -> Vec<f64> { lines.windows(2).map(|pair| (pair[0] + pair[1]) / 2.0).collect() };
    let (us, vs) = (middles(bent.start.us()), middles(bent.start.vs()));
    us.iter()
        .flat_map(|&u| vs.iter().map(move |&v| Vec2::new(u, v)))
        .filter(|&uv| bent.region.holds(uv))
        .filter_map(|uv| {
            let (linv, _) = frame_at(bent.surface, uv)?;
            let [_, by_u, by_v, _] = flat_of(bent, whole, turn, uv);
            Some(Held {
                uv,
                linv,
                along: [by_u, by_v],
            })
        })
        .collect()
}

/// True if `spline`, the spline of `bent` through its start on some of the lines of its grid, holds the start (step 4
/// of the module doc): at every place of `held` ([`held_of`]) the strain between its map, R the exp of `turn`, and
/// the map held there is at most [`START_STRAIN`]: the length of (J − J_held) L⁻ᵀ, the difference of their
/// derivatives in an orthonormal frame of the tangent plane.
///
/// # Cost
/// An evaluation of the spline per place.
fn holds_start(bent: &Bent<'_>, turn: Twist2, held: &[Held], spline: &SplineMap) -> bool {
    held.iter().all(|place| {
        let [_, by_u, by_v, _] = flat_of(bent, spline, turn, place.uv);
        let [xx, _, yy] = metric(place.linv, products([by_u - place.along[0], by_v - place.along[1]]));
        compare_with(sqrt(xx + yy), START_STRAIN) != Comparison::Greater
    })
}

/// The point and the derivatives by u, by v and by u and v of the map of bent patch `p` of `state` at `uv`, in the plane
/// before the flat mirrors it ([`flat_of`] with its spline and R as solved).
fn flat_derivatives(problem: &Problem<'_>, state: &State, p: usize, uv: Vec2) -> [Vec2; 4] {
    flat_of(&problem.bent[p], &state.splines[p], state.turn, uv)
}

/// The point and the derivatives by u, by v and by u and v at `uv` of the map of `bent` whose spline is `spline`, with
/// R the exp of `turn`, in the plane before the flat mirrors it: its spline, or where it winds R^s ∘ Ψ by the rule of
/// the product, the turn by sω and the term of the twist (ω ⊥Ψ + v) / P along the period, s = (t − start) / P.
fn flat_of(bent: &Bent<'_>, spline: &SplineMap, turn: Twist2, uv: Vec2) -> [Vec2; 4] {
    let [psi, du, dv, duv] = spline.derivatives(uv);
    let Some(winding) = bent.window else {
        return [psi, du, dv, duv];
    };
    let twist = in_map(turn, bent.mirrored);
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
/// the accuracy of the maps ([`Problem::accuracy`]): on a halved span Ψ stays one bicubic, and what a cubic leaves of a turn by the angle φ over a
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
                        compare_with((hermite - exact).length(), problem.accuracy() / TENTH) == Comparison::Greater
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
/// a span crossed by the boundary halved in each direction down to the lattice of [`STRAIN_QUADRATURE_CELLS`], at least
/// [`SPAN_HALVINGS`] times; `levels` the halvings still allowed to its columns and rows ([`Levels`]).
/// Appended to `found`, span by span.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at one of them on the patch.
fn samples(
    p: usize,
    bent: &Bent<'_>,
    spline: &SplineMap,
    levels: &Levels,
    found: &mut Vec<Sample>,
) -> Result<(), StrainError> {
    let region = bent.region;
    let (cell_rule, part_rule) = (rule(STRAIN_RULE_POINTS), rule(PART_RULE_POINTS));
    let (us, vs) = (spline.us(), spline.vs());
    // The region near each column of spans, then near each span and each part of it that the boundary crosses, so
    // that each part is told by the boundary near it. The spans are the items of a parallel phase, their points in the
    // order of the spans.
    let columns: Vec<usize> = (0..us.len() - 1).collect();
    let near_columns = map_slots(Module::GeometricAlgorithms, &columns, |&i| {
        region.near(&Box2::new(
            Vec2::new(us[i], vs[0]),
            Vec2::new(us[i + 1], vs[vs.len() - 1]),
        ))
    });
    let spans: Vec<(usize, usize)> = columns
        .iter()
        .flat_map(|&i| (0..vs.len() - 1).map(move |j| (i, j)))
        .collect();
    let by_span = map_slots(
        Module::GeometricAlgorithms,
        &spans,
        |&(i, j)| -> Result<Vec<Sample>, StrainError> {
            let mut found = Vec::new();
            // Parts with the halvings still allowed in u and in v, whether a part is a whole span, and the region near
            // the part it was cut from.
            let mut parts: Vec<(Box2, u32, u32, bool, Rc<RegionNear>)> = Vec::new();
            {
                let span = Box2::new(Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
                let halvings = |left: u32| left.saturating_sub(QUADRATURE_COARSER).max(SPAN_HALVINGS);
                let near = Rc::new(near_columns[i].near(&span));
                parts.push((span, halvings(levels.columns[i]), halvings(levels.rows[j]), true, near));
                while let Some((part, in_u, in_v, whole, near)) = parts.pop() {
                    let size = part.max - part.min;
                    if near.crosses(&part) {
                        let middle = part.center();
                        let cut = |near: &RegionNear| Rc::new(near.near(&part));
                        match (in_u > 0, in_v > 0) {
                            (true, true) => {
                                let near = cut(&near);
                                parts.extend(part.quarters().map(|q| (q, in_u - 1, in_v - 1, false, near.clone())));
                            }
                            (true, false) => {
                                let (a, b) = part.split(0, middle.x);
                                let near = cut(&near);
                                parts.extend([(a, in_u - 1, 0, false, near.clone()), (b, in_u - 1, 0, false, near)]);
                            }
                            (false, true) => {
                                let (a, b) = part.split(1, middle.y);
                                let near = cut(&near);
                                parts.extend([(a, 0, in_v - 1, false, near.clone()), (b, 0, in_v - 1, false, near)]);
                            }
                            (false, false) => {
                                // The piece of the patch in the part at its centroid, the rest beyond it at its own.
                                let all = size.x * size.y;
                                let (on, centroid) = near.clipped(&part);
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
                    // A part the boundary does not pass through lies wholly on the patch or wholly beyond it.
                    let inside = near.covers(&part);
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
            Ok(found)
        },
    );
    let start = found.len();
    found.reserve(by_span.iter().map(|span| span.as_ref().map_or(0, Vec::len)).sum());
    for span in by_span {
        found.extend(span?);
    }
    let found = &mut found[start..];
    // The continuation beyond the patch weighs [`STRAIN_BEYOND_WEIGHT`] per share of the area of the patch.
    let patch_area: f64 = found.iter().filter(|s| s.linv.is_some()).map(|s| s.area).sum();
    assert!(
        compare_exact(patch_area, 0.0, "a sum of areas, positive where the patch has any") == Ordering::Greater,
        "a patch of least strain has an area"
    );
    for beyond in found.iter_mut().filter(|s| s.linv.is_none()) {
        beyond.scale = sqrt(STRAIN_BEYOND_WEIGHT * beyond.area / patch_area);
    }
    Ok(())
}

/// The point of the quadrature of bent patch `p` at `uv` on the patch, with the weight `area` in the parameters: its
/// strain counts.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at `uv`: S_u or S_v vanishes, or the angle between
/// them is within [`ANGULAR_RESOLUTION`] of zero.
fn on_patch(p: usize, surface: &Surface, spline: &SplineMap, uv: Vec2, area: f64) -> Result<Sample, StrainError> {
    let (linv, det) = frame_at(surface, uv).ok_or(StrainError::NotComputed)?;
    Ok(Sample {
        patch: p,
        weights: spline.weights(uv),
        area,
        scale: sqrt(area * sqrt(det)),
        linv: Some(linv),
    })
}

/// L⁻¹ = [[p, 0], [q, r]] as (p, q, r), with g = L Lᵀ the first fundamental form of `surface` at `uv` (its Cholesky
/// factor: the rows of L⁻¹ take derivatives by the parameters to an orthonormal frame of the tangent plane), and
/// det g; none where the surface is not regular there: S_u or S_v is zero, or the angle between them is within
/// [`ANGULAR_RESOLUTION`] of zero.
///
/// # Cost
/// An evaluation of the first derivatives of the surface.
fn frame_at(surface: &Surface, uv: Vec2) -> Option<([f64; 3], f64)> {
    let d = surface.derivatives(uv.x, uv.y, 1);
    let (su, sv) = (d.at(1, 0), d.at(0, 1));
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = e * g - f * f;
    let (lu, lv) = (sqrt(e), sqrt(g));
    let moving =
        |speed: f64| compare_exact(speed, 0.0, "a speed of a surface, zero exactly at a pole") == Ordering::Greater;
    if !moving(lu) || !moving(lv) || classify(sqrt(det) / (lu * lv), ANGULAR_RESOLUTION) != Comparison::Greater {
        return None;
    }
    let (l11, l22) = (lu, sqrt(det / e));
    let l21 = f / l11;
    Some(([1.0 / l11, -l21 / (l11 * l22), 1.0 / l22], det))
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
fn acting<'s>(spline: &'s SplineMap, w: &SplineWeights) -> impl Iterator<Item = (usize, usize, usize)> + 's {
    let (i0, j0) = w.first;
    (0..SPAN_POINTS).map(move |k| {
        let (a, b) = (k / SPLINE_MAP_SUPPORT, k % SPLINE_MAP_SUPPORT);
        (a, b, spline.index(i0 + a, j0 + b))
    })
}

/// The point and the derivatives by u and v of `spline` through the weights `w`.
fn evaluated(spline: &SplineMap, w: &SplineWeights) -> [Vec2; 3] {
    let mut found = [Vec2::ZERO; 3];
    for (a, b, at) in acting(spline, w) {
        let (p, weights) = (spline.points()[at], w.at(a, b));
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

/// Ψ and the derivatives A along u and B along v of the map of bent patch `sample.patch` at the point `sample` for
/// `state`, in the plane of the map before R^s turns them (which JᵀJ does not see): where the patch winds, the one along
/// its period with the term (ω ⊥Ψ + v) / P of the twist.
fn along_at(problem: &Problem<'_>, state: &State, sample: &Sample) -> (Vec2, [Vec2; 2]) {
    let p = sample.patch;
    let [psi, du, dv] = evaluated(&state.splines[p], &sample.weights);
    let mut along = [du, dv];
    let bent = &problem.bent[p];
    if let Some(w) = bent.window {
        let twist = in_map(state.turn, bent.mirrored);
        along[w.axis] = along[w.axis] + (psi.perpendicular() * twist.angle() + twist.velocity()) * (1.0 / w.period);
    }
    (psi, along)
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

/// The residuals of the point `sample` of a bent patch for `state` (step 1 of the module doc): on the patch s/2
/// (M₁₁ − 1, √2 M₁₂, M₂₂ − 1) of the derivatives A and B ([`along_at`]); beyond it the second derivatives of the
/// spline ([`continuation`]).
fn sample_residuals(problem: &Problem<'_>, state: &State, sample: &Sample) -> Residuals {
    match sample.linv {
        Some(linv) => strain_residuals(linv, sample.scale, along_at(problem, state, sample).1),
        None => continuation(problem, state, sample),
    }
}

/// The residuals s/2 (M₁₁ − 1, √2 M₁₂, M₂₂ − 1) of a point of a bent patch with L⁻¹ `linv`, the factor s = `scale` and
/// the derivatives `along` = (A, B).
fn strain_residuals(linv: [f64; 3], scale: f64, along: [Vec2; 2]) -> Residuals {
    let m = metric(linv, products(along));
    let half = scale / 2.0;
    [
        half * (m[0] - 1.0),
        half * std::f64::consts::SQRT_2 * m[1],
        half * (m[2] - 1.0),
        0.0,
        0.0,
        0.0,
    ]
}

/// The residuals of the point `sample` beyond a bent patch (step 1 of the module doc): the second derivatives of its
/// spline scaled to lengths, per component.
fn continuation(problem: &Problem<'_>, state: &State, sample: &Sample) -> Residuals {
    let p = sample.patch;
    let spline = &state.splines[p];
    let extent = extent_of(&problem.bent[p]);
    let s = sample.scale;
    let mut bend = [Vec2::ZERO; 3];
    for (a, b, at) in acting(spline, &sample.weights) {
        let point = spline.points()[at];
        for (slot, w) in bend.iter_mut().zip(bending_weights(&sample.weights.at(a, b), extent)) {
            *slot = *slot + point * w;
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

/// The control points that act on a knot span of a spline map: [`SPLINE_MAP_SUPPORT`] in each direction.
const SPAN_POINTS: usize = SPLINE_MAP_SUPPORT * SPLINE_MAP_SUPPORT;

/// The unknowns that act on the points of a knot span at most: the two coordinates of every control point that acts
/// on it, and where R is solved on a patch that winds, its angle and the two coordinates of its velocity.
const ELEMENT_SLOTS: usize = 2 * SPAN_POINTS + 3;

/// A knot span of a bent patch with the points of its quadrature that lie in it, the element of the assembly: the
/// points of a span depend on the same unknowns, so their parts of Newton's equations add into one dense block over
/// them ([`element_equations`]), which is added to the equations once.
///
/// Invariant: every sample of `samples` lies on patch `patch` and acts through the control points of the span whose
/// first control point is `first`; `slots` holds each unknown that acts on them once, the coordinates x and y of a
/// control point in turn, the twist after them; `point_slot[4a + b]` is the slot of the x coordinate of the control
/// point at the offset (a, b), control points of a pole row sharing theirs. Established by [`elements`].
///
/// # Cost
/// 8 bytes per unknown that acts and per control point of the span, about 400 bytes.
struct Element {
    patch: usize,
    samples: std::ops::Range<usize>,
    slots: Vec<usize>,
    point_slot: [usize; SPAN_POINTS],
    /// The control points of the span, counted once, which take the first slots.
    points: usize,
    /// The slot of the angle of R where it is solved on a patch that winds, its velocity in the two slots after it.
    twist: Option<usize>,
}

/// The elements of the points `samples` of the quadrature (made by [`samples`], span by span) with the unknowns
/// `unknowns` of `state`: each run of points that act through the same span.
///
/// # Cost
/// O(samples), and per element its 16 control points against each other.
fn elements(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, samples: &[Sample]) -> Vec<Element> {
    let mut found = Vec::new();
    let mut start = 0;
    while start < samples.len() {
        let (patch, first) = (samples[start].patch, samples[start].weights.first);
        let end = start
            + samples[start..]
                .iter()
                .take_while(|s| s.patch == patch && s.weights.first == first)
                .count();
        let spline = &state.splines[patch];
        let mut slots: Vec<usize> = Vec::with_capacity(ELEMENT_SLOTS);
        let mut point_slot = [0; SPAN_POINTS];
        for (k, (_, _, at)) in acting(spline, &samples[start].weights).enumerate() {
            let x = unknowns.of_point(patch, at, 0);
            point_slot[k] = match slots.iter().position(|&u| u == x) {
                Some(slot) => slot,
                None => {
                    slots.extend([x, x + 1]);
                    slots.len() - 2
                }
            };
        }
        let points = slots.len() / 2;
        let twist = unknowns.turn.filter(|_| problem.bent[patch].window.is_some()).map(|t| {
            slots.extend([t, t + 1, t + 2]);
            2 * points
        });
        found.push(Element {
            patch,
            samples: start..end,
            slots,
            point_slot,
            points,
            twist,
        });
        start = end;
    }
    found
}

/// The part of Newton's equations of the points of one element, by its slots ([`Element`]).
///
/// Invariant: `normal` holds the lower triangle of H row by row, the entry of the slots (s, t), t ≤ s, at
/// s (s + 1) / 2 + t; `gradient` Jᵀr and `squares` the diagonal of JᵀJ by slot.
///
/// # Cost
/// About 5.4 KB, kept on the stack of the assembly and reused from element to element.
struct ElementEquations {
    normal: [f64; ELEMENT_SLOTS * (ELEMENT_SLOTS + 1) / 2],
    gradient: [f64; ELEMENT_SLOTS],
    squares: [f64; ELEMENT_SLOTS],
}

impl ElementEquations {
    /// The equations of no point.
    fn zero() -> ElementEquations {
        ElementEquations {
            normal: [0.0; ELEMENT_SLOTS * (ELEMENT_SLOTS + 1) / 2],
            gradient: [0.0; ELEMENT_SLOTS],
            squares: [0.0; ELEMENT_SLOTS],
        }
    }

    /// The place in `normal` of the slots (s, t), t ≤ s.
    fn at(s: usize, t: usize) -> usize {
        s * (s + 1) / 2 + t
    }
}

/// The part of Newton's equations H δ = −Jᵀr of the points of `element` at `state` (step 3 of the module doc), H = JᵀJ
/// and, of the strain, Σ rₖ ∇²rₖ, by the slots of the element, into `found`, which it sets to zero first; without
/// `hessian` only Jᵀr, H and the diagonal of JᵀJ left at zero.
///
/// The derivatives A and B of the map are linear in the control points: by the coordinate c of a control point whose
/// weights in the point and in its derivatives are (n₀, n_u, n_v), ∂A = n_u e_c and ∂B = n_v e_c, and where the patch
/// winds the term of the twist adds n₀ ⊥e_c ω / P along the period. So every row of J at a point is Σ_α n_α ρ_{c,α},
/// with ρ_{c,α} the change of the residuals for the change of A and B by a unit weight α of coordinate c, and the
/// second derivatives of C = (A·A, A·B, B·B) by two coordinates are bilinear in their weights as well: the entry of H
/// of two coordinates is nᵀ Q_{cd} n′, with Q_{cd} = (ρ_{c,α}·ρ_{d,β} + γ·∂²C_{cα,dβ}) a 3 × 3 matrix per point and pair
/// of coordinates, γ the factors of the residuals in M. Control points of a pole row, one unknown, add their weights.
/// The twist's own unknowns, the angle ω and the velocity v of R, act through explicit derivatives, and with the
/// control points also through the second derivative of A by ω and a coordinate, n₀ ⊥e_c / P. Beyond the patch the
/// residuals are the second derivatives of the spline, linear in the control points of one coordinate each.
///
/// # Cost
/// Per point on the patch about 3 multiplications per pair of the unknowns that act, about 1,600 for a span of 16
/// control points; beyond it a third of that; without `hessian` a few per unknown. No allocation.
fn element_equations(
    problem: &Problem<'_>,
    state: &State,
    samples: &[Sample],
    element: &Element,
    hessian: bool,
    found: &mut ElementEquations,
) {
    let slots = element.slots.len();
    let points = element.points;
    let bent = &problem.bent[element.patch];
    let extent = extent_of(bent);
    let winding = bent.window.map(|w| (w, in_map(state.turn, bent.mirrored)));
    // The twist of the flat: mirrored in the map, its angle and the y of its velocity change their sign.
    let sign = if bent.mirrored { -1.0 } else { 1.0 };
    let root = std::f64::consts::SQRT_2;
    found.normal[..ElementEquations::at(slots, 0)].fill(0.0);
    found.gradient[..slots].fill(0.0);
    found.squares[..slots].fill(0.0);
    let units = [Vec2::X, Vec2::Y];
    for sample in &samples[element.samples.clone()] {
        // The weights of the control points, those of a pole row added: (n, n_u, n_v, n_uv, n_uu, n_vv).
        let mut n = [[0.0; 6]; SPAN_POINTS];
        for (k, &slot) in element.point_slot.iter().enumerate() {
            let w = sample.weights.at(k / SPLINE_MAP_SUPPORT, k % SPLINE_MAP_SUPPORT);
            for (sum, x) in n[slot / 2].iter_mut().zip(w) {
                *sum += x;
            }
        }
        let Some(linv) = sample.linv else {
            // Beyond the patch: per coordinate the scaled second derivatives, the residuals of that coordinate.
            let r = continuation(problem, state, sample);
            let mut bends = [[0.0; 3]; SPAN_POINTS];
            for (bend, w) in bends.iter_mut().zip(&n[..points]) {
                *bend = bending_weights(w, extent).map(|x| sample.scale * x);
            }
            let dot = |a: &[f64; 3], b: &[f64]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            for s in 0..2 * points {
                let (m, c) = (s / 2, s % 2);
                found.gradient[s] += dot(&bends[m], &r[3 * c..3 * c + 3]);
                if !hessian {
                    continue;
                }
                found.squares[s] += dot(&bends[m], &bends[m]);
                for t in (c..=s).step_by(2) {
                    found.normal[ElementEquations::at(s, t)] += dot(&bends[m], &bends[t / 2]);
                }
            }
            continue;
        };
        let (psi, along) = along_at(problem, state, sample);
        let [a, b] = along;
        let r = strain_residuals(linv, sample.scale, along);
        let half = sample.scale / 2.0;
        // The change of the residuals for the changes `da` of A and `db` of B.
        let row = |da: Vec2, db: Vec2| -> [f64; 3] {
            let dm = metric(linv, [2.0 * a.dot(da), a.dot(db) + b.dot(da), 2.0 * b.dot(db)]);
            [half * dm[0], half * root * dm[1], half * dm[2]]
        };
        // Σ rₖ ∇²rₖ = γ · ∂²C: each residual is s/2 times an entry of M (√2 s/2 for the mixed one), M linear in C.
        let gamma = {
            let [p, q, rr] = linv;
            let f = [r[0] * half, r[1] * root * half, r[2] * half];
            [
                f[0] * p * p + f[1] * p * q + f[2] * q * q,
                f[1] * p * rr + 2.0 * f[2] * q * rr,
                f[2] * rr * rr,
            ]
        };
        // γ · ∂²C of the changes (da, db) and (da2, db2) of A and B.
        let curvature = |(da, db): (Vec2, Vec2), (da2, db2): (Vec2, Vec2)| {
            gamma[0] * 2.0 * da.dot(da2) + gamma[1] * (da.dot(db2) + da2.dot(db)) + gamma[2] * 2.0 * db.dot(db2)
        };
        // The changes of A and B per unit weight (n, n_u, n_v) of coordinate c.
        let changes = |c: usize| -> [(Vec2, Vec2); 3] {
            let unit = units[c];
            let mut turned = (Vec2::ZERO, Vec2::ZERO);
            if let Some((w, twist)) = winding {
                let share = unit.perpendicular() * (twist.angle() / w.period);
                if w.axis == 0 {
                    turned.0 = share;
                } else {
                    turned.1 = share;
                }
            }
            [turned, (unit, Vec2::ZERO), (Vec2::ZERO, unit)]
        };
        let change = [changes(0), changes(1)];
        let rho: [[[f64; 3]; 3]; 2] = change.map(|by| by.map(|(da, db)| row(da, db)));
        let dot = |x: &[f64; 3], y: &[f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
        let weights = |m: usize| [n[m][0], n[m][1], n[m][2]];
        let r3 = [r[0], r[1], r[2]];
        // Where R is solved on a patch that winds: its unknowns, the angle and the velocity's x and y, each acting
        // along the period, with their changes of A and B and their rows.
        let twist = element.twist.zip(winding).map(|(t0, (w, _))| {
            let along_period = move |by: Vec2| {
                let d = by * (1.0 / w.period);
                if w.axis == 0 { (d, Vec2::ZERO) } else { (Vec2::ZERO, d) }
            };
            let changes = [
                along_period(psi.perpendicular() * sign),
                along_period(Vec2::X),
                along_period(Vec2::Y * sign),
            ];
            (t0, along_period, changes, changes.map(|(da, db)| row(da, db)))
        });
        if !hessian {
            for s in 0..2 * points {
                let nm = weights(s / 2);
                found.gradient[s] += (0..3)
                    .map(|alpha| nm[alpha] * dot(&rho[s % 2][alpha], &r3))
                    .sum::<f64>();
            }
            if let Some((t0, _, _, rows)) = twist {
                for (i, row_i) in rows.iter().enumerate() {
                    found.gradient[t0 + i] += dot(row_i, &r3);
                }
            }
            continue;
        }
        // Q_{cd}[α][β] for c ≥ d, and of JᵀJ alone on the diagonal blocks for the squares.
        let mut q = [[[[0.0; 3]; 3]; 2]; 2];
        let mut jj = [[[0.0; 3]; 3]; 2];
        for c in 0..2 {
            for d in 0..=c {
                for alpha in 0..3 {
                    for beta in 0..3 {
                        let product = dot(&rho[c][alpha], &rho[d][beta]);
                        q[c][d][alpha][beta] = product + curvature(change[c][alpha], change[d][beta]);
                        if c == d {
                            jj[c][alpha][beta] = product;
                        }
                    }
                }
            }
        }
        // The rows of the control points: u_{m,c,d} = n_mᵀ Q_{cd}, with Q_{cd} for d > c the transpose of Q_{dc}.
        for s in 0..2 * points {
            let (m, c) = (s / 2, s % 2);
            let nm = weights(m);
            let mut u = [[0.0; 3]; 2];
            for (d, ud) in u.iter_mut().enumerate() {
                for (beta, x) in ud.iter_mut().enumerate() {
                    *x = (0..3)
                        .map(|alpha| {
                            nm[alpha]
                                * if d <= c {
                                    q[c][d][alpha][beta]
                                } else {
                                    q[d][c][beta][alpha]
                                }
                        })
                        .sum();
                }
            }
            for t in 0..=s {
                found.normal[ElementEquations::at(s, t)] += dot(&u[t % 2], &weights(t / 2));
            }
            found.gradient[s] += (0..3).map(|alpha| nm[alpha] * dot(&rho[c][alpha], &r3)).sum::<f64>();
            found.squares[s] += (0..3)
                .map(|alpha| nm[alpha] * (0..3).map(|beta| jj[c][alpha][beta] * nm[beta]).sum::<f64>())
                .sum::<f64>();
        }
        let Some((t0, along_period, twist_changes, twist_rows)) = twist else {
            continue;
        };
        for (i, (&by, row_i)) in twist_changes.iter().zip(&twist_rows).enumerate() {
            let s = t0 + i;
            for t in 0..2 * points {
                let (k, d) = (t / 2, t % 2);
                let nk = weights(k);
                let mut value: f64 = (0..3)
                    .map(|beta| nk[beta] * (dot(row_i, &rho[d][beta]) + curvature(by, change[d][beta])))
                    .sum();
                if i == 0 {
                    // The second derivative of A along the period by the angle and the coordinate: n ⊥e_d / P,
                    // mirrored with the angle.
                    let mixed = along_period(units[d].perpendicular() * sign);
                    value += nk[0] * curvature((along[0], along[1]), mixed);
                }
                found.normal[ElementEquations::at(s, t)] += value;
            }
            for (j, (&by2, row_j)) in twist_changes.iter().zip(&twist_rows).enumerate().take(i + 1) {
                found.normal[ElementEquations::at(s, t0 + j)] += dot(row_i, row_j) + curvature(by, by2);
            }
            found.gradient[s] += dot(row_i, &r3);
            found.squares[s] += dot(row_i, row_i);
        }
    }
}

/// Adds the equations `local` of `element` to H in `normal`, Jᵀr in `gradient` and the diagonal of JᵀJ in `squares`,
/// leaving out the unknowns `held`.
fn scatter(
    element: &Element,
    local: &ElementEquations,
    held: &dyn Fn(usize) -> bool,
    normal: &mut SymmetricEnvelope,
    gradient: &mut [f64],
    squares: &mut [f64],
) {
    let mut kept = [false; ELEMENT_SLOTS];
    for (keep, &x) in kept.iter_mut().zip(&element.slots) {
        *keep = !held(x);
    }
    for (s, &x) in element.slots.iter().enumerate() {
        if !kept[s] {
            continue;
        }
        gradient[x] += local.gradient[s];
        squares[x] += local.squares[s];
        for (t, &y) in element.slots[..=s].iter().enumerate() {
            if !kept[t] {
                continue;
            }
            // The slots hold distinct unknowns: each pair once.
            let (hi, lo) = if x >= y { (x, y) } else { (y, x) };
            normal.add(hi, lo, local.normal[ElementEquations::at(s, t)]);
        }
    }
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
                let v = &w.at(a, b);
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
fn energy(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    quadrature: &Quadrature,
    ties: &[TiePoint],
) -> f64 {
    let squares = |r: Residuals| r.iter().map(|x| x * x).sum::<f64>();
    let strain: f64 = quadrature
        .map(|elements| {
            elements
                .iter()
                .flat_map(|element| &quadrature.samples[element.samples.clone()])
                .map(|s| squares(sample_residuals(problem, state, s)))
                .sum::<f64>()
        })
        .into_iter()
        .sum();
    let held: f64 = ties
        .iter()
        .map(|t| squares(tie_residuals(problem, state, unknowns, t, None, None)))
        .sum();
    strain + held
}

/// The unknowns a solve from `state` keeps, because E does not change with them: a rigid motion of the whole flat, and
/// where a patch winds around its pole the centre of R, on which its pole row lies.
///
/// - With a rigid component, the motion of the first one.
/// - Without, the first bent patch is held at two points: the first keeps its place, the second the coordinate across
///   the direction between them, which holds the turn. The first is the centre of R where the patch winds around its
///   pole, otherwise the control point the patch holds best ([`shares_on_patch`]), of those it holds alike the nearest
///   to the middle of what it holds, the mean of the control points by their shares: the lines of a grid lie as the
///   surface asks for them, so that the middle one can lie at the edge of the patch or in an opening of it. The second
///   is the control point with the longest lever about the first, its distance times its share.
///
/// The lever decides how fast the solve converges: a turn of the flat about the first point by δ moves the far end of
/// the flat by δ times its size, but is resisted only by the strain that keeping the second point in place costs, of
/// the order of δ times the lever. With a lever of one span, which halves with every refinement, that is so little
/// that the damping holds the turn back, and the solve takes step after step that only turn the flat.
///
/// # Preconditions
/// `samples` are the points of the quadrature of the bent patches of `state`.
///
/// # Cost
/// O(samples of the first bent patch) and O(its control points).
fn gauge(problem: &Problem<'_>, state: &State, unknowns: &Unknowns, samples: &[Sample]) -> Vec<usize> {
    let mut gauge: Vec<usize> = Vec::new();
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
            gauge.extend([0, 1].map(|c| unknowns.of_point(p, k, c)));
        }
    }
    if !state.places.is_empty() {
        gauge.extend(unknowns.of_rigid(0));
        return gauge;
    }
    let spline = &state.splines[0];
    let points = spline.points();
    let shares = shares_on_patch(0, spline, samples);
    let greatest = |value: &dyn Fn(usize) -> f64| {
        (1..points.len()).fold(0, |best, k| {
            match compare_exact(
                value(k),
                value(best),
                "measures of one rule, the first of the greatest counts",
            ) {
                Ordering::Greater => k,
                Ordering::Less | Ordering::Equal => best,
            }
        })
    };
    let first = if gauge.is_empty() {
        let held: f64 = shares.iter().sum();
        let weighed = shares
            .iter()
            .zip(points)
            .fold(Vec2::ZERO, |sum, (&share, &point)| sum + point * share);
        let middle = weighed * (1.0 / held);
        let best = shares[greatest(&|k| shares[k])];
        let off_middle =
            |k: usize| match compare_exact(shares[k], best, "shares of one rule, one for all of the support") {
                Ordering::Equal => -(points[k] - middle).length(),
                Ordering::Less | Ordering::Greater => f64::NEG_INFINITY,
            };
        let first = greatest(&off_middle);
        gauge.extend([0, 1].map(|c| unknowns.of_point(0, first, c)));
        points[first]
    } else {
        in_map(state.turn, problem.bent[0].mirrored)
            .center()
            .expect("a patch that winds turns")
    };
    let second = greatest(&|k| shares[k] * (points[k] - first).length());
    let between = points[second] - first;
    let across = match compare_exact(between.x.abs(), between.y.abs(), "the larger coordinate of a vector") {
        Ordering::Less => 0,
        Ordering::Greater | Ordering::Equal => 1,
    };
    gauge.push(unknowns.of_point(0, second, across));
    gauge
}

/// Per control point of `spline`, the map of bent patch `p`, how much of its support lies on the patch: the
/// integral of its basis function over the patch against that over the whole support, 1 where all of it does and 0
/// where none does. Beyond the patch the map is held to it by [`STRAIN_BEYOND_WEIGHT`] alone.
///
/// # Preconditions
/// `samples` holds the points of the quadrature of that patch.
///
/// # Cost
/// O(samples of the patch), each with its 16 control points.
fn shares_on_patch(p: usize, spline: &SplineMap, samples: &[Sample]) -> Vec<f64> {
    let count = spline.points().len();
    let (mut on, mut all) = (vec![0.0; count], vec![0.0; count]);
    for sample in samples.iter().filter(|sample| sample.patch == p) {
        for (a, b, k) in acting(spline, &sample.weights) {
            let part = sample.weights.at(a, b)[0] * sample.area;
            all[k] += part;
            if sample.linv.is_some() {
                on[k] += part;
            }
        }
    }
    let share = |(on, all): (f64, f64)| match compare_exact(all, 0.0, "a sum of areas, zero only without any") {
        Ordering::Greater => on / all,
        Ordering::Less | Ordering::Equal => 0.0,
    };
    on.into_iter().zip(all).map(share).collect()
}

/// `state` solved for least strain under the ties of `problem`, the levels of the spans of its bent patches `levels`
/// (steps 2 and 3 of the module doc), with the points of the quadrature it was solved over.
///
/// # Errors
/// [`StrainError::NotComputed`] where a surface is not regular at a point of the quadrature on its patch, or a solve
/// does not converge; [`StrainError::TiesDoNotHold`] for the ties that do not hold after [`TIE_ROUNDS`].
fn solved(problem: &Problem<'_>, mut state: State, levels: &[Levels]) -> Result<(State, Vec<Sample>), StrainError> {
    let mut samples = Vec::new();
    for (p, bent) in problem.bent.iter().enumerate() {
        self::samples(p, bent, &state.splines[p], &levels[p], &mut samples)?;
    }
    let mut ties = tie_points(problem, &state);
    let free = matches!(problem.holonomy, Holonomy::Free(_));
    let unknowns = Unknowns::of(problem, &state, free);
    let n = unknowns.count;
    let gauge = gauge(problem, &state, &unknowns, &samples);
    let held = |unknown: usize| gauge.contains(&unknown);
    // The envelope: each row reaches back to the first unknown any residual couples it with.
    let mut first: Vec<usize> = (0..n).collect();
    let couple = |acting: &mut dyn Iterator<Item = usize>, first: &mut Vec<usize>| {
        let acting: Vec<usize> = acting.collect();
        if let Some(&lowest) = acting.iter().min() {
            for &u in &acting {
                first[u] = first[u].min(lowest);
            }
        }
    };
    let quadrature = Quadrature::new(problem, &state, &unknowns, samples);
    for element in &quadrature.elements {
        couple(&mut element.slots.iter().copied(), &mut first);
    }
    let mut rows: Vec<(usize, Residuals)> = Vec::new();
    for point in &ties {
        rows.clear();
        tie_residuals(problem, &state, &unknowns, point, Some(&mut rows), None);
        couple(&mut rows.iter().map(|(u, _)| *u), &mut first);
    }
    // The ties hold within a tenth of the resolution.
    let tol = LINEAR_RESOLUTION / TENTH;
    for _ in 0..TIE_ROUNDS {
        state = minimized(problem, state, &unknowns, &quadrature, &ties, &first, &held)?;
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
            return Ok((state, quadrature.samples));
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
    quadrature: &Quadrature,
    ties: &[TiePoint],
    first: &[usize],
    held: &dyn Fn(usize) -> bool,
) -> Result<State, StrainError> {
    let n = unknowns.count;
    // A step this short ends the solve whatever led to it.
    let at_rest = |moved: f64| compare_with(moved, LINEAR_RESOLUTION / TENTH) != Comparison::Greater;
    let mut current = energy(problem, &state, unknowns, quadrature, ties);
    let mut damping = DAMPING_START;
    let mut growth = DAMPING_GROWTH;
    // The factor of the last step that lowered E, with the scale of the unknowns it was solved in, its damping and how
    // far the step moved the maps.
    let mut kept: Option<Factored> = None;
    for _ in 0..STRAIN_MAX_STEPS {
        Trace::count(Counter::FlatteningSteps, 1);
        // The chord step: the gradient here through the factor of the step that led here, the Newton step to first
        // order near the least. Where it shows that the maps are near enough to the least, the solve ends without
        // assembling H anew. It has no second-order correction of the ties, without which a step leaves them: with
        // ties it is taken only where it ends the solve.
        if let Some(last) = &kept {
            let gradient = gradient_at(problem, &state, unknowns, quadrature, ties, held);
            let rhs = (0..n).map(|i| -gradient[i] / last.scale[i]).collect();
            let solution = last.factor.solve(&Vector::from_values(rhs));
            let chord = |i: usize| solution.values()[i] / last.scale[i];
            let trial = stepped(&state, unknowns, &chord);
            let moved = moved_by(problem, &state, &trial, unknowns, quadrature, &chord);
            let trial_energy = energy(problem, &trial, unknowns, quadrature, ties);
            let lower = compare_exact(
                trial_energy,
                current,
                "energies of one rule, the lower of which is kept",
            ) == Ordering::Less;
            let ended = at_rest(moved) || (lower && ties.is_empty() && last.is_near(moved, problem.solve_accuracy()));
            if lower && (ended || ties.is_empty()) {
                state = trial;
                current = trial_energy;
            }
            if ended {
                return Ok(state);
            }
        }
        let (mut scaled, gradient, squares, linear) =
            assembled(problem, &state, unknowns, quadrature, ties, first, held);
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
        scaled.scale_down(&scale);
        for i in 0..n {
            if compare_exact(scaled.at(i, i), 0.0, "a scaled diagonal, one or zero") == Ordering::Equal {
                scaled.add(i, i, 1.0);
            }
        }
        let rhs = Vector::from_values((0..n).map(|i| -gradient[i] / scale[i]).collect());
        let (factor, taken, moved) = loop {
            // Where H is not positive, the damping grows by a constant factor until it is, which finds the least
            // damping that makes it positive within that factor.
            let Ok(factor) = scaled.cholesky_raised(damping) else {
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
            let trial = stepped(&state, unknowns, &full);
            let moved = moved_by(problem, &state, &trial, unknowns, quadrature, &full);
            let trial_energy = energy(problem, &trial, unknowns, quadrature, ties);
            let lower = compare_exact(
                trial_energy,
                current,
                "energies of one rule, the lower of which is kept",
            ) == Ordering::Less;
            // A step that moves the maps by less than the accuracy ends the solve, taken where it lowers E and left
            // where it does not: at the least, E changes within its rounding.
            if at_rest(moved) {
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
            let taken = damping;
            damping *= larger_exact(
                DAMPING_FALL,
                1.0 - bent * bent * bent,
                "factors of μ, the larger of which counts",
            );
            growth = DAMPING_GROWTH;
            state = trial;
            current = trial_energy;
            break (factor, taken, moved);
        };
        kept = Some(Factored {
            factor,
            scale,
            damping: taken,
            moved,
        });
    }
    Err(StrainError::NotComputed)
}

/// The factored equations of a step of Newton that lowered E, for the chord step after it ([`minimized`]).
struct Factored {
    factor: Cholesky,
    /// The scale of the unknowns the equations were solved in.
    scale: Vec<f64>,
    /// The damping they were raised by.
    damping: f64,
    /// How far the step moved the maps.
    moved: f64,
}

impl Factored {
    /// Whether a chord step through this factor that moves the maps by `moved` shows that they lie within `accuracy` of
    /// the least: it is no longer than that and at most half as long as the step before it, so that the steps that
    /// would follow, each at most half as long as the one before, add up to no more than its own length. That holds
    /// where the damping has fallen to [`DAMPING_START`], too little to keep the steps short by itself, and where no
    /// ties act: under stiff ties that turn with an angle the least lies along a narrow curved valley, in which steps
    /// are short far from it.
    fn is_near(&self, moved: f64, accuracy: f64) -> bool {
        let free = compare_exact(self.damping, DAMPING_START, "a damping against its start") != Ordering::Greater;
        free && compare_with(moved, accuracy) != Comparison::Greater
            && compare_with(2.0 * moved, self.moved) != Comparison::Greater
    }
}

/// How far the step `step` from `state` to `trial` moves the maps: at the points of the quadrature on the bent patches,
/// linear in the step, over the extent of each rigid component, and by R: a step of the twist moves a point of the flat
/// by at most its angle times the size of the flat, which lies within it of the origin, and its velocity.
///
/// # Cost
/// Per point of the quadrature on the patches a sum over its control points.
fn moved_by(
    problem: &Problem<'_>,
    state: &State,
    trial: &State,
    unknowns: &Unknowns,
    quadrature: &Quadrature,
    step: &dyn Fn(usize) -> f64,
) -> f64 {
    let mut moved: f64 = 0.0;
    for element in &quadrature.elements {
        let mut steps = [Vec2::ZERO; SPAN_POINTS];
        for (k, &slot) in element.point_slot.iter().enumerate() {
            steps[k] = Vec2::new(step(element.slots[slot]), step(element.slots[slot + 1]));
        }
        for sample in quadrature.samples[element.samples.clone()]
            .iter()
            .filter(|sample| sample.linv.is_some())
        {
            let mut shift = Vec2::ZERO;
            for (k, by) in steps.iter().enumerate() {
                shift = shift + *by * sample.weights.at(k / SPLINE_MAP_SUPPORT, k % SPLINE_MAP_SUPPORT)[0];
            }
            moved = larger_exact(moved, shift.length(), "moves, the largest of which bounds the step");
        }
    }
    for (r, rigid) in problem.rigid.iter().enumerate() {
        let deviation = state.places[r]
            .motion()
            .deviation_over(&trial.places[r].motion(), &rigid.extent);
        moved = larger_exact(moved, deviation, "moves, the largest of which bounds the step");
    }
    if let Some(t) = unknowns.turn {
        let twist = step(t).abs() * problem.size + Vec2::new(step(t + 1), step(t + 2)).length();
        moved = larger_exact(moved, twist, "moves, the largest of which bounds the step");
    }
    moved
}

/// Jᵀr of E at `state` with the unknowns `unknowns`, the points of `quadrature` and `ties`, leaving out the unknowns
/// `held`: the right side of Newton's equations without them.
///
/// # Cost
/// Per element its residuals and their first derivatives, a fraction of its equations; per tie point its residuals with
/// their first derivatives.
fn gradient_at(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    quadrature: &Quadrature,
    ties: &[TiePoint],
    held: &dyn Fn(usize) -> bool,
) -> Vec<f64> {
    let mut gradient = vec![0.0; unknowns.count];
    let locals = quadrature.map(|elements| {
        elements
            .iter()
            .map(|element| {
                let mut local = ElementEquations::zero();
                element_equations(problem, state, &quadrature.samples, element, false, &mut local);
                local.gradient
            })
            .collect::<Vec<_>>()
    });
    for (element, local) in quadrature.elements.iter().zip(locals.iter().flatten()) {
        for (s, &x) in element.slots.iter().enumerate() {
            if !held(x) {
                gradient[x] += local[s];
            }
        }
    }
    let mut rows: Vec<(usize, Residuals)> = Vec::with_capacity(64);
    for point in ties {
        rows.clear();
        let residuals = tie_residuals(problem, state, unknowns, point, Some(&mut rows), None);
        for (x, d) in &rows {
            if !held(*x) {
                gradient[*x] += d.iter().zip(&residuals).map(|(a, b)| a * b).sum::<f64>();
            }
        }
    }
    gradient
}

/// Newton's equations of E at `state` with the unknowns `unknowns`, the points of `quadrature` and `ties`: H, of the
/// envelope `first`, Jᵀr and the diagonal of JᵀJ, leaving out the unknowns `held`; and the ties linearized there.
///
/// # Cost
/// Per element its equations ([`element_equations`]) and one addition of them; per tie point its residuals with
/// their first and second derivatives.
fn assembled(
    problem: &Problem<'_>,
    state: &State,
    unknowns: &Unknowns,
    quadrature: &Quadrature,
    ties: &[TiePoint],
    first: &[usize],
    held: &dyn Fn(usize) -> bool,
) -> (SymmetricEnvelope, Vec<f64>, Vec<f64>, TieLinearization) {
    // Newton's equations H δ = −Jᵀr: H = JᵀJ and, of the strain, Σ rₖ ∇²rₖ, which Gauss–Newton leaves out and
    // which in a soft direction (a narrow band bent in the plane) is as large as JᵀJ, so that Gauss–Newton would
    // only converge linearly there. The strain is quadratic in the control points: its second derivatives are
    // constant. The damping keeps H positive where it is not.
    let n = unknowns.count;
    let mut normal = SymmetricEnvelope::zeros(first.to_vec());
    let mut gradient = vec![0.0; n];
    // The diagonal of JᵀJ, which sets the scale of the unknowns.
    let mut squares = vec![0.0; n];
    let locals = quadrature.map(|elements| {
        elements
            .iter()
            .map(|element| {
                let mut local = ElementEquations::zero();
                element_equations(problem, state, &quadrature.samples, element, true, &mut local);
                local
            })
            .collect::<Vec<_>>()
    });
    for (element, local) in quadrature.elements.iter().zip(locals.iter().flatten()) {
        scatter(element, local, held, &mut normal, &mut gradient, &mut squares);
    }
    let mut rows: Vec<(usize, Residuals)> = Vec::with_capacity(64);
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
fn largest_change(problem: &Problem<'_>, state: &State, samples: &[Sample]) -> LargestChange {
    samples
        .iter()
        .filter_map(|sample| sample.linv.map(|linv| (sample, linv)))
        .map(|(sample, linv)| {
            let [xx, xy, yy] = metric(linv, products(along_at(problem, state, sample).1));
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
        // The region near the column of cells, which tells the cells and their parts.
        let column = region.near(&Box2::new(
            Vec2::new(us[i], vs[0]),
            Vec2::new(us[i + 1], vs[vs.len() - 1]),
        ));
        for j in 0..vs.len() - 1 {
            let cell = (Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            if !meets(cell, &column) {
                continue;
            }
            let mut c = det_coefficients(map, i, j);
            for row in poles {
                let (index, last_cell) = if row.axis == 0 { (j, last_v) } else { (i, last_u) };
                if index == if row.last { last_cell } else { 0 } {
                    c = without_pole(c, row.axis == 0, row.last);
                }
            }
            if !positive(c, cell, region, &column, FOLD_HALVINGS) {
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

/// True if the part `part` (its corners in the parameters) meets the patch, as the region near it `near` tells: the
/// boundary crosses it, or it lies wholly on the patch.
fn meets(part: (Vec2, Vec2), near: &RegionNear) -> bool {
    let part = Box2::new(part.0, part.1);
    near.crosses(&part) || near.covers(&part)
}

/// True if the polynomial with the Bernstein coefficients `c` (6 by 6, row by row in u) over `part` is positive where
/// the part meets the patch `region`, seen near the part in `near`: all coefficients positive, or after halving in
/// both directions each quarter that meets the patch is; false where a corner of a part on the patch is not positive,
/// or `halvings` run out.
fn positive(c: [f64; 36], part: (Vec2, Vec2), region: &PatchRegion, near: &RegionNear, halvings: u32) -> bool {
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
        if !meets((qlo, qhi), near) {
            return true;
        }
        positive(half(c, upper_u, upper_v), (qlo, qhi), region, near, halvings - 1)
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

#[cfg(test)]
#[path = "strain_equations_tests.rs"]
mod equations_tests;

#[cfg(test)]
#[path = "strain_levels_tests.rs"]
mod levels_tests;

#[cfg(test)]
#[path = "strain_start_tests.rs"]
mod start_tests;

#[cfg(test)]
#[path = "strain_solve_tests.rs"]
mod solve_tests;
