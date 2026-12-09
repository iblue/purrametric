//! The curvature-continuous cross section of a blend ([`crate::BallCurve::Curvature`]): between the springs, the
//! contact points of the spring ball, two transitions and a middle arc in the plane of the centre of the ball and the
//! springs. The section meets each support at its spring with the tangent and the curvature of the trace of the
//! support in that plane, and with `g3` with the rate of that curvature too.
//!
//! **Layout.** In the plane the section runs from the spring A to the spring B and turns by θ, the angle A C B at the
//! centre C of the ball. The curvature of transition i runs linearly by arc length from the curvature kᵢ of its
//! support at the spring to the curvature κ of the middle over the length Lᵢ, so it turns by τᵢ = Lᵢ · (kᵢ + κ) / 2;
//! its end, the joint Jᵢ, is the integral of its tangent, by the Gauss–Legendre rule of [`CURVATURE_LAYOUT_NODES`]
//! nodes. The middle arc joins the joints with the curvature κ: the centres of the arc seen from both joints are one
//! point, κ · (J₀ − J₁) + m₀ − m₁ = 0 with mᵢ the unit normal at Jᵢ towards the centre, and the transitions turn by the
//! share `shape` of the whole, τ₀ + τ₁ = shape · θ. Three equations in L₀, L₁ and κ, solved by Newton from the arc of
//! the ball itself (κ = 1/R, each transition as long as the turn shape · θ on it).
//!
//! **Curve.** Each piece (transition, middle, transition) is the Hermite polynomial between the jets at its ends, the
//! position, the unit tangent, the curvature and with `g3` its rate (0 at a joint), as derivatives by the arc length
//! at both ends: of degree 5, or 7 with `g3`. The parameter v of the pieces runs over their lengths, so that the
//! derivatives agree at every joint and the pieces form a B-spline C2 (C3 with `g3`) with inner knots of the degree
//! less 2 (less 3). Where the middle has no length (shape 1, or a sliver of it), the transitions meet at one joint.
//!
//! **Place.** v runs from −T/2 at the spring A to T/2 at the spring B, T the sum of the lengths. Beyond the springs the
//! transitions continue as their polynomials by [`CURVATURE_REACH`] of their lengths, no farther than where the curve
//! stays a regular B-spline and its control points satisfy what the caller asks of them ([`CurvatureArc::within`]).

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_numerics::{
    CORRECTOR_TARGET, Comparison, LINEAR_RESOLUTION, Newton, PARAMETER_RESOLUTION, Roots, Transform, Vec2, Vec3, atan2,
    classify, compare_exact, gauss_legendre, larger_exact, nth_order_reach, sin_cos,
};

use crate::bernstein::Segment;
use crate::blend_conic::{CONIC_REACH, CONIC_REACH_HALVINGS};
use crate::curve::Curve;
use crate::nurbs::NurbsCurve;

/// The nodes of the Gauss–Legendre rule over a transition. The tangent of a transition turns by at most shape · θ < π
/// over it, a quadratic of the arc length, and a rule of 16 nodes integrates the sine and the cosine of such a
/// quadratic to the rounding.
pub const CURVATURE_LAYOUT_NODES: usize = 16;

/// How far the curve of a curvature-continuous cross section reaches beyond each spring at most, as a share of the
/// length of the transition there: the share by which the conic continues its one rational quadratic beyond its band
/// ([`CONIC_REACH`]). A polynomial continued by half its interval grows its coefficients by at most 1.5 to the power
/// of its degree, and the transition stays near its support there.
pub const CURVATURE_REACH: f64 = CONIC_REACH;

/// The least length of the middle arc relative to the band below which it is dropped and the transitions meet: the
/// parameter resolution, below which the middle would be a sliver of the knots ([`pm_numerics::is_sliver`]).
const MIDDLE_SLIVER: f64 = PARAMETER_RESOLUTION;

/// What the layout needs of a support at its spring: its trace in the plane of the cross section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringJet {
    /// The curvature of the trace at the spring, positive where it bends towards the centre of the ball: 0 on a plane,
    /// the inverse radius of a circle of a cylinder whose inside holds the ball, its negative where the ball sits
    /// outside.
    pub curvature: f64,
    /// The rate of that curvature by the arc length, in the direction in which the cross section runs at the spring
    /// (from A towards B). 0 for a line or a circle, the traces of the supports a blend folds on.
    pub rate: f64,
}

/// Why a curvature-continuous section has no layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayoutError {
    /// Newton finds no lengths above 0 and no curvature of the middle above 0: a support curves towards the band about
    /// as tightly as the middle would, or the springs do not span a turn. No section at the place.
    NoLayout,
}

/// A node of the section in its plane: a spring or a joint, with what the pieces meet there.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Node {
    /// The point, in the coordinates of the plane about the centre of the ball.
    point: Vec2,
    /// The unit tangent, in the direction from A towards B.
    tangent: Vec2,
    /// The curvature, positive towards the centre (to the left of the tangent).
    curvature: f64,
    /// The rate of the curvature by the arc length.
    rate: f64,
}

impl Node {
    /// The value and the derivatives by the arc length up to the third, as vectors of the plane: the point, the
    /// tangent t, κ · n and κ′ · n − κ² · t, n the normal to the left of t.
    fn jet(&self) -> [Vec2; 4] {
        let normal = self.tangent.perpendicular();
        [
            self.point,
            self.tangent,
            normal * self.curvature,
            normal * self.rate - self.tangent * (self.curvature * self.curvature),
        ]
    }
}

/// The curvature-continuous cross section at one place: the plane, the springs and the joints with their jets, the
/// lengths of the pieces, and how far the curve reaches beyond the springs.
///
/// Invariant: `x` and `y` are perpendicular unit vectors; the lengths of the transitions and the curvature of the
/// middle are positive; the middle has a length above the sliver of [`MIDDLE_SLIVER`] or none, and then both joints
/// are one node; 0 ≤ `reach` ≤ [`CURVATURE_REACH`]; the pieces over the reach form a regular B-spline. Established by
/// [`CurvatureArc::layout`], narrowed by [`CurvatureArc::within`], kept by [`CurvatureArc::transformed`].
///
/// # Cost
/// 304 bytes, `Copy` (measured by `the_size_of_a_curvature_section`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureArc {
    /// The centre of the ball, the origin of the plane.
    centre: Vec3,
    /// The unit direction from the centre to the spring A.
    x: Vec3,
    /// The unit direction of the plane perpendicular to `x` on the side of the spring B.
    y: Vec3,
    /// The spring A, the joints J₀ and J₁, and the spring B.
    nodes: [Node; 4],
    /// The lengths of the first transition, of the middle (0 where it is dropped) and of the second transition.
    lengths: [f64; 3],
    /// Whether the rate of the curvature is continuous too: pieces of degree 7.
    g3: bool,
    /// How far the curve reaches beyond each spring, as a share of the length of the transition there.
    reach: f64,
}

/// The integrals of a transition over its share ξ ∈ [0, 1], with φ(ξ) = h + σ · L · (k ξ + (κ − k) ξ² / 2) its heading:
/// I = ∫ e(φ), K = ∫ e⊥(φ) · (k ξ + (κ − k) ξ² / 2) and M = ∫ e⊥(φ) · ξ² / 2, e(φ) = (cos φ, sin φ) and e⊥ its turn by
/// +90°. The end of the transition is its start plus σ · L · I; K and M are what its end moves by per length and per
/// curvature of the middle.
struct Transition {
    integral: Vec2,
    per_length: Vec2,
    per_curvature: Vec2,
}

/// The Gauss–Legendre rule of [`CURVATURE_LAYOUT_NODES`] nodes over [0, 1]: nodes and weights.
fn layout_rule() -> (Vec<f64>, Vec<f64>) {
    let (nodes, weights) = gauss_legendre(CURVATURE_LAYOUT_NODES);
    (
        nodes.iter().map(|x| (x + 1.0) / 2.0).collect(),
        weights.iter().map(|w| w / 2.0).collect(),
    )
}

/// The index of the piece of `pieces` that holds the place v: the first that does not end before it, the last beyond
/// the end; at a break both pieces agree.
fn piece_of(pieces: &[Segment<Vec2>], v: f64) -> usize {
    pieces
        .iter()
        .position(|p| {
            compare_exact(
                v,
                p.range().1,
                "a place against the break of a piece, where both pieces agree",
            ) != Ordering::Greater
        })
        .unwrap_or(pieces.len() - 1)
}

/// The integrals of [`Transition`] for the heading `heading` at the spring, the direction `sign` (+1 from A forward,
/// −1 from B backward), the curvature `k` of the support, the curvature `kappa` of the middle and the length.
fn transition(rule: &(Vec<f64>, Vec<f64>), heading: f64, sign: f64, k: f64, kappa: f64, length: f64) -> Transition {
    let mut out = Transition {
        integral: Vec2::ZERO,
        per_length: Vec2::ZERO,
        per_curvature: Vec2::ZERO,
    };
    for (&xi, &w) in rule.0.iter().zip(&rule.1) {
        let turned = k * xi + (kappa - k) * xi * xi / 2.0;
        let (sin, cos) = sin_cos(heading + sign * length * turned);
        let (e, normal) = (Vec2::new(cos, sin), Vec2::new(-sin, cos));
        out.integral = out.integral + e * w;
        out.per_length = out.per_length + normal * (w * turned);
        out.per_curvature = out.per_curvature + normal * (w * xi * xi / 2.0);
    }
    out
}

impl CurvatureArc {
    /// The layout of the section between the springs `springs` of the ball with the centre `centre`, for the traces
    /// `jets` of the supports there, the share `shape` of the turn that the transitions take, and with `g3` the rate
    /// of the curvature continuous: see the module.
    ///
    /// # Parameters
    /// - `centre`: the centre C of the ball.
    /// - `springs`: the springs A and B, where the ball touches the supports.
    /// - `jets`: the traces of the supports at A and at B.
    /// - `shape`: the share of the turn θ that the transitions take together.
    /// - `g3`: whether the pieces meet the rate of the curvature at the springs and the joints too.
    ///
    /// # Returns
    /// The section, with its reach at [`CURVATURE_REACH`] or narrowed to keep the curve regular.
    ///
    /// # Preconditions
    /// Finite jets; 0 < shape ≤ 1.
    ///
    /// # Errors
    /// [`LayoutError::NoLayout`] where the springs do not span a turn in (0, π) about the centre, where Newton does not
    /// converge, where a length of a transition is not above the linear resolution or the curvature of the middle not
    /// above the parameter resolution over the size of the ball, or where the curve of the band itself is not a
    /// regular B-spline.
    ///
    /// # Cost
    /// Newton on three unknowns, a few steps of two transitions over [`CURVATURE_LAYOUT_NODES`] nodes each, and the
    /// curve once to check it: some hundreds of sines and cosines and a few allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurvatureArc, SpringJet, curvature_spring_ratio};
    /// use pm_numerics::Vec3;
    ///
    /// // The corner of two perpendicular planes, springs 1 from the corner: the middle has the radius 1 / q(shape).
    /// let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// let springs = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    /// let arc = CurvatureArc::layout(Vec3::ZERO, springs, [plane; 2], 0.5, false).expect("a right angle has a layout");
    /// assert!((arc.middle_radius() * curvature_spring_ratio(0.5) - 1.0).abs() < 1e-12);
    /// ```
    pub fn layout(
        centre: Vec3,
        springs: [Vec3; 2],
        jets: [SpringJet; 2],
        shape: f64,
        g3: bool,
    ) -> Result<CurvatureArc, LayoutError> {
        let (a, b) = (springs[0] - centre, springs[1] - centre);
        let x = a.normalized().ok_or(LayoutError::NoLayout)?;
        let y = b.perpendicular_to(x).normalized().ok_or(LayoutError::NoLayout)?;
        let (r0, b2) = (a.length(), Vec2::new(b.dot(x), b.dot(y)));
        let turn = atan2(b2.y, b2.x);
        let size = (r0 + b2.length()) / 2.0;
        let start = Vec2::new(r0, 0.0);
        let headings = [FRAC_PI_2, FRAC_PI_2 + turn];
        let [k0, k1] = [jets[0].curvature, jets[1].curvature];
        let rule = layout_rule();
        // G = κ (J₀ − J₁) + m₀ − m₁ and the turn of the transitions less shape · θ, with their Jacobian by L₀, L₁, κ.
        let system = |u: &[f64; 3]| {
            let [l0, l1, kappa] = *u;
            let first = transition(&rule, headings[0], 1.0, k0, kappa, l0);
            let second = transition(&rule, headings[1], -1.0, k1, kappa, l1);
            let (j0, j1) = (start + first.integral * l0, b2 - second.integral * l1);
            let (h0, h1) = (
                headings[0] + l0 * (k0 + kappa) / 2.0,
                headings[1] - l1 * (k1 + kappa) / 2.0,
            );
            let ((s0, c0), (s1, c1)) = (sin_cos(h0), sin_cos(h1));
            let (e0, e1) = (Vec2::new(c0, s0), Vec2::new(c1, s1));
            let gap = (j0 - j1) * kappa + e0.perpendicular() - e1.perpendicular();
            let turned = l0 * (k0 + kappa) / 2.0 + l1 * (k1 + kappa) / 2.0 - shape * turn;
            // ∂J₀/∂L₀ = I₀ + L₀ K₀, ∂J₁/∂L₁ = −I₁ + L₁ K₁, ∂Jᵢ/∂κ = Lᵢ² Mᵢ; ∂mᵢ/∂hᵢ = −e(hᵢ).
            let d_l0 = (first.integral + first.per_length * l0) * kappa - e0 * ((k0 + kappa) / 2.0);
            let d_l1 = (second.integral - second.per_length * l1) * kappa - e1 * ((k1 + kappa) / 2.0);
            let d_kappa = (j0 - j1) + (first.per_curvature * (l0 * l0) - second.per_curvature * (l1 * l1)) * kappa
                - e0 * (l0 / 2.0)
                - e1 * (l1 / 2.0);
            (
                [gap.x, gap.y, turned],
                [
                    [d_l0.x, d_l1.x, d_kappa.x],
                    [d_l0.y, d_l1.y, d_kappa.y],
                    [(k0 + kappa) / 2.0, (k1 + kappa) / 2.0, (l0 + l1) / 2.0],
                ],
            )
        };
        match classify(turn * size, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(LayoutError::NoLayout),
        }
        let circle = shape * turn * size;
        let [l0, l1, kappa] = Newton::solve(
            system,
            [circle, circle, 1.0 / size],
            [0.0; 3],
            [f64::INFINITY; 3],
            CORRECTOR_TARGET / size,
        )
        .map_err(|_| LayoutError::NoLayout)?;
        let positive = |value: f64, tol: f64| classify(value, tol) == Comparison::Greater;
        if !positive(l0, LINEAR_RESOLUTION)
            || !positive(l1, LINEAR_RESOLUTION)
            || !positive(kappa * size, PARAMETER_RESOLUTION)
        {
            return Err(LayoutError::NoLayout);
        }
        let first = transition(&rule, headings[0], 1.0, k0, kappa, l0);
        let second = transition(&rule, headings[1], -1.0, k1, kappa, l1);
        let joint = |point: Vec2, heading: f64| {
            let (sin, cos) = sin_cos(heading);
            Node {
                point,
                tangent: Vec2::new(cos, sin),
                curvature: kappa,
                rate: 0.0,
            }
        };
        let spring = |point: Vec2, heading: f64, jet: SpringJet| Node {
            curvature: jet.curvature,
            rate: jet.rate,
            ..joint(point, heading)
        };
        let middle = (1.0 - shape) * turn / kappa;
        let band = l0 + middle + l1;
        let j1 = joint(b2 - second.integral * l1, headings[1] - l1 * (k1 + kappa) / 2.0);
        // A middle within the sliver of the band is dropped: the first transition ends at the second joint, which lies
        // within that sliver of the first.
        let (j0, middle) = match classify(middle, MIDDLE_SLIVER * band) {
            Comparison::Greater => (
                joint(start + first.integral * l0, headings[0] + l0 * (k0 + kappa) / 2.0),
                middle,
            ),
            Comparison::Less | Comparison::Within => (j1, 0.0),
        };
        let arc = CurvatureArc {
            centre,
            x,
            y,
            nodes: [
                spring(start, headings[0], jets[0]),
                j0,
                j1,
                spring(b2, headings[1], jets[1]),
            ],
            lengths: [l0, middle, l1],
            g3,
            reach: CURVATURE_REACH,
        };
        arc.within(|_| true).ok_or(LayoutError::NoLayout)
    }

    /// The radius of the middle arc, 1/κ.
    ///
    /// # Cost
    /// O(1).
    pub fn middle_radius(&self) -> f64 {
        1.0 / self.nodes[1].curvature
    }

    /// The lengths of the first transition, of the middle arc (0 where the transitions meet) and of the second
    /// transition, in v.
    ///
    /// # Cost
    /// O(1).
    pub fn lengths(&self) -> [f64; 3] {
        self.lengths
    }

    /// The length T of the band in v: the sum of the lengths of the pieces.
    fn band(&self) -> f64 {
        self.lengths.iter().sum()
    }

    /// The places v of the springs A and B: ∓T/2.
    ///
    /// # Cost
    /// O(1).
    pub fn contact_places(&self) -> (f64, f64) {
        let half = self.band() / 2.0;
        (-half, half)
    }

    /// The range of v that the curve covers: the band and the reach beyond each spring.
    ///
    /// # Cost
    /// O(1).
    pub fn place_range(&self) -> (f64, f64) {
        let (a, b) = self.contact_places();
        (a - self.reach * self.lengths[0], b + self.reach * self.lengths[2])
    }

    /// How far the curve reaches beyond each spring, as a share of the length of the transition there.
    ///
    /// # Cost
    /// O(1).
    pub fn reach(&self) -> f64 {
        self.reach
    }

    /// The point of the plane in space.
    fn lifted(&self, q: Vec2) -> Vec3 {
        self.centre + self.x * q.x + self.y * q.y
    }

    /// The pieces of the curve in the plane, over the band: the Hermite polynomials between the jets of the nodes,
    /// each over its interval of v. Two where the middle is dropped, three otherwise.
    fn plane_pieces(&self) -> Vec<Segment<Vec2>> {
        let derivatives = if self.g3 { 4 } else { 3 };
        let (lo, _) = self.contact_places();
        let breaks = [
            lo,
            lo + self.lengths[0],
            lo + self.lengths[0] + self.lengths[1],
            lo + self.band(),
        ];
        let piece = |from: usize, to: usize, a: f64, b: f64| {
            Segment::hermite(
                a,
                b,
                &self.nodes[from].jet()[..derivatives],
                &self.nodes[to].jet()[..derivatives],
            )
        };
        if self.has_middle() {
            vec![
                piece(0, 1, breaks[0], breaks[1]),
                piece(1, 2, breaks[1], breaks[2]),
                piece(2, 3, breaks[2], breaks[3]),
            ]
        } else {
            vec![piece(0, 2, breaks[0], breaks[1]), piece(2, 3, breaks[1], breaks[3])]
        }
    }

    /// Whether the middle arc has a length of its own.
    fn has_middle(&self) -> bool {
        compare_exact(
            self.lengths[1],
            0.0,
            "the length of the middle, set to 0 exactly where the layout drops it",
        ) == Ordering::Greater
    }

    /// The pieces of the curve in space over the place range with the reach `reach`, the end pieces continued beyond
    /// the springs ([`Segment::continued_over`]).
    fn pieces_over(&self, reach: f64) -> Vec<Segment<Vec3>> {
        let mut plane = self.plane_pieces();
        let last = plane.len() - 1;
        let (a0, b0) = plane[0].range();
        plane[0] = plane[0].continued_over(a0 - reach * self.lengths[0], b0);
        let (a1, b1) = plane[last].range();
        plane[last] = plane[last].continued_over(a1, b1 + reach * self.lengths[2]);
        plane
            .iter()
            .map(|p| {
                let (a, b) = p.range();
                let points: Vec<Vec3> = (0..=p.degree()).map(|k| self.lifted(p.points[k])).collect();
                Segment::polynomial(a, b, &points)
            })
            .collect()
    }

    /// The multiplicity of the inner knots: the degree less 2 for a join C2, less 3 for C3 with `g3`.
    fn multiplicity(&self) -> usize {
        if self.g3 { 4 } else { 3 }
    }

    /// The curve over the reach `reach` as a B-spline, if it is regular.
    fn curve_over(&self, reach: f64) -> Option<NurbsCurve> {
        NurbsCurve::from_joined_pieces(&self.pieces_over(reach), self.multiplicity()).ok()
    }

    /// The section with its reach narrowed so that its curve over the reach is a regular B-spline whose every control
    /// point satisfies `keep`, e.g. lies off the axis of a rotation that sweeps it: the largest reach up to the present
    /// one that does, found by halving it [`CONIC_REACH_HALVINGS`] times where it does not, as for a conic; empty where
    /// the band alone does not.
    ///
    /// # Preconditions
    /// The control points satisfy `keep` the less, the farther the reach.
    ///
    /// # Cost
    /// Up to [`CONIC_REACH_HALVINGS`] times the curve over a reach.
    pub fn within(&self, keep: impl Fn(Vec3) -> bool) -> Option<CurvatureArc> {
        let holds = |reach: f64| {
            self.curve_over(reach)
                .is_some_and(|curve| curve.points().iter().all(|p| keep(*p)))
        };
        if holds(self.reach) {
            return Some(*self);
        }
        if !holds(0.0) {
            return None;
        }
        let (mut near, mut far) = (0.0, self.reach);
        for _ in 0..CONIC_REACH_HALVINGS {
            let middle = (near + far) / 2.0;
            if holds(middle) {
                near = middle;
            } else {
                far = middle;
            }
        }
        Some(CurvatureArc { reach: near, ..*self })
    }

    /// The curve as a B-spline over the place v ([`CurvatureArc::place_range`]): quintic joined C2, septic joined C3
    /// with `g3`.
    ///
    /// # Cost
    /// One B-spline of 12 control points (16 with `g3`, one piece fewer without a middle) on the heap.
    pub fn curve(&self) -> Curve {
        Curve::Nurbs(Arc::new(self.curve_over(self.reach).expect(
            "the curve over the reach of a section is regular, as its layout and its narrowing established",
        )))
    }

    /// The point at the place v: the piece of v, the end pieces continued beyond the springs.
    ///
    /// # Cost
    /// The Hermite pieces of the band and one evaluation.
    pub fn point(&self, v: f64) -> Vec3 {
        let pieces = self.plane_pieces();
        self.lifted(pieces[piece_of(&pieces, v)].value(v))
    }

    /// The section moved by the rigid motion `t`.
    ///
    /// # Preconditions
    /// `t` is a rigid motion.
    ///
    /// # Cost
    /// O(1).
    pub fn transformed(&self, t: &Transform) -> CurvatureArc {
        CurvatureArc {
            centre: t.apply_point(self.centre),
            x: t.apply_vector(self.x),
            y: t.apply_vector(self.y),
            ..*self
        }
    }

    /// The place v where the ray from the centre of the ball through `p`, projected into the plane, meets the curve
    /// within its range: on the band first, else on the reach beyond either spring; empty where it meets it nowhere.
    /// The curve turns monotonically about the centre over the band, so the ray meets it there once. A place whose
    /// point lies within the target of the corrector of the line of the ray counts as on it.
    ///
    /// # Cost
    /// A root search over the pieces ([`Roots::find_in`]).
    fn ray_place(&self, p: Vec3) -> Option<f64> {
        let d = p - self.centre;
        let direction = Vec2::new(d.dot(self.x), d.dot(self.y)).normalized()?;
        let pieces = self.plane_pieces();
        let at = |v: f64| {
            let (point, slope) = pieces[piece_of(&pieces, v)].value_and_derivative(v);
            (point.cross(direction), slope.cross(direction))
        };
        let (lo, hi) = self.place_range();
        let (a, b) = self.contact_places();
        // A point of the curve on the line of the ray, on the side of the ray rather than behind the centre.
        let on_ray = |v: f64| {
            compare_exact(
                pieces[piece_of(&pieces, v)].value(v).dot(direction),
                0.0,
                "the side of the centre a point on the line of the ray lies on, a length far from zero on the curve",
            ) == Ordering::Greater
        };
        let at_target = |f: f64| classify(f, CORRECTOR_TARGET) == Comparison::Within;
        [(a, b), (lo, a), (b, hi)].into_iter().find_map(|(s, t)| {
            let (fs, ft) = (at(s), at(t));
            let root = if at_target(fs.0) {
                Some(s)
            } else if at_target(ft.0) {
                Some(t)
            } else if Roots::brackets(fs.0, ft.0) {
                Roots::find_in_from(at, (s, fs), (t, ft), CORRECTOR_TARGET).ok()
            } else {
                None
            };
            root.filter(|&v| on_ray(v))
        })
    }

    /// The place v of the point `p` of the curve, where the ray from the centre through it meets the curve; a point off
    /// the curve within a tolerance gives the place of a point of the curve near it. The ends of the range where the ray
    /// meets the curve nowhere: the nearer spring's side by the side of the ray.
    ///
    /// # Preconditions
    /// `p` lies on the curve or near it, within its range.
    ///
    /// # Cost
    /// A root search over the pieces.
    pub fn place_of(&self, p: Vec3) -> f64 {
        self.ray_place(p).unwrap_or_else(|| {
            let (lo, hi) = self.place_range();
            let d = p - self.centre;
            match compare_exact(
                d.dot(self.y),
                0.0,
                "the side of the axis towards the spring A, either at zero",
            ) {
                Ordering::Greater => hi,
                Ordering::Less | Ordering::Equal => lo,
            }
        })
    }

    /// The signed distance of `x` beyond the curve, seen from the centre of the ball, in the plane of the section:
    /// along the ray from the centre through x (projected into the plane), the distance of x from the centre less that
    /// of the point where the ray meets the curve. Positive beyond the curve, negative on the side of the centre. Where
    /// the ray meets the curve nowhere within its range, the distance from the line of the springs away from the
    /// centre, as on a chord.
    ///
    /// # Preconditions
    /// The section has been moved to the place of `x` ([`CurvatureArc::transformed`]).
    ///
    /// # Cost
    /// A root search over the pieces.
    pub fn beyond(&self, x: Vec3) -> f64 {
        let d = x - self.centre;
        let radial = (d - self.x.cross(self.y) * d.dot(self.x.cross(self.y))).length();
        match self.ray_place(x) {
            Some(v) => radial - (self.point(v) - self.centre).length(),
            None => {
                let (a, b) = (self.lifted(self.nodes[0].point), self.lifted(self.nodes[3].point));
                let middle = (a + b) * 0.5;
                let along = (b - a).normalized().expect("the springs of a section differ");
                let away = (middle - self.centre)
                    .perpendicular_to(along)
                    .normalized()
                    .expect("the centre of a section lies off the line of its springs");
                (x - middle).dot(away)
            }
        }
    }

    /// The point of the middle place v = 0, the shoulder of the section.
    ///
    /// # Cost
    /// As [`CurvatureArc::point`].
    pub fn shoulder(&self) -> Vec3 {
        self.point(0.0)
    }

    /// How far from a spring the section stays within `tol` of the trace of its support: the touch of the order one
    /// above the last the pieces meet ([`nth_order_reach`]). Without `g3` the third order, with the difference of the
    /// rates of the curvature of the section and of the trace at the spring; with `g3` the fourth, with the second rate
    /// of the curvature of the section against 0, that of a line or a circle, the traces of the supports a section
    /// folds on. The larger of the two springs, the flatter touch, as the reach of a chain takes its flattest section.
    ///
    /// # Preconditions
    /// `tol` ≥ 0.
    ///
    /// # Cost
    /// The derivatives of the two end pieces at the springs.
    pub fn touch_reach(&self, tol: f64) -> f64 {
        let pieces = self.plane_pieces();
        let last = pieces.len() - 1;
        let at_spring = |index: usize, v: f64, node: &Node| {
            // The derivatives by v at the spring, where the speed is 1 and the second derivative normal to the tangent.
            let mut derivatives = [Vec2::ZERO; 5];
            let mut piece = pieces[index];
            for derivative in &mut derivatives {
                *derivative = piece.value(v);
                piece = piece.hodograph();
            }
            if self.g3 {
                // κ″ = r″ × r‴ + r′ × r⁗ where |r′| = 1 and r′ · r″ = 0, r′ · r‴ = −κ².
                let second = derivatives[2].cross(derivatives[3]) + derivatives[1].cross(derivatives[4]);
                nth_order_reach(4, second, tol)
            } else {
                // κ′ = r′ × r‴ where |r′| = 1 and r′ · r″ = 0.
                nth_order_reach(3, derivatives[1].cross(derivatives[3]) - node.rate, tol)
            }
        };
        let (a, b) = self.contact_places();
        larger_exact(
            at_spring(0, a, &self.nodes[0]),
            at_spring(last, b, &self.nodes[3]),
            "the reaches of the two springs, the larger of which is the flatter touch; a tie changes nothing",
        )
    }
}

/// q(shape): the ratio of the radius of the spring ball to the radius of the middle arc on a right-angled wedge of
/// planes, the inverse of the middle radius that the layout gives there with springs 1 from the corner. A feature
/// gives the radius r of the middle at a right angle, and the ball of the section is that of r · q(shape): 1.080 at the
/// shape 0.1, 1.416 at 0.5 and 1.870 at 1, growing with the shape.
///
/// # Preconditions
/// 0 < `shape` ≤ 1.
///
/// # Cost
/// One layout.
///
/// # Examples
/// ```
/// use pm_geometry::curvature_spring_ratio;
///
/// assert!((curvature_spring_ratio(0.5) - 1.416).abs() < 1e-3);
/// ```
pub fn curvature_spring_ratio(shape: f64) -> f64 {
    let plane = SpringJet {
        curvature: 0.0,
        rate: 0.0,
    };
    let springs = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    let arc = CurvatureArc::layout(Vec3::ZERO, springs, [plane; 2], shape, false)
        .expect("a right angle between planes has a layout for every shape");
    1.0 / arc.middle_radius()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::eval::CurveEval;

    const PLANE: SpringJet = SpringJet {
        curvature: 0.0,
        rate: 0.0,
    };

    /// The springs of the ball of radius 1 about the origin whose contact points turn by `turn`: (1, 0, 0) and
    /// (cos turn, sin turn, 0).
    fn springs(turn: f64) -> [Vec3; 2] {
        let (sin, cos) = sin_cos(turn);
        [Vec3::new(1.0, 0.0, 0.0), Vec3::new(cos, sin, 0.0)]
    }

    fn wedge(turn: f64, jets: [SpringJet; 2], shape: f64, g3: bool) -> CurvatureArc {
        CurvatureArc::layout(Vec3::ZERO, springs(turn), jets, shape, g3).expect("a layout")
    }

    /// The signed curvature and its rate by the arc length of a piece at v, from its derivatives: κ = r′ × r″ / |r′|³.
    fn curvature_of(piece: &Segment<Vec2>, v: f64) -> (f64, f64) {
        let first = piece.hodograph();
        let second = first.hodograph();
        let third = second.hodograph();
        let (d1, d2, d3) = (first.value(v), second.value(v), third.value(v));
        let speed = d1.length();
        let kappa = d1.cross(d2) / (speed * speed * speed);
        // dκ/dt = (r′ × r‴) / |r′|³ − 3 κ (r′ · r″) / |r′|², by the arc length over the speed.
        let rate = (d1.cross(d3) / (speed * speed * speed) - 3.0 * kappa * d1.dot(d2) / (speed * speed)) / speed;
        (kappa, rate)
    }

    #[test]
    fn the_spring_ratio_has_the_values_of_the_earlier_application_and_grows_with_the_shape() {
        for (shape, q) in [(0.1, 1.080), (0.5, 1.416), (1.0, 1.870)] {
            assert!((curvature_spring_ratio(shape) - q).abs() < 5e-4, "q({shape})");
        }
        let ratios: Vec<f64> = (1..=10).map(|i| curvature_spring_ratio(f64::from(i) / 10.0)).collect();
        assert!(ratios.windows(2).all(|w| w[0] < w[1]) && ratios[0] > 1.0);
        // The middle of the layout of springs 1 from the corner of a right angle has the radius 1 / q.
        let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, false);
        assert!((arc.middle_radius() * curvature_spring_ratio(0.5) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_middle_of_a_wedge_of_sixty_degrees_is_a_twentieth_wider_than_at_a_right_angle() {
        // Faces at 60° turn the section by 120°; the ball of r · q(0.5) has the middle radius 1.05 · r there.
        let q = curvature_spring_ratio(0.5);
        let arc = CurvatureArc::layout(
            Vec3::ZERO,
            springs(2.0 * PI / 3.0).map(|p| p * q),
            [PLANE; 2],
            0.5,
            false,
        )
        .expect("a layout");
        assert!((arc.middle_radius() - 1.053).abs() < 1e-3, "{}", arc.middle_radius());
    }

    #[test]
    fn the_section_is_curvature_continuous_at_its_springs_and_joints_and_turns_by_the_shape_in_its_transitions() {
        let cylinder = SpringJet {
            curvature: 1.0 / 3.0,
            rate: 0.0,
        };
        let convex = SpringJet {
            curvature: -0.5,
            rate: 0.0,
        };
        for (jets, shape) in [([PLANE; 2], 0.5), ([cylinder, PLANE], 0.3), ([convex, cylinder], 0.8)] {
            let arc = wedge(PI / 2.0, jets, shape, false);
            let pieces = arc.plane_pieces();
            assert_eq!(pieces.len(), 3);
            let (a, b) = arc.contact_places();
            // At the springs the curvature of the trace of the support.
            assert!((curvature_of(&pieces[0], a).0 - jets[0].curvature).abs() < 1e-12);
            assert!((curvature_of(&pieces[2], b).0 - jets[1].curvature).abs() < 1e-12);
            // At the joints the curvature of the middle from both sides.
            let kappa = 1.0 / arc.middle_radius();
            for i in 0..2 {
                let at = pieces[i].range().1;
                assert!((curvature_of(&pieces[i], at).0 - kappa).abs() < 1e-12);
                assert!((curvature_of(&pieces[i + 1], at).0 - kappa).abs() < 1e-12);
            }
            // The tangent turns by shape · θ over both transitions together.
            let heading = |p: &Segment<Vec2>, v: f64| {
                let d = p.hodograph().value(v);
                atan2(d.y, d.x)
            };
            let first = heading(&pieces[0], pieces[0].range().1) - heading(&pieces[0], a);
            let second = heading(&pieces[2], b) - heading(&pieces[2], pieces[2].range().0);
            assert!((first + second - shape * PI / 2.0).abs() < 1e-9, "{jets:?}");
        }
    }

    #[test]
    fn with_g3_the_rate_of_the_curvature_is_continuous_too_and_the_curve_is_a_septic() {
        let rising = SpringJet {
            curvature: 0.1,
            rate: 0.2,
        };
        let arc = wedge(PI / 2.0, [rising, PLANE], 0.5, true);
        let pieces = arc.plane_pieces();
        assert_eq!(pieces[0].degree(), 7);
        let (a, b) = arc.contact_places();
        let (k, rate) = curvature_of(&pieces[0], a);
        assert!((k - 0.1).abs() < 1e-12 && (rate - 0.2).abs() < 1e-11, "{k} {rate}");
        assert!(curvature_of(&pieces[2], b).1.abs() < 1e-11);
        for i in 0..2 {
            let at = pieces[i].range().1;
            assert!(curvature_of(&pieces[i], at).1.abs() < 1e-11 && curvature_of(&pieces[i + 1], at).1.abs() < 1e-11);
        }
        let Curve::Nurbs(curve) = arc.curve() else {
            panic!("a B-spline");
        };
        assert_eq!(curve.knots().degree(), 7);
        // Without g3 the quintic joined C2 of a traced curve.
        let Curve::Nurbs(quintic) = wedge(PI / 2.0, [rising, PLANE], 0.5, false).curve() else {
            panic!("a B-spline");
        };
        assert_eq!(quintic.c2_quintic_layout(), Ok(()));
    }

    #[test]
    fn the_curve_is_its_pieces_and_continues_them_beyond_the_springs() {
        let bent = SpringJet {
            curvature: -0.2,
            rate: 0.0,
        };
        let arc = wedge(2.0, [PLANE, bent], 0.6, false);
        let curve = arc.curve();
        let (lo, hi) = arc.place_range();
        let (a, b) = arc.contact_places();
        assert!(lo < a && b < hi && (b - a - arc.lengths().iter().sum::<f64>()).abs() < 1e-15);
        for i in 0..=20 {
            let v = lo + (hi - lo) * f64::from(i) / 20.0;
            assert!(curve.eval(v).dist(arc.point(v)) < 1e-12, "at {v}");
        }
        assert!(arc.point(a).dist(springs(2.0)[0]) < 1e-15 && arc.point(b).dist(springs(2.0)[1]) < 1e-12);
    }

    #[test]
    fn a_symmetric_wedge_gives_a_symmetric_section_and_shape_one_two_pieces() {
        let arc = wedge(1.2, [PLANE; 2], 0.4, false);
        let [l0, _, l1] = arc.lengths();
        assert!((l0 - l1).abs() < 1e-12);
        let full = wedge(1.2, [PLANE; 2], 1.0, false);
        assert_eq!(full.lengths()[1], 0.0);
        assert_eq!(full.plane_pieces().len(), 2);
        let (a, b) = full.contact_places();
        let pieces = full.plane_pieces();
        let at = pieces[0].range().1;
        assert!((curvature_of(&pieces[0], at).0 - curvature_of(&pieces[1], at).0).abs() < 1e-12);
        assert!(full.point(a).dist(springs(1.2)[0]) < 1e-15 && full.point(b).dist(springs(1.2)[1]) < 1e-12);
    }

    #[test]
    fn a_support_that_curves_towards_the_band_more_tightly_than_the_middle_has_no_layout() {
        let tight = SpringJet {
            curvature: 4.0,
            rate: 0.0,
        };
        assert_eq!(
            CurvatureArc::layout(Vec3::ZERO, springs(PI / 2.0), [tight, PLANE], 0.5, false),
            Err(LayoutError::NoLayout)
        );
        // Springs that turn by nothing span no section.
        assert_eq!(
            CurvatureArc::layout(Vec3::ZERO, springs(0.0), [PLANE; 2], 0.5, false),
            Err(LayoutError::NoLayout)
        );
    }

    #[test]
    fn the_place_of_a_point_inverts_the_curve_and_beyond_tells_the_sides() {
        let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, false).transformed(&Transform::from_translation(Vec3::Z));
        let (lo, hi) = arc.place_range();
        let (a, b) = arc.contact_places();
        let centre = Vec3::Z;
        for i in 0..=10 {
            let v = lo + (hi - lo) * f64::from(i) / 10.0;
            let p = arc.point(v);
            // The ray is met to the target of the corrector, at a speed of about 1.
            assert!((arc.place_of(p) - v).abs() < 2.0 * CORRECTOR_TARGET, "at {v}");
            assert!(arc.beyond(p).abs() < 2.0 * CORRECTOR_TARGET);
            if (a..=b).contains(&v) {
                assert!(arc.beyond(centre + (p - centre) * 1.01) > 0.0);
                assert!(arc.beyond(centre + (p - centre) * 0.99) < 0.0);
            }
        }
    }

    #[test]
    fn the_touch_of_a_curvature_continuous_section_reaches_farther_than_that_of_its_ball() {
        let tol = 1e-6;
        for g3 in [false, true] {
            let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, g3);
            let reach = arc.touch_reach(tol);
            assert!(
                reach.is_finite() && reach > pm_numerics::second_order_reach(1.0, tol),
                "g3 {g3}: {reach}"
            );
            // Within the reach the section stays within the tolerance of the plane x = 1 of the spring (1, 0).
            let (a, _) = arc.contact_places();
            let p = arc.point(a + reach / 2.0);
            assert!((p.x - 1.0).abs() < tol, "g3 {g3}");
        }
    }

    #[test]
    fn the_size_of_a_curvature_section() {
        assert_eq!(std::mem::size_of::<CurvatureArc>(), 304);
    }
}
