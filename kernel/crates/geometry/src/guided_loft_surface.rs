//! The guided loft surface: S(u, v) = P′(v) + M(v) · (L(u, v) − P(v)), a loft surface L ([`LoftSurface`]) moved at
//! each v by the similarity that carries two anchors P and Q of its curve at v onto their targets P′ and Q′:
//! M = s · R with the scale s = |Q′ − P′| / |Q − P| and R the rotation of least angle that turns Q − P into the
//! direction of Q′ − P′, about their cross product. With D = Q − P and E = Q′ − P′, M x = [(D · E) x + k × x + (k · x)
//! k / (|D| |E| + D · E)] / |D|², k = D × E: M D = E, and M is the identity where E = D.
//!
//! - **Ends** ([`LoftGuidance::Ends`]): the anchors are the ends of the pieces, P(v) = L(0, v) and Q(v) = L(1, v); an
//!   end with a guide goes onto it, one without stays where the sections put it. The side edges of the loft follow the
//!   guides, and a piece between them keeps the shape the sections give it at v: a segment stays a segment, an arc an
//!   arc.
//! - **Ring** ([`LoftGuidance::Ring`]): a ring guided at one point, whose piece runs from the guide around to it, so
//!   that both ends are one anchor. The second anchor is the spine c(v) = Σⱼ Lⱼ(v) · cⱼ through the centres of the
//!   rings, its target lifted along n(v) = Σⱼ Lⱼ(v) · nⱼ, the normals of the sections, by the part of the move of the
//!   guided end along it: c′ = c + ((P′ − P) · n) n / |n|². The ring keeps its plane, lifts with the guide, and scales
//!   and turns in its plane about its centre.
//!
//! A guide runs with v by the weights of the loft: its parameter t(v) = Σⱼ Lⱼ(v) · tⱼ with tⱼ where it meets section j,
//! and the target P′(v) = G(t(v)) − Σⱼ Lⱼ(v) · eⱼ, where eⱼ = G(tⱼ) − P(vⱼ) is how far the guide misses the section, a
//! rounding within the tolerance of the loft. So every target is its anchor at the nodes, M the identity there, and
//! the surface passes through the sections; the guide lies on it within its miss.
//!
//! Why a similarity: it keeps the shape of the curve at v, so that what the sections and the guides describe exactly
//! comes out exactly: two coaxial circles with meridian arcs as guides, one or two opposite each other, give a torus;
//! straight guides between the points of two sections give the ruled surface of the loft without them. Rejected: the
//! correction of a Coons patch, L + (1 − u) (P′ − P) + u (Q′ − Q), which shears a curved piece instead (a circle with
//! two guides opposite each other bulges near them and stays where it is between them), and one similarity for the
//! whole section, which cannot follow more than two guides.
//!
//! Why a type of its own: the loft and the guides stay exact, as the loft surface keeps its sections exact. The
//! similarity is written once on jets ([`Jet`]): over `f64` they give the derivatives up to
//! [`MAX_DERIVATIVE_ORDER`] by the rules of differentiation, over [`Range`] the enclosures of the value and of S_v over
//! a region, from which the box, the normal cone and the bounds of the derivatives follow by interval arithmetic and
//! shrink with the region. Nothing is sampled, and no solver runs in an evaluation.

use std::cmp::Ordering;
use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{
    BitHash, Box2, Box3, Jet, Jet3, JetScalar, Range, Transform, Vec2, Vec3, VectorSpace, compare_exact, composed,
    cross_of_ranges, is_sliver, larger_exact, same_parameter, smaller_exact, sqrt,
};

use crate::analytic_box::box3;
use crate::bernstein::cone_of;
use crate::curve::Curve;
use crate::curve_chain::CurveChain;
use crate::derivatives::{MAX_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::SurfaceEval;
use crate::line2::Line2;
use crate::loft_surface::{LoftBlend, LoftSurface};
use crate::normal_cone::NormalCone;
use crate::nurbs::Nurbs;
use crate::pcurve::PCurve;
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// The length of the jets of a point evaluation: the value and the derivatives up to [`MAX_DERIVATIVE_ORDER`].
/// Follows from it.
const POINT_JET: usize = MAX_DERIVATIVE_ORDER + 1;

/// The length of the jets of an enclosure over a region: the value and S_v, what the box, the normal cone and the
/// bounds of the derivatives need. Follows from them.
const ENCLOSURE_JET: usize = 2;

/// The most halvings in v of a region whose enclosure by interval arithmetic is unbounded
/// ([`GuidedLoftSurface::enclosures`]): over a whole face the chord of the similarity may turn so far that every
/// coordinate of it passes 0, and then |D|², which the similarity divides by, encloses 0 though it never is. Halving v
/// narrows the turn per piece; 6 halvings, 64 pieces, bound a chord that turns by less than a quarter turn per
/// sixty-fourth of the face, sixteen quarter turns over it, far beyond any guide that leaves a regular face. Depends on
/// nothing else.
const ENCLOSURE_HALVINGS: usize = 6;

/// The most halvings of the search for the v at which a guide reaches a parameter ([`parameter_of`]): each halves the
/// range of v, and 64 of them bring any range of finite numbers down to neighbouring ones, which the parameter
/// resolution stops long before. Follows from the 64 bits of a double.
const INVERSE_HALVINGS: usize = 64;

/// A guide of a loft: a chain of curves the side of the loft follows ([`CurveChain`], e.g. a line, an arc and a line
/// tangent to each other, or a single curve), and the parameter of the chain where it meets each section, in the order
/// of the sections. Between the sections the parameter runs by the weights of the loft, t(v) = Σⱼ Lⱼ(v) ·
/// tⱼ: for two sections in proportion to v.
///
/// Invariant: one parameter per section, strictly monotone along the sections. Established by the caller; the guided
/// loft surface asserts the count and [`LoftGuide::runs_monotone`] tells the rest.
///
/// # Cost
/// The chain (its curves cheap to clone) and a number per section.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftGuide {
    /// The chain of the guide, C1 in its parameter where its pieces join tangentially.
    pub chain: CurveChain,
    /// Per section the parameter of the chain where the guide meets it.
    pub parameters: Vec<f64>,
}

impl LoftGuide {
    /// The parameter of the chain as a function of v over the weights of `blend`, t(v) = Σⱼ Lⱼ(v) · tⱼ: a function of
    /// the knots of the weights with the coefficients summed.
    ///
    /// # Preconditions
    /// One parameter per node of `blend`.
    fn run(&self, blend: &LoftBlend) -> Nurbs<f64> {
        let weights = blend.weights();
        assert_eq!(
            self.parameters.len(),
            weights.len(),
            "a guide of a loft has a parameter per section"
        );
        let count = weights[0].points().len();
        let coefficients = (0..count)
            .map(|k| {
                self.parameters
                    .iter()
                    .zip(weights)
                    .fold(0.0, |sum, (&t, w)| sum + t * w.points()[k])
            })
            .collect();
        Nurbs::function(Arc::clone(weights[0].knots()), coefficients)
            .expect("the coefficients of the weights, one per basis function")
    }

    /// True if the parameter of the guide runs strictly one way over the loft, from the first node of `blend` to the
    /// last: the range of dt/dv there excludes 0. Always for two sections whose parameters differ; for more the
    /// interpolation may overshoot where the guide runs much faster between some sections than between others.
    ///
    /// # Parameters
    /// - `blend`: the weights of the loft.
    ///
    /// # Returns
    /// Whether the guide runs monotone; conservative, a range of the slope that holds 0 says no.
    ///
    /// # Preconditions
    /// One parameter per node of `blend`.
    ///
    /// # Cost
    /// The coefficients summed, O(sections²), and the hull of the slope per span.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveChain, Line, LoftBlend, LoftGuide};
    /// use pm_numerics::Vec3;
    ///
    /// let line = CurveChain::single(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 2.0);
    /// let blend = LoftBlend::new(&[0.0, 1.0, 2.0]);
    /// let even = LoftGuide { chain: line.clone(), parameters: vec![0.0, 1.0, 2.0] };
    /// let back = LoftGuide { chain: line, parameters: vec![0.0, 2.0, 1.0] };
    /// assert!(even.runs_monotone(&blend) && !back.runs_monotone(&blend));
    /// ```
    pub fn runs_monotone(&self, blend: &LoftBlend) -> bool {
        let nodes = blend.nodes();
        let slopes = self.run(blend).slope_range(nodes[0], nodes[nodes.len() - 1]);
        let side = |x: f64| compare_exact(x, 0.0, "a bound of the slope of the run of a guide against 0");
        side(slopes.lo()) == Ordering::Greater || side(slopes.hi()) == Ordering::Less
    }

    /// The same guide under the rigid motion `t`: the chain transformed, the parameters kept.
    fn transformed(&self, t: &Transform) -> LoftGuide {
        LoftGuide {
            chain: self.chain.transformed(t),
            parameters: self.parameters.clone(),
        }
    }
}

/// What the similarity of a guided loft carries onto its guides (see the module).
///
/// Invariant: `Ends` has at least one guide; `Ring` has one centre and one normal per section, the normals not zero and
/// pointing the same way along the loft, and belongs to a loft of whole rings. Established by the caller;
/// [`GuidedLoftSurface::new`] asserts it.
///
/// # Cost
/// Its guides and, for a ring, two vectors per section.
#[derive(Clone, Debug, PartialEq)]
pub enum LoftGuidance {
    /// The ends of the pieces at u = 0 and at u = 1, each onto its guide or, without one, kept.
    Ends {
        /// The guide of the end at u = 0.
        start: Option<LoftGuide>,
        /// The guide of the end at u = 1.
        end: Option<LoftGuide>,
    },
    /// A ring guided at the one point where its piece begins and ends, scaled and turned about its centre.
    Ring {
        /// The guide.
        guide: LoftGuide,
        /// Per section the centre of its ring.
        centres: Vec<Vec3>,
        /// Per section the normal of its plane, all pointing the same way along the loft.
        normals: Vec<Vec3>,
    },
}

impl LoftGuidance {
    /// The guides, in the order start, end; the one of a ring.
    pub fn guides(&self) -> Vec<&LoftGuide> {
        match self {
            LoftGuidance::Ends { start, end } => start.iter().chain(end.iter()).collect(),
            LoftGuidance::Ring { guide, .. } => vec![guide],
        }
    }

    /// The same guidance under the rigid motion `t`.
    fn transformed(&self, t: &Transform) -> LoftGuidance {
        match self {
            LoftGuidance::Ends { start, end } => LoftGuidance::Ends {
                start: start.as_ref().map(|g| g.transformed(t)),
                end: end.as_ref().map(|g| g.transformed(t)),
            },
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            } => LoftGuidance::Ring {
                guide: guide.transformed(t),
                centres: centres.iter().map(|&c| t.apply_point(c)).collect(),
                normals: normals.iter().map(|&n| t.apply_vector(n)).collect(),
            },
        }
    }
}

impl BitHash for LoftGuidance {
    /// The kind, then per guide its curve and parameters, for a ring its centres and normals.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let guide = |g: &LoftGuide, state: &mut H| {
            g.chain.bit_hash(state);
            (g.parameters.len() as u64).bit_hash(state);
            for t in &g.parameters {
                t.bit_hash(state);
            }
        };
        match self {
            LoftGuidance::Ends { start, end } => {
                0u64.bit_hash(state);
                for end in [start, end] {
                    match end {
                        Some(g) => {
                            1u64.bit_hash(state);
                            guide(g, state);
                        }
                        None => 0u64.bit_hash(state),
                    }
                }
            }
            LoftGuidance::Ring {
                guide: g,
                centres,
                normals,
            } => {
                1u64.bit_hash(state);
                guide(g, state);
                for p in centres.iter().chain(normals) {
                    p.bit_hash(state);
                }
            }
        }
    }
}

/// How far a guide runs from the curve the weights draw through its points at the sections: δ(v) = G(t(v)) − Σⱼ
/// Lⱼ(v) · G(tⱼ), 0 at every node. The target of an anchor P is P + δ, which is the guide less its misses at the
/// sections (see the module).
///
/// Invariant: `through` holds the point of the guide at each section; `run` is its parameter over the weights of the
/// loft. Established by [`Deviation::new`].
#[derive(Clone, Debug, PartialEq)]
struct Deviation {
    /// The chain of the guide.
    chain: CurveChain,
    /// Its parameter as a function of v ([`LoftGuide::run`]).
    run: Nurbs<f64>,
    /// Per section the point of the guide there.
    through: Vec<Vec3>,
}

impl Deviation {
    /// The deviation of `guide` over the weights of `blend`.
    fn new(guide: &LoftGuide, blend: &LoftBlend) -> Deviation {
        Deviation {
            chain: guide.chain.clone(),
            run: guide.run(blend),
            through: guide.parameters.iter().map(|&t| guide.chain.eval(t)).collect(),
        }
    }

    /// The deviation at v and its derivatives up to `order`, the places above it 0: G ∘ t by the rule of Faà di Bruno
    /// ([`composed`]) less the weighted points.
    fn jet(&self, blend: &LoftBlend, v: f64, order: usize) -> Jet3<f64, POINT_JET> {
        let inner = cut(self.run.derivatives_at(v, order), order);
        let c = self.chain.derivatives(inner[0], order);
        let outer = std::array::from_fn(|k| if k <= order { c.at(k) } else { Vec3::ZERO });
        let along = cut(composed(outer, inner), order);
        let through = weighted(blend, &self.through, v, order);
        Jet3::of(std::array::from_fn(|k| along[k] - through[k]))
    }

    /// Enclosures of the deviation and of its derivative over [v0, v1]: the box of the guide over the range of its run
    /// and its derivative box times the range of the slope of the run, less the weighted points ([`weighted_ranges`]).
    fn enclosure(&self, blend: &LoftBlend, v0: f64, v1: f64) -> Jet3<Range, ENCLOSURE_JET> {
        let t = self.run.value_range(v0, v1);
        let speed = self.run.slope_range(v0, v1);
        let value = ranges_of(&self.chain.bounding_box(t.lo(), t.hi()));
        let slope = ranges_of(&self.chain.derivative_box(t.lo(), t.hi())).map(|r| r.times(speed));
        let (through, through_slope) = weighted_ranges(blend, &self.through, v0, v1);
        Jet3::of_ranges([value, slope]).minus(Jet3::of_ranges([through, through_slope]))
    }

    /// The boundaries of the spans of the guide strictly inside (v0, v1), mapped to v by its run.
    fn inner_bounds(&self, v0: f64, v1: f64, out: &mut Vec<f64>) {
        let t = Range::spanning(self.run.eval(v0), self.run.eval(v1));
        let spans = self.chain.spans(t.lo(), t.hi());
        if spans.len() > 2 {
            for &at in &spans[1..spans.len() - 1] {
                out.push(parameter_of(&self.run, at, v0, v1));
            }
        }
    }

    /// The span of the guide at v mapped to v by its run, within [lo, hi], the span of the weights there; on a boundary
    /// the one that begins there.
    fn span_within(&self, v: f64, lo: f64, hi: f64) -> (f64, f64) {
        let (a, b) = self.chain.span_at(self.run.eval(v));
        let run = Range::spanning(self.run.eval(lo), self.run.eval(hi));
        let inside = |t: f64| {
            compare_exact(t, run.lo(), "a boundary of the guide against its run over the span") == Ordering::Greater
                && compare_exact(t, run.hi(), "a boundary of the guide against its run over the span") == Ordering::Less
        };
        let mut ends = (lo, hi);
        for t in [a, b] {
            if t.is_finite() && inside(t) {
                let at = parameter_of(&self.run, t, lo, hi);
                match compare_exact(
                    at,
                    v,
                    "a boundary of a span against the parameter asked; at a tie it begins there",
                ) {
                    Ordering::Greater => ends.1 = smaller_exact(ends.1, at, "two ends; a tie changes nothing"),
                    Ordering::Less | Ordering::Equal => {
                        ends.0 = larger_exact(ends.0, at, "two starts; a tie changes nothing");
                    }
                }
            }
        }
        ends
    }
}

/// Σⱼ Lⱼ⁽ᵏ⁾(v) · wⱼ for k up to `order`, the places above it 0.
fn weighted(blend: &LoftBlend, values: &[Vec3], v: f64, order: usize) -> [Vec3; POINT_JET] {
    let mut sum = [Vec3::ZERO; POINT_JET];
    for (&w, weight) in values.iter().zip(blend.weights()) {
        let l = weight.derivatives_at(v, order);
        for k in 0..=order {
            sum[k] = sum[k] + w * l[k];
        }
    }
    sum
}

/// Ranges of the coordinates of Σⱼ Lⱼ(v) · wⱼ and of its derivative over [v0, v1], summed about w₀: Σⱼ Lⱼ = 1 and Σⱼ
/// Lⱼ′ = 0, so the value is w₀ + Σⱼ Lⱼ · (wⱼ − w₀) and the derivative Σⱼ Lⱼ′ · (wⱼ − w₀), and a wide range of a weight
/// multiplies only the spread of the values about w₀.
fn weighted_ranges(blend: &LoftBlend, values: &[Vec3], v0: f64, v1: f64) -> ([Range; 3], [Range; 3]) {
    let reference = values[0];
    let mut value = <[f64; 3]>::from(reference).map(Range::point);
    let mut slope = [Range::point(0.0); 3];
    for (&w, weight) in values.iter().zip(blend.weights()) {
        let (l, dl) = (weight.value_range(v0, v1), weight.slope_range(v0, v1));
        let about = w - reference;
        for k in 0..3 {
            let c = Range::point(about.component(k));
            value[k] = value[k].plus(l.times(c));
            slope[k] = slope[k].plus(dl.times(c));
        }
    }
    (value, slope)
}

/// The derivatives up to `order`, the places above it set to 0.
fn cut<P: VectorSpace, const N: usize>(mut d: [P; N], order: usize) -> [P; N] {
    for slot in d.iter_mut().skip(order + 1) {
        *slot = P::ZERO;
    }
    d
}

/// The ranges of the coordinates of a box.
fn ranges_of(b: &Box3) -> [Range; 3] {
    std::array::from_fn(|k| Range::new(b.min.component(k), b.max.component(k)))
}

/// The length of the longest vector in coordinate ranges.
fn longest(r: &[Range; 3]) -> f64 {
    sqrt(r.iter().map(|x| x.largest_magnitude() * x.largest_magnitude()).sum())
}

/// The v in [lo, hi] at which the monotone run reaches `t`, by halving to the parameter resolution; an end where `t`
/// lies beyond the run there.
fn parameter_of(run: &Nurbs<f64>, t: f64, lo: f64, hi: f64) -> f64 {
    let rising = compare_exact(
        run.eval(hi),
        run.eval(lo),
        "the ends of a monotone run, which decide its way",
    ) == Ordering::Greater;
    let (mut a, mut b) = (lo, hi);
    for _ in 0..INVERSE_HALVINGS {
        if same_parameter(a, b) {
            break;
        }
        let m = (a + b) / 2.0;
        let below = compare_exact(
            run.eval(m),
            t,
            "a value of a monotone run against the one sought, halved",
        ) == Ordering::Less;
        if below == rising {
            a = m;
        } else {
            b = m;
        }
    }
    (a + b) / 2.0
}

/// The columns of the similarity M that turns and scales the chord `d` into the chord `e` (see the module), as jets:
/// M x = [(d · e) x + k × x + (k · x) k / (|d| |e| + d · e)] / |d|² with k = d × e, column i the image of the axis i.
///
/// Over `f64` the chord `d` is not zero and `e` does not point against it; over ranges a divisor that holds 0 gives an
/// unbounded enclosure.
fn similarity<T: JetScalar, const N: usize>(d: Jet3<T, N>, e: Jet3<T, N>) -> [Jet3<T, N>; 3] {
    let dd = d.dot(d);
    let de = d.dot(e);
    let k = d.cross(e);
    let w = dd.times(e.dot(e)).root().plus(de);
    let scale = Jet::constant(T::constant(1.0)).over(dd);
    let per_w = Jet::constant(T::constant(1.0)).over(w);
    std::array::from_fn(|i| {
        let mut axis = [T::constant(0.0); 3];
        axis[i] = T::constant(1.0);
        let unit = Jet3::constant(axis);
        unit.times(de)
            .plus(k.cross(unit))
            .plus(k.times(k.coordinate(i).times(per_w)))
            .times(scale)
    })
}

/// How the anchors of a guided loft move: the deviations of the guides that move them.
///
/// The deviations are boxed: each holds the curve of its guide by value, some 600 bytes, which made the two variants
/// of very different sizes. One allocation per guide when the surface is made, none when it is evaluated.
#[derive(Clone, Debug, PartialEq)]
enum Moves {
    /// The end at u = 0 and the end at u = 1 by the deviations of their guides, or not at all.
    Ends {
        /// The deviation of the guide of the end at u = 0.
        start: Option<Box<Deviation>>,
        /// The deviation of the guide of the end at u = 1.
        end: Option<Box<Deviation>>,
    },
    /// The end of a ring by the deviation of its guide, the centre lifted along the normals of the sections.
    Ring {
        /// The deviation of the guide.
        deviation: Box<Deviation>,
        /// Per section the normal of its plane.
        normals: Vec<Vec3>,
    },
}

/// A loft surface moved at each v by the similarity that carries it onto its guides (see the module); u runs along the
/// pieces over [0, 1], v from section to section over the nodes of the loft.
///
/// Invariant: the guidance fits the loft ([`LoftGuidance`]): a parameter per section for each guide, for a ring a
/// centre and a normal per section and pieces that are whole rings; the tracks follow from the loft and the guidance.
/// Established by [`GuidedLoftSurface::new`]. The anchors lie apart, a target never turns against its anchor, and the
/// surface is regular where it is used, which its creator checks over the face by the normal cone.
///
/// # Cost
/// The loft surface, the guides, and per section the anchor and the chord, and per guide its run and a point per
/// section, behind the `Arc` of [`Surface::GuidedLoft`]. An evaluation costs one of the loft, weighted sums over the
/// sections, a point of each guide and some 300 operations of the similarity on jets; an enclosure the box and the
/// derivative ranges of the loft, the boxes of its pieces, and those of the guides.
#[derive(Clone, Debug, PartialEq)]
pub struct GuidedLoftSurface {
    loft: LoftSurface,
    guidance: LoftGuidance,
    /// Per section the point of its piece at u = 0: the anchor P(v) = Σⱼ Lⱼ(v) · Pⱼ(0).
    anchor: Vec<Vec3>,
    /// Per section the chord from the anchor to the second anchor: the end of its piece at u = 1, or the centre of a
    /// ring.
    chord: Vec<Vec3>,
    /// How the anchors move.
    moves: Moves,
}

impl GuidedLoftSurface {
    /// The loft `loft` moved onto the guides of `guidance` (see the module).
    ///
    /// # Parameters
    /// - `loft`: the surface through the pieces of the sections.
    /// - `guidance`: what moves onto which guide.
    ///
    /// # Returns
    /// The surface.
    ///
    /// # Preconditions
    /// The invariant of [`LoftGuidance`] against `loft`; each guide meets its anchor at each section within the
    /// tolerance of the loft.
    ///
    /// # Cost
    /// Per guide its run, O(sections²), and a point of the guide per section.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{
    ///     Circle, Curve, CurveChain, Frame, GuidedLoftSurface, Line, LoftBlend, LoftGuidance, LoftGuide, LoftSection,
    ///     LoftSurface, SectionMap, SurfaceEval,
    /// };
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::PI;
    ///
    /// // A segment from (0, 0, 0) to (2, 0, 0) and the same 2 above, its end at u = 0 guided along a half circle that
    /// // bulges out to x = −1 halfway: the segment at v = 1 runs from (−1, 0, 1) to (2, 0, 1).
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 2.0 };
    /// let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    /// let blend = LoftBlend::new(&[0.0, 2.0]);
    /// let loft = LoftSurface::new(vec![piece(0.0), piece(2.0)], blend);
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::Z).expect("a frame");
    /// let arc = Curve::Circle(Circle::new(frame, 1.0));
    /// let start = LoftGuide { chain: CurveChain::single(arc, PI, 2.0 * PI), parameters: vec![PI, 2.0 * PI] };
    /// let s = GuidedLoftSurface::new(loft, LoftGuidance::Ends { start: Some(start), end: None });
    /// assert!(s.eval(0.0, 1.0).dist(Vec3::new(-1.0, 0.0, 1.0)) < 1e-12);
    /// assert!(s.eval(1.0, 1.0).dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-12);
    /// ```
    pub fn new(loft: LoftSurface, guidance: LoftGuidance) -> GuidedLoftSurface {
        let blend = loft.blend();
        let at = |u: f64| -> Vec<Vec3> { loft.sections().iter().map(|s| s.point(u)).collect() };
        let anchor = at(0.0);
        let (chord, moves) = match &guidance {
            LoftGuidance::Ends { start, end } => {
                assert!(
                    start.is_some() || end.is_some(),
                    "a guided loft has a guide at one end of its pieces at least"
                );
                let deviation = |g: &Option<LoftGuide>| g.as_ref().map(|g| Box::new(Deviation::new(g, blend)));
                let chord = at(1.0).iter().zip(&anchor).map(|(&q, &p)| q - p).collect();
                (
                    chord,
                    Moves::Ends {
                        start: deviation(start),
                        end: deviation(end),
                    },
                )
            }
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            } => {
                let n = loft.sections().len();
                assert!(
                    loft.periods().0.is_some() && centres.len() == n && normals.len() == n,
                    "a guided ring is a loft of whole rings with a centre and a normal per section"
                );
                let chord = centres.iter().zip(&anchor).map(|(&c, &p)| c - p).collect();
                (
                    chord,
                    Moves::Ring {
                        deviation: Box::new(Deviation::new(guide, blend)),
                        normals: normals.clone(),
                    },
                )
            }
        };
        GuidedLoftSurface {
            loft,
            guidance,
            anchor,
            chord,
            moves,
        }
    }

    /// The loft surface before it is moved.
    pub fn loft(&self) -> &LoftSurface {
        &self.loft
    }

    /// What moves onto which guide.
    pub fn guidance(&self) -> &LoftGuidance {
        &self.guidance
    }

    /// The range the definition of the surface gives, that of its loft ([`LoftSurface::defined_range`]): [0, 1] ×
    /// [v₀, vₙ].
    ///
    /// # Cost
    /// O(1).
    pub fn defined_range(&self) -> Box2 {
        self.loft.defined_range()
    }

    /// A range that surely contains d · S_v(u, v) for every (u, v) of `region`, as [`LoftSurface::v_slope_range`] for
    /// the loft: from the enclosures of S_v by interval arithmetic on jets.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane, possibly of no width in u or v.
    /// - `direction`: the direction to measure S_v along, e.g. the normal of a section.
    ///
    /// # Returns
    /// The range of d · S_v over `region`: conservative, deterministic, and shrinking with the region.
    ///
    /// # Preconditions
    /// `region` is not empty and bounded.
    ///
    /// # Cost
    /// One enclosure of the loft and of the anchors.
    pub fn v_slope_range(&self, region: Box2, direction: Vec3) -> Range {
        let (_, _, sv) = self.enclosures(region);
        let along = |k: usize| sv[k].times(Range::point(direction.component(k)));
        along(0).plus(along(1)).plus(along(2))
    }

    /// The jets of the anchor P, of the move δ of its target P′ = P + δ, and of the columns of M, each weighted sum
    /// over the sections evaluated by `weighted` and each deviation by `deviation`. The chord after the move is E = D −
    /// δ_P + δ_Q for the ends, an end without a guide not moving; for a ring E = D − δ + n (δ · n) / |n|², the centre
    /// lifted along the normal.
    fn motion<T: JetScalar, const N: usize>(
        &self,
        weighted: impl Fn(&[Vec3]) -> Jet3<T, N>,
        deviation: impl Fn(&Deviation) -> Jet3<T, N>,
    ) -> (Jet3<T, N>, Jet3<T, N>, [Jet3<T, N>; 3]) {
        let p = weighted(&self.anchor);
        let d = weighted(&self.chord);
        let still = Jet3::constant([T::constant(0.0); 3]);
        let (moved, e) = match &self.moves {
            Moves::Ends { start, end } => {
                let start = start.as_deref().map_or(still, &deviation);
                let end = end.as_deref().map_or(still, &deviation);
                (start, d.minus(start).plus(end))
            }
            Moves::Ring {
                deviation: guided,
                normals,
            } => {
                let delta = deviation(guided.as_ref());
                let n = weighted(normals);
                let lift = n.times(delta.dot(n).over(n.dot(n)));
                (delta, d.minus(delta).plus(lift))
            }
        };
        (p, moved, similarity(d, e))
    }

    /// Enclosures over `region` of the coordinates of S, of S_u and of S_v: of P + δ + M (L − P), M L_u and P_v + δ_v +
    /// M_v (L − P) + M (L_v − P_v), by interval arithmetic on jets; where they come out unbounded, over the halves of the
    /// region in v, united ([`ENCLOSURE_HALVINGS`]). L − P = Σⱼ Lⱼ · (Pⱼ(u) − Pⱼ(0)) comes from the boxes
    /// of the pieces less their points at u = 0 ([`GuidedLoftSurface::relative_ranges`]), so that L and P, which move
    /// together in v, are not enclosed apart.
    fn enclosures(&self, region: Box2) -> ([Range; 3], [Range; 3], [Range; 3]) {
        self.enclosures_within(region, 0)
    }

    /// [`GuidedLoftSurface::enclosures`] over `region`, halved in v where they are unbounded, down to
    /// [`ENCLOSURE_HALVINGS`] from `depth`, and the halves united.
    fn enclosures_within(&self, region: Box2, depth: usize) -> ([Range; 3], [Range; 3], [Range; 3]) {
        let found = self.enclosed(region);
        let bounded = |r: &[Range; 3]| r.iter().all(|x| x.lo().is_finite() && x.hi().is_finite());
        let (v0, v1) = (region.min.y, region.max.y);
        if (bounded(&found.0) && bounded(&found.1) && bounded(&found.2))
            || depth == ENCLOSURE_HALVINGS
            || !(v0.is_finite() && v1.is_finite())
            || is_sliver(v0, v1)
        {
            return found;
        }
        let middle = (v0 + v1) / 2.0;
        let lower = Box2::new(region.min, Vec2::new(region.max.x, middle));
        let upper = Box2::new(Vec2::new(region.min.x, middle), region.max);
        let (a, b) = (
            self.enclosures_within(lower, depth + 1),
            self.enclosures_within(upper, depth + 1),
        );
        let union = |x: [Range; 3], y: [Range; 3]| std::array::from_fn(|k| x[k].union(y[k]));
        (union(a.0, b.0), union(a.1, b.1), union(a.2, b.2))
    }

    /// The enclosures of [`GuidedLoftSurface::enclosures`] over `region` in one piece, unbounded where a divisor of the
    /// similarity encloses 0.
    fn enclosed(&self, region: Box2) -> ([Range; 3], [Range; 3], [Range; 3]) {
        let (v0, v1) = (region.min.y, region.max.y);
        let blend = self.loft.blend();
        let (p, moved, m) = self.motion(
            |values| {
                let (value, slope) = weighted_ranges(blend, values, v0, v1);
                Jet3::of_ranges([value, slope])
            },
            |d| d.enclosure(blend, v0, v1),
        );
        let x = Jet3::of_ranges(self.relative_ranges(region));
        let (su, _) = self.loft.derivative_ranges(region);
        let surface = x.mapped(&m).plus(p).plus(moved);
        let along_u = Jet3::of_ranges([su, [Range::point(0.0); 3]]).mapped(&m);
        (surface.ranges(0), along_u.ranges(0), surface.ranges(1))
    }

    /// Ranges of the coordinates of L − P = Σⱼ Lⱼ(v) · (Pⱼ(u) − Pⱼ(0)) and of its derivative in v over `region`, summed
    /// about the middle r of the first relative box: r + Σⱼ Lⱼ · (bⱼ − r) and Σⱼ Lⱼ′ · (bⱼ − r) with bⱼ the box of piece
    /// j over [u0, u1] less its point at u = 0, as the loft sums its boxes ([`LoftSurface::bounding_box`]).
    fn relative_ranges(&self, region: Box2) -> [[Range; 3]; 2] {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let relative = |j: usize| {
            let b = ranges_of(&self.loft.sections()[j].bounding_box(u0, u1));
            std::array::from_fn::<Range, 3, _>(|k| {
                let a = self.anchor[j].component(k);
                Range::new(b[k].lo() - a, b[k].hi() - a)
            })
        };
        let first = relative(0);
        let reference: [f64; 3] = std::array::from_fn(|k| (first[k].lo() + first[k].hi()) / 2.0);
        let mut value = reference.map(Range::point);
        let mut slope = [Range::point(0.0); 3];
        for (j, weight) in self.loft.blend().weights().iter().enumerate() {
            let b = relative(j);
            let (l, dl) = (weight.value_range(v0, v1), weight.slope_range(v0, v1));
            for k in 0..3 {
                let about = Range::new(b[k].lo() - reference[k], b[k].hi() - reference[k]);
                value[k] = value[k].plus(l.times(about));
                slope[k] = slope[k].plus(dl.times(about));
            }
        }
        [value, slope]
    }

    /// The curve of the line `line` on this surface, closing with the period of the surface in u where it has one along
    /// the line.
    fn curve_on(&self, line: Line2, closes: Option<f64>) -> Curve {
        let surface = Surface::GuidedLoft(Arc::new(self.clone()));
        let pcurve = PCurve::Line2(line);
        Curve::Surface(Arc::new(match closes {
            Some(period) => SurfaceCurve::closing(surface, pcurve, period),
            None => SurfaceCurve::new(surface, pcurve),
        }))
    }

    /// The deviations of the guides.
    fn deviations(&self) -> Vec<&Deviation> {
        match &self.moves {
            Moves::Ends { start, end } => start.as_deref().into_iter().chain(end.as_deref()).collect(),
            Moves::Ring { deviation, .. } => vec![&**deviation],
        }
    }
}

impl SurfaceEval for GuidedLoftSurface {
    /// The section itself at a node, bit for bit as the loft gives it; otherwise P + δ + M (L − P).
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let point = self.loft.eval(u, v);
        let blend = self.loft.blend();
        if blend.node_at(v).is_some() {
            return point;
        }
        let (p, moved, m) = self.motion(
            |values| Jet3::<f64, 1>::of([weighted(blend, values, v, 0)[0]]),
            |d| Jet3::of([d.jet(blend, v, 0).at(0)]),
        );
        Jet3::of([point]).minus(p).mapped(&m).plus(p).plus(moved).at(0)
    }

    /// ∂u^i ∂v^k S by the rule of Leibniz on jets in v: for i > 0 the jet of M times that of ∂u^i L, for i = 0 that of M
    /// times L − P plus those of P and δ. At a node the derivatives along u alone are those of the section, bit for
    /// bit. One evaluation of the loft and of each guide, no allocation.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let blend = self.loft.blend();
        let node = blend.node_at(v).is_some();
        let s = self.loft.derivatives(u, v, order);
        let (p, moved, m) = self.motion(
            |values| Jet3::of(weighted(blend, values, v, order)),
            |d| d.jet(blend, v, order),
        );
        let mut d = SurfaceDerivatives::new(order);
        for i in 0..=order {
            let along: [Vec3; POINT_JET] =
                std::array::from_fn(|k| if k + i <= order { s.at(i, k) } else { Vec3::ZERO });
            let x = Jet3::of(along);
            let surface = if i == 0 {
                x.minus(p).mapped(&m).plus(p).plus(moved)
            } else {
                x.mapped(&m)
            };
            for k in 0..=order - i {
                let value = if node && k == 0 { s.at(i, 0) } else { surface.at(k) };
                d.set(i, k, value);
            }
        }
        d
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        let d = self.derivatives(u, v, 1);
        d.at(1, 0)
            .cross(d.at(0, 1))
            .normalized()
            .expect("a guided loft surface is regular where it is used")
    }

    /// Those of the loft: 1 in u where every piece is a whole ring, which a ring guided at one point keeps (its anchor
    /// is both ends); never in v.
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        self.loft.periods()
    }

    /// That of the loft: the sections decide where u is defined, and in v the weights and the guides continue (a guide
    /// on its extension). Where the similarity degenerates (the anchors meet, a target turns against its anchor) the
    /// surface is not regular, which the creator checks over the face.
    fn domain(&self, within: Box2) -> Domain {
        self.loft.domain(within)
    }

    /// Per coordinate the common part of two enclosures: P + δ + M (L − P) by interval arithmetic
    /// ([`GuidedLoftSurface::enclosures`]), and the centred form S(m) + S_u · [−h_u, h_u] + S_v · [−h_v, h_v] about the
    /// middle m of the region with its half widths h and the enclosures of the derivatives there. Both hold the surface
    /// over the region, so their common part does. Conservative up to rounding.
    ///
    /// Decision: the centred form as well, not the interval arithmetic alone. The anchor, the guide and the similarity
    /// move together in v, but each is enclosed by itself, so the plain enclosure is several times wider than the
    /// surface even over a small region; the centred form multiplies the overestimation only by the size of the region
    /// and closes in on the surface quadratically.
    fn bounding_box(&self, region: Box2) -> Box3 {
        let (value, su, sv) = self.enclosures(region);
        let half = (region.max - region.min) * 0.5;
        if !(half.x.is_finite() && half.y.is_finite()) {
            return box3(value);
        }
        let middle = (region.min + region.max) * 0.5;
        let centre = self.eval(middle.x, middle.y);
        let ranges = std::array::from_fn(|k| {
            let spread = su[k]
                .times(Range::new(-half.x, half.x))
                .plus(sv[k].times(Range::new(-half.y, half.y)));
            let centred = Range::point(centre.component(k)).plus(spread);
            value[k].meet_exact(centred).unwrap_or(value[k])
        });
        box3(ranges)
    }

    /// The cone about the box of S_u × S_v, from their enclosures by the interval arithmetic of the cross product
    /// ([`cross_of_ranges`]); no statement where the box holds the origin or is unbounded.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (_, su, sv) = self.enclosures(region);
        let normals = box3(cross_of_ranges(su, sv));
        if !normals.is_finite() || normals.contains(Vec3::ZERO) {
            return NormalCone::all();
        }
        cone_of(normals.corners().into_iter())
    }

    /// Those of the loft, and in v the boundaries of the spans of the guides mapped to v by their runs, merged and
    /// without slivers.
    ///
    /// # Preconditions
    /// Those of the trait; the region is bounded in u where a section is a circle or an ellipse.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let (us, vs) = self.loft.spans(region);
        let (v0, v1) = (region.min.y, region.max.y);
        // A region of no width in v is one span; an unbounded one has no guide to map.
        if vs.len() < 2 || !(v0.is_finite() && v1.is_finite()) {
            return (us, vs);
        }
        let mut inner: Vec<f64> = vs[1..vs.len() - 1].to_vec();
        for deviation in self.deviations() {
            deviation.inner_bounds(v0, v1, &mut inner);
        }
        inner.sort_by(|a, b| compare_exact(*a, *b, "boundaries of spans in v, sorted"));
        let mut merged = vec![v0];
        for x in inner {
            let last = *merged.last().expect("the start is there");
            if !is_sliver(last, x) && !is_sliver(x, v1) {
                merged.push(x);
            }
        }
        merged.push(v1);
        (us, merged)
    }

    /// Bounds of |S_u| and |S_v|: the longest vectors of their enclosures; ∞ over a region on which one is unbounded.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let (_, su, sv) = self.enclosures(region);
        Some(Vec2::new(longest(&su), longest(&sv)))
    }

    /// The curve of the line on this surface, each with the parameter of the surface: the moved curves have no type of
    /// their own.
    ///
    /// Deviation: never empty, as for the loft: a guided loft has no pole.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        Some(match axis {
            ParameterAxis::V => self.curve_on(Line2::new(Vec2::new(at, 0.0), Vec2::Y), None),
            ParameterAxis::U => self.curve_on(Line2::new(Vec2::new(0.0, at), Vec2::X), self.periods().0),
        })
    }

    /// That of the loft in u; in v the span of the weights there, cut by the spans of the guides mapped to v.
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        let width = self.loft.span_widths(u, v);
        let (mut lo, mut hi) = self.loft.blend().weights()[0].span_at(v);
        if lo.is_finite() && hi.is_finite() {
            for deviation in self.deviations() {
                (lo, hi) = deviation.span_within(v, lo, hi);
            }
        }
        Vec2::new(width.x, hi - lo)
    }

    /// The loft and the guides transformed; the similarity commutes with a rigid motion.
    fn transformed(&self, t: &Transform) -> Surface {
        Surface::GuidedLoft(Arc::new(GuidedLoftSurface::new(
            self.loft.moved(t),
            self.guidance.transformed(t),
        )))
    }
}

impl BitHash for GuidedLoftSurface {
    /// The loft, then the guidance.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.loft.bit_hash(state);
        self.guidance.bit_hash(state);
    }
}

/// A short description for developers, e.g. `guided loft sections=2 guides=1`.
impl fmt::Display for GuidedLoftSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "guided loft sections={} guides={}",
            self.loft.sections().len(),
            self.guidance.guides().len()
        )
    }
}

#[cfg(test)]
mod tests;
