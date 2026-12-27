//! The guided loft surface: S(u, v) = P′(v) + M(v) · (L(u, v) − P(v)) + c(u, v), a loft surface L ([`LoftSurface`])
//! moved at each v by an affine map onto the guides of its piece ([`LoftGuidance`]), as CADFS
//! moves a loft onto its guides, measured against it. P(v) is
//! the point of the first anchor of the piece before the move and P′(v) where it lies after it; M is linear; c corrects
//! what no affine map reaches.
//!
//! **Anchors** ([`LoftGuidance::Span`]): the outer loop of a section is cut into stretches (by its creator, as far as
//! the move of a guide reaches; at its sharp vertices for CADFS), and a stretch with guides follows
//! them as a whole. Its anchors are the points of its guides, which move onto them, and the vertices at its ends that
//! no guide runs through, which stay where the loft without guides puts them. A guide runs with v by the weights of the
//! loft: its parameter t(v) = Σⱼ Lⱼ(v) · tⱼ with tⱼ where it meets section j; its point before the move is Σⱼ Lⱼ(v) ·
//! G(tⱼ), its point after it G(t(v)), so it moves by δ(v) = G(t(v)) − Σⱼ Lⱼ(v) · G(tⱼ), 0 at every node, and a kept
//! vertex by 0.
//!
//! **The map** of a stretch is one of two ([`StretchMap`]), both about the centroid of the anchors: P is the centroid
//! of the anchors Xᵢ, P′ = P + δ̄ that of their targets, and M carries the chords Dᵢ = Xᵢ − P towards Eᵢ = Dᵢ + δᵢ − δ̄.
//! The affine map ([`StretchMap::Affine`]), as CADFS moves a loft, fits them by least squares and keeps
//! the normal n of the section. Where the chords span the plane across n, M = K H⁻¹ with H = n nᵀ + Σ Dᵢ Dᵢᵀ and K = n
//! nᵀ + Σ Eᵢ Dᵢᵀ; it carries two and three anchors exactly. Where they lie along one line r across n, M = I + G rᵀ with
//! r · D = 1 for the longest chord D, r · n = 0 and G = Σ (r · Dᵢ)(Eᵢ − Dᵢ) / Σ (r · Dᵢ)²: it stretches along the line
//! and keeps every length across it, and carries two anchors exactly. Where they are one point, M = I. So two guides
//! opposite each other stretch a circle along their chord and keep its width across, four around it keep it round, and
//! the sides of a polygon between two kept vertices stay where they are. Without a map ([`StretchMap::Identity`]), M =
//! I whatever the anchors: the stretch moves by the mean move δ̄ and the rest below carries every anchor.
//!
//! **What the map misses**: the rest rᵢ = Eᵢ − M Dᵢ at each anchor, 0 where the map carries it, is added between the
//! two anchors a and b the piece lies between, linearly in the fraction f of the stretch from a to b: c = (1 − f) r_a +
//! f r_b with f running from f₀ at u = 0 to f₁ at u = 1. So every guide lies on the surface. Without a map the rest is
//! rᵢ = δᵢ − δ̄, and S = L + (1 − f) δ_a + f δ_b: every point moves by the blend of the moves of its two anchors.
//!
//! **A ring about the axis of its guide** ([`LoftGuidance::Ring`]): a closed loop without sharp vertices guided at one
//! point whose guide makes a surface of revolution (its creator decides where) is scaled and turned about its centre
//! onto the guide, lifted along the normals by the part of the move along them, as CADFS makes it. Here
//! P is the point of the guide before the move and M the similarity that turns and scales the chord D = c − P from it
//! to the centre c(v) = Σⱼ Lⱼ(v) · cⱼ into E = D − δ + n (δ · n) / |n|².
//!
//! These maps give what the loft of CADFS gives: one guide moves a ring along unscaled, but makes the
//! belt of a torus of two coaxial circles with a meridian; two guides opposite each other make an ellipse as wide as
//! the circles across them, four guides around them a circle again, and a guide at a corner of a polygon tilts the two
//! sides at the corner only. Straight guides between the points of two sections move nothing, and the loft keeps the
//! ruled surface it has without them.
//!
//! The loft and the guides stay exact in this type, as the loft surface keeps its sections exact. The map is
//! written once on jets ([`Jet`]): over `f64` they give the derivatives up to [`MAX_DERIVATIVE_ORDER`] by the rules of
//! differentiation, over [`Range`] the enclosures of the value and of S_v over a region, from which the box, the normal
//! cone and the bounds of the derivatives follow by interval arithmetic and shrink with the region, and to the fourth
//! order the bounds of the higher derivatives of the map, for the certified approximation of the surface by patches.
//! Nothing is sampled, and no solver runs in an evaluation.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    Bounded, Box2, Box3, Comparison, Jet, Jet3, JetScalar, LINEAR_RESOLUTION, Placement, Range, Transform, UpperBound,
    Vec2, Vec3, binomial, clamp_exact, classify, compare_exact, compare_parameters, composed, equal_exact, is_sliver,
    larger_exact, same_parameter, smaller_exact, total_order_key,
};

use crate::analytic_box::{box3, ranges3};
use crate::approximation::{HigherDerivativeBounds, bounds_over_halves, composed_bounds};
use crate::bernstein::{cone_of_ranges, magnitude_of};
use crate::curve::Curve;
use crate::curve_chain::CurveChain;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain, ParameterAxis, SurfaceSide};
use crate::eval::{DerivativeEnclosures, FirstOrderEnclosures, SurfaceEval, oriented_box_with};
use crate::line2::Line2;
use crate::loft_surface::{LoftBlend, LoftSurface, SectionRanges, SectionTerms, WeightTerms};
use crate::normal_cone::NormalCone;
use crate::nurbs::Nurbs;
use crate::pcurve::PCurve;
use crate::piece_memo::PieceMemo;
use crate::singularity::{C1_JOINT_ORDER, Singularity, SingularityKind, across, canonical, lines_in};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// Enclosures of the coordinates of S, of S_u and of S_v over a region ([`GuidedLoftSurface::enclosures`]).
type Enclosures = ([Range; 3], [Range; 3], [Range; 3]);

/// The length of the jets of an enclosure over a region: the value and S_v, what the box, the normal cone and the
/// bounds of the derivatives need. Follows from them.
const ENCLOSURE_JET: usize = 2;

/// The most halvings in v of a region whose enclosure by interval arithmetic is unbounded
/// ([`GuidedLoftSurface::enclosures`]) or whose bounds of the higher derivatives are
/// ([`SurfaceEval::higher_derivative_bounds`]), and of a span of a box over which the chord of the map turns by more
/// than [`ENCLOSURE_TURN`] ([`SurfaceEval::bounding_box`]): over a whole face the chord of the map may turn so far that
/// every coordinate of it passes 0, and then |D|², which the map divides by, encloses 0 though it never is. Halving v
/// narrows the turn per piece; 6 halvings, 64 pieces, bound a chord that turns by less than a quarter turn per
/// sixty-fourth of the face, sixteen quarter turns over it, far beyond any guide that leaves a regular face. Depends on
/// nothing else.
const ENCLOSURE_HALVINGS: usize = 6;

/// The largest turn of the chord of the map over a piece of a region that is enclosed in one
/// ([`GuidedLoftSurface::enclosures`]), in radians: the anchor, the guides and the map are each enclosed by
/// themselves, and over a turn every coordinate of the chord and of the normal spreads over a range as wide as the
/// sine of the turn, which the map multiplies. A sixteenth of a right angle, measured on a quarter turn of a segment
/// along two guides: the box over the face came to 1.3 times the box of its points with it, 2.1 times with twice the
/// turn and 17 times with four times; the quarter turn takes 16 pieces per box. Only the box halves by the turn: the
/// normal cone and the bounds of the derivatives are asked by callers that subdivide themselves, and halving inside
/// them as well multiplied the work of the check of regularity of an elbow tenfold. Depends on nothing else.
const ENCLOSURE_TURN: f64 = std::f64::consts::FRAC_PI_8 / 4.0;

/// The most anchors of a stretch whose moves an evaluation keeps on the stack ([`GuidedLoftSurface::motion`]): eight,
/// more than a stretch of the parts has (its guides and the sharp vertices at its ends, two to four); a stretch of more
/// takes one allocation per evaluation. Depends on nothing else.
const INLINE_ANCHORS: usize = 8;

/// The most halvings of the range of v in which a guide is looked at for a place where it turns back
/// ([`LoftGuide::turns_back`]): 20 bring the range of a loft down to a millionth, where the hull of the slope of a run,
/// whose spans are as long as the sections lie apart, holds 0 only if the slope is 0 there but for as much. Depends on
/// nothing else.
const TURN_HALVINGS: usize = 20;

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
/// loft surface asserts the count and [`LoftGuide::turns_back`] tells the rest.
///
/// # Cost
/// The chain (its curves cheap to clone) and a number per section.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftGuide {
    /// The chain of the guide, C1 in its parameter where its pieces join tangentially.
    pub chain: CurveChain,
    /// Per section the parameter of the chain where the guide meets it.
    pub parameters: Vec<f64>,
    /// The piece of the chain the guide runs on alone between the sections ([`CurveChain::piece_alone`]), for the
    /// part of a loft between two joints ([`LoftGuide::alone_at`]); none for the whole chain. The guide still meets
    /// the sections where the chain does.
    pub alone: Option<usize>,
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

    /// Where the parameter of the guide does not run strictly from its first value to its last over the loft, from the
    /// first node of `blend` to the last: the first place on the guide at which the range of dt/dv holds 0 or lies on
    /// the other side of it, however small the range of v ([`TURN_HALVINGS`]); none for a guide that runs one way.
    /// Never for two sections whose parameters differ; for more the interpolation may overshoot where the guide runs
    /// much faster between some sections than between others.
    ///
    /// # Parameters
    /// - `blend`: the weights of the loft.
    ///
    /// # Returns
    /// The point of the guide where it turns back.
    ///
    /// # Preconditions
    /// One parameter per node of `blend`.
    ///
    /// # Cost
    /// The coefficients summed, O(sections²), and the hull of the slope per span; again per half where the hull holds
    /// 0.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveChain, Line, LoftBlend, LoftGuide};
    /// use pm_numerics::Vec3;
    ///
    /// let line = CurveChain::single(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 2.0);
    /// let blend = LoftBlend::new(&[0.0, 1.0, 2.0]);
    /// let even = LoftGuide { chain: line.clone(), parameters: vec![0.0, 1.0, 2.0], alone: None };
    /// let back = LoftGuide { chain: line, parameters: vec![0.0, 2.0, 1.0], alone: None };
    /// assert!(even.turns_back(&blend).is_none());
    /// // Beyond the parameter 2 it meets the second section at, where the way back to the third begins.
    /// assert!(back.turns_back(&blend).is_some_and(|p| p.z >= 2.0));
    /// ```
    pub fn turns_back(&self, blend: &LoftBlend) -> Option<Vec3> {
        let (nodes, run) = (blend.nodes(), self.run(blend));
        let side = |x: f64| compare_exact(x, 0.0, "a bound of the slope of the run of a guide against 0");
        let rises = compare_exact(
            self.parameters[self.parameters.len() - 1],
            self.parameters[0],
            "the parameters of a guide at the first and the last section",
        ) == Ordering::Greater;
        let goes_on = |v0: f64, v1: f64| {
            let slopes = run.slope_range(v0, v1);
            match rises {
                true => side(slopes.lo()) == Ordering::Greater,
                false => side(slopes.hi()) == Ordering::Less,
            }
        };
        let mut ranges = vec![(nodes[0], nodes[nodes.len() - 1], 0)];
        while let Some((v0, v1, halvings)) = ranges.pop() {
            if goes_on(v0, v1) {
                continue;
            }
            let middle = (v0 + v1) / 2.0;
            if halvings == TURN_HALVINGS {
                return Some(self.chain.eval(run.eval(middle)));
            }
            ranges.push((middle, v1, halvings + 1));
            ranges.push((v0, middle, halvings + 1));
        }
        None
    }

    /// The values of v strictly between the first and the last node of `blend` at which the guide passes a joint of
    /// its chain where its curvature jumps beyond `tol` ([`CurveChain::curvature_jumps`]), ascending: where its
    /// parameter t(v) reaches the joint. There the surface that follows the guide is C1 only (the curvature of the
    /// guide jumps from a line into an arc), so whoever builds faces on it ends them there. A joint within the
    /// parameter resolution of the first or the last node lies at that section and is left out.
    ///
    /// # Parameters
    /// - `blend`: the weights of the loft.
    /// - `tol`: the tolerance of the guide.
    ///
    /// # Preconditions
    /// One parameter per node of `blend`; the guide runs one way ([`LoftGuide::turns_back`]).
    ///
    /// # Cost
    /// The run, and a search by halving per joint inside.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line, LoftBlend, LoftGuide};
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// // A line up the z axis of length 1 into a quarter of the circle of radius 1 about (−1, 0, 1), from the section
    /// // at v = 0 to the one at v = 1 + π / 2: the curvature jumps at the joint, v = 1.
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 1.0, false);
    /// let frame = Frame::new(Vec3::new(-1.0, 0.0, 1.0), -Vec3::Y, Vec3::X).expect("a frame");
    /// let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 1.0)), 0.0, FRAC_PI_2, false);
    /// let chain = CurveChain::new(vec![line, arc], false);
    /// let guide = LoftGuide { chain, parameters: vec![0.0, 1.0 + FRAC_PI_2], alone: None };
    /// let joints = guide.joints(&LoftBlend::new(&[0.0, 1.0 + FRAC_PI_2]), 1e-5);
    /// assert_eq!(joints.len(), 1);
    /// assert!((joints[0] - 1.0).abs() < 1e-12);
    /// ```
    pub fn joints(&self, blend: &LoftBlend, tol: f64) -> Vec<f64> {
        let run = self.run(blend);
        let nodes = blend.nodes();
        let (v0, vn) = (nodes[0], nodes[nodes.len() - 1]);
        let ends = Range::spanning(run.eval(v0), run.eval(vn));
        let inside = |x: f64, lo: f64, hi: f64| {
            compare_parameters(x, lo) == Comparison::Greater && compare_parameters(x, hi) == Comparison::Less
        };
        self.followed()
            .curvature_jumps(tol)
            .into_iter()
            .filter(|&t| inside(t, ends.lo(), ends.hi()))
            .map(|t| parameter_of(&run, t, v0, vn))
            .filter(|&v| inside(v, v0, vn))
            .fold(Vec::new(), with_joint)
    }

    /// The index of the piece of the chain the guide runs on at v, at a joint the piece that begins there in the
    /// direction of the chain ([`CurveChain::piece_parameter`]).
    ///
    /// # Preconditions
    /// One parameter per node of `blend`.
    ///
    /// # Cost
    /// The run, and O(log pieces).
    pub fn piece_at(&self, blend: &LoftBlend, v: f64) -> usize {
        self.chain.piece_parameter(self.run(blend).eval(v)).0
    }

    /// The guide with the piece of its chain it runs on at v alone ([`CurveChain::piece_alone`]): the same over the
    /// part of the loft where it runs on that piece, its curve continued beyond, so that a surface that follows it is
    /// as smooth there as the piece. It meets the sections where the whole chain does.
    ///
    /// # Preconditions
    /// One parameter per node of `blend`.
    ///
    /// # Cost
    /// A clone of the piece and the run.
    pub fn alone_at(&self, blend: &LoftBlend, v: f64) -> LoftGuide {
        LoftGuide {
            chain: self.chain.clone(),
            parameters: self.parameters.clone(),
            alone: Some(self.piece_at(blend, v)),
        }
    }

    /// The guide along its whole chain, without a piece alone: what [`LoftGuide::alone_at`] narrows. A surface that
    /// follows it holds every section, and over the part of the loft where the guide runs on one piece it is the
    /// surface that follows that piece alone.
    ///
    /// # Cost
    /// A clone of the chain and the parameters.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, CurveChain, Line, LoftGuide};
    /// use pm_numerics::Vec3;
    ///
    /// let chain = CurveChain::single(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 2.0);
    /// let alone = LoftGuide { chain, parameters: vec![0.0, 2.0], alone: Some(0) };
    /// assert_eq!(alone.whole(), LoftGuide { alone: None, ..alone.clone() });
    /// ```
    pub fn whole(&self) -> LoftGuide {
        LoftGuide {
            chain: self.chain.clone(),
            parameters: self.parameters.clone(),
            alone: None,
        }
    }

    /// The chain the guide runs along between the sections: the piece alone where it has one, the whole chain
    /// otherwise.
    ///
    /// # Cost
    /// A clone of the chain or of the piece.
    pub fn followed(&self) -> CurveChain {
        match self.alone {
            Some(piece) => self.chain.piece_alone(piece),
            None => self.chain.clone(),
        }
    }

    /// The curve the guide runs along between the first and the last section, with its parameters at both, where the
    /// parameter of the guide maps affinely to that of one curve ([`CurveChain::affine_curve`]): a chain of one piece,
    /// or a piece alone on a line or an arc. Then a side edge along the guide is that curve itself. Empty otherwise.
    ///
    /// # Preconditions
    /// At least one parameter.
    ///
    /// # Cost
    /// The chain followed, a clone of the curve.
    pub fn curve(&self) -> Option<(Curve, f64, f64)> {
        let chain = self.followed();
        let curve = chain.affine_curve()?.clone();
        let at = |t: f64| chain.piece_parameter(t).1;
        Some((
            curve,
            at(self.parameters[0]),
            at(self.parameters[self.parameters.len() - 1]),
        ))
    }

    /// The same guide under the similarity `t`: the image of the chain ([`CurveChain::similar`]), the parameters at
    /// the sections times its factor. Empty where a curve has no image.
    fn similar(&self, t: &Transform) -> Option<LoftGuide> {
        let k = self.chain.parameter_factor(t);
        Some(LoftGuide {
            chain: self.chain.similar(t)?,
            parameters: self.parameters.iter().map(|p| p * k).collect(),
            alone: self.alone,
        })
    }
}

/// An anchor of a stretch of a guided loft ([`LoftGuidance::Span`]).
///
/// # Cost
/// A guide, or a point per section.
#[derive(Clone, Debug, PartialEq)]
pub enum LoftAnchor {
    /// A guide, whose point moves onto it.
    Guide(LoftGuide),
    /// A sharp vertex no guide runs through, which stays: per section its point.
    Kept(Vec<Vec3>),
}

impl LoftAnchor {
    /// The same anchor under the similarity `t`; empty where the guide has no image.
    fn similar(&self, t: &Transform) -> Option<LoftAnchor> {
        Some(match self {
            LoftAnchor::Guide(g) => LoftAnchor::Guide(g.similar(t)?),
            LoftAnchor::Kept(points) => LoftAnchor::Kept(points.iter().map(|&p| t.apply_point(p)).collect()),
        })
    }
}

/// How a stretch of a guided loft follows its anchors ([`LoftGuidance::Span`], see the module).
///
/// Invariant: none.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StretchMap {
    /// The affine map that carries the anchors onto their targets by least squares and keeps the normal, and the rest
    /// it misses blended between the two anchors of each piece: the stretch keeps its shape as far as an affine map
    /// can.
    Affine,
    /// No map: the whole move of each anchor is blended between the two anchors of each piece, in proportion to the
    /// fraction of the way between them, so every point moves by a mean of the moves of its two neighbouring anchors.
    Identity,
}

/// What a piece of a guided loft follows (see the module).
///
/// Invariant: `Ring` belongs to a piece of a closed loop without sharp vertices (every piece of it moves alike) and has
/// one centre and one normal per section; `Span` has a guide
/// among its anchors, one point per section for each kept anchor, the anchors apart at every section, one normal per
/// section, `between` two anchors, and `fractions` ascending within [0, 1]; the normals are not zero and point the
/// same way along the loft. Established by the caller; [`GuidedLoftSurface::new`] asserts the counts.
///
/// # Cost
/// Its guides and anchors, and two vectors per section.
#[derive(Clone, Debug, PartialEq)]
pub enum LoftGuidance {
    /// A closed loop without sharp vertices with one guide, scaled and turned about its centre, whole or a piece of it.
    Ring {
        /// The guide.
        guide: LoftGuide,
        /// Per section the centre of its ring.
        centres: Vec<Vec3>,
        /// Per section the normal of its plane.
        normals: Vec<Vec3>,
    },
    /// A piece of a stretch, moved by the map of the anchors of the stretch and the rest blended between its two
    /// anchors.
    Span {
        /// The anchors of the stretch, in their order along it.
        anchors: Vec<LoftAnchor>,
        /// Per section the normal of its plane.
        normals: Vec<Vec3>,
        /// The two anchors the piece lies between, at its start and at its end in the order of the stretch.
        between: [usize; 2],
        /// The fractions of the way from the first of them to the second where the piece begins and ends.
        fractions: [f64; 2],
        /// How the stretch follows its anchors.
        map: StretchMap,
    },
}

impl LoftGuidance {
    /// The guides, in the order of the anchors.
    pub fn guides(&self) -> Vec<&LoftGuide> {
        match self {
            LoftGuidance::Ring { guide, .. } => vec![guide],
            LoftGuidance::Span { anchors, .. } => anchors
                .iter()
                .filter_map(|a| match a {
                    LoftAnchor::Guide(g) => Some(g),
                    LoftAnchor::Kept(_) => None,
                })
                .collect(),
        }
    }

    /// The same guidance under the similarity `t`: guides and points by their images, the normals turned (their
    /// lengths kept). Empty where a guide has no image.
    fn similar(&self, t: &Transform) -> Option<LoftGuidance> {
        let vectors = |v: &[Vec3]| v.iter().map(|&n| t.apply_direction(n)).collect();
        Some(match self {
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            } => LoftGuidance::Ring {
                guide: guide.similar(t)?,
                centres: centres.iter().map(|&c| t.apply_point(c)).collect(),
                normals: vectors(normals),
            },
            LoftGuidance::Span {
                anchors,
                normals,
                between,
                fractions,
                map,
            } => LoftGuidance::Span {
                anchors: anchors.iter().map(|a| a.similar(t)).collect::<Option<_>>()?,
                normals: vectors(normals),
                map: *map,
                between: *between,
                fractions: *fractions,
            },
        })
    }
}

impl LoftGuidance {
    /// The values of v strictly between the first and the last node of `blend` at which a guide passes a joint of its
    /// chain where its curvature jumps ([`LoftGuide::joints`]), ascending, joints of several guides within the
    /// parameter resolution of each other once. The map follows every guide of the piece, so the surface is C1 only at
    /// each of them.
    ///
    /// # Parameters
    /// - `blend`: the weights of the loft.
    /// - `tols`: the tolerance of each guide, in the order of [`LoftGuidance::guides`].
    ///
    /// # Preconditions
    /// One parameter per node of `blend` for every guide; every guide runs monotone; a tolerance per guide.
    ///
    /// # Cost
    /// Those of [`LoftGuide::joints`] per guide, and O(joints²) to merge them.
    pub fn joints(&self, blend: &LoftBlend, tols: &[f64]) -> Vec<f64> {
        let guides = self.guides();
        assert_eq!(guides.len(), tols.len(), "a tolerance per guide");
        guides
            .into_iter()
            .zip(tols)
            .flat_map(|(g, &tol)| g.joints(blend, tol))
            .fold(Vec::new(), with_joint)
    }

    /// The same guidance with every guide replaced by the piece of its chain it runs on at v alone
    /// ([`LoftGuide::alone_at`]): the surface of the part of the loft between two joints, as smooth as those pieces.
    ///
    /// # Preconditions
    /// One parameter per node of `blend` for every guide.
    ///
    /// # Cost
    /// A clone of the guidance with one piece per guide.
    pub fn alone_at(&self, blend: &LoftBlend, v: f64) -> LoftGuidance {
        self.with_guides(|g| g.alone_at(blend, v))
    }

    /// The same guidance with every guide along its whole chain ([`LoftGuide::whole`]): the surface of the whole loft,
    /// which the surface of every part between two joints ([`LoftGuidance::alone_at`]) follows over its range.
    ///
    /// # Cost
    /// A clone of the guidance.
    pub fn whole(&self) -> LoftGuidance {
        self.with_guides(LoftGuide::whole)
    }

    /// The same guidance with every guide replaced by `replaced` of it, the rest cloned.
    fn with_guides(&self, replaced: impl Fn(&LoftGuide) -> LoftGuide) -> LoftGuidance {
        match self {
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            } => LoftGuidance::Ring {
                guide: replaced(guide),
                centres: centres.clone(),
                normals: normals.clone(),
            },
            LoftGuidance::Span {
                anchors,
                normals,
                between,
                fractions,
                map,
            } => LoftGuidance::Span {
                map: *map,
                anchors: anchors
                    .iter()
                    .map(|a| match a {
                        LoftAnchor::Guide(g) => LoftAnchor::Guide(replaced(g)),
                        LoftAnchor::Kept(points) => LoftAnchor::Kept(points.clone()),
                    })
                    .collect(),
                normals: normals.clone(),
                between: *between,
                fractions: *fractions,
            },
        }
    }

    /// Whether the map of a stretch carries every anchor onto its target, so that the surface needs no rest between
    /// them (see the module): one anchor, or with the affine map two whose chord reaches across the normals or three
    /// that span the plane across them. Always for a ring. Decided at the nodes, as the surface decides it.
    ///
    /// # Preconditions
    /// The invariant of [`LoftGuidance`].
    ///
    /// # Cost
    /// A point of each guide and a chord per anchor and section.
    pub fn carries_every_anchor(&self) -> bool {
        match self {
            LoftGuidance::Ring { .. } => true,
            LoftGuidance::Span {
                anchors, normals, map, ..
            } => {
                let (_, chords) = centred(&anchor_points(anchors), normals.len());
                stretch_fit(*map, &chords, normals).is_exact(anchors.len())
            }
        }
    }
}

/// Per anchor, per section, its point before the move: that of the guide where it meets the section, or the kept
/// vertex.
fn anchor_points(anchors: &[LoftAnchor]) -> Vec<Vec<Vec3>> {
    anchors
        .iter()
        .map(|a| match a {
            LoftAnchor::Guide(g) => g.parameters.iter().map(|&t| g.chain.eval(t)).collect(),
            LoftAnchor::Kept(points) => points.clone(),
        })
        .collect()
}

/// Per section the centroid of `points` (per anchor, per section), and per anchor, per section the chord from it.
///
/// # Preconditions
/// Every anchor has `sections` points.
fn centred(points: &[Vec<Vec3>], sections: usize) -> (Vec<Vec3>, Vec<Vec<Vec3>>) {
    assert!(
        points.iter().all(|p| p.len() == sections),
        "an anchor of a guided stretch has a point per section"
    );
    let per = 1.0 / points.len() as f64;
    let centroid: Vec<Vec3> = (0..sections)
        .map(|j| points.iter().fold(Vec3::ZERO, |sum, p| sum + p[j]) * per)
        .collect();
    let chords = points
        .iter()
        .map(|p| p.iter().zip(&centroid).map(|(&q, &c)| q - c).collect())
        .collect();
    (centroid, chords)
}

/// Where a guide ends ([`Deviation::ends`]). Every end is infinite where the guide goes on without end.
///
/// The end of the domain of a guide and the end up to which it is evaluated are two questions
/// ([`CurveEval::held_range`](crate::CurveEval::held_range)): a guide that folds beyond its data ends there and is
/// evaluated beyond, and the held range of a curve on a surface is proven over boxes and may end before the data do.
#[derive(Clone, Copy, Debug)]
struct GuideEnds {
    /// The range of v over which the guide is defined and regular, with why it ends on each side: `on_chain` mapped to
    /// v by the run ([`Deviation::v_range_of`]). Known to the parameter resolution where an end is an inverse of the
    /// run.
    domain: CurveDomain,
    /// The domain of the chain in its own parameter ([`CurveChain::domain`]).
    on_chain: Range,
    /// The range of v beyond which the guide is not evaluated: that of its chain ([`CurveChain::held_range`]) mapped
    /// to v by the run.
    held: Range,
}

/// How far a guide runs from the curve the weights draw through its points at the sections: δ(v) = G(t(v)) − Σⱼ
/// Lⱼ(v) · G(tⱼ), 0 at every node. The target of an anchor P is P + δ, which is the guide less its misses at the
/// sections (see the module).
///
/// Invariant: `through` holds the point of the guide at each section; `run` is its parameter over the weights of the
/// loft; `bounds` holds only what [`Deviation::bound_in`] builds from them. Established by [`Deviation::new`].
#[derive(Clone, Debug)]
struct Deviation {
    /// The chain the guide runs along ([`LoftGuide::followed`]).
    chain: CurveChain,
    /// Its parameter as a function of v ([`LoftGuide::run`]).
    run: Nurbs<f64>,
    /// Per section the point of the guide there.
    through: Vec<Vec3>,
    /// The bounds of the spans of the guide mapped to v ([`Deviation::bound_in`]), by the bound and the span of the
    /// weights, as [`total_order_key`]s.
    bounds: KeyedCache<(i64, i64, i64), Option<f64>>,
    /// Where the guide ends ([`Deviation::ends`]), found on first use: every evaluation and the domain of the surface
    /// ask for it, and its search halves the run to the parameter resolution, [`INVERSE_HALVINGS`] points of the run
    /// per bound.
    ends: Cache<GuideEnds>,
}

impl PartialEq for Deviation {
    /// Equal definitions: the cache follows from them.
    fn eq(&self, other: &Deviation) -> bool {
        self.chain == other.chain
            && self.run == other.run
            && equal_exact(
                &self.through,
                &other.through,
                "the stored points of two definitions, the same values or not",
            )
    }
}

impl Deviation {
    /// The deviation of `guide` over the weights of `blend`.
    fn new(guide: &LoftGuide, blend: &LoftBlend) -> Deviation {
        Deviation {
            chain: guide.followed(),
            run: guide.run(blend),
            through: guide.parameters.iter().map(|&t| guide.chain.eval(t)).collect(),
            bounds: KeyedCache::new(),
            ends: Cache::new(),
        }
    }

    /// The deviation at v and its derivatives up to the order N − 1: G ∘ t by the rule of Faà di Bruno
    /// ([`composed`]) less the points weighted by `weights`, the derivatives of the weights at v
    /// ([`LoftBlend::with_derivatives_at`]).
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`NEXT_DERIVATIVE_ORDER`] + 1. For order four every guide piece has a fourth derivative. The guide is
    /// evaluated at v ([`CurveEval::evaluated_at`](crate::CurveEval::evaluated_at)); an end of its domain counts up to
    /// the parameter resolution ([`Deviation::held_parameter`]).
    fn jet<const N: usize>(&self, weights: &[[f64; N]], v: f64) -> Jet3<f64, N> {
        let mut inner = self.run.cubic_jet::<N>(v);
        inner[0] = self.held_parameter(v, inner[0]);
        let guide = self
            .chain
            .jet(inner[0])
            .expect("the guide supports the requested order");
        let along = composed(guide, inner);
        let through = weighted(weights, &self.through);
        Jet3::of(std::array::from_fn(|k| along[k] - through[k]))
    }

    /// Enclosures of the deviation and of its derivatives up to the order N − 1 over [v0, v1]: the box of the guide
    /// over the range of its run, its derivative box times the range of the slope of the run; the higher ones in the
    /// form `form` ([`HigherOrders`]) from their bounds ([`Deviation::higher_bounds`]); less the weighted points
    /// ([`weighted_ranges`]) with the weight ranges over [v0, v1] ([`LoftBlend::weight_ranges`]). Empty where
    /// N > 2 and the guide has no bounds of its higher derivatives over the range.
    ///
    /// # Cost
    /// Boxes of the guide and its bounds over the range. The centred
    /// form also takes the derivatives at the middle, a signed enclosure
    /// of the chain and the derivative hulls of the run.
    fn enclosure<const N: usize>(
        &self,
        weights: &[[Range; N]],
        v0: f64,
        v1: f64,
        form: HigherOrders,
    ) -> Option<Jet3<Range, N>> {
        let t = self.run.value_range(v0, v1);
        let higher = if N > 2 {
            self.higher_bounds(v0, v1)?.map(UpperBound::value)
        } else {
            [0.0; 4]
        };
        // G ∘ t and its derivatives up to the order 3 at the middle, for the centred form.
        let middle = Range::new(v0, v1).middle();
        let reach = Range::new(v0, v1).reach_from(middle);
        let centred = N > 2 && form == HigherOrders::Centred;
        let centre = if centred {
            let run = self.run.derivatives_at(middle, 3);
            let inner: [f64; 4] = std::array::from_fn(|k| run[k]);
            let c = self.chain.derivatives(self.held_parameter(middle, inner[0]), 3);
            composed(std::array::from_fn(|k| c.at(k)), inner)
        } else {
            [Vec3::ZERO; 4]
        };
        let mut along = std::array::from_fn(|k| match k {
            0 => ranges3(&self.chain.bounding_box(t.lo(), t.hi())),
            1 => {
                let speed = self.run.slope_range(v0, v1);
                ranges3(&self.chain.derivative_box(t.lo(), t.hi())).map(|r| r.times(speed))
            }
            2 | 3 if centred => Range::centred_coordinates(
                Some(centre[k]),
                UpperBound::new(higher[k - 1]),
                UpperBound::new(higher[k]),
                reach,
            ),
            _ => [Range::new(-higher[k - 1], higher[k - 1]); 3],
        });
        // The signed composition retains the directions of the
        // derivatives even at the highest order. Intersect with the
        // bounds from the middle and the derivative lengths.
        if centred && let Some(chain) = self.chain.enclosed_jet(t.lo(), t.hi()) {
            let run = self.run.derivative_ranges(v0, v1).expect("a guide run is polynomial");
            let signed = chain.composed(Jet::new(run));
            for (k, row) in along.iter_mut().enumerate().skip(2) {
                for (coordinate, range) in row.iter_mut().zip(signed.ranges(k)) {
                    *coordinate = coordinate.meet_exact(range).unwrap_or(range);
                }
            }
        }
        Some(Jet3::of_ranges(along).minus(weighted_ranges(weights, &self.through)))
    }

    /// Bounds of |(G ∘ t)⁽ᵏ⁾| over [v0, v1] for k = 1 … 4 (entry k − 1), the guide G along its run t: those of the
    /// chain over the range of the run ([`CurveChain::derivative_bounds_to_fourth`]) composed with those of the run
    /// ([`Nurbs::hodograph_bounds`]) by the rule of Faà di Bruno ([`composed_bounds`]); ∞ in the fourth where the run
    /// or the chain may jump in its third derivative. Empty where the run passes a joint of the chain
    /// within the range or the chain has no bounds.
    fn higher_bounds(&self, v0: f64, v1: f64) -> Option<[UpperBound; 4]> {
        let t = self.run.value_range(v0, v1);
        let chain = self.chain.derivative_bounds_to_fourth(t.lo(), t.hi())?;
        let [_, f1, f2, f3, f4] = self.run.hodograph_bounds(v0, v1, magnitude_of);
        Some(composed_bounds(chain, [f1, f2, f3, f4]))
    }

    /// Whether the searches take the chain by Taylor pieces over the range of its parameter that [v0, v1] runs through
    /// ([`CurveChain::has_taylor_pieces`]).
    ///
    /// # Cost
    /// That of [`CurveChain::has_taylor_pieces`].
    fn has_taylor_pieces(&self, v0: f64, v1: f64) -> bool {
        let t = self.run.value_range(v0, v1);
        self.chain.has_taylor_pieces(t.lo(), t.hi())
    }

    /// Whether the parameter of the guide rises with v.
    fn rises(&self) -> bool {
        let (v0, vn) = self.run.knots().range();
        compare_exact(self.run.eval(vn), self.run.eval(v0), "the ends of a monotone run") == Ordering::Greater
    }

    /// Where the guide ends, found once.
    ///
    /// # Cost
    /// A lookup; on the first ask the domain and the held range of the chain and up to four inversions of the run.
    fn ends(&self) -> GuideEnds {
        *self.ends.get_or_build(|| {
            let chain = self.chain.domain();
            let on_chain = chain.range.expect("the domain of a chain holds its range");
            let (lo, hi) = self.v_range_of(on_chain.ends());
            let (start, end) = if self.rises() {
                (chain.start, chain.end)
            } else {
                (chain.end, chain.start)
            };
            let (held_lo, held_hi) = self.v_range_of(self.chain.held_range().ends());
            GuideEnds {
                domain: CurveDomain {
                    range: Some(Range::new(lo, hi)),
                    start,
                    end,
                },
                on_chain,
                held: Range::new(held_lo, held_hi),
            }
        })
    }

    /// The parameter `t` of the run at `v`, held in the domain of its chain where v lies in that of the guide up to the
    /// parameter resolution: an end in v is an inverse of the run, known to that resolution, and a steep run makes more
    /// of it than the resolution of its own parameter. Beyond, `t` as it is.
    ///
    /// # Cost
    /// O(1) once the ends are found.
    fn held_parameter(&self, v: f64, t: f64) -> f64 {
        let ends = self.ends();
        match ends.domain.range.expect("the domain of a guide holds it").holds(v) {
            Placement::Within => clamp_exact(
                t,
                ends.on_chain.lo(),
                ends.on_chain.hi(),
                "a parameter held in the domain of its chain; a tie changes nothing",
            ),
            Placement::Before | Placement::Beyond => t,
        }
    }

    /// The range of v over which the parameter of the guide runs over [s_lo, s_hi] of its chain, each infinite end
    /// unbounded: the run is monotone and runs on beyond the first and the last node along its tangent there (the
    /// extension of the weights), so each finite end is reached at one v, inside by halving, beyond by the tangent.
    fn v_range_of(&self, (s_lo, s_hi): (f64, f64)) -> (f64, f64) {
        let (v0, vn) = self.run.knots().range();
        let rising = self.rises();
        // The v at which the run reaches s.
        let at = |s: f64| {
            let (r0, rn) = (self.run.eval(v0), self.run.eval(vn));
            let before = Range::spanning(r0, rn);
            // The run reaches the ends of what it runs along at the first and the last node, up to its rounding.
            if same_parameter(s, r0) {
                return v0;
            }
            if same_parameter(s, rn) {
                return vn;
            }
            if compare_exact(s, before.lo(), "a parameter against the run over the loft") == Ordering::Less
                || compare_exact(s, before.hi(), "a parameter against the run over the loft") == Ordering::Greater
            {
                // Beyond the nodes: along the tangent of the end it lies beyond, which is the extension of the run
                // itself. The weights of a loft have natural ends (no bend there, [`LoftBlend`]), and so has the run,
                // their sum with the parameters of the guide: its extension is the line of its tangent, without the
                // term of the second order a bend would give it in the transition, and this inverse is exact.
                let beyond_end =
                    (compare_exact(s, rn, "a parameter against the end of the run") == Ordering::Greater) == rising;
                let (v, r) = if beyond_end { (vn, rn) } else { (v0, r0) };
                v + (s - r) / self.run.derivatives_at(v, 1)[1]
            } else {
                parameter_of(&self.run, s, v0, vn)
            }
        };
        let bound = |s: f64, infinite: f64| if s.is_finite() { at(s) } else { infinite };
        if rising {
            (bound(s_lo, f64::NEG_INFINITY), bound(s_hi, f64::INFINITY))
        } else {
            (bound(s_hi, f64::NEG_INFINITY), bound(s_lo, f64::INFINITY))
        }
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
    ///
    /// # Cost
    /// A point of the run, the span of the chain there and two lookups ([`Deviation::bound_in`]).
    fn span_within(&self, v: f64, lo: f64, hi: f64) -> (f64, f64) {
        let (a, b) = self.chain.span_at(self.run.eval(v));
        let mut ends = (lo, hi);
        for t in [a, b] {
            if let Some(at) = self.bound_in(t, lo, hi) {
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

    /// The v in (lo, hi) at which the run reaches the bound `t` of a span of the guide ([`parameter_of`]); empty where
    /// `t` is infinite or the run over [lo, hi] does not pass it. Kept per bound and span of the weights.
    ///
    /// # Cost
    /// A lookup; on the first ask for a key two points of the run and [`INVERSE_HALVINGS`] more.
    fn bound_in(&self, t: f64, lo: f64, hi: f64) -> Option<f64> {
        if !t.is_finite() {
            return None;
        }
        let key = (total_order_key(t), total_order_key(lo), total_order_key(hi));
        self.bounds.get_or_build(key, || {
            let run = Range::spanning(self.run.eval(lo), self.run.eval(hi));
            let inside = compare_exact(t, run.lo(), "a boundary of the guide against its run over the span")
                == Ordering::Greater
                && compare_exact(t, run.hi(), "a boundary of the guide against its run over the span")
                    == Ordering::Less;
            inside.then(|| parameter_of(&self.run, t, lo, hi))
        })
    }
}

/// Σⱼ Lⱼ⁽ᵏ⁾(v) · wⱼ for k < N, from the derivatives `weights` of the weights at v, entry j those of Lⱼ
/// ([`LoftBlend::with_derivatives_at`]).
fn weighted<const N: usize>(weights: &[[f64; N]], values: &[Vec3]) -> [Vec3; N] {
    let mut sum = [Vec3::ZERO; N];
    for (&w, l) in values.iter().zip(weights) {
        for k in 0..N {
            sum[k] = sum[k] + w * l[k];
        }
    }
    sum
}

/// The jet of ranges of the coordinates of Σⱼ Lⱼ(v) · wⱼ over the range of v
/// ([`LoftBlend::weight_ranges`]), summed about w₀: Σⱼ Lⱼ = 1 and Σⱼ Lⱼ⁽ᵏ⁾ = 0 for k ≥ 1, giving w₀ + Σⱼ Lⱼ · (wⱼ − w₀)
/// and the derivatives Σⱼ Lⱼ⁽ᵏ⁾ · (wⱼ − w₀), and a wide range of a weight multiplies only the spread of the values
/// about w₀.
fn weighted_ranges<const N: usize>(weights: &[[Range; N]], values: &[Vec3]) -> Jet3<Range, N> {
    let reference = values[0];
    let mut sum = [[Range::point(0.0); 3]; N];
    sum[0] = <[f64; 3]>::from(reference).map(Range::point);
    for (&w, ranges) in values.iter().zip(weights) {
        let about = w - reference;
        for (slot, range) in sum.iter_mut().zip(ranges) {
            for (k, coordinate) in slot.iter_mut().enumerate() {
                *coordinate = coordinate.plus(range.times(Range::point(about.component(k))));
            }
        }
    }
    Jet3::of_ranges(sum)
}

/// `sorted` with `v` inserted in ascending order, left out where it lies within the parameter resolution of a value
/// already there: joints of guides at the same v are one joint of the surface.
fn with_joint(mut sorted: Vec<f64>, v: f64) -> Vec<f64> {
    if sorted.iter().any(|&x| same_parameter(x, v)) {
        return sorted;
    }
    let at = sorted.partition_point(|&x| compare_exact(x, v, "joints in v, apart, sorted") == Ordering::Less);
    sorted.insert(at, v);
    sorted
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

/// What the chords of a stretch span ([`Fit`]): a line where one reaches across the normals beyond the linear
/// resolution at every node, along the longest, the plane where another reaches across it and the normals as far, the
/// decision of the construction about which anchors span the plane of the section.
///
/// # Parameters
/// - `chords`: per anchor, per section, the chord from the centroid of the anchors to it.
/// - `normals`: per section the normal of its plane.
fn fit_of(chords: &[Vec<Vec3>], normals: &[Vec3]) -> Fit {
    let units: Vec<Vec3> = normals
        .iter()
        .map(|n| n.normalized().expect("the normal of a section is not zero"))
        .collect();
    // The least over the nodes of how far chord k reaches across the normal and, if given, across chord `first`.
    let reach = |k: usize, first: Option<usize>| {
        chords[k]
            .iter()
            .zip(&units)
            .enumerate()
            .map(|(j, (&d, &n))| match first {
                None => d.cross(n).length(),
                Some(f) => match n.cross(chords[f][j]).normalized() {
                    Some(across) => d.dot(across).abs(),
                    None => 0.0,
                },
            })
            .fold(f64::INFINITY, |least, x| {
                smaller_exact(least, x, "the least of lengths; a tie changes nothing")
            })
    };
    let farthest = |first: Option<usize>| {
        (0..chords.len())
            .map(|k| (k, reach(k, first)))
            .filter(|&(_, r)| classify(r, LINEAR_RESOLUTION) == Comparison::Greater)
            .fold(None, |best: Option<(usize, f64)>, (k, r)| match best {
                Some((_, b)) if compare_exact(r, b, "two reaches; a tie keeps the first") != Ordering::Greater => best,
                _ => Some((k, r)),
            })
            .map(|(k, _)| k)
    };
    match farthest(None) {
        None => Fit::Identity,
        Some(first) => match farthest(Some(first)) {
            None => Fit::Line(first),
            Some(second) => Fit::Plane(first, second),
        },
    }
}

/// The fit of a stretch that follows its anchors by `map`: by [`fit_of`] its chords `chords` (per anchor, per section)
/// across the normals `normals` where the map is affine, the identity where there is none.
///
/// # Cost
/// That of [`fit_of`] for an affine map, O(1) otherwise.
fn stretch_fit(map: StretchMap, chords: &[Vec<Vec3>], normals: &[Vec3]) -> Fit {
    match map {
        StretchMap::Affine => fit_of(chords, normals),
        StretchMap::Identity => Fit::Identity,
    }
}

/// The columns of the identity as jets.
fn identity<T: JetScalar, const N: usize>() -> [Jet3<T, N>; 3] {
    std::array::from_fn(|i| {
        let mut axis = [T::constant(0.0); 3];
        axis[i] = T::constant(1.0);
        Jet3::constant(axis)
    })
}

/// The columns of the affine map that carries the columns `c` onto `f`, M = F C⁻¹, with C⁻¹ = adj(C) / det(C): its
/// rows are c₁ × c₂, c₂ × c₀ and c₀ × c₁ over c₀ · (c₁ × c₂). The columns of C are independent.
fn carrying<T: JetScalar, const N: usize>(c: [Jet3<T, N>; 3], f: [Jet3<T, N>; 3]) -> [Jet3<T, N>; 3] {
    let rows = [c[1].cross(c[2]), c[2].cross(c[0]), c[0].cross(c[1])];
    let per = Jet::constant(T::constant(1.0)).over(c[0].dot(rows[0]));
    std::array::from_fn(|i| {
        f[0].times(rows[0].coordinate(i))
            .plus(f[1].times(rows[1].coordinate(i)))
            .plus(f[2].times(rows[2].coordinate(i)))
            .times(per)
    })
}

/// What the chords of a stretch from the centroid of its anchors span across the normal, at every node beyond the
/// linear resolution ([`GuidedLoftSurface::new`]), and so which affine map fits them (see the module).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fit {
    /// Nothing: the anchors are one point, the map the identity.
    Identity,
    /// A line, along the chord to this anchor, the longest: the map stretches along it.
    Line(usize),
    /// The plane across the normal, spanned by the chords to these two anchors, the longest and the one farthest
    /// across it: the map fits all chords by least squares.
    Plane(usize, usize),
}

impl Fit {
    /// Whether the map carries every one of `anchors` anchors onto its target: one point, two on a line, three in the
    /// plane. Then the map is that of the anchors the fit names alone, and the rest is 0.
    fn is_exact(self, anchors: usize) -> bool {
        match self {
            Fit::Identity => anchors == 1,
            Fit::Line(_) => anchors == 2,
            Fit::Plane(..) => anchors == 3,
        }
    }
}

/// How a guided loft moves its piece (see the module).
#[derive(Clone, Debug, PartialEq)]
enum Moves {
    /// A ring scaled and turned about its centre.
    Ring {
        /// The deviation of the guide, boxed: as large as all of a stretch.
        deviation: Box<Deviation>,
        /// Per section the chord from the point of the guide to the centre of the ring.
        chord: Vec<Vec3>,
        /// Per section the normal of its plane.
        normals: Vec<Vec3>,
    },
    /// A piece of a stretch moved by the affine map of its anchors.
    Span {
        /// Per anchor its deviation; none for a kept vertex, which does not move.
        deviations: Vec<Option<Deviation>>,
        /// Per anchor, per section, the chord from the centroid of the anchors to it before the move.
        chords: Vec<Vec<Vec3>>,
        /// Per section the normal of its plane.
        normals: Vec<Vec3>,
        /// What the chords span.
        fit: Fit,
        /// The two anchors the piece lies between.
        between: [usize; 2],
        /// The fractions of the way between them where the piece begins and ends.
        fractions: [f64; 2],
    },
}

/// The motion of a guided loft at v, as jets: the point P, its move δ to P′ = P + δ, the columns of M, and for a
/// stretch the rests at the two anchors of the piece.
#[derive(Clone, Copy, Debug)]
struct Motion<T: JetScalar, const N: usize> {
    /// The point P.
    anchor: Jet3<T, N>,
    /// Its move δ.
    moved: Jet3<T, N>,
    /// The columns of M.
    map: [Jet3<T, N>; 3],
    /// The rests r_a and r_b; none for a ring and where the map carries every anchor.
    rest: Option<(Jet3<T, N>, Jet3<T, N>)>,
}

/// How the enclosure of a deviation takes the derivatives of the orders 2 and higher of a guide over a range
/// ([`Deviation::enclosure`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HigherOrders {
    /// Symmetric about 0 from their bounds: no evaluation, but as wide however narrow the range.
    Symmetric,
    /// The orders 2 and 3 in the centred form ([`Range::centred_coordinates`]), their values at the middle m of the
    /// range within the bound of the next order times the reach from m (the mean value theorem), met with the
    /// symmetric range. Intersect the orders 2 to 4 with the signed enclosures of the composition
    /// of the chain with its run where available. As in the Taylor patches, the error of
    /// the evaluation at the middle is not added. Taken for the enclosures of the derivatives of the surface
    /// ([`GuidedLoftSurface::derivative_enclosures`]); its cheap bounds, which the search uses, are symmetric.
    Centred,
}

/// Bounds over a region of the motion of a guided loft and of its derivatives in v, entry k the k-th
/// ([`GuidedLoftSurface::motion_bounds`]).
///
/// Invariant: every entry is not negative; ∞ above the order computed and where interval arithmetic gives no bound.
/// Established by [`GuidedLoftSurface::motion_bounds`].
///
/// # Cost
/// 160 bytes on the stack.
struct MotionBounds {
    /// |M⁽ᵏ⁾| in the operator norm, bounded through the Gram matrix of its columns ([`UpperBound::matrix_norm_over`]).
    map: [UpperBound; 5],
    /// |A⁽ᵏ⁾| of the anchor after the move, A = P + δ̄.
    anchor: [UpperBound; 5],
    /// |c⁽ᵏ⁾| of the rest over the fractions of the region.
    rest: [UpperBound; 5],
    /// |∂u c⁽ᵏ⁾| of the rest.
    rest_slope: [UpperBound; 5],
}

/// A loft surface L moved at each v onto the guides of its piece (see the module); u runs along the piece over [0, 1],
/// v from section to section over the nodes of the loft.
///
/// Invariant: the guidance fits the loft ([`LoftGuidance`]); the anchor, the chords and the fit follow from the loft
/// and the guidance. Established by [`GuidedLoftSurface::new`]. The anchors lie apart at every v, and the surface is
/// regular where it is used, which its creator checks over the face by the normal cone.
///
/// # Cost
/// The loft surface, the guides, and per section the anchor, a chord per anchor and the normal, and per guide its run
/// and a point per section, behind the `Arc` of [`Surface::GuidedLoft`]. An evaluation costs one of the loft, weighted
/// sums over the sections, a point of each guide and some 300 operations of the map on jets, and per anchor beyond
/// those the map carries exactly some 100 more; an
/// enclosure the box and the derivative ranges of the loft, the boxes of its pieces, and those of the guides.
#[derive(Clone, Debug, PartialEq)]
pub struct GuidedLoftSurface {
    loft: LoftSurface,
    guidance: LoftGuidance,
    /// Per section the point of the first anchor there before the move: P(v) = Σⱼ Lⱼ(v) · Pⱼ.
    anchor: Vec<Vec3>,
    /// How the piece moves.
    moves: Moves,
    /// What the bounds of the higher derivatives over a region take from its range of v alone, kept per range
    /// ([`Rows`]).
    rows: Rows,
    /// What the enclosures over a region take from its range of u alone, kept per range ([`Columns`]).
    columns: Columns,
    /// The enclosures and the approximations of the pieces of the range the searches asked for ([`PieceMemo`]).
    pub(crate) memo: PieceMemo,
}

/// What the enclosures and the bounds of the higher derivatives of a guided loft over a region take from its range of v
/// alone, kept per range of v asked for: whether its guides have bounds there and their fourth derivatives may be
/// finite ([`Deviation::higher_bounds`], with the weights), the interval arithmetic of the motion to an order
/// ([`GuidedLoftSurface::motion_bounds`]), that of the enclosures ([`GuidedLoftSurface::enclosed`]) and whether the
/// chord of the map turns far ([`GuidedLoftSurface::turns_far`]). The motion depends on v alone, and the nodes of a
/// subdivision of the parameter plane share their range of v with every node beside them in u: a patch tree of 1,500
/// nodes over a guided loft asked for the bounds of each, the interval arithmetic of the motion on jets of the fourth
/// order three quarters of the cost of each approximation, for a few dozen distinct ranges of v.
///
/// Invariant: each entry depends only on the surface definition and the v interval. The surface fills the
/// entries on demand, including the weight terms in [`GuidedLoftSurface::bounds_of_piece`].
///
/// # Cost
/// Per range of v asked two words, about 700 bytes per order of the motion and as much for the enclosures, and 32 bytes
/// per section for the enclosure. The derivative bounds take another 40 bytes per section and 80 per section
/// per polynomial piece. One lookup per quantity.
#[derive(Clone, Debug, Default)]
struct Rows {
    /// Weight bounds and ranges for the higher derivatives, keyed by the ends of the v interval.
    weights: KeyedCache<(i64, i64), Arc<WeightTerms>>,
    /// Per range of v (the [`total_order_key`]s of its ends) whether the fourth derivatives of the weights and of the
    /// guides may be finite over it; empty where a guide has no bounds there.
    guides: KeyedCache<(i64, i64), Option<bool>>,
    /// Per range of v and length N of the jets the motion over it ([`MotionRow`]).
    motion: KeyedCache<(i64, i64, usize), Arc<MotionRow>>,
    /// Per range of v the ranges of the weights and of the motion with its first derivative over it
    /// ([`GuidedLoftSurface::enclosure_row`]).
    enclosure: KeyedCache<(i64, i64), Arc<EnclosureRow>>,
    /// Per range of v whether the chord of the map turns far over it ([`GuidedLoftSurface::turns_far`]).
    turns: KeyedCache<(i64, i64), bool>,
}

/// What the enclosures of a guided loft over a region take from its range of v alone
/// ([`GuidedLoftSurface::enclosed`]): per weight the ranges of its value and its slope, and the motion with its first
/// derivative by interval arithmetic.
///
/// # Cost
/// About 700 bytes and 32 bytes per section.
#[derive(Debug)]
struct EnclosureRow {
    weights: Vec<[Range; ENCLOSURE_JET]>,
    motion: Motion<Range, ENCLOSURE_JET>,
}

impl PartialEq for Rows {
    /// Always: the entries follow from the definition of the surface, which compares apart.
    fn eq(&self, _: &Rows) -> bool {
        true
    }
}

/// The section ranges for enclosures ([`LoftSurface::section_ranges`]) and the terms for higher derivative bounds
/// ([`LoftSurface::section_terms`]) of a guided loft, kept per range of u asked for, the counterpart of
/// [`Rows`] across. The nodes of a subdivision of the parameter plane share their range of u with every node above and
/// below them in v, and the boxes of the pieces of the sections were a third of an enclosure.
///
/// Invariant: an entry holds what its key computes. Established by [`GuidedLoftSurface::enclosed`] and
/// [`GuidedLoftSurface::bounds_of_piece`].
///
/// # Cost
/// Per range of u asked two words and per section 96 bytes for the enclosure and 272 bytes for the derivative
/// bounds. One lookup per quantity.
#[derive(Clone, Debug, Default)]
struct Columns {
    /// Section bounds and ranges relative to the anchors, keyed by the ends of the u interval.
    terms: KeyedCache<(i64, i64), Option<Arc<Vec<SectionTerms>>>>,
    /// Per range of u (the [`total_order_key`]s of its ends) the ranges of the sections over it.
    sections: KeyedCache<(i64, i64), Arc<Vec<SectionRanges>>>,
}

impl PartialEq for Columns {
    /// Always: the entries follow from the definition of the surface, which compares apart.
    fn eq(&self, _: &Columns) -> bool {
        true
    }
}

/// Per order of a derivative up to the fourth the ranges of the coordinates of a vector.
type OrderRanges = [[Range; 3]; 5];

/// The motion of a guided loft over a range of v ([`GuidedLoftSurface::motion_bounds`]): the bounds of M and of the
/// anchor after the move per order, and the ranges of the rests r_a and r_b − r_a per order, from which the bounds of
/// the rest over a range of u follow.
///
/// Invariant: entries above the order computed are ∞ (the bounds) or the whole line (the ranges). Established by
/// [`GuidedLoftSurface::motion_row`].
///
/// # Cost
/// About 700 bytes.
#[derive(Debug)]
struct MotionRow {
    /// |M⁽ᵏ⁾| in the operator norm, bounded through the Gram matrix of its columns ([`UpperBound::matrix_norm_over`]).
    map: [UpperBound; 5],
    /// |A⁽ᵏ⁾| of the anchor after the move.
    anchor: [UpperBound; 5],
    /// The ranges of the coordinates of r_a⁽ᵏ⁾ and of (r_b − r_a)⁽ᵏ⁾; none for a ring and where the map carries every
    /// anchor.
    rest: Option<(OrderRanges, OrderRanges)>,
}

impl GuidedLoftSurface {
    /// The loft `loft` moved onto the guides of `guidance` (see the module). What the chords of a stretch span is
    /// decided here, over the nodes.
    ///
    /// # Parameters
    /// - `loft`: the surface through the pieces of the sections.
    /// - `guidance`: what the piece follows.
    ///
    /// # Returns
    /// The surface.
    ///
    /// # Preconditions
    /// The invariant of [`LoftGuidance`] against `loft`; each guide meets the loft at each section within its
    /// tolerance; no section of `loft` is a point ([`crate::LoftSection::of_point`]): the motion onto the guides has no pole.
    ///
    /// # Cost
    /// Per guide its run, O(sections²), and a point of the guide per section; per anchor a chord per section.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{
    ///     Circle, Curve, CurveChain, Frame, GuidedLoftSurface, Line, LoftAnchor, LoftBlend, LoftGuidance, LoftGuide,
    ///     LoftSection, LoftSurface, SectionMap, StretchMap, SurfaceEval,
    /// };
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::PI;
    ///
    /// // A segment from (0, 0, 0) to (2, 0, 0) and the same 2 above, its start guided along a half circle that bulges
    /// // out to x = −1 halfway, its end kept: the segment tilts, from (−1, 0, 1) to (2, 0, 1) at v = 1.
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 2.0 };
    /// let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    /// let blend = LoftBlend::new(&[0.0, 2.0]);
    /// let loft = LoftSurface::new(vec![piece(0.0), piece(2.0)], blend);
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::Z).expect("a frame");
    /// let arc = Curve::Circle(Circle::new(frame, 1.0));
    /// let chain = CurveChain::single(arc, PI, 2.0 * PI);
    /// let guide = LoftGuide { chain, parameters: vec![PI, 2.0 * PI], alone: None };
    /// let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
    /// let guidance = LoftGuidance::Span {
    ///     anchors: vec![LoftAnchor::Guide(guide), kept],
    ///     normals: vec![Vec3::Z, Vec3::Z],
    ///     between: [0, 1],
    ///     fractions: [0.0, 1.0],
    ///     map: StretchMap::Affine,
    /// };
    /// let s = GuidedLoftSurface::new(loft, guidance);
    /// assert!(s.eval(0.0, 1.0).dist(Vec3::new(-1.0, 0.0, 1.0)) < 1e-12);
    /// assert!(s.eval(1.0, 1.0).dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-12);
    /// ```
    pub fn new(loft: LoftSurface, guidance: LoftGuidance) -> GuidedLoftSurface {
        assert!(
            loft.sections().iter().all(|s| s.as_point().is_none()),
            "the loft of a guided loft has no section that is a point"
        );
        let blend = loft.blend();
        let n = loft.sections().len();
        let (anchor, moves) = match &guidance {
            LoftGuidance::Ring {
                guide,
                centres,
                normals,
            } => {
                assert!(
                    centres.len() == n && normals.len() == n,
                    "a guided ring has a centre and a normal per section"
                );
                let deviation = Deviation::new(guide, blend);
                let anchor = deviation.through.clone();
                let chord = centres.iter().zip(&anchor).map(|(&c, &p)| c - p).collect();
                let moves = Moves::Ring {
                    deviation: Box::new(deviation),
                    chord,
                    normals: normals.clone(),
                };
                (anchor, moves)
            }
            LoftGuidance::Span {
                anchors,
                normals,
                between,
                fractions,
                map,
            } => {
                assert!(
                    normals.len() == n && between.iter().all(|&k| k < anchors.len()),
                    "a guided stretch has a normal per section and the piece lies between two of its anchors"
                );
                let deviations: Vec<Option<Deviation>> = anchors
                    .iter()
                    .map(|a| match a {
                        LoftAnchor::Guide(g) => Some(Deviation::new(g, blend)),
                        LoftAnchor::Kept(_) => None,
                    })
                    .collect();
                let (anchor, chords) = centred(&anchor_points(anchors), n);
                let moves = Moves::Span {
                    deviations,
                    fit: stretch_fit(*map, &chords, normals),
                    chords,
                    normals: normals.clone(),
                    between: *between,
                    fractions: *fractions,
                };
                (anchor, moves)
            }
        };
        GuidedLoftSurface {
            loft,
            guidance,
            anchor,
            moves,
            rows: Rows::default(),
            columns: Columns::default(),
            memo: PieceMemo::default(),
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

    /// The motion at v as jets ([`Motion`]), each weighted sum over the sections evaluated by `weighted` and each
    /// deviation by `deviation`. A ring: M the similarity of the chord to the centre D into E = D − δ + n (δ · n) /
    /// |n|². A stretch: M the affine map of its chords Dᵢ onto Eᵢ = Dᵢ + δᵢ − δ̄ that keeps the normal (see the
    /// module), and where it may miss an anchor of the piece the rests there.
    fn motion<T: Bounded, const N: usize>(
        &self,
        weighted: impl Fn(&[Vec3]) -> Jet3<T, N>,
        deviation: impl Fn(&Deviation) -> Jet3<T, N>,
    ) -> Motion<T, N> {
        let anchor = weighted(&self.anchor);
        match &self.moves {
            Moves::Ring {
                deviation: guided,
                chord,
                normals,
            } => {
                let moved = deviation(guided.as_ref());
                let d = weighted(chord);
                let n = weighted(normals);
                let lift = n.times(moved.dot(n).over(n.dot(n)));
                Motion {
                    anchor,
                    moved,
                    map: d.similarity_onto(d.minus(moved).plus(lift), None),
                    rest: None,
                }
            }
            Moves::Span {
                deviations,
                chords,
                normals,
                fit,
                between,
                ..
            } => {
                let still = Jet3::constant([T::constant(0.0); 3]);
                // The move of each anchor, on the stack up to INLINE_ANCHORS anchors.
                let (mut inline, mut spilled) = ([still; INLINE_ANCHORS], Vec::new());
                let moves: &mut [Jet3<T, N>] = if deviations.len() <= INLINE_ANCHORS {
                    &mut inline[..deviations.len()]
                } else {
                    spilled.resize(deviations.len(), still);
                    &mut spilled
                };
                for (slot, d) in moves.iter_mut().zip(deviations) {
                    if let Some(d) = d {
                        *slot = deviation(d);
                    }
                }
                let moves = &*moves;
                let per = Jet::constant(T::constant(1.0 / moves.len() as f64));
                let moved = moves.iter().fold(still, |sum, &m| sum.plus(m)).times(per);
                // The chord to anchor k before the move, and its change Eₖ − Dₖ = δₖ − δ̄.
                let chord = |k: usize| weighted(&chords[k]);
                let change = |k: usize| moves[k].minus(moved);
                // The normal as the weights give it: the map of a line and the exact map of three anchors are
                // homogeneous in it; the least squares weigh it against the chords and take it as a unit.
                let n = weighted(normals);
                // Special cases, tested against the least squares: where the map carries every anchor it is that of
                // the anchors the fit names alone, which interval arithmetic encloses without the sums over all.
                let exact = fit.is_exact(chords.len());
                let map = match *fit {
                    Fit::Identity => identity(),
                    Fit::Line(j) => {
                        // r = ((n · n) d − (d · n) n) / ((d · d)(n · n) − (d · n)²): r · d = 1, r · n = 0.
                        let d = chord(j);
                        let (dn, nn) = (d.dot(n), n.dot(n));
                        let r = d
                            .times(nn)
                            .minus(n.times(dn))
                            .times(Jet::constant(T::constant(1.0)).over(d.dot(d).times(nn).minus(dn.times(dn))));
                        let g = if exact {
                            change(j)
                        } else {
                            let zero = Jet::constant(T::constant(0.0));
                            let (mut g, mut weight) = (still, zero);
                            for k in 0..chords.len() {
                                let s = r.dot(chord(k));
                                g = g.plus(change(k).times(s));
                                weight = weight.plus(s.times(s));
                            }
                            g.times(Jet::constant(T::constant(1.0)).over(weight))
                        };
                        let columns = identity::<T, N>();
                        std::array::from_fn(|i| columns[i].plus(g.times(r.coordinate(i))))
                    }
                    Fit::Plane(i, j) if exact => {
                        let (di, dj) = (chord(i), chord(j));
                        carrying([di, dj, n], [di.plus(change(i)), dj.plus(change(j)), n])
                    }
                    Fit::Plane(..) => {
                        // M = K H⁻¹ with H = n nᵀ + Σ Dₖ Dₖᵀ and K = n nᵀ + Σ Eₖ Dₖᵀ, as columns, n a unit.
                        let n = n.times(Jet::constant(T::constant(1.0)).over(n.dot(n).root()));
                        let outer = |a: Jet3<T, N>, b: Jet3<T, N>| -> [Jet3<T, N>; 3] {
                            std::array::from_fn(|r| a.times(b.coordinate(r)))
                        };
                        let (mut h, mut k) = (outer(n, n), outer(n, n));
                        for i in 0..chords.len() {
                            let d = chord(i);
                            let (hd, kd) = (outer(d, d), outer(d.plus(change(i)), d));
                            h = std::array::from_fn(|r| h[r].plus(hd[r]));
                            k = std::array::from_fn(|r| k[r].plus(kd[r]));
                        }
                        carrying(h, k)
                    }
                };
                // The rest Eₖ − M Dₖ.
                let miss = |k: usize| {
                    let d = chord(k);
                    d.plus(change(k)).minus(d.mapped(&map))
                };
                Motion {
                    anchor,
                    moved,
                    map,
                    rest: (!exact).then(|| (miss(between[0]), miss(between[1]))),
                }
            }
        }
    }

    /// The fraction of the way between the two anchors of the piece at u, and its slope along u; 0 and 0 for a ring,
    /// which has no rest.
    fn fraction(&self, u: f64) -> (f64, f64) {
        match &self.moves {
            Moves::Span { fractions, .. } => {
                let slope = fractions[1] - fractions[0];
                (fractions[0] + slope * u, slope)
            }
            Moves::Ring { .. } => (0.0, 0.0),
        }
    }

    /// The ranges of [`GuidedLoftSurface::fraction`] over [u0, u1] of `region` and of its slope, on ranges rounded
    /// outward: they hold the exact fraction f₀ + (f₁ − f₀) u of the stored fractions over the region.
    fn fraction_ranges(&self, region: Box2) -> (Range, Range) {
        match &self.moves {
            Moves::Span { fractions, .. } => {
                let slope = Range::point(fractions[1]).minus(Range::point(fractions[0]));
                let along = slope.times(Range::new(region.min.x, region.max.x));
                (Range::point(fractions[0]).plus(along), slope)
            }
            Moves::Ring { .. } => (Range::point(0.0), Range::point(0.0)),
        }
    }

    /// Enclosures over `region` of the coordinates of S, of S_u and of S_v: of P + δ + M (L − P), M L_u and P_v + δ_v +
    /// M_v (L − P) + M (L_v − P_v), by interval arithmetic on jets; where they come out unbounded, over the halves of
    /// the region in v, united ([`ENCLOSURE_HALVINGS`]). L − P = Σⱼ Lⱼ · (Cⱼ(u) − Pⱼ) comes from the boxes of the
    /// pieces Cⱼ less the anchors Pⱼ ([`GuidedLoftSurface::relative_ranges`]), so that L and P, which move together in
    /// v, are not enclosed apart.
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

    /// True if the chord the map turns, before or after the move, turns by more than [`ENCLOSURE_TURN`] between `v0`
    /// and the middle or between the middle and `v1`: then the map is enclosed in halves.
    ///
    /// # Cost
    /// A lookup; per range of v asked three chords of the map once ([`Rows`]).
    fn turns_far(&self, v0: f64, v1: f64) -> bool {
        let key = (total_order_key(v0), total_order_key(v1));
        self.rows.turns.get_or_build(key, || self.turns_far_over(v0, v1))
    }

    /// [`GuidedLoftSurface::turns_far`], decided.
    fn turns_far_over(&self, v0: f64, v1: f64) -> bool {
        let at = [v0, (v0 + v1) / 2.0, v1].map(|v| self.chord_at(v));
        let far = |a: Vec3, b: Vec3| {
            compare_exact(
                a.angle(b),
                ENCLOSURE_TURN,
                "a turn against the bound of a piece of an enclosure; either side encloses the surface",
            ) == Ordering::Greater
        };
        at.windows(2).any(|w| match (w[0], w[1]) {
            (Some((d0, e0)), Some((d1, e1))) => far(d0, d1) || far(e0, e1),
            _ => false,
        })
    }

    /// The chord the map turns at v and its target: for a ring D = c − P and D − δ, for a stretch the chord of the
    /// fit from the centroid of the anchors to its anchor and the same after the move; none where the map is the
    /// identity or a chord is zero.
    fn chord_at(&self, v: f64) -> Option<(Vec3, Vec3)> {
        let (d, e) = self.loft.blend().with_derivatives_at::<1, _>(v, |weights| {
            let at = |values: &[Vec3]| weighted(weights, values)[0];
            let moved = |d: &Deviation| d.jet(weights, v).at(0);
            match &self.moves {
                Moves::Ring { deviation, chord, .. } => {
                    let d = at(chord);
                    Some((d, d - moved(deviation.as_ref())))
                }
                Moves::Span {
                    deviations,
                    chords,
                    fit,
                    ..
                } => {
                    let j = match *fit {
                        Fit::Identity => return None,
                        Fit::Line(j) | Fit::Plane(j, _) => j,
                    };
                    // The sum of the moves and the move of anchor j, in one pass.
                    let (mut sum, mut own) = (Vec3::ZERO, Vec3::ZERO);
                    for (k, deviation) in deviations.iter().enumerate() {
                        let m = deviation.as_ref().map_or(Vec3::ZERO, moved);
                        sum = sum + m;
                        if k == j {
                            own = m;
                        }
                    }
                    let mean = sum * (1.0 / deviations.len() as f64);
                    let d = at(&chords[j]);
                    Some((d, d + own - mean))
                }
            }
        })?;
        Some((d.normalized()?, e.normalized()?))
    }

    /// The enclosures of [`GuidedLoftSurface::enclosures`] over `region` in one piece, unbounded where a divisor of the
    /// map encloses 0.
    fn enclosed(&self, region: Box2) -> ([Range; 3], [Range; 3], [Range; 3]) {
        let (v0, v1) = (region.min.y, region.max.y);
        let row = self
            .rows
            .enclosure
            .get_or_build((total_order_key(v0), total_order_key(v1)), || {
                Arc::new(self.enclosure_row(v0, v1))
            });
        let (weights, motion) = (&row.weights, row.motion);
        let (u0, u1) = (region.min.x, region.max.x);
        let sections = self
            .columns
            .sections
            .get_or_build((total_order_key(u0), total_order_key(u1)), || {
                Arc::new(self.loft.section_ranges(u0, u1))
            });
        let x = Jet3::of_ranges(self.relative_ranges(&sections, weights));
        let (su, _) = LoftSurface::derivative_ranges_of(&sections, weights);
        let mut surface = x.mapped(&motion.map).plus(motion.anchor).plus(motion.moved);
        let mut along_u = Jet3::of_ranges([su, [Range::point(0.0); 3]]).mapped(&motion.map);
        if let Some((ra, rb)) = motion.rest {
            // c = r_a + f (r_b − r_a) over the fractions of the region, c_u = (f₁ − f₀)(r_b − r_a).
            let (f, slope) = self.fraction_ranges(region);
            let difference = rb.minus(ra);
            surface = surface.plus(ra).plus(difference.times(Jet::constant(f)));
            let du = difference.times(Jet::constant(slope));
            along_u = along_u.plus(Jet3::of_ranges([du.ranges(0), [Range::point(0.0); 3]]));
        }
        (surface.ranges(0), along_u.ranges(0), surface.ranges(1))
    }

    /// What [`GuidedLoftSurface::enclosed`] takes from [v0, v1] alone ([`EnclosureRow`]): the ranges of the weights
    /// and the motion over it by interval arithmetic on jets of the value and the slope.
    ///
    /// # Cost
    /// The ranges of the weights, the enclosures of the deviations and the map on jets of ranges.
    fn enclosure_row(&self, v0: f64, v1: f64) -> EnclosureRow {
        let weights = self.loft.blend().weight_ranges::<ENCLOSURE_JET>(v0, v1);
        let motion = self.motion(
            |values| weighted_ranges(&weights, values),
            |d| {
                d.enclosure(&weights, v0, v1, HigherOrders::Symmetric)
                    .expect("the value and the slope of a guide are enclosed without bounds of higher derivatives")
            },
        );
        EnclosureRow { weights, motion }
    }

    /// Ranges of the coordinates of L − P = Σⱼ Lⱼ(v) · (Cⱼ(u) − Pⱼ) and of its derivative in v over a region, summed
    /// about the middle r of the first relative box: r + Σⱼ Lⱼ · (bⱼ − r) and Σⱼ Lⱼ′ · (bⱼ − r) with bⱼ the box of
    /// piece j over the range of u less its anchor, the point of the first guide there, as the loft sums its boxes
    /// ([`LoftSurface::bounding_box`]). From the ranges of the sections over the range of u (`sections`,
    /// [`LoftSurface::section_ranges`]) and the weight ranges in v ([`LoftBlend::weight_ranges`]).
    fn relative_ranges(&self, sections: &[SectionRanges], weights: &[[Range; ENCLOSURE_JET]]) -> [[Range; 3]; 2] {
        let relative = |j: usize| {
            let b = sections[j].value;
            std::array::from_fn::<Range, 3, _>(|k| {
                let a = self.anchor[j].component(k);
                Range::new(b[k].lo() - a, b[k].hi() - a)
            })
        };
        let first = relative(0);
        let reference: [f64; 3] = std::array::from_fn(|k| (first[k].lo() + first[k].hi()) / 2.0);
        let mut value = reference.map(Range::point);
        let mut slope = [Range::point(0.0); 3];
        for (j, &[l, dl]) in weights.iter().enumerate() {
            let b = relative(j);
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

    /// The box of [`SurfaceEval::bounding_box`] over `region` ([`GuidedLoftSurface::box_and_enclosures`]).
    fn box_of(&self, region: Box2) -> Box3 {
        self.box_and_enclosures(region).0
    }

    /// The box of [`SurfaceEval::bounding_box`] over `region`, and the enclosures of [`GuidedLoftSurface::enclosures`]
    /// over the whole region where the box was built from them in one piece (one span in v, no halving by the turn),
    /// so that a caller who needs both ([`SurfaceEval::first_order_enclosures`]) does not compute them twice; the same
    /// enclosures as computed again.
    fn box_and_enclosures(&self, region: Box2) -> (Box3, Option<Enclosures>) {
        let (v0, v1) = (region.min.y, region.max.y);
        if !(v0.is_finite() && v1.is_finite()) || is_sliver(v0, v1) {
            let (b, whole) = self.box_of_span(region);
            return (b, Some(whole));
        }
        let (_, vs) = self.spans(region);
        if let [_, _] = vs.as_slice() {
            return self.box_of_turn(region, 0);
        }
        let b = vs.windows(2).fold(Box3::empty(), |b, w| {
            let piece = Box2::new(Vec2::new(region.min.x, w[0]), Vec2::new(region.max.x, w[1]));
            b.union(&self.box_of_turn(piece, 0).0)
        });
        (b, None)
    }

    /// The box of [`SurfaceEval::bounding_box`] over `region`, halved in v from `depth` on down to
    /// [`ENCLOSURE_HALVINGS`] where the chord of the map turns by more than [`ENCLOSURE_TURN`] over it
    /// ([`GuidedLoftSurface::turns_far`]), the halves united; and the enclosures over `region` where it was not halved.
    fn box_of_turn(&self, region: Box2, depth: usize) -> (Box3, Option<Enclosures>) {
        let (v0, v1) = (region.min.y, region.max.y);
        if depth == ENCLOSURE_HALVINGS || is_sliver(v0, v1) || !self.turns_far(v0, v1) {
            let (b, whole) = self.box_of_span(region);
            return (b, Some(whole));
        }
        let middle = (v0 + v1) / 2.0;
        let lower = Box2::new(region.min, Vec2::new(region.max.x, middle));
        let upper = Box2::new(Vec2::new(region.min.x, middle), region.max);
        let b = self
            .box_of_turn(lower, depth + 1)
            .0
            .union(&self.box_of_turn(upper, depth + 1).0);
        (b, None)
    }

    /// The box of [`SurfaceEval::bounding_box`] over `region` in one piece: the common part of the enclosure and of the
    /// centred form; and the enclosures over `region` it was built from.
    fn box_of_span(&self, region: Box2) -> (Box3, Enclosures) {
        let whole = self.enclosures(region);
        let (value, su, sv) = whole;
        let half = (region.max - region.min) * 0.5;
        if !(half.x.is_finite() && half.y.is_finite()) {
            return (box3(value), whole);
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
        (box3(ranges), whole)
    }

    /// The bounds of the higher derivatives over `region` in one piece ([`SurfaceEval::higher_derivative_bounds`]), and
    /// whether the region fits one span of the weights with continuous third derivatives of the guides and
    /// sections. With S = A + M X + c, A =
    /// P + δ̄ the anchor after the move, X
    /// = L − P and c linear in u, ∂uⁱ ∂vᵏ S = Σⱼ C(k, j) M⁽ᵏ⁻ʲ⁾ ∂uⁱ ∂vʲ X + δᵢ₀ (A⁽ᵏ⁾ + c⁽ᵏ⁾) + δᵢ₁ ∂u c⁽ᵏ⁾, bounded
    /// term by term: X by the loft about the anchors ([`LoftSurface::relative_derivative_bounds`]), M, A and the rests
    /// by [`GuidedLoftSurface::motion_bounds`]. Empty where a guide or a section has no bounds over the region.
    fn bounds_of_piece(&self, region: Box2) -> Option<(HigherDerivativeBounds, bool)> {
        let (v0, v1) = (region.min.y, region.max.y);
        let (u0, u1) = (region.min.x, region.max.x);
        let sections = self
            .columns
            .terms
            .get_or_build((total_order_key(u0), total_order_key(u1)), || {
                self.loft.section_terms(u0, u1, |j| self.anchor[j]).map(Arc::new)
            })?;
        let weights = self
            .rows
            .weights
            .get_or_build((total_order_key(v0), total_order_key(v1)), || {
                Arc::new(self.loft.blend().weight_terms(v0, v1))
            });
        let x = weights.relative_bounds(&sections);
        let smooth = self.row_guides(v0, v1)? && (0..=4).all(|i| x[i][4 - i].is_finite());
        let m = if smooth {
            self.motion_bounds::<5>(region)
        } else {
            self.motion_bounds::<4>(region)
        };
        let entry = |n: usize, i: usize| {
            let k = n - i;
            let moved: UpperBound = (0..=k)
                .map(|j| UpperBound::new(binomial(k, j)) * (m.map[k - j] * x[i][j]))
                .sum();
            match i {
                0 => moved + m.anchor[n] + m.rest[n],
                1 => moved + m.rest_slope[k],
                _ => moved,
            }
        };
        let third = std::array::from_fn(|i| entry(3, i));
        let fourth = if smooth {
            std::array::from_fn(|i| entry(4, i))
        } else {
            [UpperBound::INFINITY; 5]
        };
        Some((HigherDerivativeBounds { third, fourth }, smooth))
    }

    /// Enclosures over `region` of the coordinates of every ∂uⁱ ∂vʲ S with 1 ≤ i + j ≤ 4 of S = A + M X + c (see
    /// [`GuidedLoftSurface::bounds_of_piece`]): ∂uⁱ ∂vʲ S = Σₖ C(j, k) M⁽ʲ⁻ᵏ⁾ ∂uⁱ ∂vᵏ X + δᵢ₀ (A⁽ʲ⁾ + c⁽ʲ⁾) + δᵢ₁ ∂u
    /// c⁽ʲ⁾, every term a range per coordinate: the motion on jets of five ranges ([`GuidedLoftSurface::motion`] with
    /// [`Deviation::enclosure`], centred), X = L − P by its ranges ([`LoftSurface::smooth_derivative_ranges`]). Empty
    /// where a third derivative may jump in v ([`GuidedLoftSurface::row_guides`]) or
    /// a section has no bounds of the fourth order over the range of u.
    ///
    /// # Cost
    /// The motion on jets of five ranges (some thousand products of ranges), the ranges of X and some five hundred
    /// operations on ranges: 1.1 to 1.4 times the cheap bounds, 25 to 75 µs per region on the guided lofts of the
    /// tests.
    fn enclosed_derivatives(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let (v0, v1) = (region.min.y, region.max.y);
        if !self.row_guides(v0, v1)? {
            return None;
        }
        let weights = self.loft.blend().weight_ranges::<5>(v0, v1);
        let motion = self.motion(
            |values| weighted_ranges(&weights, values),
            |d| {
                d.enclosure(&weights, v0, v1, HigherOrders::Centred)
                    .expect("every guide has bounds over the range, which the rows of the guides tell")
            },
        );
        // ∂uⁱ ∂vᵏ X of X = L − P over ranges.
        let x = self.loft.smooth_derivative_ranges(region, |m| self.anchor[m])?;
        let (f, slope) = self.fraction_ranges(region);
        let anchor = motion.anchor.plus(motion.moved);
        Some(DerivativeEnclosures::from_fn(|i, j| {
            let mut sum = [Range::point(0.0); 3];
            for (k, xs) in x[i].iter().enumerate().take(j + 1) {
                let factor = binomial(j, k);
                for (column, xc) in motion.map.iter().zip(xs) {
                    let entries = column.ranges(j - k);
                    for (slot, e) in sum.iter_mut().zip(entries) {
                        *slot = slot.plus(e.times(*xc).scaled(factor));
                    }
                }
            }
            if i == 0 {
                let a = anchor.ranges(j);
                for (slot, r) in sum.iter_mut().zip(a) {
                    *slot = slot.plus(r);
                }
            }
            if let Some((ra, rb)) = motion.rest {
                let (start, difference) = (ra.ranges(j), rb.minus(ra).ranges(j));
                for (c, slot) in sum.iter_mut().enumerate() {
                    match i {
                        0 => *slot = slot.plus(start[c]).plus(f.times(difference[c])),
                        1 => *slot = slot.plus(slope.times(difference[c])),
                        _ => {}
                    }
                }
            }
            sum
        }))
    }

    /// Bounds over `region` of the motion and its derivatives in v up to the order N − 1 (∞ above), by interval
    /// arithmetic on jets of that order ([`GuidedLoftSurface::motion`]) with the ranges of the weights
    /// ([`LoftBlend::weight_ranges`]) and the deviation enclosures ([`Deviation::enclosure`]): of the matrix M by its
    /// operator norm over the ranges of its columns ([`UpperBound::matrix_norm_over`]; for a rotation times a scale the
    /// scale, where the Frobenius norm was √3 times it), of the anchor after the move A = P + δ̄, of the rest c = r_a +
    /// f (r_b − r_a) over the fractions f of the region and of ∂u c = (f₁ − f₀)(r_b − r_a); 0 for the rests where there
    /// are none.
    ///
    /// # Preconditions
    /// Every guide has bounds of its higher derivatives over `region` ([`Deviation::higher_bounds`]); N is 4 or 5.
    ///
    /// # Cost
    /// Per range of v the interval arithmetic of the motion once ([`GuidedLoftSurface::motion_row`]), then a lookup and
    /// the rests over the fractions of the region.
    fn motion_bounds<const N: usize>(&self, region: Box2) -> MotionBounds {
        let (v0, v1) = (region.min.y, region.max.y);
        let key = (total_order_key(v0), total_order_key(v1), N);
        let row = self
            .rows
            .motion
            .get_or_build(key, || Arc::new(self.motion_row::<N>(v0, v1)));
        let mut bounds = MotionBounds {
            map: row.map,
            anchor: row.anchor,
            rest: [UpperBound::INFINITY; 5],
            rest_slope: [UpperBound::INFINITY; 5],
        };
        let (f, slope) = self.fraction_ranges(region);
        let slope = UpperBound::new(slope.largest_magnitude());
        let rest = row.rest.map(|(ra, difference)| {
            let (ra, difference) = (
                Jet3::<Range, N>::of_ranges(std::array::from_fn(|k| ra[k])),
                Jet3::<Range, N>::of_ranges(std::array::from_fn(|k| difference[k])),
            );
            (ra.plus(difference.times(Jet::constant(f))), difference)
        });
        for k in 0..N {
            (bounds.rest[k], bounds.rest_slope[k]) = match rest {
                Some((at, difference)) => (
                    UpperBound::length_over(at.ranges(k)),
                    slope * UpperBound::length_over(difference.ranges(k)),
                ),
                None => (UpperBound::ZERO, UpperBound::ZERO),
            };
        }
        bounds
    }

    /// The motion over [v0, v1] by interval arithmetic on jets of length N ([`MotionRow`]), for
    /// [`GuidedLoftSurface::motion_bounds`].
    ///
    /// # Preconditions
    /// Those of [`GuidedLoftSurface::motion_bounds`].
    ///
    /// # Cost
    /// The ranges of the weights, the enclosures of the deviations and the map on jets of ranges: some thousand
    /// interval products for N = 5.
    fn motion_row<const N: usize>(&self, v0: f64, v1: f64) -> MotionRow {
        let weights = self.loft.blend().weight_ranges::<N>(v0, v1);
        let motion = self.motion(
            |values| weighted_ranges(&weights, values),
            |d| {
                d.enclosure(&weights, v0, v1, HigherOrders::Symmetric)
                    .expect("the guides have bounds over the region, the precondition")
            },
        );
        let mut row = MotionRow {
            map: [UpperBound::INFINITY; 5],
            anchor: [UpperBound::INFINITY; 5],
            rest: None,
        };
        let anchor = motion.anchor.plus(motion.moved);
        for k in 0..N {
            // The operator norm over the ranges of the columns: |M⁽ᵏ⁾ x| ≤ the bound · |x| for every x.
            row.map[k] = UpperBound::matrix_norm_over(std::array::from_fn(|j| motion.map[j].ranges(k)));
            row.anchor[k] = UpperBound::length_over(anchor.ranges(k));
        }
        row.rest = motion.rest.map(|(ra, rb)| {
            let difference = rb.minus(ra);
            let whole = [Range::ALL; 3];
            (
                std::array::from_fn(|k| if k < N { ra.ranges(k) } else { whole }),
                std::array::from_fn(|k| if k < N { difference.ranges(k) } else { whole }),
            )
        });
        row
    }

    /// Whether the searches take the guided loft over `region` by Taylor patches ([`Surface::has_taylor_patches`]): as
    /// they take each guide by Taylor pieces over the range of its chain that the range of v runs through; the
    /// sections of the loft are no curves on surfaces.
    ///
    /// # Preconditions
    /// `region` is bounded.
    ///
    /// # Cost
    /// Per guide that of [`CurveChain::has_taylor_pieces`]: O(pieces), and the parts of the range where the chain holds
    /// a curve on a surface (one allocation).
    pub(crate) fn has_taylor_patches(&self, region: Box2) -> bool {
        let takes = |d: &Deviation| d.has_taylor_pieces(region.min.y, region.max.y);
        match &self.moves {
            Moves::Ring { deviation, .. } => takes(deviation),
            Moves::Span { deviations, .. } => deviations.iter().flatten().all(takes),
        }
    }

    /// Whether the fourth derivatives of the weights and of every guide may be finite over [v0, v1].
    /// No third derivative of a weight ([`LoftBlend::smooth_over`]) or guide may jump there
    /// ([`Deviation::higher_bounds`]); empty where a guide has no bounds. Kept per range ([`Rows`]).
    ///
    /// # Cost
    /// A lookup; per range of v asked the hodographs of a weight and the bounds of each guide once.
    fn row_guides(&self, v0: f64, v1: f64) -> Option<bool> {
        let key = (total_order_key(v0), total_order_key(v1));
        self.rows.guides.get_or_build(key, || {
            let mut smooth = self.loft.blend().smooth_over(v0, v1);
            for deviation in self.deviations() {
                smooth &= deviation.higher_bounds(v0, v1)?[3].is_finite();
            }
            Some(smooth)
        })
    }

    /// [`SurfaceEval::derivatives`] up to the order N − 1, on jets of length N.
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`MAX_DERIVATIVE_ORDER`] + 1.
    fn derivatives_to<const N: usize>(&self, u: f64, v: f64) -> SurfaceDerivatives {
        let rows = self.jet::<N>(u, v);
        SurfaceDerivatives::from_fn(N - 1, |i, j| rows[i][j])
    }

    /// The v jets of the u derivatives through total order N − 1. Apply the motion of the guides to
    /// each row of the loft, keeping the section itself for the pure u derivatives at a node.
    ///
    /// # Preconditions
    /// The surface is defined at (u, v), 1 ≤ N ≤ [`NEXT_DERIVATIVE_ORDER`] + 1. Order four requires
    /// [`GuidedLoftSurface::has_fourth_derivatives`].
    fn jet<const N: usize>(&self, u: f64, v: f64) -> [[Vec3; N]; N] {
        let blend = self.loft.blend();
        let node = blend.node_at(v).is_some();
        let (mut rows, motion) = blend.with_derivatives_at::<N, _>(v, |weights| {
            (
                self.loft
                    .jet_weighted(u, v, weights)
                    .expect("the sections support the requested order"),
                self.motion(|values| Jet3::of(weighted(weights, values)), |d| d.jet(weights, v)),
            )
        });
        let (p, m) = (motion.anchor, &motion.map);
        let (f, slope) = self.fraction(u);
        for (i, row) in rows.iter_mut().enumerate() {
            let x = Jet3::of(*row);
            // The rest c = (1 − f) r_a + f r_b, linear in u: c_u = (f₁ − f₀)(r_b − r_a), nothing beyond.
            let rest = motion.rest.map(|(ra, rb)| match i {
                0 => ra.times(Jet::constant(1.0 - f)).plus(rb.times(Jet::constant(f))),
                1 => rb.minus(ra).times(Jet::constant(slope)),
                _ => Jet3::constant([0.0; 3]),
            });
            let mut surface = if i == 0 {
                x.minus(p).mapped(m).plus(p).plus(motion.moved)
            } else {
                x.mapped(m)
            };
            if let Some(rest) = rest {
                surface = surface.plus(rest);
            }
            for (k, slot) in row.iter_mut().enumerate().take(N - i).skip(usize::from(node)) {
                *slot = surface.at(k);
            }
        }
        rows
    }

    /// The box `b` cut at the ends beyond which the surface is not evaluated ([`crate::Surface::held_at_ends`]): in u
    /// those of its loft ([`LoftSurface::held_at_ends`]), in v where a guide is not evaluated
    /// ([`CurveChain::held_range`], mapped to v by its run).
    ///
    /// # Cost
    /// A lookup per guide; on the first ask up to four inversions of its run each.
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        self.deviations().fold(self.loft.held_at_ends(b), |b, deviation| {
            b.intersection(&ParameterAxis::V.band(deviation.ends().held))
        })
    }

    /// The deviations of the guides.
    fn deviations(&self) -> impl Iterator<Item = &Deviation> {
        let (ring, span) = match &self.moves {
            Moves::Ring { deviation, .. } => (Some(deviation.as_ref()), &[][..]),
            Moves::Span { deviations, .. } => (None, deviations.as_slice()),
        };
        ring.into_iter().chain(span.iter().flatten())
    }
}

impl SurfaceEval for GuidedLoftSurface {
    /// The section itself at a node as the loft gives it; otherwise P + δ + M (L − P) + c.
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let blend = self.loft.blend();
        if blend.node_at(v).is_some() {
            return self.loft.eval(u, v);
        }
        let (point, motion) = blend.with_derivatives_at::<1, _>(v, |weights| {
            (
                self.loft.eval_weighted(u, weights),
                self.motion(|values| Jet3::of(weighted(weights, values)), |d| d.jet(weights, v)),
            )
        });
        let moved = Jet3::of([point])
            .minus(motion.anchor)
            .mapped(&motion.map)
            .plus(motion.anchor)
            .plus(motion.moved)
            .at(0);
        match motion.rest {
            Some((ra, rb)) => {
                let (f, _) = self.fraction(u);
                moved + ra.at(0) * (1.0 - f) + rb.at(0) * f
            }
            None => moved,
        }
    }

    /// ∂u^i ∂v^k S by the rule of Leibniz on jets in v: for i > 0 the jet of M times that of ∂u^i L, for i = 0 that of
    /// M times L − P plus those of P and δ; the rest where there is one, linear in u. At a node the derivatives along u
    /// alone are those of the section. One evaluation of the loft, of each weight and of each guide, on
    /// jets as long as the order asks ([`GuidedLoftSurface::derivatives_to`]), no allocation. The places up to the
    /// order are the same values whatever the length of the jets.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        match order {
            0 => self.derivatives_to::<1>(u, v),
            1 => self.derivatives_to::<2>(u, v),
            2 => self.derivatives_to::<3>(u, v),
            _ => self.derivatives_to::<{ MAX_DERIVATIVE_ORDER + 1 }>(u, v),
        }
    }

    /// The motion has fourth derivatives where the loft and every piece of its guides do. The weights and
    /// guide runs are piecewise cubic. At a joint the chain selects the same piece as at lower orders.
    fn has_fourth_derivatives(&self) -> bool {
        self.loft.has_fourth_derivatives()
            && self
                .deviations()
                .all(|d| d.chain.pieces().iter().all(|p| p.curve.has_fourth_derivative()))
    }

    /// The five fourth partials of the moved loft, from the same jets as the lower orders.
    /// Empty where a section or a guide lacks the derivatives. One pass over the sections and guide pieces
    /// for availability, then one evaluation of each section and guide.
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        self.has_fourth_derivatives().then(|| {
            let rows = self.jet::<FOURTH_DERIVATIVES>(u, v);
            std::array::from_fn(|i| rows[i][NEXT_DERIVATIVE_ORDER - i])
        })
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.normal_off_folds(u, v)
            .expect("a guided loft surface is regular where it is used")
    }

    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        self.derivatives(u, v, 1).normal()
    }

    /// Those of the loft: 1 in u where every piece is a whole ring, which the map keeps, the same for all of u; never
    /// in v.
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        self.loft.periods()
    }

    /// [`GuidedLoftSurface::defined_range`], that of its loft, cut in v where a guide is not evaluated beyond
    /// ([`GuidedLoftSurface::held_at_ends`]): a guide that follows one piece of its chain alone may have data over a
    /// part of the loft only. An end of the loft that lies beyond such an end by no more than the parameter resolution
    /// stays, as in [`GuidedLoftSurface::domain`].
    fn defined_region(&self) -> Option<Box2> {
        let mut region = self.defined_range();
        for deviation in self.deviations() {
            let held = deviation.ends().held;
            if held.holds(region.min.y) == Placement::Before {
                region.min.y = held.lo();
            }
            if held.holds(region.max.y) == Placement::Beyond {
                region.max.y = held.hi();
            }
        }
        Some(region)
    }

    /// That of the loft: the sections decide where u is defined, and in v the weights and the guides continue (a guide
    /// on its extension); cut in v where a guide ends, with its reason ([`CurveChain::domain`]):
    /// [`EndOfData`](crate::DomainLimit::EndOfData) where the data of its curve end,
    /// [`Singular`](crate::DomainLimit::Singular) at the pole of the map of a piece alone. An end of `within` that lies
    /// beyond such an end by no more than the parameter resolution is not cut: the end is an inverse of the run, known
    /// to that resolution, and a face that ends with its guide has its sides there. Where the map degenerates (the
    /// guides meet, a target chord turns against its chord) the surface is not regular, which the creator checks over
    /// the face.
    fn domain(&self, within: Box2) -> Domain {
        let mut domain = self.loft.domain(within);
        if domain.range.is_empty() {
            return domain;
        }
        for deviation in self.deviations() {
            let CurveDomain { range, start, end } = deviation.ends().domain;
            let (lo, hi) = range.expect("the domain of a guide holds it").ends();
            if compare_parameters(lo, domain.range.min.y) == Comparison::Greater {
                domain.range.min.y = lo;
                domain.limits[SurfaceSide::VMin.index()] = start;
            }
            if compare_parameters(hi, domain.range.max.y) == Comparison::Less {
                domain.range.max.y = hi;
                domain.limits[SurfaceSide::VMax.index()] = end;
            }
            if compare_exact(
                domain.range.min.y,
                domain.range.max.y,
                "the ends of the range in v after a cut",
            ) == Ordering::Greater
            {
                return Domain {
                    range: Box2::empty(),
                    limits: domain.limits,
                };
            }
        }
        domain
    }

    /// The union over the spans in v of the region ([`SurfaceEval::spans`]), each halved where the chord of the map
    /// turns far ([`GuidedLoftSurface::box_of_turn`]), of per coordinate the common part of two enclosures: P + δ + M (L − P) by interval arithmetic
    /// ([`GuidedLoftSurface::enclosures`]), and the centred form S(m) + S_u · [−h_u, h_u] + S_v · [−h_v, h_v] about the
    /// middle m of the piece with its half widths h and the enclosures of the derivatives there. Both hold the surface
    /// over the piece, so their common part does. Conservative up to rounding.
    fn bounding_box(&self, region: Box2) -> Box3 {
        self.box_of(region)
    }

    /// The extents of one box ([`SurfaceEval::bounding_box`]) along each of `ds`: the same values as one box per
    /// direction, which the default asks, for a sixth of the work of the six directions of a subdivision.
    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        let b = self.bounding_box(region);
        ds.iter().map(|&d| b.extent_along(d)).collect()
    }

    /// The cone about the box of S_u × S_v, from their enclosures by the interval arithmetic of the cross product
    /// ([`cross_of_ranges`]); no statement where the box holds the origin or is unbounded.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (_, su, sv) = self.enclosures(region);
        cone_of_ranges(su, sv)
    }

    /// The four from the work of two: the box with the enclosures of the region where it built them in one piece
    /// ([`GuidedLoftSurface::box_and_enclosures`]), else the enclosures once more; the cone and the bounds from those
    /// enclosures, and the extents of the oriented box from the box. The same values as each method gives.
    fn first_order_enclosures(&self, region: Box2) -> FirstOrderEnclosures {
        let (space, whole) = self.box_and_enclosures(region);
        let (_, su, sv) = whole.unwrap_or_else(|| self.enclosures(region));
        FirstOrderEnclosures {
            space,
            oriented: oriented_box_with(self, region, |axes| {
                axes.iter().map(|&d| space.extent_along(d)).collect()
            }),
            cone: cone_of_ranges(su, sv),
            derivatives: Some(Vec2::new(
                UpperBound::length_over(su).value(),
                UpperBound::length_over(sv).value(),
            )),
        }
    }

    /// Those of the loft, and in v the boundaries of the spans of the guides mapped to v by their runs, merged and
    /// without slivers.
    ///
    /// # Preconditions
    /// Those of the trait; the region is bounded in u where a section is a circle or an ellipse.
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Those of the loft, and across v the boundaries of the spans of the guides mapped to v by their runs, among them
    /// the joins of the pieces of their chains, as joints of [`C1_JOINT_ORDER`]: a chain joins C1, its curvature may
    /// jump there ([`LoftGuide::joints`]).
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = self.loft.singularities(region);
        let (v0, v1) = across(region, ParameterAxis::U);
        let mut inner = Vec::new();
        for deviation in self.deviations() {
            deviation.inner_bounds(v0, v1, &mut inner);
        }
        lines_in(
            &mut out,
            ParameterAxis::U,
            (v0, v1),
            inner.into_iter().map(|at| (at, SingularityKind::Joint(C1_JOINT_ORDER))),
        );
        canonical(out)
    }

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
        Some(Vec2::new(
            UpperBound::length_over(su).value(),
            UpperBound::length_over(sv).value(),
        ))
    }

    /// ∂uⁱ ∂vᵏ S of S = P + δ̄ + M (L − P) + c by the rule of Leibniz in v, each term bounded by the product of the
    /// bounds of its factors: M, P + δ̄ and the rests by interval arithmetic on jets of the order 4 over the range of v
    /// (the order 3 where a third derivative may jump within it), L − P by the loft about its anchors
    /// ([`LoftSurface::relative_derivative_bounds`]); over the halves of the region in v where interval arithmetic
    /// gives no bound, down to [`ENCLOSURE_HALVINGS`] halvings ([`bounds_over_halves`]). The fourth ones ∞ where a node
    /// of the weights, a knot of a section or a span of a guide with a jump in its third derivative lies within the
    /// region. Empty where a guide passes a joint of its chain within the region, at which the second derivatives of
    /// the surface jump, and where a guide or a section has no bounds.
    ///
    /// # Cost
    /// Per distinct range of u the section terms, per distinct range of v the weight terms, guide bounds and
    /// motion on jets. Per piece O(25 · sections) range operations per span of the weights to combine the axes.
    /// At most 2⁷ − 1 pieces where the map turns far.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        bounds_over_halves(region, ENCLOSURE_HALVINGS, &|piece| self.bounds_of_piece(piece))
    }

    /// ∂uⁱ ∂vʲ S of S = A + M X + c over ranges per coordinate ([`GuidedLoftSurface::enclosed_derivatives`]), the sums
    /// of the rule of Leibniz as ranges, so that the terms M⁽ʲ⁻ᵏ⁾ ∂vᵏ X, which cancel where the guides run straight,
    /// are not added by their lengths.
    ///
    /// # Cost
    /// The motion on jets of five ranges per coordinate and the sections over the range of u; see
    /// [`GuidedLoftSurface::enclosed_derivatives`].
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        self.enclosed_derivatives(region)
    }

    /// The curve of the line on this surface, each with the parameter of the surface: the moved curves have no type of
    /// their own. Never empty, as for the loft: a guided loft has no pole.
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

    /// Those of the loft: both free.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, false]
    }

    /// The images of the loft and of the guides; the map, built from anchors, rings and their affine maps, commutes
    /// with a similarity.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::GuidedLoft(Arc::new(GuidedLoftSurface::new(
            self.loft.moved(t)?,
            self.guidance.similar(t)?,
        ))))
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
