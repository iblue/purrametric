//! The flattening of a set of pieces of surfaces into one plane: each patch (a surface over the region its loops bound,
//! e.g. a Face) mapped onto the plane by its development, laid out rigidly beside its neighbours along their joins
//! (the curves of an edge they share smoothly), and repeated where the patches go around by a motion R of the plane.
//! E.g. the plane of a sketch drawn on curved Faces. The flattening knows no Faces: patches, joins and the origin are
//! given as data, and the errors name patches and joins.
//!
//! **The map.** The map of patch f is Φ_f = M_f ∘ m_f ∘ D_f: its development D_f ([`Development`]), mirrored by m_f,
//! (x, y) ↦ (x, −y), where the patch lies against its surface, so that the plane looks at every patch from the side it
//! faces, and moved by the rigid motion M_f. Its inverse Ψ_f takes a point of the plane back to the parameters.
//!
//! **The layout.** The patch of the origin is moved so that the origin goes to (0, 0) and the direction of S_u there to
//! +x. The origin may lie beyond its patch, where a closed form of the development goes on; a computed one ends with
//! the box of its patch and is continued from the nearest place of the box by its derivatives there. The others are
//! laid out across the joins of a spanning tree, breadth first from the origin: the motion that takes the points of the
//! join on the new patch onto those on the placed one. A join that does not fit within the sum of the tolerances of the
//! two sides means that the two developments of its edge differ.
//!
//! **Going around.** Every way around the patches gives a motion: a join outside the tree compares the placement its
//! patch has with the one the join would give it, and a patch that winds around its surface compares its development
//! with itself one period on. Such a motion within [`pm_numerics::LINEAR_RESOLUTION`] of the identity over the flat
//! means the way comes back (a hole); otherwise it goes around a band and is R or its inverse. All of them must agree:
//! one R, or [`FlatteningError::WaysGoAround`] naming every way that does not come back: developable patches have no
//! curvature, so the developments along two paths around one way agree, and a way whose motion is not a power of R runs
//! around another way, which goes around as well. Two independent ways may also go around by the same R: each boundary
//! of the patches is walked along its lanes, across the joins at their ends, adding up the powers of R of the joins it
//! crosses and of the periods of a window it steps over; one band with holes has two boundaries that go around, by R
//! and by R⁻¹, and more than two are [`FlatteningError::WaysGoAround`] as well. Patches of least strain are held to the
//! powers of R before the solve (the turns of their ties, R once around a patch that winds), and the same walk refuses
//! them there.
//!
//! **Turns.** Around a band the flat is a row of turns, copies of the main turn moved by Rᵏ. A translation R puts them
//! side by side without end; a rotation R about a centre c turns them about it, and the flat reaches half a revolution
//! from the origin to either side, where the cut, a ray from c, ends it. Every point within the reach has a turn
//! coordinate, how many turns along R it lies from the origin ([`Turns::coordinate`]), and the main turn holds the
//! points within half a turn of the origin: its ends are the two lines across R, or the two rays from c, half a turn
//! on either side. Where a patch closes around its surface or a ring of patches meets itself plays no part.
//!
//! **The layout and the main turn.** The layout lays every patch once, cut where it closes: a patch that winds over a
//! window of one period, a ring of patches at a join outside the tree. That copy is how the maps Φ_f are placed, not
//! the main turn: a point of the layout lies on the main turn moved by the turns of its own coordinate
//! ([`Flattening::turn_at`]), so that the main turn is the layout cut at its ends and every piece moved onto it.
//!
//! **One-to-one.** The flat must not lie over itself within its reach ([`FlatteningError::Overlaps`]); [`proof`]
//! proves it.
//!
//! **Curved patches.** A patch whose surface cannot be unrolled is laid flat together with the other such patches it is
//! joined to: where they all lie on one torus, by the map of least strain that keeps its meridians, in closed form
//! ([`meridian`]); otherwise by the map of least strain, solved ([`strain`]). A join between such a patch
//! and a developable one is refused ([`FlatteningError::DevelopmentsDoNotFit`] naming it): the developable patch keeps
//! its lengths and the flat is C1 across every join, which no map of least strain is beside a rigid side.

mod bending;
#[cfg(test)]
mod bending_tests;
mod boundary;
mod folds;
mod laid;
mod layout;
#[cfg(test)]
mod main_turn_tests;
mod meridian;
#[cfg(test)]
mod meridian_tests;
mod metric;
#[cfg(test)]
mod metric_tests;
mod pieces;
#[cfg(test)]
mod pieces_tests;
mod proof;
mod region;
mod strain;
#[cfg(test)]
mod strain_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod ways_tests;

use std::cell::RefCell;
use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};
use std::ops::RangeInclusive;
use std::sync::{Arc, Mutex, PoisonError};

use pm_geometry::{
    Development, Line2, PCurve, PCurveEval, ParameterAxis, Surface, SurfaceEval, SymmetricForm2, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, Motion2, Vec2, asin, atan2, classify, compare_exact,
    compare_with_tolerance, larger_exact, largest_exact, same_parameter, sin_cos, smaller_exact, smallest_exact,
};

use crate::{GeometricAlgorithmsPCurve, IntersectionError};

pub use bending::{Bending, BentFlat};
pub use boundary::{FlatCurve, FlatImage};
pub use laid::LaidMesh;
pub use layout::{JOIN_PARTS, SWEEP_PARTS};
pub use metric::{FacesMetric, METRIC_FADE_SHARE};
use pieces::passes;
pub use pieces::{CUT_TOLERANCE, FlatCrossing, FlatPiece, PiecesError};
pub use proof::{ANGLE_DISTANCE_RATIO, ANGLE_HALVINGS, PROBE_DEPTH, PROBE_OFFSET};
use region::PatchRegion;
pub use strain::STRAIN_ACCURACY_SHARE;

/// A lane of the boundary of a patch: the curve in the parameter plane of its surface over the range of its edge, run
/// from t0 to t1 or backwards, the patch on its left seen from the side the patch faces.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatLane {
    /// The curve in the parameter plane, at the parameter of the edge.
    pub pcurve: PCurve,
    /// The range of the edge, t0 < t1.
    pub range: (f64, f64),
    /// True if the lane runs from t1 to t0.
    pub backwards: bool,
    /// The join the lane belongs to, none for a lane on the boundary of the flat.
    pub join: Option<usize>,
    /// True if its edge has no vertex: the lane is alone in its loop, and its curve on the surface runs on smoothly
    /// over its start. A lane alone in its loop whose edge has a vertex may have a corner there.
    pub ring: bool,
}

/// A patch: a surface over the region its loops bound.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatPatch {
    /// The surface.
    pub surface: Surface,
    /// True if the patch faces against the normal of its surface: the flat mirrors its parameter plane.
    pub against: bool,
    /// The loops, each a closed chain of lanes in the parameter plane.
    pub loops: Vec<Vec<FlatLane>>,
    /// The direction (0 for u, 1 for v) of a period of the surface that the loops wind around, none if they close in
    /// the parameter plane.
    pub winds: Option<usize>,
}

/// A join: an edge two patches share smoothly (or one patch twice), given by the two lanes that run along it, as
/// (patch, loop, lane).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlatJoin {
    /// The lanes of the two sides.
    pub sides: [(usize, usize, usize); 2],
}

/// The origin: the place on the surface of a patch that goes to (0, 0). It may lie beyond the patch, e.g. in a hole of
/// it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatOrigin {
    /// The patch.
    pub patch: usize,
    /// The parameters on its surface.
    pub uv: Vec2,
}

/// A way around the patches that does not come back: the joins it crosses and the patches it runs through, for the
/// message that names them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlatPath {
    /// The joins.
    pub joins: Vec<usize>,
    /// The patches.
    pub patches: Vec<usize>,
}

/// A pole of the surface of a patch that the patch reaches: the line of its parameters along `axis` (0: a u line) at
/// `at` across, one point of the surface, and that point's image in the flat on the main turn.
#[derive(Clone, Copy, Debug, PartialEq)]
struct FlatPole {
    /// The patch.
    patch: usize,
    /// The direction the pole line runs along: 0 for u.
    axis: usize,
    /// The other parameter on the line.
    at: f64,
    /// The image of the pole as its patch is laid out.
    image: Vec2,
}

/// How much a flat changes its patches at most: the lengths and the angles, both from the principal stretches λ₁ ≥ λ₂
/// of the map at a point, the largest and the smallest factor by which it changes a length there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LargestChange {
    /// The largest relative change of a length: max |λ − 1|.
    pub length: f64,
    /// The largest change of the angle between two directions, in radians: 2 arcsin((λ₁ − λ₂) / (λ₁ + λ₂)), which a
    /// pair of directions at ±45° to the principal ones takes.
    pub angle: f64,
}

impl LargestChange {
    /// No change: a map that keeps every length.
    pub const NONE: LargestChange = LargestChange {
        length: 0.0,
        angle: 0.0,
    };

    /// The changes at a point where the map has the principal stretches `stretches`, the larger first.
    ///
    /// # Preconditions
    /// Both stretches positive.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::LargestChange;
    ///
    /// // Stretched by 10 % one way and kept the other: lengths change by 10 %, a right angle by about 5.4°.
    /// let change = LargestChange::of_stretches((1.1, 1.0));
    /// assert!((change.length - 0.1).abs() < 1e-12);
    /// assert!((change.angle - 2.0 * (0.1f64 / 2.1).asin()).abs() < 1e-12);
    /// ```
    pub fn of_stretches((larger, smaller): (f64, f64)) -> LargestChange {
        let larger_of = |a: f64, b: f64| larger_exact(a, b, "changes, the larger of which counts");
        LargestChange {
            length: larger_of((larger - 1.0).abs(), (smaller - 1.0).abs()),
            angle: 2.0 * asin((larger - smaller) / (larger + smaller)),
        }
    }

    /// The larger change of each kind of `self` and `other`.
    pub fn with(self, other: LargestChange) -> LargestChange {
        let larger_of = |a: f64, b: f64| larger_exact(a, b, "changes, the larger of which counts");
        LargestChange {
            length: larger_of(self.length, other.length),
            angle: larger_of(self.angle, other.angle),
        }
    }
}

/// Why a set of patches has no flattening.
#[derive(Clone, Debug, PartialEq)]
pub enum FlatteningError {
    /// The map of least strain folds these patches: they are curved too strongly to be laid flat together.
    Folds(Vec<usize>),
    /// The developments do not fit: every join named does not lay its two sides onto each other within their
    /// tolerances, or joins a developable patch to one that cannot be unrolled (module doc).
    DevelopmentsDoNotFit(Vec<FlatPath>),
    /// Two independent ways around go around: the ways named come back by motions that are not the powers of one R
    /// (module doc), which no row of copies under one motion lays out in the plane.
    WaysGoAround(Vec<FlatPath>),
    /// The join can only be laid out by a reflection: the patches have no two sides.
    Reflects(usize),
    /// The flat lies over itself: these patches come to lie over each other.
    Overlaps(Vec<usize>),
    /// The development of the patch could not be computed.
    NotComputed(usize),
    /// The origin lies at the apex of the cone of its patch or beyond it, where the flat has no place for it.
    OriginBeyondApex,
}

/// A part of a curve of the flat as it lies within the reach ([`Turns::parts_in_reach`]): its range of the parameter
/// of the curve, and the turn k whose copy Rᵏ of the part lies within the reach.
pub type PartInReach = ((f64, f64), i32);

/// How the flat goes around.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Turns {
    /// It does not: one turn.
    None,
    /// Around a band by a translation: the turns lie side by side without end.
    Beside(Motion2),
    /// Around a band by a rotation about `center`: the turns lie about it, out to half a revolution on either side of
    /// the origin; beyond lies the cut.
    About {
        /// R.
        motion: Motion2,
        /// The fixed point of R.
        center: Vec2,
        /// The angle of R, unrolled: how far going once around turns the flat about the centre, beyond ±π where the
        /// turn of a cone is wider than half a revolution (2π · sin α).
        angle: f64,
        /// The angle of the origin (0, 0) about the centre, the middle of the main turn and of the reach: the main turn
        /// spans half of `angle` to either side of it, the reach half a revolution.
        middle: f64,
    },
}

impl Turns {
    /// The turns about the point a rotation keeps: those of a flat known by its R alone, e.g. from a file.
    ///
    /// # Parameters
    /// - `motion`: R.
    /// - `angle`: the angle of R, unrolled ([`Turns::About`]).
    ///
    /// # Returns
    /// None for a motion that does not rotate, which turns about no point.
    ///
    /// # Preconditions
    /// `angle` is an angle of `motion`: one of those that differ from [`Motion2::angle`] by whole revolutions.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // Two thirds of a revolution about (0, 5), the origin straight below the centre.
    /// let motion = Motion2::rotation_about(Vec2::new(0.0, 5.0), 4.0);
    /// let turns = Turns::about(motion, 4.0).expect("a rotation");
    /// assert!((turns.coordinate(Vec2::new(5.0, 5.0)) - std::f64::consts::FRAC_PI_2 / 4.0).abs() < 1e-12);
    /// assert_eq!(Turns::about(Motion2::translation(Vec2::X), 0.0), None);
    /// ```
    pub fn about(motion: Motion2, angle: f64) -> Option<Turns> {
        let center = motion.fixed_point()?;
        Some(Turns::About {
            motion,
            center,
            angle,
            middle: atan2(-center.y, -center.x),
        })
    }

    /// R, none without a band.
    pub fn motion(&self) -> Option<Motion2> {
        match self {
            Turns::None => None,
            Turns::Beside(r) | Turns::About { motion: r, .. } => Some(*r),
        }
    }

    /// Rᵏ; the identity without a band.
    pub fn power(&self, k: i32) -> Motion2 {
        self.motion().map_or(Motion2::IDENTITY, |r| r.power(k))
    }

    /// The turn coordinate of the point `p` of the flat within the reach: how many turns along R it lies from the
    /// origin (0, 0). With a translation its distance along R over the length of R; with a rotation its angle about the
    /// centre, unrolled within the reach, less that of the origin, over the angle of R; 0 without R. The copy under R
    /// of a point lies one turn farther; the main turn holds the points from −1/2 up to 1/2.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let beside = Turns::Beside(Motion2::translation(Vec2::new(10.0, 0.0)));
    /// assert!((beside.coordinate(Vec2::new(25.0, 3.0)) - 2.5).abs() < 1e-12);
    /// // A quarter revolution about (0, 5), the origin straight below the centre.
    /// let center = Vec2::new(0.0, 5.0);
    /// let about = Turns::About {
    ///     motion: Motion2::rotation_about(center, PI / 2.0),
    ///     center,
    ///     angle: PI / 2.0,
    ///     middle: -PI / 2.0,
    /// };
    /// assert!((about.coordinate(Vec2::new(5.0, 5.0)) - 1.0).abs() < 1e-12);
    /// assert!((about.coordinate(Vec2::new(-5.0, 5.0)) + 1.0).abs() < 1e-12);
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn coordinate(&self, p: Vec2) -> f64 {
        match *self {
            Turns::About { middle, .. } => self.coordinate_unrolled(p, middle),
            Turns::None | Turns::Beside(_) => self.coordinate_unrolled(p, 0.0),
        }
    }

    /// The turn of the point `p` of the flat within the reach: the k whose copy Rᵏ of the main turn holds it, with
    /// k − 1/2 ≤ [`Turns::coordinate`] < k + 1/2; 0 without R.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let turns = Turns::Beside(Motion2::translation(Vec2::new(10.0, 0.0)));
    /// assert_eq!(turns.turn_of(Vec2::new(4.0, 1.0)), 0);
    /// assert_eq!(turns.turn_of(Vec2::new(5.0, 1.0)), 1, "the end at half a turn belongs to the next");
    /// assert_eq!(turns.turn_of(Vec2::new(-5.0, 1.0)), 0);
    /// assert_eq!(turns.turn_of(Vec2::new(-26.0, 1.0)), -3);
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn turn_of(&self, p: Vec2) -> i32 {
        turn_of_coordinate(self.coordinate(p))
    }

    /// The turn k whose copy Rᵏ p of the point `p` lies nearest to the turn coordinate `coordinate`
    /// ([`Turns::coordinate`]), so that what lies there goes on there when the flat is laid out anew: how far around a
    /// place lies is counted in turns, since a length in the flat says it only for a turn of one width. Halfway between
    /// two copies, as far as the place of `p` is known (the linear resolution), the one farther along R: a middle that
    /// comes to lie just opposite of where it was, as that of a rim cut open there, is on one turn whichever way the
    /// rounding goes. 0 without R, and at the centre of a rotation, where all copies are one point.
    ///
    /// # Parameters
    /// - `p`: a point of the flat within the reach.
    /// - `coordinate`: a turn coordinate of this flat, or of the one it replaces.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let beside = |width: f64| Turns::Beside(Motion2::translation(Vec2::new(width, 0.0)));
    /// // Just before the end of a turn 100 wide; on a turn 10 wide the same place comes out just after it.
    /// let lay = beside(100.0).coordinate(Vec2::new(49.0, 0.0));
    /// assert_eq!(beside(10.0).turn_nearest(Vec2::new(-4.9, 0.0), lay), 1);
    /// assert_eq!(beside(10.0).turn_nearest(Vec2::new(4.9, 0.0), lay), 0);
    /// // Opposite of the origin, whether the rounding puts it at the start of the main turn or at its end.
    /// assert_eq!(beside(10.0).turn_nearest(Vec2::new(-5.0 - 1e-12, 0.0), 0.0), 1);
    /// assert_eq!(beside(10.0).turn_nearest(Vec2::new(-5.0 + 1e-12, 0.0), 0.0), 1);
    /// ```
    pub fn turn_nearest(&self, p: Vec2, coordinate: f64) -> i32 {
        match self {
            Turns::None => return 0,
            Turns::About { center, .. } if p.coincides(*center, LINEAR_RESOLUTION) => return 0,
            Turns::Beside(_) | Turns::About { .. } => {}
        }
        let apart = coordinate - self.coordinate(p);
        let turn = turn_of_coordinate(apart);
        let resolution = self.coordinate_gradient(p).length() * LINEAR_RESOLUTION;
        match compare_with_tolerance(apart, f64::from(turn) + 0.5, resolution) {
            Comparison::Within => turn + 1,
            Comparison::Less | Comparison::Greater => turn,
        }
    }

    /// The turn coordinate of `p` ([`Turns::coordinate`]), its angle about the centre of a rotation unrolled within
    /// half a revolution of the angle `about` instead of within the reach: where the angles of a set of points follow
    /// on from each other about another angle than the origin's, as those of the layout of the patches do
    /// ([`Flattening::turn_at`]). `about` plays no part without a rotation.
    fn coordinate_unrolled(&self, p: Vec2, about: f64) -> f64 {
        match *self {
            Turns::None => 0.0,
            Turns::Beside(r) => {
                let t = r.shift();
                p.dot(t) / t.dot(t)
            }
            Turns::About {
                center, angle, middle, ..
            } => (angle_about(center, about, p) - middle) / angle,
        }
    }

    /// The gradient of the turn coordinate ([`Turns::coordinate`]) at the point `p`: R's shift over its squared length
    /// with a translation, the direction of growing angle about the centre over the distance from it and the angle of R
    /// with a rotation, zero without R.
    ///
    /// # Preconditions
    /// `p` is not the centre of a rotation.
    fn coordinate_gradient(&self, p: Vec2) -> Vec2 {
        match *self {
            Turns::None => Vec2::ZERO,
            Turns::Beside(r) => {
                let t = r.shift();
                t * (1.0 / t.dot(t))
            }
            Turns::About { center, angle, .. } => {
                let d = p - center;
                d.perpendicular() * (1.0 / (d.dot(d) * angle))
            }
        }
    }

    /// The turns k for which the copy under Rᵏ of what lies in the box `b` of the flat can meet what lies in the box
    /// `a`, both within the reach; empty without R. Two things meet where they come within the linear resolution of
    /// each other, so `a` is grown by it, and a copy that touches it counts, whichever way the rounding goes. With a
    /// translation: those that the extents of the boxes along R let meet, where their extents across R overlap at all.
    /// With a rotation: those whose angles about the centre, unrolled within the reach, let the copy of `b` meet `a`,
    /// where the distances of the boxes from the centre overlap at all; a box around the centre or over the cut of the
    /// reach spans the whole reach. The range may hold turns whose copies miss `a`, never one whose copy meets it.
    ///
    /// # Preconditions
    /// The boxes are not empty.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Box2, Motion2, Vec2};
    ///
    /// let turns = Turns::Beside(Motion2::translation(Vec2::new(10.0, 0.0)));
    /// let a = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(25.0, 1.0));
    /// let b = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// assert_eq!(turns.reaching(&a, &b), 0..=2);
    /// assert!(Turns::None.reaching(&a, &b).is_empty());
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn reaching(&self, a: &Box2, b: &Box2) -> RangeInclusive<i32> {
        let a = &a.expanded(LINEAR_RESOLUTION);
        match *self {
            Turns::None => NO_TURNS,
            Turns::Beside(r) => {
                let shift = r.shift();
                let width = shift.length();
                let across = Vec2::new(-shift.y, shift.x);
                let along = |bx: &Box2, d: Vec2| {
                    let at = bx.corners().map(|c| c.dot(d) / width);
                    (
                        smallest_exact(
                            at,
                            f64::INFINITY,
                            "the extent of a box along a direction, from its corners",
                        ),
                        largest_exact(
                            at,
                            f64::NEG_INFINITY,
                            "the extent of a box along a direction, from its corners",
                        ),
                    )
                };
                // The copies move along R only: their extent across R is that of b.
                let ((a_lo, a_hi), (b_lo, b_hi)) = (along(a, across), along(b, across));
                if compare_exact(a_hi, b_lo, "extents of conservative boxes") == Ordering::Less
                    || compare_exact(b_hi, a_lo, "extents of conservative boxes") == Ordering::Less
                {
                    return NO_TURNS;
                }
                let ((a_lo, a_hi), (b_lo, b_hi)) = (along(a, shift), along(b, shift));
                whole_turns((a_lo - b_hi) / width, (a_hi - b_lo) / width)
            }
            Turns::About {
                center, angle, middle, ..
            } => {
                let from_center = |bx: &Box2| {
                    let far = bx.corners().map(|c| (c - center).length());
                    (
                        bx.distance_to(center),
                        largest_exact(far, 0.0, "the farthest corner of a box, which is its farthest point"),
                    )
                };
                let ((a_near, a_far), (b_near, b_far)) = (from_center(a), from_center(b));
                if compare_exact(a_far, b_near, "distances from the centre of conservative boxes") == Ordering::Less
                    || compare_exact(b_far, a_near, "distances from the centre of conservative boxes") == Ordering::Less
                {
                    return NO_TURNS;
                }
                let ((a_lo, a_hi), (b_lo, b_hi)) = (angles_of(center, middle, a), angles_of(center, middle, b));
                // The copy of b spans [b_lo + kφ, b_hi + kφ]; it meets [a_lo, a_hi] for these k.
                turns_between((a_lo - b_hi) / angle, (a_hi - b_lo) / angle, angle)
            }
        }
    }

    /// The turn k whose copy Rᵏ p of the point `p` lies on `q` within `tol`, among the turns that can bring it there
    /// ([`Turns::reaching`]); 0 where p itself does, also without R; none where no copy does. E.g. where a curve that
    /// is laid into the flat piece by piece goes on: the copy of the next piece that starts where the last one ends.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let turns = Turns::Beside(Motion2::translation(Vec2::new(10.0, 0.0)));
    /// assert_eq!(turns.turn_onto(Vec2::new(1.0, 2.0), Vec2::new(21.0, 2.0), 1e-9), Some(2));
    /// assert_eq!(turns.turn_onto(Vec2::new(1.0, 2.0), Vec2::new(1.0, 3.0), 1e-9), None);
    /// ```
    ///
    /// # Cost
    /// O(1) besides one motion per turn the boxes of the points let reach.
    pub fn turn_onto(&self, p: Vec2, q: Vec2, tol: f64) -> Option<i32> {
        if p.coincides(q, tol) {
            return Some(0);
        }
        let near = |at: Vec2| Box2::new(at - Vec2::new(tol, tol), at + Vec2::new(tol, tol));
        self.reaching(&near(q), &near(p))
            .find(|&k| self.power(k).apply(p).coincides(q, tol))
    }

    /// The turns a view of the flat shows around `content`, the box of what it draws, where `extent` is the box of the
    /// main turn: with a translation, every turn whose copy of the main turn can meet the content or the main turn
    /// ([`Turns::reaching`]) and one more on each side; with a rotation, every turn whose copy of the main turn lies
    /// partly within the reach, so that the turns fill it up to the cut ([`Turns::sector`]); turn 0 alone without R.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Box2, Motion2, Vec2};
    ///
    /// let turns = Turns::Beside(Motion2::translation(Vec2::new(10.0, 0.0)));
    /// let main = Box2::new(Vec2::new(-5.0, 0.0), Vec2::new(5.0, 3.0));
    /// let content = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(12.0, 2.0));
    /// // Turn 1 meets the content, turn −1 touches the main turn; one more on each side.
    /// assert_eq!(turns.shown(&content, &main), -2..=2);
    /// assert_eq!(Turns::None.shown(&content, &main), 0..=0);
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn shown(&self, content: &Box2, extent: &Box2) -> RangeInclusive<i32> {
        match *self {
            Turns::None => 0..=0,
            Turns::Beside(_) => {
                let reached = self.reaching(&content.union(extent), extent);
                (reached.start() - 1)..=(reached.end() + 1)
            }
            Turns::About {
                center, angle, middle, ..
            } => {
                let (lo, hi) = angles_of(center, middle, extent);
                // The copy spans [lo + kφ, hi + kφ]; it lies partly within (middle − π, middle + π) for these k.
                turns_between((middle - PI - hi) / angle, (middle + PI - lo) / angle, angle)
            }
        }
    }

    /// With a rotation, the angles about the centre between which the copy of the flat k turns on lies within the
    /// reach ([`Turns::copy_reaches`]): the reach, (m − π, m + π) about the angle m of the middle of the main turn,
    /// less the part the turns carried the copy past the cut, (m − π + max(kφ, 0), m + π + min(kφ, 0)). None without a
    /// rotation, where every turn lies wholly within the flat, and for a turn carried past the whole reach.
    ///
    /// # Cost
    /// O(1).
    pub fn sector(&self, k: i32) -> Option<(f64, f64)> {
        let Turns::About { angle, middle, .. } = *self else {
            return None;
        };
        let (reach, carried) = (middle, f64::from(k) * angle);
        let (from, to) = match compare_exact(
            carried,
            0.0,
            "the sign of the angle a whole number of turns carry the flat, exact for the turn 0",
        ) {
            Ordering::Greater => (reach - PI + carried, reach + PI),
            Ordering::Less => (reach - PI, reach + PI + carried),
            Ordering::Equal => (reach - PI, reach + PI),
        };
        match compare_exact(from, to, "the ends of a sector, of which equal ones hold nothing") {
            Ordering::Less => Some((from, to)),
            Ordering::Equal | Ordering::Greater => None,
        }
    }

    /// With a rotation, the cut of the reach: the centre and the unit direction of the ray from it opposite the middle
    /// of the main turn, beyond which the flat does not reach. None without a rotation.
    pub fn cut(&self) -> Option<(Vec2, Vec2)> {
        let Turns::About { center, middle, .. } = *self else {
            return None;
        };
        Some((center, cut_direction(middle)))
    }

    /// Whether the point `p` of the flat lies on the cut ([`Turns::cut`]) within `tol`. The flat ends there on both
    /// sides, so that such a point lies at one place of the Faces for what comes to it from one side of the cut and at
    /// another for what comes from the other. False without a rotation.
    ///
    /// # Parameters
    /// - `p`: the point.
    /// - `tol`: how far it may lie from the cut, or from its start, the centre.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{LINEAR_RESOLUTION, Motion2, Vec2};
    ///
    /// // Turns about (0, 5) with the origin straight below: the cut runs straight up from there.
    /// let turns = Turns::about(Motion2::rotation_about(Vec2::new(0.0, 5.0), 1.0), 1.0).expect("a rotation");
    /// let on_cut = |x: f64, y: f64| turns.is_on_cut(Vec2::new(x, y), LINEAR_RESOLUTION);
    /// assert!(on_cut(0.0, 9.0) && on_cut(0.0, 5.0));
    /// assert!(!on_cut(0.0, 1.0) && !on_cut(0.1, 9.0));
    /// ```
    pub fn is_on_cut(&self, p: Vec2, tol: f64) -> bool {
        let Some((center, direction)) = self.cut() else {
            return false;
        };
        let out = p - center;
        classify(direction.cross(out), tol) == Comparison::Within
            && classify(direction.dot(out), tol) != Comparison::Less
    }

    /// Where the label of turn k is drawn: the middle of the copy k turns on of the main turn, whose box is `extent`,
    /// as far as it is shown. Without a rotation Rᵏ of the middle of `extent`; with one, the point at the distance of
    /// that middle from the centre, at the middle of the angles the copy spans within its sector ([`Turns::sector`]).
    ///
    /// # Preconditions
    /// The copy is shown: `k` lies in [`Turns::shown`] for the main turn `extent`.
    ///
    /// # Cost
    /// O(1).
    pub fn label(&self, k: i32, extent: &Box2) -> Vec2 {
        let at = extent.center();
        let Turns::About {
            center, angle, middle, ..
        } = *self
        else {
            return self.power(k).apply(at);
        };
        let (from, to) = self.sector(k).expect("a shown turn has a sector");
        let (lo, hi) = angles_of(center, middle, extent);
        let carried = f64::from(k) * angle;
        let (lo, hi) = (
            larger_exact(
                lo + carried,
                from,
                "the angles the copy spans and its sector, of which the shown part is the common one",
            ),
            smaller_exact(
                hi + carried,
                to,
                "the angles the copy spans and its sector, of which the shown part is the common one",
            ),
        );
        let (sin, cos) = sin_cos((lo + hi) / 2.0);
        center + Vec2::new(cos, sin) * (at - center).length()
    }

    /// With a rotation, the outline of the part of the plane in which turn k is shown: the sector of the turn
    /// ([`Turns::sector`]) out to `radius` from the centre, as a polygon from the centre along the arc and back, whose
    /// corners on the arc lie so far out that its sides hold the arc. None without a rotation, where every turn is shown
    /// in the whole plane, and for a turn carried past the whole reach.
    ///
    /// # Preconditions
    /// `radius` is positive and finite.
    ///
    /// # Cost
    /// O(corners): one per step of a fixed angle along the arc.
    pub fn sector_outline(&self, k: i32, radius: f64) -> Option<Vec<Vec2>> {
        let Turns::About { center, .. } = *self else {
            return None;
        };
        let (from, to) = self.sector(k)?;
        let steps = ((to - from) / SECTOR_STEP).ceil();
        let step = (to - from) / steps;
        // A side between corners at the distance r / cos(step / 2) passes the centre at r.
        let (_, half) = sin_cos(step / 2.0);
        let far = radius / half;
        let mut outline = Vec::with_capacity(steps as usize + 2);
        outline.push(center);
        outline.extend((0..=steps as usize).map(|i| {
            let (sin, cos) = sin_cos(from + step * i as f64);
            center + Vec2::new(cos, sin) * far
        }));
        Some(outline)
    }
}

impl Turns {
    /// True if the copy k turns on of the point `q` of the flat lies within the reach, carried with the turns: always
    /// with a translation; with a rotation, where the angle of `q` about the centre, unrolled within the reach, stays
    /// within half a revolution of the middle of the main turn when the angle of R is added k times. A copy carried
    /// beyond lies over the flat of another turn: the same place of the plane, another place of the Faces. The cut
    /// ([`Turns::cut`]), at half a revolution within the angular resolution, belongs to the reach from both sides: what
    /// lies on it has a place on either.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_geometric_algorithms::Turns;
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // The main turn spans 135° about (0, 5) with its middle straight below the centre, where the origin lies.
    /// let center = Vec2::new(0.0, 5.0);
    /// let angle = 0.75 * PI;
    /// let turns = Turns::About { motion: Motion2::rotation_about(center, angle), center, angle, middle: -PI / 2.0 };
    /// assert!(turns.copy_reaches(Vec2::ZERO, 1));
    /// assert!(!turns.copy_reaches(Vec2::ZERO, 2), "one and a half revolutions on");
    /// assert!(turns.copy_reaches(Vec2::new(0.0, 7.0), 0), "on the cut, straight above the centre");
    /// assert!(Turns::Beside(Motion2::translation(Vec2::new(1.0, 0.0))).copy_reaches(Vec2::ZERO, 7));
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn copy_reaches(&self, q: Vec2, k: i32) -> bool {
        match *self {
            Turns::None | Turns::Beside(_) => true,
            Turns::About {
                center, angle, middle, ..
            } => {
                let carried = angle_about(center, middle, q) + f64::from(k) * angle;
                match compare_with_tolerance((carried - middle).abs(), PI, ANGULAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                }
            }
        }
    }

    /// The parts of `curve` over `range` whose copies k turns on lie within the reach ([`Turns::copy_reaches`]), in
    /// the order along it: the whole range without a rotation. With one, the points whose copies reach are bounded by
    /// two rays from the centre, the cut of the reach and the ray that k turns carry onto it; the range is cut where
    /// the curve meets them ([`ray_crossings`]), and the parts whose middle reaches are kept.
    ///
    /// # Errors
    /// Those of the intersection of the curve with the rays.
    ///
    /// # Cost
    /// With a rotation two intersections of the curve with a line.
    pub fn copy_ranges(&self, curve: &PCurve, range: (f64, f64), k: i32) -> Result<Vec<(f64, f64)>, IntersectionError> {
        let Turns::About {
            center, angle, middle, ..
        } = *self
        else {
            return Ok(vec![range]);
        };
        let cut = cut_direction(middle);
        let (sin, cos) = sin_cos(-f64::from(k) * angle);
        let carried_onto_cut = Vec2::new(cos * cut.x - sin * cut.y, sin * cut.x + cos * cut.y);
        let mut cuts = vec![range.0];
        cuts.extend(ray_crossings(curve, range, center, &[cut, carried_onto_cut])?);
        cuts.push(range.1);
        Ok(cuts
            .windows(2)
            .map(|w| (w[0], w[1]))
            .filter(|&(lo, hi)| {
                compare_exact(lo, hi, "consecutive parameters, of which equal ones bound nothing") == Ordering::Less
                    && self.copy_reaches(curve.eval((lo + hi) / 2.0), k)
            })
            .collect())
    }

    /// The parts of `curve` over `range` as they lie within the reach, followed along the curve from its point at
    /// `from`, which lies within it: each part with the turn k whose copy Rᵏ of it lies within the reach. Without a
    /// rotation the whole range on turn 0. With one, the curve is cut where it crosses the cut of the reach
    /// ([`ray_crossings`]): across a crossing it passes a revolution about the centre beyond the reach, the way it turns
    /// there, and lies on nothing (a curve that only touches the cut stays on its side). The parts on the side of `from`
    /// stay on turn 0; a part beyond is laid back by the turns that bring the middle of its continued angle nearest to
    /// the middle of the main turn.
    ///
    /// # Returns
    /// The parts, (range, k), in the order along the curve.
    ///
    /// # Errors
    /// Those of the intersection of the curve with the cut.
    ///
    /// # Preconditions
    /// range.0 < range.1; `from` lies in the range, and the point of the curve there within the reach.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_geometric_algorithms::Turns;
    /// use pm_geometry::{Circle2, Frame2, PCurve};
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // A turn of 1.4π about the origin, its main turn about +y; the cut runs along −y.
    /// let turns = Turns::About {
    ///     motion: Motion2::rotation_about(Vec2::ZERO, 1.4 * PI),
    ///     center: Vec2::ZERO,
    ///     angle: 1.4 * PI,
    ///     middle: PI / 2.0,
    /// };
    /// // An arc of the turn about the centre, from 0.2π, followed from its start: it crosses the cut at 1.5π.
    /// let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 2.0));
    /// let parts = turns.parts_in_reach(&circle, (0.2 * PI, 1.6 * PI), 0.2 * PI).expect("intersects");
    /// assert_eq!(parts.len(), 2);
    /// assert_eq!(parts[0].1, 0);
    /// // The part beyond, from 1.5π to 1.6π, laid back one turn: to 0.1π to 0.2π, where the arc starts.
    /// assert!((parts[0].0.1 - 1.5 * PI).abs() < 1e-12 && parts[1].1 == -1);
    /// ```
    ///
    /// # Cost
    /// With a rotation one intersection of the curve with a line, and a derivative per crossing.
    pub fn parts_in_reach(
        &self,
        curve: &PCurve,
        range: (f64, f64),
        from: f64,
    ) -> Result<Vec<PartInReach>, IntersectionError> {
        let Turns::About {
            center, angle, middle, ..
        } = *self
        else {
            return Ok(vec![(range, 0)]);
        };
        let cut = cut_direction(middle);
        let cuts = ray_crossings(curve, range, center, &[cut])?;
        // The revolutions a crossing carries the curve beyond the reach, forward along it: +1 where it turns
        // counterclockwise about the centre across the cut, −1 clockwise, none where it runs along the cut there.
        let across = Vec2::new(-cut.y, cut.x);
        let revolutions = |s: f64| -> i32 {
            let lever = (curve.eval(s) - center).length();
            match curve.derivative(s).normalized() {
                None => 0,
                Some(direction) => match across.side_within(direction, lever, LINEAR_RESOLUTION) {
                    Comparison::Greater => 1,
                    Comparison::Less => -1,
                    Comparison::Within => 0,
                },
            }
        };
        let mut bounds = vec![range.0];
        bounds.extend(cuts.iter().copied());
        bounds.push(range.1);
        let home = cuts
            .iter()
            .filter(|&&s| compare_exact(s, from, "a cut against the parameter followed from") == Ordering::Less)
            .count();
        let mut beyond = vec![0; cuts.len() + 1];
        for i in (home + 1)..beyond.len() {
            beyond[i] = beyond[i - 1] + revolutions(cuts[i - 1]);
        }
        for i in (0..home).rev() {
            beyond[i] = beyond[i + 1] - revolutions(cuts[i]);
        }
        Ok(bounds
            .windows(2)
            .zip(beyond)
            .map(|(w, n)| {
                let k = match n {
                    0 => 0,
                    _ => {
                        let continued =
                            angle_about(center, middle, curve.eval((w[0] + w[1]) / 2.0)) + TAU * f64::from(n);
                        -((continued - middle) / angle).round() as i32
                    }
                };
                ((w[0], w[1]), k)
            })
            .collect())
    }
}

/// The angles about the centre `center` of a rotation that the box `bx` spans, unrolled about the angle `middle` of the
/// middle of the main turn ([`angle_about`]): the whole reach for a box around the centre or over the cut of the reach.
fn angles_of(center: Vec2, middle: f64, bx: &Box2) -> (f64, f64) {
    let whole = (middle - PI, middle + PI);
    if bx.contains(center) {
        return whole;
    }
    let at = bx.corners().map(|c| angle_about(center, middle, c));
    let lo = smallest_exact(
        at,
        f64::INFINITY,
        "the angles of the corners of a box, spanning its extremes",
    );
    let hi = largest_exact(
        at,
        f64::NEG_INFINITY,
        "the angles of the corners of a box, spanning its extremes",
    );
    // A box beside the centre spans at most half a revolution; corners farther apart lie on both sides of the cut of
    // the reach.
    match compare_exact(hi - lo, PI, "the span of the angles against half a revolution") {
        Ordering::Greater => whole,
        Ordering::Less | Ordering::Equal => (lo, hi),
    }
}

/// The whole numbers of turns k for which k · `angle` lies between `lo` · `angle` and `hi` · `angle`: [lo, hi] for a
/// positive angle, [hi, lo] for a negative one.
fn turns_between(lo: f64, hi: f64, angle: f64) -> RangeInclusive<i32> {
    match compare_exact(angle, 0.0, "the unrolled angle of R, never zero for a rotation") {
        Ordering::Greater => whole_turns(lo, hi),
        Ordering::Less | Ordering::Equal => whole_turns(hi, lo),
    }
}

/// The angle of `p` about the centre `center` of a rotation R, unrolled about the angle `middle` of the middle of the
/// main turn: within (−π, π] of it inside the reach.
pub(super) fn angle_about(center: Vec2, middle: f64, p: Vec2) -> f64 {
    let d = p - center;
    unroll(atan2(d.y, d.x), middle, TAU)
}

/// The direction of the cut of the reach of a rotation R whose main turn has its middle at the angle `middle` about the
/// centre: the ray from the centre opposite that middle, beyond which the flat does not reach.
fn cut_direction(middle: f64) -> Vec2 {
    let (sin, cos) = sin_cos(middle);
    Vec2::new(-cos, -sin)
}

/// The parameters inside `range` where `curve` meets the rays from `center` in the unit directions `directions`:
/// where it crosses or touches one and the ends of the sections lying on one, ascending. A meeting within the
/// parameter resolution of an end of the range is that end, and is left out: the range is cut there already, and a
/// part between it and the end would hold no point of its own. Meetings within the parameter resolution of each other
/// are one.
///
/// # Errors
/// Those of the intersection of the curve with a ray.
///
/// # Cost
/// One intersection of the curve with a line per direction.
pub(super) fn ray_crossings(
    curve: &PCurve,
    range: (f64, f64),
    center: Vec2,
    directions: &[Vec2],
) -> Result<Vec<f64>, IntersectionError> {
    let b = curve.bounding_box(range.0, range.1);
    // Beyond the farthest point of the curve, so that the ray crosses all of it.
    let far = b.distance_to(center) + b.diagonal() + CUT_TOLERANCE;
    let mut crossings = Vec::new();
    for &direction in directions {
        let ray = PCurve::Line2(Line2::new(center, direction));
        let x = curve.intersect_pcurve(&ray, range.0, range.1, 0.0, far, LINEAR_RESOLUTION)?;
        crossings.extend(
            x.points
                .iter()
                .map(|p| p.t)
                .chain(x.overlaps.iter().flat_map(|o| [o.t0, o.t1]))
                .filter(|&s| !same_parameter(s, range.0) && !same_parameter(s, range.1)),
        );
    }
    crossings.sort_by(|a, b| compare_exact(*a, *b, "parameters on one curve, sorted exactly"));
    crossings.dedup_by(|a, b| same_parameter(*a, *b));
    Ok(crossings)
}

/// The largest angle between two corners of the outline of a sector ([`Turns::sector_outline`]): a sixteenth of a
/// revolution, at which the corners lie 2 % beyond the radius (1 / cos(π / 16)), so that the outline stays close to the
/// arc it holds.
const SECTOR_STEP: f64 = TAU / 16.0;

/// The empty range of turns.
#[allow(
    clippy::reversed_empty_ranges,
    reason = "the empty range of turns, which yields none by intent"
)]
const NO_TURNS: RangeInclusive<i32> = 1..=0;

/// The turn of a point whose turn coordinate is `coordinate`: the whole number k with k − 1/2 ≤ coordinate < k + 1/2,
/// so that a point on the end of a turn half a turn on belongs to the next.
fn turn_of_coordinate(coordinate: f64) -> i32 {
    // Saturating, as the turns an i32 counts.
    (coordinate + 0.5).floor() as i32
}

/// The whole numbers in [lo, hi]: the turns whose copies fall within that many turns.
fn whole_turns(lo: f64, hi: f64) -> RangeInclusive<i32> {
    // Saturating: a range beyond the turns an i32 counts is clipped to them.
    (lo.ceil() as i32)..=(hi.floor() as i32)
}

/// The place of a point of the flat on the patches: the patch, the parameters on its surface (in the window of the
/// layout of a patch that winds), and the turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatPlace {
    /// The patch.
    pub patch: usize,
    /// The parameters on its surface.
    pub uv: Vec2,
    /// The turn: the point is Rᵗᵘʳⁿ of the point of the main turn at the parameters
    /// ([`Flattening::point_on_main_turn`]).
    pub turn: i32,
    /// True if the parameters lie on the patch within the reach, false beyond it or beyond the reach, where the surface
    /// continues.
    pub on_patch: bool,
}

/// A point of a patch in the flat as its parameters continue ([`Flattening::continued`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Continued {
    /// The point of the flat.
    pub(super) point: Vec2,
    /// Its turn coordinate, followed on from the origin along the layout.
    pub(super) coordinate: f64,
    /// The derivatives of the coordinate by u and v.
    pub(super) slope: Vec2,
}

/// The map of one patch: its development, the mirror and the placement, Φ = place ∘ mirror ∘ development.
#[derive(Clone, Debug, PartialEq)]
struct PatchMap {
    development: Development,
    against: bool,
    place: Motion2,
    /// For a patch that winds: the window of one period that is its part of the main turn.
    window: Option<Window>,
}

/// The window of a patch that winds around a period of its surface: the parameters from `start` to `start` + `period`
/// along `axis`, and the turn that one period on reaches.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Window {
    /// The direction: 0 for u, 1 for v.
    axis: usize,
    /// The start of the window.
    start: f64,
    /// The period.
    period: f64,
    /// The turn one period on along the axis lies on: +1 where it moves the flat by R, −1 by R⁻¹.
    turn: i32,
}

impl PatchMap {
    /// The development mirrored: (x, y) ↦ (x, −y) for a patch against its surface.
    fn mirror(&self, p: Vec2) -> Vec2 {
        if self.against { Vec2::new(p.x, -p.y) } else { p }
    }

    /// Φ at `uv`.
    fn point(&self, uv: Vec2) -> Vec2 {
        self.place.apply(self.mirror(self.development.point(uv)))
    }

    /// The derivatives of Φ by u and v at `uv`.
    fn jacobian(&self, uv: Vec2) -> [Vec2; 2] {
        self.development
            .jacobian(uv)
            .map(|d| self.place.apply_vector(self.mirror(d)))
    }

    /// The second derivatives of Φ at `uv`: by u twice, by u and v, by v twice.
    fn second_derivatives(&self, uv: Vec2) -> [Vec2; 3] {
        self.development
            .second_derivatives(uv)
            .map(|d| self.place.apply_vector(self.mirror(d)))
    }

    /// The direction of Φ along u at `uv` on the surface `surface`: that of Φ_u, and where the u line contracts there to
    /// a pole, where Φ_u vanishes as S_u does, its limit from the side of `inside`: that of Φ_uv, turned round where
    /// `inside` lies below the pole in v, as [`Surface::u_direction`] takes S_u. None where it vanishes, and at a pole
    /// where `inside` lies on its line.
    fn u_direction(&self, surface: &Surface, uv: Vec2, inside: Vec2) -> Option<Vec2> {
        if surface.pole_axis(uv, LINEAR_RESOLUTION) != Some(ParameterAxis::U) {
            return self.jacobian(uv)[0].normalized();
        }
        let mixed = self
            .place
            .apply_vector(self.mirror(self.development.second_derivatives(uv)[1]))
            .normalized()?;
        Some(if ParameterAxis::U.beyond_line(uv, inside)? {
            mixed
        } else {
            -mixed
        })
    }

    /// Φ at `uv` and its direction along u there ([`PatchMap::u_direction`]), also beyond the patch: a development in
    /// closed form goes on there, a computed one is continued from the nearest place of `within`, the box of the patch,
    /// by its derivatives there. None at the apex of a cone and beyond it.
    fn continued(&self, surface: &Surface, uv: Vec2, within: Box2) -> Option<(Vec2, Vec2)> {
        let near = match (self.development.covers(uv), &self.development) {
            (true, _) => uv,
            (false, Development::Computed(_) | Development::Strained(_)) => within.held(uv),
            (false, _) => return None,
        };
        let [du, dv] = self.jacobian(near);
        let along = self
            .u_direction(surface, near, within.center())
            .expect("Φ_u, at a pole Φ_uv, does not vanish on a patch");
        let beyond = uv - near;
        Some((self.point(near) + du * beyond.x + dv * beyond.y, along))
    }

    /// The linear part and the offset of place ∘ mirror, the affine map that takes the development into the plane.
    fn affine(&self) -> ([Vec2; 2], Vec2) {
        let columns = [self.mirror(Vec2::X), self.mirror(Vec2::Y)].map(|d| self.place.apply_vector(d));
        (columns, self.place.apply(Vec2::ZERO))
    }

    /// The linear part and the offset of the inverse of place ∘ mirror, the affine map that takes the plane back into
    /// the development: the transpose of the orthogonal linear part.
    fn inverse_affine(&self) -> ([Vec2; 2], Vec2) {
        let ([a, b], offset) = self.affine();
        let columns = [Vec2::new(a.x, b.x), Vec2::new(a.y, b.y)];
        (columns, -(columns[0] * offset.x + columns[1] * offset.y))
    }

    /// Ψ at `p`, near `near`.
    fn parameters(&self, p: Vec2, near: Vec2) -> Option<Vec2> {
        self.development
            .parameters(self.mirror(self.place.inverse().apply(p)), near)
    }

    /// `uv` brought into the window, and the turn on which `uv` lies relative to it.
    fn reduced(&self, uv: Vec2) -> (Vec2, i32) {
        match self.window {
            None => (uv, 0),
            Some(w) => {
                let t = uv.component(w.axis);
                let k = ((t - w.start) / w.period).floor();
                (uv.with_component(w.axis, t - k * w.period), k as i32 * w.turn)
            }
        }
    }
}

/// The flattening of a set of patches (module doc).
///
/// Invariant: one map per patch; the origin's patch maps the origin to (0, 0); every placed patch fits its neighbours
/// across the joins of the tree within the sum of their tolerances; every way around gives R, its inverse or the
/// identity; the flat does not lie over itself within its reach. Established by [`Flattening::new`].
///
/// # Cost
/// Per patch its development (a few dozen bytes or a grid), its placement and the polylines of its loops in the parameter plane;
/// the curves of the boundary in the flat.
#[derive(Clone, Debug, PartialEq)]
pub struct Flattening {
    patches: Vec<FlatPatch>,
    joins: Vec<FlatJoin>,
    maps: Vec<PatchMap>,
    regions: Vec<PatchRegion>,
    turns: Turns,
    /// The angle about the centre of a rotation R about which the angles of the layout unroll
    /// ([`Flattening::turn_at`]); 0 without a rotation.
    unrolled_about: f64,
    /// The box of the main turn in the plane.
    extent: Box2,
    /// The box of the image of each patch as it is laid out.
    boxes: Vec<Box2>,
    /// The images of every lane, each on the main turn at its middle ([`Flattening::lanes`]).
    lanes: Vec<FlatCurve>,
    /// Per join the turn k across it in the layout: its second side as laid out, at the parameters of its lane as
    /// given, moved by Rᵏ lies on its first. 0 where both sides lie on each other as laid out (every join of the
    /// layout's tree, and one that closes a way around a hole); otherwise ±1, a join where the layout of a ring of
    /// patches closes.
    join_turns: Vec<i32>,
    /// The origin as given.
    origin: FlatOrigin,
    /// The curves of the boundary of the main turn in the plane: the images of the lanes that belong to no join.
    boundary: Vec<FlatCurve>,
    /// The largest change of the patches of least strain ([`Flattening::largest_change`]).
    largest_change: Option<LargestChange>,
    /// The images of every lane within the reach ([`Flattening::lanes_in_reach`]).
    lanes_in_reach: Vec<FlatCurve>,
    /// Those of them that belong to no join ([`Flattening::boundary_in_reach`]).
    boundary_in_reach: Vec<FlatCurve>,
    /// The poles the patches reach, with their images.
    poles: Vec<FlatPole>,
}

/// The flattenings computed lately, newest first, by their inputs ([`Flattening::shared`]).
type Recent = Vec<(
    (Vec<FlatPatch>, Vec<FlatJoin>, FlatOrigin),
    Result<Arc<Flattening>, FlatteningError>,
)>;

/// The flattenings [`Flattening::shared`] keeps: those of the last few sets of Faces laid flat, as a sketch, its
/// regeneration and the features on its regions lay out the same Faces again and again. Each holds its maps, up to a
/// few megabytes for a Face of least strain. Depends on nothing else.
pub const FLATTENINGS_KEPT: usize = 16;

/// The flattenings computed lately ([`Flattening::shared`]), for the threads that keep none of their own.
static RECENT: Mutex<Recent> = Mutex::new(Vec::new());

thread_local! {
    /// The flattenings the calling thread keeps for itself inside [`Flattening::with_own_shared`].
    static OWN: RefCell<Option<Recent>> = const { RefCell::new(None) };
}

/// `f` on the list of the flattenings computed lately that the calling thread uses: its own inside
/// [`Flattening::with_own_shared`], else the list of the process. The list of the process is taken also after a thread
/// unwound while holding it (a bug, or a stop of its request in a comparison of inputs): it changes only by whole
/// entries inserted, removed and cut off, so it is consistent at every point an unwind can leave it.
fn with_recent<T>(f: impl FnOnce(&mut Recent) -> T) -> T {
    OWN.with(|own| match own.borrow_mut().as_mut() {
        Some(kept) => f(kept),
        None => f(&mut RECENT.lock().unwrap_or_else(PoisonError::into_inner)),
    })
}

impl Flattening {
    /// The flattening of `patches`, `joins` and `origin` ([`Flattening::new`]), shared: where one of the last
    /// [`FLATTENINGS_KEPT`] had equal inputs, it is taken again, its outcome as it was. Laying the same Faces flat
    /// again, as a sketch and its regeneration do, and the features on its regions, then costs a comparison of the
    /// inputs. The outcome is that of [`Flattening::new`] whether it is taken again or computed: a cache that changes
    /// only the speed.
    ///
    /// # Errors
    /// As for [`Flattening::new`].
    ///
    /// # Preconditions
    /// As for [`Flattening::new`].
    ///
    /// # Cost
    /// A comparison of the inputs with each kept, O(size of the inputs); otherwise [`Flattening::new`].
    pub fn shared(
        patches: Vec<FlatPatch>,
        joins: Vec<FlatJoin>,
        origin: FlatOrigin,
    ) -> Result<Arc<Flattening>, FlatteningError> {
        let inputs = (patches, joins, origin);
        // The outcome kept for the inputs, moved to the front.
        fn recent(
            kept: &mut Recent,
            inputs: &(Vec<FlatPatch>, Vec<FlatJoin>, FlatOrigin),
        ) -> Option<Result<Arc<Flattening>, FlatteningError>> {
            let at = kept.iter().position(|(key, _)| key == inputs)?;
            let entry = kept.remove(at);
            let outcome = entry.1.clone();
            kept.insert(0, entry);
            Some(outcome)
        }
        if let Some(outcome) = with_recent(|kept| recent(kept, &inputs)) {
            return outcome;
        }
        // Computed without the lock, so that other flattenings go on meanwhile; equal inputs computed twice at once give
        // the same outcome, and the first kept stays.
        let outcome = Flattening::new(inputs.0.clone(), inputs.1.clone(), inputs.2).map(Arc::new);
        with_recent(|kept| {
            if let Some(earlier) = recent(kept, &inputs) {
                return earlier;
            }
            kept.insert(0, (inputs, outcome.clone()));
            kept.truncate(FLATTENINGS_KEPT);
            outcome
        })
    }

    /// Runs `body` with [`Flattening::shared`] on this thread keeping its own flattenings, empty at the start and
    /// dropped at the end, instead of those of the process: what `body` lays flat is taken again by `body` alone,
    /// and what other bodies laid flat before is not taken. For work that must not profit from other work, such as
    /// the build of each part in a measurement of the time all parts take. The list of the process is back after
    /// `body`, also if it unwinds.
    ///
    /// # Preconditions
    /// Every call of [`Flattening::shared`] that `body` makes is on the calling thread; on another thread it takes
    /// the list of the process.
    pub fn with_own_shared<R>(body: impl FnOnce() -> R) -> R {
        struct Restore(Option<Recent>);
        impl Drop for Restore {
            fn drop(&mut self) {
                OWN.with(|own| *own.borrow_mut() = self.0.take());
            }
        }
        let _restore = Restore(OWN.with(|own| own.borrow_mut().replace(Vec::new())));
        body()
    }

    /// The flattening of `patches`, joined by `joins`, laid out from `origin` (module doc).
    ///
    /// # Parameters
    /// - `patches`: the patches.
    /// - `joins`: the edges they share smoothly; every lane of a patch that names a join is one of its two sides.
    /// - `origin`: the place that goes to (0, 0), the direction of S_u there to +x.
    ///
    /// # Returns
    /// The flattening.
    ///
    /// # Errors
    /// [`FlatteningError::OriginBeyondApex`] for an origin at the apex of the cone of its patch or beyond it;
    /// [`FlatteningError::NotComputed`] where a development or the least strain fails;
    /// [`FlatteningError::Folds`] where the least strain folds patches; [`FlatteningError::Reflects`] for a join that only a reflection lays out;
    /// [`FlatteningError::DevelopmentsDoNotFit`] for a join that does not fit, and for the joins between a developable
    /// patch and one that cannot be unrolled; [`FlatteningError::WaysGoAround`] for the ways that do not come back as
    /// powers of one R; [`FlatteningError::Overlaps`] where the flat lies over
    /// itself.
    ///
    /// # Preconditions
    /// At least one patch; the patches are connected through the joins and have a boundary (a lane that belongs to no
    /// join); every join names two lanes of the same edge, at the same parameters, and every lane that names a join is
    /// one of its sides; no patch reaches a point where its surface is singular; the origin lies in the domain of the
    /// surface of its patch.
    ///
    /// # Cost
    /// The developments; per join [`layout::JOIN_PARTS`] + 1 evaluations of both maps; the curves of the boundary in
    /// the flat; the proof ([`proof`]).
    pub fn new(
        patches: Vec<FlatPatch>,
        joins: Vec<FlatJoin>,
        origin: FlatOrigin,
    ) -> Result<Flattening, FlatteningError> {
        assert!(!patches.is_empty(), "a flattening has a patch");
        assert!(
            patches
                .iter()
                .flat_map(|p| p.loops.iter().flatten())
                .any(|lane| lane.join.is_none()),
            "the patches of a flattening have a boundary"
        );
        let regions: Vec<PatchRegion> = patches.iter().map(PatchRegion::new).collect();
        let layout = layout::lay_out(&patches, &joins, &regions, origin)?;
        // The poles each patch reaches: a pole line of its surface on which its region ends.
        let poles = patches
            .iter()
            .enumerate()
            .flat_map(|(f, patch)| patch.surface.poles().into_iter().map(move |pole| (f, pole)))
            .filter(|(_, pole)| pole.kind == pm_geometry::SingularityKind::Pole)
            .filter_map(|(f, pole)| {
                let (axis, across) = (pole.axis.index(), 1 - pole.axis.index());
                let bounds = regions[f].bounds();
                let reached = same_parameter(bounds.min.component(across), pole.at)
                    || same_parameter(bounds.max.component(across), pole.at);
                reached.then(|| FlatPole {
                    patch: f,
                    axis,
                    at: pole.at,
                    image: layout.maps[f].point(regions[f].middle().with_component(across, pole.at)),
                })
            })
            .collect();
        let mut flattening = Flattening {
            patches,
            joins,
            maps: layout.maps,
            regions,
            turns: layout.turns,
            unrolled_about: layout.unrolled_about,
            extent: layout.extent,
            boxes: layout.boxes,
            join_turns: layout.join_turns,
            largest_change: layout.largest_change,
            poles,
            origin,
            lanes: Vec::new(),
            boundary: Vec::new(),
            lanes_in_reach: Vec::new(),
            boundary_in_reach: Vec::new(),
        };
        // What lies on the main turn follows from the maps and the turns.
        let extent = flattening.main_turn_extent();
        let lanes = flattening.laid_lanes()?;
        let on_boundary = |c: &&FlatCurve| flattening.patches[c.lane.0].loops[c.lane.1][c.lane.2].join.is_none();
        let boundary = lanes.iter().filter(on_boundary).cloned().collect();
        let lanes_in_reach = boundary::curves_in_reach(&lanes, flattening.turns)?;
        let boundary_in_reach = lanes_in_reach.iter().filter(on_boundary).cloned().collect();
        flattening.extent = extent;
        flattening.lanes = lanes;
        flattening.boundary = boundary;
        flattening.lanes_in_reach = lanes_in_reach;
        flattening.boundary_in_reach = boundary_in_reach;
        proof::prove(&flattening)?;
        Ok(flattening)
    }

    /// The patches as given.
    pub fn patches(&self) -> &[FlatPatch] {
        &self.patches
    }

    /// The joins as given.
    pub fn joins(&self) -> &[FlatJoin] {
        &self.joins
    }

    /// The origin as given.
    pub fn origin(&self) -> FlatOrigin {
        self.origin
    }

    /// How the flat goes around.
    pub fn turns(&self) -> Turns {
        self.turns
    }

    /// The box of the main turn in the plane: of the polylines of the loops of the patches in their parameters laid
    /// onto it ([`Flattening::laid_polyline`]), so that it may fall short of an image that bulges between their points,
    /// e.g. a ring of a cone.
    pub fn extent(&self) -> Box2 {
        self.extent
    }

    /// The images of every lane, in the order of the patches, loops and lanes, each on the main turn at its middle: a
    /// lane may run on beyond an end of the main turn into the turn beside it.
    pub fn lanes(&self) -> &[FlatCurve] {
        &self.lanes
    }

    /// The curves of the boundary of the main turn in the plane: the images of the lanes that belong to no join.
    pub fn boundary(&self) -> &[FlatCurve] {
        &self.boundary
    }

    /// The images of every lane as they lie within the reach: those of [`Flattening::lanes`], each cut where it runs
    /// on beyond the cut of a flat that turns about a point, the part beyond laid back by the turns that bring it
    /// within the reach, where it lies on its Faces. Every point of them lies on its lane at the place of the plane it
    /// lies at. In the order of the lanes, the parts of each in the order along it; the lanes themselves where the flat
    /// does not turn about a point, or no lane runs on beyond the cut.
    pub fn lanes_in_reach(&self) -> &[FlatCurve] {
        &self.lanes_in_reach
    }

    /// The images of the lanes within the reach that belong to no join ([`Flattening::lanes_in_reach`]): the boundary
    /// of the flat as a sketch on it holds it.
    pub fn boundary_in_reach(&self) -> &[FlatCurve] {
        &self.boundary_in_reach
    }

    /// The development of patch `f`.
    pub fn development(&self, f: usize) -> &Development {
        &self.maps[f].development
    }

    /// The rigid motion of patch `f` after its development (mirrored where the patch lies against its surface).
    pub fn placement(&self, f: usize) -> Motion2 {
        self.maps[f].place
    }

    /// True if patch `f` lies against its surface: its development is mirrored before it is placed.
    pub fn is_mirrored(&self, f: usize) -> bool {
        self.maps[f].against
    }

    /// The largest change of lengths and angles from the patches to the flat; none where every length is true by
    /// construction: every patch is unrolled.
    pub fn largest_change(&self) -> Option<LargestChange> {
        self.largest_change
    }

    /// The principal stretches of Φ_f at the parameters `uv` of patch `f`, the larger first: the largest and the
    /// smallest factor by which the flat changes a length on the patch there ([`SymmetricForm2::stretches`] of JᵀJ
    /// against the first fundamental form of the surface). Both 1 on a patch that is unrolled.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies in the domain of its development, or a whole number of periods from it on a patch
    /// that winds, where its surface is regular.
    ///
    /// # Cost
    /// The first derivatives of the surface and of Φ_f at `uv`.
    pub fn stretches(&self, f: usize, uv: Vec2) -> (f64, f64) {
        // A period on, the map is that of the window turned, which keeps its stretches.
        let (uv, _) = self.maps[f].reduced(uv);
        let d = self.patches[f].surface.derivatives(uv.x, uv.y, 1);
        let surface = SymmetricForm2::gram(d.at(1, 0), d.at(0, 1));
        let [ju, jv] = self.jacobian(f, uv);
        SymmetricForm2::gram(ju, jv).stretches(&surface)
    }

    /// Φ_f: the point of the flat at the parameters `uv` of patch `f` as the patch is laid out (module doc), on the
    /// turn of the layout their period copy puts it; [`Flattening::point_on_main_turn`] for the point of the main turn.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies in the domain of its development.
    pub fn point(&self, f: usize, uv: Vec2) -> Vec2 {
        self.maps[f].point(uv)
    }

    /// The turn on which Φ_f(`uv`) lies, the parameters `uv` of patch `f` continued as they are given: the k whose copy
    /// Rᵏ of the main turn holds it. Within the window of the layout the turn of its coordinate ([`Turns::turn_of`]),
    /// its angle about the centre of a rotation followed on from the origin along the layout; a period on along the
    /// axis of a patch that winds, the turn of one period more.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies in the domain of its development.
    ///
    /// # Cost
    /// One evaluation of Φ_f.
    pub fn turn_at(&self, f: usize, uv: Vec2) -> i32 {
        let (reduced, periods) = self.maps[f].reduced(uv);
        self.layout_turn(self.maps[f].point(reduced)) + periods
    }

    /// The turn of the point `q` of the layout, every patch once as laid out: that of its turn coordinate
    /// ([`Turns::coordinate`]), its angle about the centre of a rotation unrolled as the layout's angles are.
    fn layout_turn(&self, q: Vec2) -> i32 {
        turn_of_coordinate(self.turns.coordinate_unrolled(q, self.unrolled_about))
    }

    /// The point of the main turn at the parameters `uv` of patch `f`: Φ_f(`uv`) moved by R⁻ᵏ, k its turn
    /// ([`Flattening::turn_at`]); the same point for parameters a period apart on a patch that winds.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies in the domain of its development.
    ///
    /// # Cost
    /// One evaluation of Φ_f.
    pub fn point_on_main_turn(&self, f: usize, uv: Vec2) -> Vec2 {
        let q = self.laid_out_point(f, uv);
        self.turns.power(-self.layout_turn(q)).apply(q)
    }

    /// Φ_f at the parameters `uv` of patch `f` continued as they are given (module doc), with the turn coordinate of
    /// that point followed on from the origin along the layout ([`Flattening::turn_at`]) and its derivatives by u and
    /// v. On a patch that winds, one period on along its axis the point lies one turn of its window on, and the
    /// coordinate with it: both continue across the window, as the parameters do.
    ///
    /// # Cost
    /// One evaluation of Φ_f and of its derivatives.
    pub(super) fn continued(&self, f: usize, uv: Vec2) -> Continued {
        let map = &self.maps[f];
        let (reduced, periods) = map.reduced(uv);
        let q = map.point(reduced);
        let gradient = self.turns.coordinate_gradient(q);
        let [du, dv] = map.jacobian(reduced);
        Continued {
            point: self.turns.power(periods).apply(q),
            coordinate: self.turns.coordinate_unrolled(q, self.unrolled_about) + f64::from(periods),
            slope: Vec2::new(gradient.dot(du), gradient.dot(dv)),
        }
    }

    /// Φ_f(`uv`) brought into the window of the layout of a patch that winds: the point of the layout, every patch once
    /// as laid out, at the parameters `uv` of patch `f`.
    pub(super) fn laid_out_point(&self, f: usize, uv: Vec2) -> Vec2 {
        let (reduced, _) = self.maps[f].reduced(uv);
        self.maps[f].point(reduced)
    }

    /// The point of the flat of the place `place`: its point of the main turn ([`Flattening::point_on_main_turn`])
    /// moved by Rᵗᵘʳⁿ.
    pub fn point_of(&self, place: &FlatPlace) -> Vec2 {
        self.turns
            .power(place.turn)
            .apply(self.point_on_main_turn(place.patch, place.uv))
    }

    /// The derivatives of Φ_f by u and v at `uv`.
    pub fn jacobian(&self, f: usize, uv: Vec2) -> [Vec2; 2] {
        self.maps[f].jacobian(uv)
    }

    /// Ψ_f: the parameters on patch `f` whose point is `p`, near `near` where several are.
    pub fn parameters(&self, f: usize, p: Vec2, near: Vec2) -> Option<Vec2> {
        self.maps[f].parameters(p, near)
    }

    /// True if the parameters `uv` lie on patch `f` (in any period copy of a patch that winds).
    pub fn holds(&self, f: usize, uv: Vec2) -> bool {
        self.regions[f].holds(uv)
    }

    /// The middle of patch `f` on the main turn, in its parameter plane: the middle of the box of its loops, and along
    /// the axis a patch winds around the middle of its window. A start for Newton on it, from which the images within
    /// the reach unroll onto the main turn, also where a turn is wider than half a revolution about a point.
    fn middle_of(&self, f: usize) -> Vec2 {
        let middle = self.regions[f].middle();
        match &self.maps[f].window {
            Some(w) => middle.with_component(w.axis, w.start + w.period / 2.0),
            None => middle,
        }
    }

    /// True if the point `p` of the flat lies within the reach: always without a rotation R; with one, at most half a
    /// revolution about its centre from the middle of the main turn ([`Turns::copy_reaches`] on the main turn).
    pub fn reaches(&self, p: Vec2) -> bool {
        self.turns.copy_reaches(p, 0)
    }

    /// The turns of the layout that may hold `p`, nearest first: the k for which R⁻ᵏ p may lie on a patch as it is laid
    /// out. The turn of `p` ([`Turns::turn_of`]) and one to each side: the layout holds the origin and spans less than
    /// a turn along R, so that its points lie less than a turn from the origin, on the main turn or the turn beside it.
    fn turn_candidates(&self, p: Vec2) -> Vec<i32> {
        if self.turns.motion().is_none() {
            return vec![0];
        }
        let k = self.turns.turn_of(p);
        vec![k, k - 1, k + 1]
    }

    /// The pole of patch `f` whose image `q` of the main turn is: where every parameter along the pole line is one point
    /// of the surface, so that Newton on the map, whose derivative along the line vanishes there, finds none.
    fn pole_at(&self, f: usize, q: Vec2) -> Option<&FlatPole> {
        self.poles
            .iter()
            .find(|pole| pole.patch == f && pole.image.coincides(q, LINEAR_RESOLUTION))
    }

    /// The parameters of `q`, a point of the main turn, on patch `f`, near `near`: Ψ_f, and at the image of a pole the
    /// pole with the parameter along its line that of `near`, the limit along the way the point came from.
    fn parameters_near(&self, f: usize, q: Vec2, near: Vec2) -> Option<Vec2> {
        match self.pole_at(f, q) {
            Some(pole) => Some(near.with_component(1 - pole.axis, pole.at)),
            None => self.maps[f].parameters(q, near),
        }
    }

    /// The place of the point `p` of the flat: on the turn and patch whose image holds it, the copy of the place on its
    /// turn reaching ([`Turns::copy_reaches`]), so that about the centre of a rotation it is the copy at p unrolled
    /// within the reach and not one a revolution away; or, beyond every patch or beyond the reach, on the patch nearest
    /// it on the nearest turn, where its surface continues.
    ///
    /// # Parameters
    /// - `p`: the point of the flat.
    /// - `near`: a place to stay near, e.g. that of the point before along a curve: its patch is tried first and Newton
    ///   starts from its parameters.
    ///
    /// # Returns
    /// The place; none only where no patch has parameters for `p` (beyond a computed development's grid on every
    /// patch, or at the apex of a cone).
    ///
    /// # Cost
    /// Per candidate turn and patch an inverse map and a test of the region: O(patches · lanes) at worst.
    pub fn place_of(&self, p: Vec2, near: Option<&FlatPlace>) -> Option<FlatPlace> {
        let mut order: Vec<usize> = (0..self.maps.len()).collect();
        let distance = |f: usize| self.boxes[f].distance_to(p);
        order.sort_by(|&a, &b| {
            compare_exact(
                distance(a),
                distance(b),
                "distances to boxes, the nearer patch is tried first",
            )
            .then(a.cmp(&b))
        });
        if let Some(n) = near {
            order.retain(|&f| f != n.patch);
            order.insert(0, n.patch);
        }
        let start = |f: usize| match near {
            Some(n) if n.patch == f => n.uv,
            _ => self.middle_of(f),
        };
        let mut beyond: Option<FlatPlace> = None;
        for k in self.turn_candidates(p) {
            for &f in &order {
                let Some((place, _)) = self.place_on(f, p, k, start(f)) else {
                    continue;
                };
                if place.on_patch {
                    return Some(place);
                }
                if beyond.is_none() {
                    beyond = Some(place);
                }
            }
        }
        beyond
    }

    /// The place of the point `p` of the flat on the patches with their edges: that of [`Flattening::place_of`] on a
    /// patch, and that of a point on the image of an edge, within the linear resolution, also where its parameters lie
    /// beyond the patch by that much. So a point laid from an edge or a vertex has a place, on whichever side of the
    /// edge the rounding puts it.
    ///
    /// # Parameters
    /// - `p`: the point of the flat.
    ///
    /// # Returns
    /// The place, on its patch; none where `p` lies beyond the patches or beyond the reach.
    ///
    /// # Cost
    /// That of [`Flattening::place_of`]; for a point off the patches also a box test per lane and candidate turn, and
    /// per lane whose box holds the point the samples of its image and a Newton.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{FlatLane, FlatOrigin, FlatPatch, Flattening};
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::Vec2;
    ///
    /// // A square of side 1 on the plane z = 0, laid out from its middle.
    /// let corners = [Vec2::ZERO, Vec2::X, Vec2::X + Vec2::Y, Vec2::Y];
    /// let side = |k: usize| FlatLane {
    ///     pcurve: PCurve::Line2(Line2::new(corners[k], corners[(k + 1) % 4] - corners[k])),
    ///     range: (0.0, 1.0),
    ///     backwards: false,
    ///     join: None,
    ///     ring: false,
    /// };
    /// let square = FlatPatch {
    ///     surface: Surface::Plane(Plane::new(Frame::WORLD)),
    ///     against: false,
    ///     loops: vec![(0..4).map(side).collect()],
    ///     winds: None,
    /// };
    /// let origin = FlatOrigin { patch: 0, uv: Vec2::new(0.5, 0.5) };
    /// let flat = Flattening::new(vec![square], Vec::new(), origin).expect("a flattening");
    ///
    /// // Every side belongs to the square; what lies farther out does not.
    /// for out in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y] {
    ///     assert!(flat.place_with_edges(out * 0.5).is_some());
    ///     assert!(flat.place_with_edges(out * 0.501).is_none());
    /// }
    /// ```
    pub fn place_with_edges(&self, p: Vec2) -> Option<FlatPlace> {
        if let Some(place) = self.place_of(p, None).filter(|place| place.on_patch) {
            return Some(place);
        }
        self.turn_candidates(p).into_iter().find_map(|k| {
            let q = self.turns.power(-k).apply(p);
            self.lanes_in_reach.iter().find_map(|image| {
                let (f, l, i) = image.lane;
                let feet = passes(&image.curve, image.curve_range(), q, LINEAR_RESOLUTION);
                let at = feet.first().map(|s| (s - image.shift) / image.scale)?;
                let on_edge = self.patches[f].loops[l][i].pcurve.eval(at);
                let (place, at_p) = self.place_on(f, p, k + image.turn, on_edge)?;
                at_p.then_some(FlatPlace {
                    on_patch: true,
                    ..place
                })
            })
        })
    }

    /// The place on patch `f` of the point `p` of the flat as the copy k turns on of a point of the layout: the
    /// parameters of R⁻ᵏ p under Φ_f found from `start`, reduced into the window, on the turn they put p on. With it
    /// whether that copy lies at p within the reach: in the plane a rotation carries points onto p from more than one
    /// sheet of the angle about its centre, and within the reach only the copy that reaches ([`Turns::copy_reaches`])
    /// lies at p. The place is on the patch where it lies at p and the region of the patch holds it.
    ///
    /// # Returns
    /// The place and whether its copy lies at p; none where Φ_f has no parameters for R⁻ᵏ p.
    ///
    /// # Cost
    /// One inverse map and one evaluation of Φ_f.
    fn place_on(&self, f: usize, p: Vec2, k: i32, start: Vec2) -> Option<(FlatPlace, bool)> {
        let q = self.turns.power(-k).apply(p);
        let uv = self.parameters_near(f, q, start)?;
        let (reduced, periods) = self.maps[f].reduced(uv);
        // A pole the patch reaches is a point of it, whichever parameter along its line the place carries.
        let held = self.pole_at(f, q).is_some() || self.regions[f].holds(reduced);
        // p is Rᵏ⁺ᵖᵉʳⁱᵒᵈˢ of Φ_f at the reduced parameters, which lies on the turn of the layout it lies on.
        let laid = self.maps[f].point(reduced);
        let layout_turn = self.layout_turn(laid);
        let turn = k + periods + layout_turn;
        let main = self.turns.power(-layout_turn).apply(laid);
        let at_p = self.reaches(p) && self.turns.copy_reaches(main, turn);
        let place = FlatPlace {
            patch: f,
            uv: reduced,
            turn,
            on_patch: at_p && held,
        };
        Some((place, at_p))
    }
}
