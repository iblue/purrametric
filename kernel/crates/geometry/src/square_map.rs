//! The square map of a Face: where a net over the unit square [0, 1]² lies in the parameter plane of the Surface of a
//! Face, so that a net fitted to the Surface stands for it point by point (the net at (s, t) for the Surface at
//! Q(s, t)), and the curves of the Lanes of the Face are carried into the parameter plane of the net.
//!
//! **The sides map.** A Face with four sides (one Loop cut at four corners) is mapped by the Coons map of its sides in
//! the parameter plane of its Surface: the linear blends of opposite sides minus the bilinear blend of the corners
//! ([`coons_point`]), the formula SubD From Faces lays its grid with. Each side is parametrized by the parameters of its
//! pieces, each piece affinely onto its share of [0, 1], the shares in proportion to the lengths of the pieces on the
//! Surface. So every piece of a side is carried onto a segment of a line of the grid, at the same parameter as its
//! curve ([`SidesMap::carried`]).
//!
//! The sides are given in the order round the Face, the first along the first direction of the net (s), from the
//! corner at (0, 0): side 0 at t = 0 running with s, side 1 at s = 1 running with t, side 2 at t = 1 running back,
//! side 3 at s = 0 running back.
//!
//! | Where | What the sides map is |
//! |---|---|
//! | on a side | the piece of the side at the share, exactly |
//! | inside | the Coons blend of the four sides |
//! | the sides close in the parameter plane, the corners span an area, the Jacobian keeps its sign at every place asked | regular: [`SidesMap::grid`] gives its points |
//! | a side meets the next one only across a period of the Surface | [`SquareMapError::Wraps`] |
//! | a side of no length, corners of no area | [`SquareMapError::Degenerate`] |
//! | a place where the Jacobian is zero or of the other sign than the area of the corners | [`SquareMapError::Folds`] |
//! | a place at a pole of the Surface, or beyond where it is defined and regular | [`SquareMapError::Pole`], [`SquareMapError::OutsideSurface`] |

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, PARAMETER_RESOLUTION, SolveError, Vec2, VectorSpace, classify, compare_exact,
    compare_parameters, compare_with_tolerance,
};

use crate::curve_chain::WIDE_KINK;
use crate::domain::DomainLimit;
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::line2::Line2;
use crate::pcurve::PCurve;
use crate::surface::Surface;

/// The number of sides of a Face that the sides map takes.
pub const SQUARE_SIDES: usize = 4;

/// The largest share of the turn of the least of four corners by which another joint may turn and still be a kink
/// within a side: a quarter. Four right angles leave room for a bend of 22.5 degrees within a side, while a cut corner
/// (two joints of 45 degrees beside three right angles) or a pentagon has five corners. A choice.
pub const SIDE_KINK_SHARE: f64 = 0.25;

/// True if the outline of a Face has a corner, not a kink, at a joint where it turns by `turn` radians: by more than
/// [`WIDE_KINK`], the bound itself within the angular resolution counted as a kink. At a corner that turns by less, a
/// square laid over the Face would be nearly flat: the sine of the angle is below 0.09.
///
/// # Examples
/// ```
/// use pm_geometry::is_corner;
///
/// assert!(is_corner(90f64.to_radians()));
/// assert!(!is_corner(1f64.to_radians()));
/// ```
pub fn is_corner(turn: f64) -> bool {
    turns_beyond(turn, WIDE_KINK)
}

/// True if `turn` exceeds `bound` by more than the angular resolution.
fn turns_beyond(turn: f64, bound: f64) -> bool {
    match compare_with_tolerance(turn, bound, ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The four corners of the outline of a Face, told from the kinks within its sides by how far the outline turns at each
/// of its joints. A joint is clear if it turns by more than [`WIDE_KINK`].
///
/// | Clear joints | Corners |
/// |---|---|
/// | four | these |
/// | more than four, and beside the four that turn most each turns by at most [`SIDE_KINK_SHARE`] of the least of the four | the four that turn most |
/// | fewer than four, and the outline turns at four joints in all | these four: it can be cut nowhere else |
/// | otherwise | none: the outline has as many corners as clear joints |
///
/// The choice does not depend on where the outline starts: two joints that turn alike are both corners or both none.
/// Nor does it change at the bound: the corners are always the four joints that turn most, so that a joint which comes
/// to turn a little more than the bound decides at most whether there are corners, never which.
///
/// # Parameters
/// - `turns`: how far the outline turns at each joint, in radians from 0 to π, in the order round it
///   ([`ChainPiece::turn_to`](crate::ChainPiece::turn_to)); none where it goes on tangentially within the tolerance of
///   the joint ([`ChainPiece::joint_with`](crate::ChainPiece::joint_with)).
///
/// # Returns
/// The positions of the four corners in `turns`, ascending.
///
/// # Errors
/// The number of clear joints of an outline that does not have four corners.
///
/// # Cost
/// O(joints · log joints), one allocation.
///
/// # Examples
/// ```
/// use pm_geometry::square_corners;
///
/// let degrees = |turns: &[f64]| turns.iter().map(|t| Some(t.to_radians())).collect::<Vec<_>>();
/// // A square whose first side has a slight kink.
/// assert_eq!(square_corners(&degrees(&[90.0, 1.0, 90.0, 90.0, 90.0])), Ok([0, 2, 3, 4]));
/// // A triangle, and a square with one corner cut off.
/// assert_eq!(square_corners(&degrees(&[120.0, 120.0, 120.0])), Err(3));
/// assert_eq!(square_corners(&degrees(&[90.0, 45.0, 45.0, 90.0, 90.0])), Err(5));
/// // An outline that turns at four joints only, at two of them slightly.
/// assert_eq!(square_corners(&degrees(&[1.5, 2.0, 92.0, 92.0])), Ok([0, 1, 2, 3]));
/// ```
pub fn square_corners(turns: &[Option<f64>]) -> Result<[usize; SQUARE_SIDES], usize> {
    // The joints at which the outline turns, those that turn most first.
    let mut kinks: Vec<(usize, f64)> = turns
        .iter()
        .enumerate()
        .filter_map(|(k, turn)| turn.map(|turn| (k, turn)))
        .collect();
    kinks.sort_by(|a, b| {
        compare_exact(
            b.1,
            a.1,
            "the order of the turns only: where two are alike, the share below takes both or none",
        )
    });
    let clear = kinks.iter().filter(|(_, turn)| is_corner(*turn)).count();
    let &[first, second, third, fourth, ref others @ ..] = &kinks[..] else {
        return Err(clear);
    };
    let stand_out = match clear.cmp(&SQUARE_SIDES) {
        Ordering::Less => others.is_empty(),
        Ordering::Equal => true,
        Ordering::Greater => others
            .iter()
            .all(|&(_, turn)| !turns_beyond(turn, SIDE_KINK_SHARE * fourth.1)),
    };
    if !stand_out {
        return Err(clear);
    }
    let mut corners = [first, second, third, fourth].map(|(k, _)| k);
    corners.sort_unstable();
    Ok(corners)
}

/// A piece of a side of a Face: a range of a curve in the parameter plane of its Surface, run in a direction.
///
/// Invariant: `t0` < `t1`, both finite and in the domain of the curve. Checked by whoever takes the piece (the sides
/// map, SubD From Faces), not the type.
#[derive(Clone, Debug, PartialEq)]
pub struct SidePiece {
    /// The curve in the parameter plane of the Surface.
    pub curve: PCurve,
    /// The start of its range.
    pub t0: f64,
    /// The end of its range.
    pub t1: f64,
    /// Whether the side runs through the curve from `t1` to `t0`.
    pub reversed: bool,
}

/// The point of the Coons patch of four sides at (u, v) of the unit square: the linear blends of the opposite sides minus
/// the bilinear blend of the corners. On the sides it is the side, at the corners the corner.
///
/// # Parameters
/// - `u`, `v`: the place in the square.
/// - `sides`: the four sides where the lines of the place meet them, in square coordinates: the side v = 0 at u, the
///   side u = 1 at v, the side v = 1 at u, the side u = 0 at v.
/// - `corners`: the corners at (0, 0), (1, 0), (1, 1), (0, 1).
///
/// # Returns
/// The point of the patch.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_geometry::coons_point;
/// use pm_numerics::Vec2;
///
/// // The four sides of the rectangle [0, 2] × [0, 1] give the affine map onto it.
/// let (u, v) = (0.25, 0.5);
/// let sides = [Vec2::new(2.0 * u, 0.0), Vec2::new(2.0, v), Vec2::new(2.0 * u, 1.0), Vec2::new(0.0, v)];
/// let corners = [Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 1.0)];
/// assert!((coons_point(u, v, sides, corners) - Vec2::new(0.5, 0.5)).length() < 1e-15);
/// ```
pub fn coons_point<P: VectorSpace>(u: f64, v: f64, sides: [P; SQUARE_SIDES], corners: [P; SQUARE_SIDES]) -> P {
    let [bottom, right, top, left] = sides;
    bottom * (1.0 - v) + top * v + left * (1.0 - u) + right * u
        - (corners[0] * ((1.0 - u) * (1.0 - v))
            + corners[1] * (u * (1.0 - v))
            + corners[2] * (u * v)
            + corners[3] * ((1.0 - u) * v))
}

/// The derivatives by u and by v of the Coons patch of [`coons_point`] at (u, v).
///
/// # Parameters
/// - `u`, `v`, `sides`, `corners`: as for [`coons_point`].
/// - `rates`: the derivatives of the four sides at the same places, each by its own square coordinate: of the sides
///   v = 0 and v = 1 by u, of the sides u = 1 and u = 0 by v.
///
/// # Returns
/// The derivatives by u and by v.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_geometry::coons_derivatives;
/// use pm_numerics::Vec2;
///
/// // The rectangle [0, 2] × [0, 1]: the derivatives are (2, 0) and (0, 1) everywhere.
/// let (u, v) = (0.25, 0.5);
/// let sides = [Vec2::new(2.0 * u, 0.0), Vec2::new(2.0, v), Vec2::new(2.0 * u, 1.0), Vec2::new(0.0, v)];
/// let rates = [Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0)];
/// let corners = [Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 1.0)];
/// let [du, dv] = coons_derivatives(u, v, sides, rates, corners);
/// assert!((du - Vec2::new(2.0, 0.0)).length() < 1e-15 && (dv - Vec2::new(0.0, 1.0)).length() < 1e-15);
/// ```
pub fn coons_derivatives<P: VectorSpace>(
    u: f64,
    v: f64,
    sides: [P; SQUARE_SIDES],
    rates: [P; SQUARE_SIDES],
    corners: [P; SQUARE_SIDES],
) -> [P; 2] {
    let [bottom, right, top, left] = sides;
    let [d_bottom, d_right, d_top, d_left] = rates;
    let du = d_bottom * (1.0 - v) + d_top * v + right
        - left
        - ((corners[1] - corners[0]) * (1.0 - v) + (corners[2] - corners[3]) * v);
    let dv = d_left * (1.0 - u) + d_right * u + top
        - bottom
        - ((corners[3] - corners[0]) * (1.0 - u) + (corners[2] - corners[1]) * u);
    [du, dv]
}

/// Why a Face has no sides map, or the map is not regular where it is asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SquareMapError {
    /// A side ends where the next begins only across a period of the Surface: the Face winds around it.
    Wraps,
    /// A side has no pieces, a piece has no ascending finite range or no length on the Surface, or the corners span no
    /// area in the parameter plane.
    Degenerate,
    /// At a place the Jacobian of the map is zero or of the other sign than the area of the corners: the map folds.
    Folds,
    /// A place lies at a pole of the Surface.
    Pole,
    /// A place lies beyond where the Surface is defined and regular.
    OutsideSurface,
    /// The length of a piece on the Surface could not be measured.
    Length(SolveError),
}

/// One side of a sides map: its pieces in the order they run, and the share of [0, 1] each takes.
///
/// Invariant: `shares` has one more entry than `pieces`, rises strictly from exactly 0 to exactly 1, and piece k takes
/// the shares from `shares[k]` to `shares[k + 1]`. Established by [`SidesMap::new`].
#[derive(Clone, Debug, PartialEq)]
struct SquareSide {
    pieces: Vec<SidePiece>,
    shares: Vec<f64>,
}

impl SquareSide {
    /// The index of the piece that holds the share `share`: the last whose share starts at or before it.
    fn piece_at(&self, share: f64) -> usize {
        let after = self.shares[1..self.pieces.len()].partition_point(|&start| {
            compare_exact(
                start,
                share,
                "a share against the starts of the pieces of the side, exact: at a start both pieces give the point \
                 where they meet",
            ) != Ordering::Greater
        });
        after.min(self.pieces.len() - 1)
    }

    /// The parameter of piece `k` at the share `share` and the rate of that parameter per share: affine over the
    /// share of the piece, from its start to its end in the direction the side runs.
    fn parameter_at(&self, k: usize, share: f64) -> (f64, f64) {
        let piece = &self.pieces[k];
        let (a, b) = (self.shares[k], self.shares[k + 1]);
        let fraction = (share - a) / (b - a);
        let rate = (piece.t1 - piece.t0) / (b - a);
        match piece.reversed {
            false => (piece.t0 + fraction * (piece.t1 - piece.t0), rate),
            true => (piece.t1 - fraction * (piece.t1 - piece.t0), -rate),
        }
    }

    /// The point of the side at the share `share` and its derivative by the share.
    fn at(&self, share: f64) -> (Vec2, Vec2) {
        let k = self.piece_at(share);
        let (t, rate) = self.parameter_at(k, share);
        let curve = &self.pieces[k].curve;
        (curve.eval(t), curve.derivative(t) * rate)
    }
}

/// The sides map of a Face with four sides (see the module).
///
/// Invariant: four sides, each with its pieces and shares ([`SquareSide`]); side k ends where side k + 1 begins in the
/// parameter plane, without a period between them; `corners[k]` is the start of side k; the corners span an area.
/// Established by [`SidesMap::new`].
///
/// # Cost
/// The pieces of the sides (a curve in the parameter plane each) and a share per piece.
#[derive(Clone, Debug, PartialEq)]
pub struct SidesMap {
    sides: [SquareSide; SQUARE_SIDES],
    corners: [Vec2; SQUARE_SIDES],
}

impl SidesMap {
    /// The sides map of four sides of a Face on `surface`.
    ///
    /// # Parameters
    /// - `surface`: the Surface of the Face.
    /// - `sides`: the four sides in the order round the Face (see the module), each its pieces in the order they run.
    ///
    /// # Returns
    /// The map; the shares of the pieces of a side in proportion to their lengths on the Surface.
    ///
    /// # Errors
    /// [`SquareMapError::Degenerate`] for a side without pieces, a piece without an ascending finite range or of no
    /// length, or corners of no area; [`SquareMapError::Wraps`] where a side meets the next across a period;
    /// [`SquareMapError::Length`] where a length cannot be measured.
    ///
    /// # Cost
    /// The length of every piece on the Surface (a quadrature each where it has no closed form).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, SidesMap, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The rectangle [0, 2] × [0, 1] of a plane, its sides from corner to corner.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let side = |from: Vec2, to: Vec2| {
    ///     let length = (to - from).length();
    ///     vec![SidePiece { curve: PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length))), t0: 0.0, t1: length, reversed: false }]
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 1.0)];
    /// let map = SidesMap::new(&plane, [side(c[0], c[1]), side(c[1], c[2]), side(c[2], c[3]), side(c[3], c[0])])
    ///     .expect("four sides");
    /// assert!((map.point(0.5, 0.25) - Vec2::new(1.0, 0.25)).length() < 1e-15);
    /// ```
    pub fn new(surface: &Surface, sides: [Vec<SidePiece>; SQUARE_SIDES]) -> Result<SidesMap, SquareMapError> {
        let mut made = Vec::with_capacity(SQUARE_SIDES);
        for pieces in sides {
            made.push(square_side(surface, pieces)?);
        }
        let sides: [SquareSide; SQUARE_SIDES] = made.try_into().expect("four sides were made from four");
        for k in 0..SQUARE_SIDES {
            let end = sides[k].at(1.0).0;
            let start = sides[(k + 1) % SQUARE_SIDES].at(0.0).0;
            let moved = surface.unrolled(start, end);
            let shifted = compare_exact(
                moved.x,
                start.x,
                "a point moved by whole periods equals itself exactly where it is moved by none",
            ) != Ordering::Equal
                || compare_exact(
                    moved.y,
                    start.y,
                    "a point moved by whole periods equals itself exactly where it is moved by none",
                ) != Ordering::Equal;
            if shifted {
                return Err(SquareMapError::Wraps);
            }
        }
        let corners = [0, 1, 2, 3].map(|k| sides[k].at(0.0).0);
        let map = SidesMap { sides, corners };
        match classify(Vec2::signed_area(corners), PARAMETER_RESOLUTION * map.box_area()) {
            Comparison::Within => Err(SquareMapError::Degenerate),
            Comparison::Less | Comparison::Greater => Ok(map),
        }
    }

    /// The point of the parameter plane of the Surface at (s, t) of the square.
    ///
    /// # Preconditions
    /// s and t lie in [0, 1].
    ///
    /// # Cost
    /// Four evaluations of curves in the parameter plane.
    pub fn point(&self, s: f64, t: f64) -> Vec2 {
        coons_point(s, t, self.side_points(s, t).map(|(p, _)| p), self.corners)
    }

    /// The derivatives of the map by s and by t at (s, t): the columns of its Jacobian.
    ///
    /// # Preconditions
    /// s and t lie in [0, 1].
    ///
    /// # Cost
    /// Four evaluations of curves in the parameter plane with their first derivatives.
    pub fn derivatives(&self, s: f64, t: f64) -> [Vec2; 2] {
        let at = self.side_points(s, t);
        coons_derivatives(s, t, at.map(|(p, _)| p), at.map(|(_, d)| d), self.corners)
    }

    /// The four sides where the lines of (s, t) meet them, in square coordinates, with their derivatives by their
    /// square coordinate.
    fn side_points(&self, s: f64, t: f64) -> [(Vec2, Vec2); SQUARE_SIDES] {
        let ([bottom, top], [right, left]) = (self.along_s(s), self.along_t(t));
        [bottom, right, top, left]
    }

    /// The sides t = 0 and t = 1 at s, with their derivatives by s.
    fn along_s(&self, s: f64) -> [(Vec2, Vec2); 2] {
        let (p, d) = self.sides[2].at(1.0 - s);
        [self.sides[0].at(s), (p, d * -1.0)]
    }

    /// The sides s = 1 and s = 0 at t, with their derivatives by t.
    fn along_t(&self, t: f64) -> [(Vec2, Vec2); 2] {
        let (p, d) = self.sides[3].at(1.0 - t);
        [self.sides[1].at(t), (p, d * -1.0)]
    }

    /// Whether the map keeps the orientation of the parameter plane, as it does where the sides run round a positive
    /// area: the normal S_s × S_t of the Surface over the square then points along its normal S_u × S_v, else against
    /// it.
    ///
    /// # Cost
    /// The box of the corners and the joints of the sides.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, SidesMap, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let around = |c: [Vec2; 4]| {
    ///     let sides = [0, 1, 2, 3].map(|k| {
    ///         let curve = PCurve::Line2(Line2::new(c[k], c[(k + 1) % 4] - c[k]));
    ///         vec![SidePiece { curve, t0: 0.0, t1: 1.0, reversed: false }]
    ///     });
    ///     SidesMap::new(&plane, sides).expect("four sides")
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
    /// assert!(around(c).keeps_orientation());
    /// assert!(!around([c[0], c[3], c[2], c[1]]).keeps_orientation());
    /// ```
    pub fn keeps_orientation(&self) -> bool {
        match classify(Vec2::signed_area(self.corners), PARAMETER_RESOLUTION * self.box_area()) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => unreachable!("the corners of a map span an area"),
        }
    }

    /// The corners at (0, 0), (1, 0), (1, 1), (0, 1), in the parameter plane of the Surface.
    pub fn corners(&self) -> [Vec2; SQUARE_SIDES] {
        self.corners
    }

    /// The area of the box of the corners and the pieces of the sides in the parameter plane, the scale of a decision
    /// on areas and determinants of the map.
    fn box_area(&self) -> f64 {
        let mut bounds = Box2::empty();
        for side in &self.sides {
            for k in 0..side.pieces.len() {
                for share in [side.shares[k], side.shares[k + 1]] {
                    bounds = bounds.union(&Box2::from_point(side.at(share).0));
                }
            }
        }
        let size = bounds.max - bounds.min;
        size.x * size.y
    }

    /// The piece of side `side` at the share `share` along it, and the parameter of that piece there: the parameter of
    /// its curve, which is the parameter of its Edge. At the share where two pieces meet, the later piece.
    ///
    /// # Preconditions
    /// `side` < 4; `share` lies in [0, 1].
    ///
    /// # Cost
    /// O(log of the pieces of the side).
    pub fn on_side(&self, side: usize, share: f64) -> (usize, f64) {
        let square = &self.sides[side];
        let k = square.piece_at(share);
        (k, square.parameter_at(k, share).0)
    }

    /// The point of side `side` itself at the share `share` along it, in the direction in which it runs, in the
    /// parameter plane of the Surface. The sides of a Face meet at a Vertex within its tolerance only, and by a share of
    /// that gap [`SidesMap::point`] parts from a side on the boundary of the square: what is to lie on the side takes
    /// this point.
    ///
    /// # Preconditions
    /// `side` < 4; `share` lies in [0, 1].
    ///
    /// # Cost
    /// One evaluation of a curve in the parameter plane.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, SidesMap, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A unit square whose last side ends a hundredth beside the start of the first one.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let side = |from: Vec2, to: Vec2| {
    ///     vec![SidePiece { curve: PCurve::Line2(Line2::new(from, to - from)), t0: 0.0, t1: 1.0, reversed: false }]
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
    /// let beside = Vec2::new(0.0, 0.01);
    /// let sides = [side(c[0], c[1]), side(c[1], c[2]), side(c[2], c[3]), side(c[3], beside)];
    /// let map = SidesMap::new(&plane, sides).expect("four sides");
    /// assert_eq!(map.side_point(0, 0.5), Vec2::new(0.5, 0.0));
    /// assert!((map.point(0.5, 0.0) - Vec2::new(0.5, 0.005)).length() < 1e-15);
    /// ```
    pub fn side_point(&self, side: usize, share: f64) -> Vec2 {
        self.sides[side].at(share).0
    }

    /// The pieces of side `side` in the order they run.
    ///
    /// # Preconditions
    /// `side` < 4.
    pub fn pieces(&self, side: usize) -> &[SidePiece] {
        &self.sides[side].pieces
    }

    /// The shares of the pieces of side `side`: one more than pieces, from 0 to 1.
    ///
    /// # Preconditions
    /// `side` < 4.
    pub fn shares(&self, side: usize) -> &[f64] {
        &self.sides[side].shares
    }

    /// The places along the direction `direction` of the square (0 for s, 1 for t) at which one of the two sides along it
    /// goes from one piece to the next, where the map may bend: side by side, those of a side as it runs; without 0
    /// and 1.
    ///
    /// # Preconditions
    /// `direction` < 2.
    ///
    /// # Cost
    /// O(pieces), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, SidesMap, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The rectangle [0, 4] × [0, 1] of a plane, its side at t = 1 in two pieces that meet at (3, 1).
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let piece = |from: Vec2, to: Vec2| {
    ///     let length = (to - from).length();
    ///     let curve = PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length)));
    ///     SidePiece { curve, t0: 0.0, t1: length, reversed: false }
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), Vec2::new(4.0, 1.0), Vec2::new(0.0, 1.0)];
    /// let joint = Vec2::new(3.0, 1.0);
    /// let top = vec![piece(c[2], joint), piece(joint, c[3])];
    /// let sides = [vec![piece(c[0], c[1])], vec![piece(c[1], c[2])], top, vec![piece(c[3], c[0])]];
    /// let map = SidesMap::new(&plane, sides).expect("four sides");
    /// assert!((map.bends(0)[0] - 0.75).abs() < 1e-15);
    /// assert!(map.bends(1).is_empty());
    /// ```
    pub fn bends(&self, direction: usize) -> Vec<f64> {
        // The sides 0 and 1 run with their direction, 2 and 3 against it.
        let inner = |side: usize| {
            let shares = &self.sides[side].shares;
            shares[1..shares.len() - 1].iter()
        };
        let with = inner(direction).copied();
        with.chain(inner(direction + 2).map(|share| 1.0 - share)).collect()
    }

    /// The curve in the parameter plane of the net of piece `piece` of side `side`: a segment of a line of the grid at
    /// the same parameter as the piece (side 0 on t = 0, side 1 on s = 1, side 2 on t = 1, side 3 on s = 0).
    ///
    /// # Preconditions
    /// `side` < 4; `piece` is a piece of it.
    ///
    /// # Cost
    /// O(1).
    pub fn carried(&self, side: usize, piece: usize) -> PCurve {
        let square = &self.sides[side];
        let p = &square.pieces[piece];
        let (a, b) = (square.shares[piece], square.shares[piece + 1]);
        // The share at the parameter τ of the piece is a + (τ − t0) · rate, or a + (t1 − τ) · rate where it runs back.
        let rate = (b - a) / (p.t1 - p.t0);
        let (share_at_zero, share_rate) = match p.reversed {
            false => (a - p.t0 * rate, rate),
            true => (a + p.t1 * rate, -rate),
        };
        let (origin, direction) = match side {
            0 => (Vec2::new(share_at_zero, 0.0), Vec2::new(share_rate, 0.0)),
            1 => (Vec2::new(1.0, share_at_zero), Vec2::new(0.0, share_rate)),
            2 => (Vec2::new(1.0 - share_at_zero, 1.0), Vec2::new(-share_rate, 0.0)),
            3 => (Vec2::new(0.0, 1.0 - share_at_zero), Vec2::new(0.0, -share_rate)),
            _ => panic!("a square has four sides, got side {side}"),
        };
        PCurve::Line2(Line2::new(origin, direction))
    }

    /// The points of the parameter plane of the Surface at the places of a grid of the square, once the map is regular
    /// there: the Jacobian has the sign of the area of the corners at every place (decided by [`classify`] at
    /// [`PARAMETER_RESOLUTION`] times the area of the box of the sides), and the Surface is defined and regular over
    /// the box of the places up to the resolution of the parameters ([`crate::Domain::covers`]).
    ///
    /// # Parameters
    /// - `surface`: the Surface of the Face.
    /// - `ss`, `ts`: the places of the grid along s and along t, in [0, 1].
    ///
    /// # Returns
    /// The points row by row, those of one s together: that of (`ss[a]`, `ts[b]`) at a · `ts.len()` + b, the same as
    /// [`SidesMap::point`] gives there.
    ///
    /// # Errors
    /// [`SquareMapError::Folds`] at the first place where the Jacobian is zero or of the other sign;
    /// [`SquareMapError::Pole`] where the Surface ends at a pole within the box of the places,
    /// [`SquareMapError::OutsideSurface`] where it ends otherwise.
    ///
    /// # Cost
    /// Two evaluations of curves in the parameter plane with their first derivatives per place along s and per place
    /// along t, O(1) arithmetic per place of the grid, and the domain of the Surface once.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, SidesMap, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The rectangle [0, 2] × [0, 1] of a plane.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let side = |from: Vec2, to: Vec2| {
    ///     vec![SidePiece { curve: PCurve::Line2(Line2::new(from, to - from)), t0: 0.0, t1: 1.0, reversed: false }]
    /// };
    /// let c = [Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 1.0)];
    /// let map = SidesMap::new(&plane, [side(c[0], c[1]), side(c[1], c[2]), side(c[2], c[3]), side(c[3], c[0])])
    ///     .expect("four sides");
    /// let grid = map.grid(&plane, &[0.0, 0.5], &[0.0, 0.5, 1.0]).expect("a regular map");
    /// assert!((grid[4] - Vec2::new(1.0, 0.5)).length() < 1e-15);
    /// ```
    pub fn grid(&self, surface: &Surface, ss: &[f64], ts: &[f64]) -> Result<Vec<Vec2>, SquareMapError> {
        let scale = PARAMETER_RESOLUTION * self.box_area();
        let orientation = classify(Vec2::signed_area(self.corners), scale);
        let across: Vec<_> = ts.iter().map(|&t| (t, self.along_t(t))).collect();
        let mut bounds = Box2::empty();
        let mut points = Vec::with_capacity(ss.len() * ts.len());
        for &s in ss {
            let [bottom, top] = self.along_s(s);
            for &(t, [right, left]) in &across {
                let at = [bottom, right, top, left];
                let sides = at.map(|(p, _)| p);
                let [du, dv] = coons_derivatives(s, t, sides, at.map(|(_, d)| d), self.corners);
                if classify(du.cross(dv), scale) != orientation {
                    return Err(SquareMapError::Folds);
                }
                let point = coons_point(s, t, sides, self.corners);
                bounds = bounds.union(&Box2::from_point(point));
                points.push(point);
            }
        }
        let domain = surface.domain(bounds);
        if domain.covers(bounds) {
            return Ok(points);
        }
        match domain.limits.iter().flatten().any(|&limit| limit == DomainLimit::Pole) {
            true => Err(SquareMapError::Pole),
            false => Err(SquareMapError::OutsideSurface),
        }
    }
}

/// A side of pieces with their shares in proportion to their lengths on `surface`.
fn square_side(surface: &Surface, pieces: Vec<SidePiece>) -> Result<SquareSide, SquareMapError> {
    if pieces.is_empty() {
        return Err(SquareMapError::Degenerate);
    }
    let mut lengths = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        let ascending =
            piece.t0.is_finite() && piece.t1.is_finite() && compare_parameters(piece.t0, piece.t1) == Comparison::Less;
        if !ascending {
            return Err(SquareMapError::Degenerate);
        }
        let (curve, scale, shift) = piece.curve.curve_on(surface);
        let (a, b) = (scale * piece.t0 + shift, scale * piece.t1 + shift);
        let (lo, hi) = match compare_exact(a, b, "the ends of a range mapped by a factor, ordered as they come") {
            Ordering::Greater => (b, a),
            Ordering::Less | Ordering::Equal => (a, b),
        };
        let length = curve.length(lo, hi).map_err(SquareMapError::Length)?;
        if classify(length, PARAMETER_RESOLUTION * (hi - lo).abs()) != Comparison::Greater {
            return Err(SquareMapError::Degenerate);
        }
        lengths.push(length);
    }
    let total: f64 = lengths.iter().sum();
    let mut shares = Vec::with_capacity(pieces.len() + 1);
    let mut along = 0.0;
    shares.push(0.0);
    for length in &lengths[..lengths.len() - 1] {
        along += length;
        shares.push(along / total);
    }
    shares.push(1.0);
    Ok(SquareSide { pieces, shares })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The corners of an outline that turns by `turns` degrees at its joints.
    fn corners(turns: &[f64]) -> Result<[usize; SQUARE_SIDES], usize> {
        square_corners(&turns.iter().map(|t| Some(t.to_radians())).collect::<Vec<_>>())
    }

    #[test]
    fn the_four_joints_that_stand_out_are_the_corners_wherever_the_outline_starts() {
        // Four corners alone, also a blunt one; kinks of the noise of a fit; a bend that is slight beside right angles.
        assert_eq!(corners(&[90.0, 90.0, 90.0, 90.0]), Ok([0, 1, 2, 3]));
        assert_eq!(corners(&[120.0, 10.0, 110.0, 120.0]), Ok([0, 1, 2, 3]));
        let outline = [90.0, 1e-3, 88.0, 90.0, 0.4, 20.0, 180.0];
        assert_eq!(corners(&outline), Ok([0, 2, 3, 6]));
        for start in 1..outline.len() {
            let turned: Vec<f64> = (0..outline.len())
                .map(|k| outline[(k + start) % outline.len()])
                .collect();
            let mut expected = [0, 2, 3, 6].map(|k| (k + outline.len() - start) % outline.len());
            expected.sort_unstable();
            assert_eq!(corners(&turned), Ok(expected), "from joint {start}");
        }
    }

    #[test]
    fn an_outline_without_four_clear_corners_says_how_many_it_has() {
        assert_eq!(corners(&[]), Err(0));
        assert_eq!(corners(&[2.0, 0.1]), Err(0));
        // A triangle with kinks: none of them makes up for the missing corner.
        assert_eq!(corners(&[120.0, 2.0, 120.0, 1e-3, 120.0]), Err(3));
        // A pentagon, a cut corner, and a bend of a third of the least corner.
        assert_eq!(corners(&[72.0; 5]), Err(5));
        assert_eq!(corners(&[90.0, 45.0, 45.0, 90.0, 90.0]), Err(5));
        assert_eq!(corners(&[90.0, 90.0, 90.0, 90.0, 30.0]), Err(5));
        assert_eq!(corners(&[90.0, 90.0, 90.0, 90.0, 22.5]), Ok([0, 1, 2, 3]));
        // The bound itself is a kink.
        assert_eq!(corners(&[120.0, 120.0, 120.0, 5.0, 0.1]), Err(3));
    }

    #[test]
    fn the_corners_are_the_same_just_below_and_just_above_the_bound_of_a_kink() {
        let bound = WIDE_KINK.to_degrees();
        for (slight, corner) in [(bound - 0.1, false), (bound, false), (bound + 0.1, true)] {
            assert_eq!(is_corner(slight.to_radians()), corner, "{slight}");
            // A kink within a side of a rectangle, and the least of four corners.
            assert_eq!(corners(&[90.0, slight, 90.0, 90.0, 90.0]), Ok([0, 2, 3, 4]), "{slight}");
            assert_eq!(corners(&[slight, 120.0, 120.0, 115.0]), Ok([0, 1, 2, 3]), "{slight}");
            // The least of four beside a further kink: at the bound it becomes clear that there are four, not which.
            let beside = corners(&[slight, 120.0, 120.0, 115.0, 0.5]);
            assert_eq!(beside, if corner { Ok([0, 1, 2, 3]) } else { Err(3) }, "{slight}");
        }
    }

    #[test]
    fn an_outline_that_turns_at_four_joints_only_is_cut_there_however_slightly_it_turns() {
        assert_eq!(corners(&[1.4, 2.2, 92.0, 92.0]), Ok([0, 1, 2, 3]));
        // Joints that are tangent within their tolerance do not count, and a fifth kink leaves the choice open.
        let turns = [Some(1.4), None, Some(2.2), Some(92.0), None, Some(92.0)].map(|t| t.map(f64::to_radians));
        assert_eq!(square_corners(&turns), Ok([0, 2, 3, 5]));
        assert_eq!(corners(&[1.4, 0.1, 2.2, 92.0, 92.0]), Err(2));
        assert_eq!(square_corners(&[None; 4]), Err(0));
    }
    use std::sync::Arc;

    use crate::circle2::Circle2;
    use crate::cylinder::Cylinder;
    use crate::frame::{Frame, Frame2};
    use crate::knots::KnotVector;
    use crate::nurbs_surface::NurbsSurface;
    use crate::plane::Plane;
    use pm_numerics::Vec3;

    fn line(from: Vec2, to: Vec2) -> SidePiece {
        let length = (to - from).length();
        SidePiece {
            curve: PCurve::Line2(Line2::new(from, (to - from) * (1.0 / length))),
            t0: 0.0,
            t1: length,
            reversed: false,
        }
    }

    fn plane() -> Surface {
        Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")))
    }

    /// The sides of the quadrilateral with the corners `c`, each one line.
    fn quadrilateral(c: [Vec2; 4]) -> [Vec<SidePiece>; 4] {
        [0, 1, 2, 3].map(|k| vec![line(c[k], c[(k + 1) % 4])])
    }

    #[test]
    fn four_lines_of_a_rectangle_give_the_affine_map() {
        let c = [
            Vec2::new(1.0, 2.0),
            Vec2::new(4.0, 2.0),
            Vec2::new(4.0, 7.0),
            Vec2::new(1.0, 7.0),
        ];
        let map = SidesMap::new(&plane(), quadrilateral(c)).expect("four sides");
        for (s, t) in [(0.0, 0.0), (0.3, 0.6), (1.0, 0.25), (0.5, 1.0)] {
            let affine = Vec2::new(1.0 + 3.0 * s, 2.0 + 5.0 * t);
            assert!((map.point(s, t) - affine).length() < 1e-14, "at {s}, {t}");
            let [ds, dt] = map.derivatives(s, t);
            assert!((ds - Vec2::new(3.0, 0.0)).length() < 1e-14 && (dt - Vec2::new(0.0, 5.0)).length() < 1e-14);
        }
        // The grid has the points of the map, those of one s together.
        let (ss, ts) = ([0.0, 0.5, 1.0], [0.0, 0.25, 0.5, 1.0]);
        let grid = map.grid(&plane(), &ss, &ts).expect("a regular map");
        let single: Vec<Vec2> = ss.iter().flat_map(|&s| ts.map(|t| map.point(s, t))).collect();
        assert_eq!(grid, single);
    }

    #[test]
    fn a_face_that_ends_with_its_surface_has_a_map_whatever_the_rounding_of_its_sides() {
        // The unit square in a plane whose data end at v = 1.
        let corners = [Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
        let knots = Arc::new(KnotVector::clamped_uniform(1, 1).expect("a line"));
        let patch = NurbsSurface::new(knots.clone(), knots, corners.to_vec(), Vec::new()).expect("a bilinear patch");
        let data = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let surface = Surface::Nurbs(Arc::new(patch.limited_to_data(data)));
        let up_to = |v: f64| {
            let c = [Vec2::ZERO, Vec2::X, Vec2::new(1.0, v), Vec2::new(0.0, v)];
            // The plane goes on beyond the end, so the sides have their lengths there too.
            let map = SidesMap::new(&plane(), quadrilateral(c)).expect("four sides");
            map.grid(&surface, &[0.0, 0.5, 1.0], &[0.0, 0.5, 1.0]).map(|_| ())
        };
        assert_eq!(up_to(1.0), Ok(()));
        assert_eq!(up_to(1.0 + 1e-14), Ok(()));
        let rounded = [
            Vec2::ZERO,
            Vec2::X,
            Vec2::new(1.0, 1.0 + 1e-14),
            Vec2::new(0.0, 1.0 + 1e-14),
        ];
        assert!(SidesMap::new(&surface, quadrilateral(rounded)).is_ok());
        assert_eq!(up_to(1.0 + 1e-6), Err(SquareMapError::OutsideSurface));
    }

    #[test]
    fn the_derivatives_are_those_of_the_points() {
        // A quadrilateral with a curved side: the derivatives against central differences of the points.
        let c = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.5),
            Vec2::new(3.5, 3.0),
            Vec2::new(-0.5, 2.5),
        ];
        let mut sides = quadrilateral(c);
        let arc = Circle2::new(
            Frame2::new(Vec2::new(2.0, -3.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            5.0,
        );
        let (a0, a1) = (pm_numerics::atan2(3.0, -2.0), pm_numerics::atan2(3.5, 1.5));
        sides[0] = vec![SidePiece {
            curve: PCurve::Circle2(arc),
            t0: a1,
            t1: a0,
            reversed: true,
        }];
        let c0 = sides[0][0].curve.eval(a0);
        let c1 = sides[0][0].curve.eval(a1);
        sides[1] = vec![line(c1, c[2])];
        sides[3] = vec![line(c[3], c0)];
        let map = SidesMap::new(&plane(), sides).expect("four sides");
        let h = 1e-6;
        for (s, t) in [(0.2, 0.3), (0.7, 0.9), (0.5, 0.5)] {
            let [ds, dt] = map.derivatives(s, t);
            let fs = (map.point(s + h, t) - map.point(s - h, t)) * (0.5 / h);
            let ft = (map.point(s, t + h) - map.point(s, t - h)) * (0.5 / h);
            assert!((ds - fs).length() < 1e-7 && (dt - ft).length() < 1e-7, "at {s}, {t}");
        }
        // The side keeps its points: the arc at the shares of its length.
        assert!((map.point(0.0, 0.0) - c0).length() < 1e-14 && (map.point(1.0, 0.0) - c1).length() < 1e-14);
    }

    #[test]
    fn a_side_of_two_pieces_takes_shares_in_proportion_to_their_lengths_and_carries_each_onto_a_grid_line() {
        let c = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.0),
            Vec2::new(4.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        let mut sides = quadrilateral(c);
        // The first side in a piece of length 1 and one of length 3, the second run back over its curve.
        let back = line(c[1], Vec2::new(1.0, 0.0));
        sides[0] = vec![line(c[0], Vec2::new(1.0, 0.0)), SidePiece { reversed: true, ..back }];
        let map = SidesMap::new(&plane(), sides).expect("four sides");
        assert_eq!(map.shares(0), &[0.0, 0.25, 1.0]);
        for piece in 0..2 {
            let carried = map.carried(0, piece);
            let original = &map.sides[0].pieces[piece];
            for k in 0..=4 {
                let tau = original.t0 + (original.t1 - original.t0) * f64::from(k) / 4.0;
                // The carried curve lies on t = 0 at the share of the point of the piece, at the same parameter.
                let st = carried.eval(tau);
                assert!(st.y.abs() < 1e-15);
                assert!(
                    (map.point(st.x, 0.0) - original.curve.eval(tau)).length() < 1e-14,
                    "piece {piece} at {tau}"
                );
            }
        }
        // The other sides: the lines s = 1, t = 1 and s = 0, at the parameter of their pieces.
        for side in 1..4 {
            let carried = map.carried(side, 0);
            let original = &map.sides[side].pieces[0];
            for tau in [original.t0, 0.5 * (original.t0 + original.t1), original.t1] {
                let st = carried.eval(tau);
                assert!(
                    (map.point(st.x, st.y) - original.curve.eval(tau)).length() < 1e-14,
                    "side {side}"
                );
            }
        }
        // The piece and its parameter at a share are the inverse of the carried curve: the share of the point carried.
        for share in [0.0, 0.1, 0.25, 0.6, 1.0] {
            let (piece, tau) = map.on_side(0, share);
            assert!((map.carried(0, piece).eval(tau).x - share).abs() < 1e-15, "at {share}");
            assert!((map.pieces(0)[piece].curve.eval(tau) - map.point(share, 0.0)).length() < 1e-14);
        }
        // Where two pieces meet, the later one.
        assert_eq!(map.on_side(0, 0.25).0, 1);
    }

    #[test]
    fn the_point_of_a_side_lies_on_it_also_where_the_sides_leave_a_gap_at_a_corner() {
        let c = [
            Vec2::ZERO,
            Vec2::new(4.0, 0.0),
            Vec2::new(4.0, 3.0),
            Vec2::new(0.0, 3.0),
        ];
        let closed = SidesMap::new(&plane(), quadrilateral(c)).expect("four sides");
        // The last side ends beside the start of the first one, and the second consists of two pieces.
        let gap = Vec2::new(0.0, 0.01);
        let mut sides = quadrilateral(c);
        let joint = Vec2::new(4.0, 1.0);
        sides[1] = vec![line(c[1], joint), line(joint, c[2])];
        sides[3] = vec![line(c[3], c[0] + gap)];
        let open = SidesMap::new(&plane(), sides).expect("four sides");
        let square =
            |side: usize, share: f64| [(share, 0.0), (1.0, share), (1.0 - share, 1.0), (0.0, 1.0 - share)][side];
        for share in [0.0, 0.25, 0.5, 1.0] {
            for side in 0..SQUARE_SIDES {
                let (s, t) = square(side, share);
                assert!((closed.side_point(side, share) - closed.point(s, t)).length() < 1e-14);
            }
            // The first two sides are where they were; the map parts from the first by its share of the gap.
            for side in [0, 1] {
                assert!((open.side_point(side, share) - closed.side_point(side, share)).length() < 1e-14);
            }
            let off = open.point(share, 0.0) - open.side_point(0, share);
            assert!((off - gap * (1.0 - share)).length() < 1e-14, "{off:?} at {share}");
        }
    }

    #[test]
    fn four_sides_that_bend_into_each_other_fold() {
        // The first side bulges past the opposite one: the map folds inside.
        let c = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.0),
            Vec2::new(4.0, 1.0),
            Vec2::new(0.0, 1.0),
        ];
        let mut sides = quadrilateral(c);
        // The first side rises to (2, 3), over the opposite side at t = 1.
        sides[0] = vec![line(c[0], Vec2::new(2.0, 3.0)), line(Vec2::new(2.0, 3.0), c[1])];
        let map = SidesMap::new(&plane(), sides).expect("four sides");
        let places: Vec<f64> = (0..=8).map(|k| f64::from(k) / 8.0).collect();
        assert_eq!(map.grid(&plane(), &places, &places), Err(SquareMapError::Folds));
    }

    #[test]
    fn sides_that_meet_only_across_a_period_wrap() {
        // A band around a cylinder cut at one place: the last side ends a period away from where the first begins.
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        let tau = std::f64::consts::TAU;
        let sides = [
            vec![line(Vec2::new(0.0, 0.0), Vec2::new(tau, 0.0))],
            vec![line(Vec2::new(tau, 0.0), Vec2::new(tau, 1.0))],
            vec![line(Vec2::new(tau, 1.0), Vec2::new(0.0, 1.0))],
            vec![line(Vec2::new(0.0, 1.0), Vec2::new(tau, 0.5))],
        ];
        assert_eq!(SidesMap::new(&cylinder, sides), Err(SquareMapError::Wraps));
    }

    #[test]
    fn a_side_of_no_length_is_degenerate() {
        let c = [
            Vec2::new(0.0, 0.0),
            Vec2::new(4.0, 0.0),
            Vec2::new(4.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        let mut sides = quadrilateral(c);
        sides[1] = Vec::new();
        assert_eq!(SidesMap::new(&plane(), sides), Err(SquareMapError::Degenerate));
    }
}
