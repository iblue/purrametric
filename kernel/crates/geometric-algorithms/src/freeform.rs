//! The base net of a Freeform on a sides map ([`freeform_base`]): the B-spline net of a chosen space over the unit
//! square that meets the conditions of the held sides of a Face, order by order, and then lies nearest to the Surface
//! of the Face point by point through the square map ([`SidesMap`]). The edits that move its control points are in the
//! module of [`EditEntry`].
//!
//! **Rule.** Among the nets of the space, the base B first meets the conditions of the held Edges in the order of
//! their importance (position, tangent, curvature, rate of curvature), and then has the least sum of the squared
//! distances between B(s, t) and the Surface at Q(s, t) over places that lie evenly in the square, Q the sides map. The
//! places are 4 (p + 1) per span and direction, the ends of the spans included ([`REBUILD_PLACES_PER_POINT`] per
//! control point of a span, the number of the rebuild of a curve), so that the sum stands for the integral of the
//! squared distance; the parameters of the places are those of Q and are not corrected.
//!
//! **Passes.** The derivative of order m across a side of a clamped net is Σ_{r ≤ m} c(m, r) · row_r, the rows r of
//! control points counted from the side and c(m, r) the derivatives of the first basis functions across at the side,
//! so a target D_m of order m is a target R_m = (D_m − Σ_{r < m} c(m, r) · row_r) / c(m, m) of row m. Pass m (0 to the
//! highest order asked) fits row m of every side that holds an order m or more by least squares to R_m over the places
//! of the side, the four sides of a pass one system (a corner a side reaches first in the pass is one unknown of both,
//! a control point an earlier pass kept is held). Along a held piece of order m or more, D_m is the target of its
//! condition ([`SurfaceDerivatives::matched_cross_derivative`], position: the Edge itself); elsewhere it is what the
//! Surface at Q has for position and first derivative, and the preceding net for higher orders.
//! Of the row, the control points the held pieces bind are
//! kept ([`freeform_bound`]); every other control point is then fitted to the places of the square with the kept ones
//! held, and that is the net of pass m, the pass before of pass m + 1. The net of the last pass is B.
//!
//! | Situation | What happens |
//! |---|---|
//! | no held piece | one least squares of every control point |
//! | a piece of order k on a side | rows 0 to k at the side over the span of the piece kept, each in its pass |
//! | an order above the degree across a side | the side takes no pass of that order; the acceptance finds the order missed |
//! | rows of two opposite sides that meet (too few rows) | the later pass holds what the earlier kept; the order is missed |
//! | a piece between two rebuilt Faces | the mean of their targets; a fold back of their normals fails |
//! | the sides map folds, or leaves the Surface, at a place | [`FreeformFitError::Map`] |
//! | the net B is not regular | [`FreeformFitError::Folds`] |

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    Basis, ControlLaying, Curve, CurveEval, Frame2, KnotVector, NurbsError, NurbsSurface, PCurve, SQUARE_SIDES,
    SidesMap, SplineData, SquareMapError, Surface, SurfaceDerivatives, SurfaceEval,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, Extremum, LINEAR_RESOLUTION, SolveError, SymmetricEnvelope, Vec2, Vec3,
    atan2, classify, compare_exact, compare_parameters, larger_exact, part_bound, part_bounds, sin_cos,
};

use crate::rebuild::REBUILD_PLACES_PER_POINT;
use crate::square_lattice::SquareLattice;

/// The share of the largest distance at the places of a fit from which a place is worth a closer look: the distance of a
/// fit of degree p swings up to p + 1 times in a span, so at 4 (p + 1) places a span a peak lies at most an eighth of a
/// half wave from a place and is at most cos²(π/8) = 0.85 of itself there in two directions. Below that share a place
/// belongs to no peak above the largest one seen.
const PEAK_SHARE: f64 = 0.75;

/// How closely a peak of the distance is found, as a share of the interval between the neighbouring places: a hundredth,
/// at which the height is off by some 1e-4 of itself.
const PEAK_WIDTH: f64 = 0.01;

/// How often the peak is sought along s and then along t: the second round corrects a ridge that lies askew.
const PEAK_ROUNDS: usize = 2;

/// The highest order of continuity a held Edge asks: G3, the rate of curvature.
pub const FREEFORM_MAX_ORDER: usize = 3;

/// The space of a net over the unit square: its degree and its number of equal spans per direction (u = s first).
///
/// Invariant: none; a space whose knots the kernel refuses (a degree outside 1 to the highest, inner knots of a degree
/// below 3) fails in [`NetSpace::knots`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NetSpace {
    /// The degree per direction.
    pub degree: [usize; 2],
    /// The number of spans per direction.
    pub spans: [usize; 2],
}

impl NetSpace {
    /// The clamped uniform knots of the two directions ([`KnotVector::clamped_uniform`]).
    ///
    /// # Errors
    /// The [`NurbsError`] of a direction whose knots the kernel refuses.
    ///
    /// # Preconditions
    /// At least one span per direction.
    pub fn knots(&self) -> Result<[Arc<KnotVector>; 2], NurbsError> {
        let u = KnotVector::clamped_uniform(self.degree[0], self.spans[0])?;
        let v = KnotVector::clamped_uniform(self.degree[1], self.spans[1])?;
        Ok([Arc::new(u), Arc::new(v)])
    }

    /// The number of control points per direction: degree + spans.
    pub fn counts(&self) -> [usize; 2] {
        [self.degree[0] + self.spans[0], self.degree[1] + self.spans[1]]
    }
}

/// What lies on the other side of a held piece: a Surface with the curve of the piece's Edge in its parameter plane
/// at the parameter of the Edge, and the sign that turns its normal S_u × S_v outward (+1 or −1).
#[derive(Clone, Copy, Debug)]
pub struct OtherSide<'a> {
    /// The Surface of the Face on the other side.
    pub surface: &'a Surface,
    /// The curve of the Edge in its parameter plane, at the parameter of the Edge.
    pub pcurve: &'a PCurve,
    /// +1 if the Face's outward normal is S_u × S_v, −1 if it is the opposite.
    pub facing: f64,
    /// Whether the Face lies to the left of `pcurve` in the parameter plane, `pcurve` run by rising parameter.
    pub left: bool,
}

/// The degree in which the tangent planes of [`SmoothPlanes`] change along their Edge: that of one span of a net with
/// the default degree, so that a net with few spans can follow them.
const PLANE_DEGREE: usize = 5;

/// Tangent planes along an Edge that change along it as smoothly as one span of a net. Two nets that are held to the
/// same planes along a common Edge are tangent to each other; both follow them with few spans, which they could not do
/// with the planes of a Surface that waves.
#[derive(Clone, Debug, PartialEq)]
pub struct SmoothPlanes {
    /// A field of the degree [`PLANE_DEGREE`] over the parameters of the Edge, without weights. Its part across the Edge
    /// is the direction of the normal.
    field: SplineData,
}

impl SmoothPlanes {
    /// The normal at the parameter `t` of the Edge that runs there in the direction `along`, of length 1; none where the
    /// field runs along the Edge.
    fn normal(&self, t: f64, along: Vec3) -> Option<Vec3> {
        let field = self.field.eval(t);
        (field - along * field.dot(along)).normalized()
    }
}

/// A held interval of a side of the net. The caller supplies one or two other sides and a valid order.
#[derive(Clone, Debug)]
pub struct FreeformPiece<'a> {
    /// The order the piece is held to, 0 (position) to [`FREEFORM_MAX_ORDER`].
    pub order: usize,
    /// The curve of the Edge, at the parameter of the piece.
    pub curve: &'a Curve,
    /// The tolerance of the Edge: the scale of the decision whether two normals of the other side fold back.
    pub tol: f64,
    /// The other side: one Surface (a Face that stays, or the Face itself for an open Edge), or two (the mean of two
    /// rebuilt Faces).
    pub others: Vec<OtherSide<'a>>,
    /// The tangent planes the piece follows in place of those of the other sides; none where it follows these. They are
    /// of the order 1: with them, `order` is at most 1.
    pub planes: Option<Arc<SmoothPlanes>>,
}

/// Why a held piece has no tangent plane to follow at a place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum NoNormal {
    /// A Surface of the other side has no normal there.
    Undefined,
    /// The normals of the two rebuilt Faces cancel: the Faces fold back onto each other.
    FoldsBack,
}

impl FreeformPiece<'_> {
    /// The outward normal the piece asks of the net at the parameter `tau` of its Edge, of length 1: that of its own
    /// planes, or without them that of the other side, of two rebuilt Faces the normalized sum of both. With it the
    /// derivatives of the other sides there up to the order `m`, as many as there are other sides.
    fn target_normal(&self, tau: f64, m: usize, lever: f64) -> Result<(Vec3, [SurfaceDerivatives; 2]), NoNormal> {
        let mut sides = [SurfaceDerivatives::new(m); 2];
        let mut sum = Vec3::ZERO;
        for (at, other) in sides.iter_mut().zip(&self.others) {
            let uv = other.surface.beside_curve(other.pcurve, tau, other.left, self.tol, m);
            *at = other.surface.derivatives(uv.x, uv.y, m);
            sum = sum + at.normal().ok_or(NoNormal::Undefined)? * other.facing;
        }
        let normal = match self.others.len() {
            1 => sum,
            _ => match classify(sum.length() * lever, self.tol) {
                Comparison::Greater => sum * (1.0 / sum.length()),
                Comparison::Within => return Err(NoNormal::FoldsBack),
                Comparison::Less => panic!("a length is not negative, got {}", sum.length()),
            },
        };
        let Some(planes) = &self.planes else {
            return Ok((normal, sides));
        };
        assert!(
            self.order <= 1,
            "planes along an Edge are followed in the order 1, asked {}",
            self.order
        );
        let along = self.curve.derivative(tau).normalized().ok_or(NoNormal::Undefined)?;
        let own = planes.normal(tau, along).ok_or(NoNormal::Undefined)?;
        Ok((own, sides))
    }
}

/// What the base fit of a Face takes.
///
/// Invariant: `pieces[k]` has one entry per piece of side k of `map`.
#[derive(Clone, Debug)]
pub struct FreeformInput<'a> {
    /// The Surface of the Face before the rebuild.
    pub surface: &'a Surface,
    /// The sides map of the Face, its sides in the sense of its Loop from the first direction.
    pub map: &'a SidesMap,
    /// The points of the Surface seen through the map, where they were read before for the fits of other spaces; without
    /// them the fit reads its own.
    pub lattice: Option<&'a SquareLattice>,
    /// The space of the net.
    pub space: NetSpace,
    /// Per side, one condition per piece. A free interval needs no Edge or neighbour.
    pub pieces: [Vec<Option<FreeformPiece<'a>>>; SQUARE_SIDES],
    /// The lever of the decisions on directions: the diagonal of the box of the Faces involved.
    pub lever: f64,
}

impl FreeformInput<'_> {
    /// The points of the Surface seen through the map at a grid of places, those of one s together.
    ///
    /// # Errors
    /// Those of [`SidesMap::grid`]; none where the points are those of a lattice.
    fn grid(&self, ss: &[f64], ts: &[f64]) -> Result<Vec<Vec3>, SquareMapError> {
        match self.lattice {
            Some(lattice) => Ok(lattice.grid(ss, ts)),
            None => {
                let places = self.map.grid(self.surface, ss, ts)?;
                Ok(places.into_iter().map(|uv| self.surface.eval(uv.x, uv.y)).collect())
            }
        }
    }

    /// The point of the Surface seen through the map at a place of the square.
    fn point(&self, s: f64, t: f64) -> Vec3 {
        match self.lattice {
            Some(lattice) => lattice.point(s, t),
            None => {
                let uv = self.map.point(s, t);
                self.surface.eval(uv.x, uv.y)
            }
        }
    }

    /// How the tangent plane that a held piece asks for lies, at the corners of the square, against the one the net has
    /// there: the plane of the two held sides that meet in the corner, which the net follows in position.
    ///
    /// # Parameters
    /// - `side`, `piece`: the piece asked about.
    ///
    /// # Returns
    /// For the start and the end of the piece in the sense of its side: at a corner the turn about the Edge that takes
    /// the plane asked for into that of the sides. None for a free piece, one held in position only, an end that is no
    /// corner with a held side, and where the two sides run along each other or a tangent or a normal is undefined.
    ///
    /// # Preconditions
    /// `side` < 4; `piece` is a piece of that side.
    ///
    /// # Cost
    /// Per corner a point of three curves and the first derivatives of the Surfaces of the other sides.
    pub fn corner_turns(&self, side: usize, piece: usize) -> [Option<CornerTurn>; 2] {
        let at_corner = |own_share: f64, next: usize, next_share: f64| {
            let asked = self.pieces[side][piece].as_ref().filter(|asked| asked.order >= 1)?;
            let (own_piece, parameter) = self.map.on_side(side, own_share);
            if own_piece != piece {
                return None;
            }
            let (next_piece, next_parameter) = self.map.on_side(next, next_share);
            let met = self.pieces[next][next_piece].as_ref()?;
            let own = asked.curve.derivative(parameter).normalized()?;
            let sides = own.cross(met.curve.derivative(next_parameter).normalized()?);
            match classify(sides.length(), ANGULAR_RESOLUTION) {
                Comparison::Greater => (),
                Comparison::Within | Comparison::Less => return None,
            }
            let (normal, _) = asked.target_normal(parameter, 1, self.lever).ok()?;
            // The planes have no sides: the turn is the smaller one, at most a right angle.
            let (sine, cosine) = (own.dot(normal.cross(sides)), normal.dot(sides));
            let angle = match classify(cosine, ANGULAR_RESOLUTION) {
                Comparison::Less => atan2(-sine, -cosine),
                Comparison::Within | Comparison::Greater => atan2(sine, cosine),
            };
            Some(CornerTurn { parameter, angle })
        };
        [
            at_corner(0.0, (side + SQUARE_SIDES - 1) % SQUARE_SIDES, 1.0),
            at_corner(1.0, (side + 1) % SQUARE_SIDES, 0.0),
        ]
    }

    /// Smooth tangent planes along a held piece that agree at its ends with the held sides that meet there: those the
    /// piece asks for, turned about the Edge by the angles `ends` at its ends ([`FreeformInput::corner_turns`]) and
    /// between them by an angle that changes evenly, brought to the degree [`PLANE_DEGREE`] by least squares with fixed
    /// ends. None where a normal is undefined or the least squares fail.
    ///
    /// # Preconditions
    /// `side` < 4; `piece` is a held piece of that side; the parameters of `ends` ascend.
    ///
    /// # Cost
    /// The derivatives of the Surfaces of the other sides at some twenty places.
    pub fn smooth_planes(&self, side: usize, piece: usize, ends: [CornerTurn; 2]) -> Option<SmoothPlanes> {
        let asked = self.pieces[side][piece].as_ref()?;
        let [start, end] = ends;
        let turned = |part: f64| {
            let t = start.parameter + (end.parameter - start.parameter) * part;
            let along = asked.curve.derivative(t).normalized()?;
            let (normal, _) = asked.target_normal(t, 1, self.lever).ok()?;
            let (sine, cosine) = sin_cos(start.angle + (end.angle - start.angle) * part);
            Some((t, normal * cosine + along.cross(normal) * sine))
        };
        let samples = freeform_places(PLANE_DEGREE, 1).into_iter().map(turned);
        let (places, normals): (Vec<f64>, Vec<Vec3>) = samples.collect::<Option<Vec<_>>>()?.into_iter().unzip();
        let mut layings = [ControlLaying::Free; PLANE_DEGREE + 1];
        layings[0] = ControlLaying::Held(*normals.first()?);
        layings[PLANE_DEGREE] = ControlLaying::Held(*normals.last()?);
        let knots = [start.parameter, end.parameter].map(|t| [t; PLANE_DEGREE + 1]).concat();
        let fitted = SplineData::least_squares(PLANE_DEGREE, knots, false, &layings, &places, &normals);
        let (field, _) = fitted.ok()?;
        Some(SmoothPlanes { field })
    }

    /// The larger angle at the corners of a held piece between the tangent plane it asks for and that of the held sides
    /// ([`FreeformInput::corner_turns`]), in radians, from 0 to π/2; none where neither end has one. Where it is not
    /// zero, the net misses the tangency at that corner with any number of spans.
    ///
    /// # Preconditions
    /// Those of [`FreeformInput::corner_turns`].
    pub fn corner_mismatch(&self, side: usize, piece: usize) -> Option<f64> {
        let turns = self.corner_turns(side, piece).into_iter().flatten();
        turns
            .map(|turn| turn.angle.abs())
            .reduce(|a, b| larger_exact(a, b, "two angles of one piece, the larger decides"))
    }
}

/// The turn at a corner of the square that takes the tangent plane a held piece asks for into that of the held sides
/// ([`FreeformInput::corner_turns`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerTurn {
    /// The parameter of the piece's Edge at the corner.
    pub parameter: f64,
    /// The angle about the direction of the Edge's curve, by the right hand, in radians, from −π/2 to π/2.
    pub angle: f64,
}

/// Why a base net cannot be made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FreeformFitError {
    /// The knots of the space are refused.
    Space(NurbsError),
    /// The sides map folds or leaves the Surface at a place of the fit.
    Map(SquareMapError),
    /// The two Faces of a piece between two rebuilt Faces fold back onto each other: no common tangent plane.
    NoCommonTangentPlane {
        /// The side.
        side: usize,
        /// The piece of the side.
        piece: usize,
    },
    /// A Surface of the other side of a piece has no normal or no rate along the derivative across, or the Edge no
    /// tangent, at a place: its target is undefined.
    NoTarget {
        /// The side.
        side: usize,
        /// The piece of the side.
        piece: usize,
    },
    /// A least squares of the fit has no unique solution.
    Singular,
    /// The net is not regular.
    Folds,
}

/// The base net of a Face, and the control points its held pieces bind.
///
/// Invariant: `bound` has one entry per control point of `surface`, row by row; the net meets the conditions of the
/// held pieces as far as the space allows. Established by [`freeform_base`].
#[derive(Clone, Debug)]
pub struct FreeformBase {
    /// The net B, regular, not rational, clamped over [0, 1]².
    pub surface: NurbsSurface,
    /// Per control point whether a held piece binds it ([`freeform_bound`]).
    pub bound: Vec<bool>,
    /// The largest distance of a point of the net from the point of the Surface it stands for, in mm
    /// ([`Places::deviation`]). The largest distance of either from the other is at most this.
    pub deviation: f64,
}

/// The places of a fit over [0, 1] for `spans` equal spans of `degree`: per span 4 (`degree` + 1) of them evenly,
/// its ends included and shared with the next span ([`REBUILD_PLACES_PER_POINT`]).
///
/// # Preconditions
/// `spans` ≥ 1.
///
/// # Cost
/// One allocation of spans · (4 (degree + 1) − 1) + 1 places.
pub fn freeform_places(degree: usize, spans: usize) -> Vec<f64> {
    let per_span = REBUILD_PLACES_PER_POINT * (degree + 1);
    let mut places = Vec::with_capacity(spans * (per_span - 1) + 1);
    places.push(0.0);
    for k in 0..spans {
        let (a, b) = (part_bound(0.0, 1.0, spans, k), part_bound(0.0, 1.0, spans, k + 1));
        places.extend(part_bounds(a, b, per_span - 1).skip(1));
    }
    places
}

/// The control point of row `row` from side `side` at the place `along` along it, as an index row by row of a net of
/// `counts` control points: side 0 at t = 0 (rows of constant v counted up), side 1 at s = 1, side 2 at t = 1, side 3
/// at s = 0; `along` counts with s on sides 0 and 2 and with t on sides 1 and 3.
fn row_point(side: usize, row: usize, along: usize, counts: [usize; 2]) -> usize {
    let [nu, nv] = counts;
    let (i, j) = match side {
        0 => (along, row),
        1 => (nu - 1 - row, along),
        2 => (along, nv - 1 - row),
        3 => (row, along),
        _ => panic!("a square has four sides, got side {side}"),
    };
    i * nv + j
}

/// The direction of a side as a pair (along, across): 0 for u (s), 1 for v (t).
fn directions(side: usize) -> (usize, usize) {
    match side {
        0 | 2 => (0, 1),
        1 | 3 => (1, 0),
        _ => panic!("a square has four sides, got side {side}"),
    }
}

/// Where a side lies across: at the start of the across direction (sides 0 and 3, into the square along it) or at its
/// end (sides 1 and 2, into the square against it).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum End {
    Start,
    Stop,
}

impl End {
    /// The end of side `side`.
    fn of(side: usize) -> End {
        match side {
            0 | 3 => End::Start,
            1 | 2 => End::Stop,
            _ => panic!("a square has four sides, got side {side}"),
        }
    }

    /// The parameter of the end, 0 or 1.
    fn parameter(self) -> f64 {
        match self {
            End::Start => 0.0,
            End::Stop => 1.0,
        }
    }

    /// The sign of the direction into the square against the across direction.
    fn sign(self) -> f64 {
        match self {
            End::Start => 1.0,
            End::Stop => -1.0,
        }
    }

    /// The basis function across of the row `row` counted from the side, of `count` functions.
    fn function(self, row: usize, count: usize) -> usize {
        match self {
            End::Start => row,
            End::Stop => count - 1 - row,
        }
    }
}

/// The share along side `side` (in the sense it runs) of the place `x` of its direction in the square.
fn share_of(side: usize, x: f64) -> f64 {
    match side {
        0 | 1 => x,
        _ => 1.0 - x,
    }
}

/// The value of basis function `index` of `basis` in its derivative `order`, zero where it vanishes there.
fn basis_value(basis: &Basis, order: usize, index: usize, degree: usize) -> f64 {
    let first = basis.first();
    let offset = index as isize - first;
    match offset >= 0 && offset <= degree as isize {
        true => basis.at(order, offset as usize),
        false => 0.0,
    }
}

/// The control points a held piece binds (section 5 of the rule of the Freeform), and per control point the lowest
/// order across at which it is bound: the order of the pass that keeps it. A control point is bound by a piece of
/// order k on a side if its basis function across the side does not vanish at the side up to the order k
/// ([`KnotVector::nonvanishing_order`]) and its function along the side has a support that meets the range of the
/// piece on the side (the open support against the closed range, by [`compare_parameters`], `Within` meeting).
///
/// # Parameters
/// - `map`: the sides map, for the ranges of the pieces.
/// - `orders`: per side, per piece of it, the order it is held to or none.
/// - `knots`: the knots of the net in u and v.
///
/// # Returns
/// Per control point, row by row, the lowest order across at which a held piece binds it; none for a free one.
///
/// # Preconditions
/// `orders[k]` has one entry per piece of side k of `map`; the knots are clamped over [0, 1].
///
/// # Cost
/// O(control points of a row · rows bound) per held piece.
pub fn freeform_bound(
    map: &SidesMap,
    orders: &[Vec<Option<usize>>; SQUARE_SIDES],
    knots: &[Arc<KnotVector>; 2],
) -> Vec<Option<usize>> {
    let counts = [knots[0].count(), knots[1].count()];
    let mut bound = vec![None::<usize>; counts[0] * counts[1]];
    for (side, pieces) in orders.iter().enumerate() {
        assert_eq!(
            pieces.len(),
            map.pieces(side).len(),
            "a condition per piece of side {side}"
        );
        let (along, across) = directions(side);
        let end = End::of(side);
        let shares = map.shares(side);
        for (piece, order) in pieces.iter().enumerate() {
            let Some(order) = *order else { continue };
            let (a, b) = (share_of(side, shares[piece]), share_of(side, shares[piece + 1]));
            let (x0, x1) = match side {
                0 | 1 => (a, b),
                _ => (b, a),
            };
            for row in 0..counts[across] {
                let function = end.function(row, counts[across]);
                let Some(lowest) = knots[across].nonvanishing_order(function, end.parameter()) else {
                    continue;
                };
                if lowest > order {
                    continue;
                }
                for q in 0..counts[along] {
                    let (start, stop) = knots[along].support(q);
                    let meets = compare_parameters(start, x1) != Comparison::Greater
                        && compare_parameters(x0, stop) != Comparison::Greater;
                    if meets {
                        let at = &mut bound[row_point(side, row, q, counts)];
                        *at = Some(at.map_or(lowest, |known| known.min(lowest)));
                    }
                }
            }
        }
    }
    bound
}

/// The fit of a net over the square to values at the places of a grid: the Gram matrices of the two directions at
/// their places and the projection Nᵀ F M of the values, which every least squares of the fit reads. The values are
/// the Surface at Q(s, t) for the base net, a field of displacements for an edit expressed in another space.
pub(crate) struct Places {
    /// The knots and the control points per direction.
    knots: [Arc<KnotVector>; 2],
    counts: [usize; 2],
    /// The places per direction.
    places: [Vec<f64>; 2],
    /// The basis at every place per direction, up to the order 0.
    bases: [Vec<Basis>; 2],
    /// The Surface at Q(s_a, t_b), at a · (places in t) + b.
    grid: Vec<Vec3>,
    /// The Gram matrix Σ_a N_i(x_a) N_k(x_a) per direction, dense.
    gram: [Vec<f64>; 2],
    /// Σ_a Σ_b N_i(s_a) M_j(t_b) F(a, b) per control point, row by row.
    projection: Vec<Vec3>,
}

impl Places {
    /// The places of the fit of the space of `knots` per direction ([`freeform_places`]).
    pub(crate) fn of(knots: &[Arc<KnotVector>; 2]) -> [Vec<f64>; 2] {
        [0, 1].map(|d| freeform_places(knots[d].degree(), knots[d].intervals().count()))
    }

    /// The fit of the space of `knots` to the values `value(s, t)` at the places `places`.
    pub(crate) fn with_values(
        knots: [Arc<KnotVector>; 2],
        places: [Vec<f64>; 2],
        value: impl Fn(f64, f64) -> Vec3,
    ) -> Places {
        let grid = places[0]
            .iter()
            .flat_map(|&s| places[1].iter().map(move |&t| (s, t)))
            .map(|(s, t)| value(s, t))
            .collect();
        Places::with_grid(knots, places, grid)
    }

    /// The fit of the space of `knots` to the values `grid` at the places `places`, those of one s together.
    fn with_grid(knots: [Arc<KnotVector>; 2], places: [Vec<f64>; 2], grid: Vec<Vec3>) -> Places {
        let counts = [knots[0].count(), knots[1].count()];
        let bases = [0, 1].map(|d| places[d].iter().map(|&x| knots[d].basis(x, 0)).collect::<Vec<_>>());
        let gram = [0, 1].map(|d| {
            let (n, p) = (counts[d], knots[d].degree());
            let mut g = vec![0.0; n * n];
            for basis in &bases[d] {
                let first = basis.first() as usize;
                for r in 0..=p {
                    for c in 0..=p {
                        g[(first + r) * n + first + c] += basis.at(0, r) * basis.at(0, c);
                    }
                }
            }
            g
        });
        // Nᵀ F, then (Nᵀ F) M: each place touches p + 1 functions per direction.
        let (mv, [nu, nv]) = (places[1].len(), counts);
        let (pu, pv) = (knots[0].degree(), knots[1].degree());
        let mut half = vec![Vec3::ZERO; nu * mv];
        for (a, basis) in bases[0].iter().enumerate() {
            let first = basis.first() as usize;
            for r in 0..=pu {
                let w = basis.at(0, r);
                for b in 0..mv {
                    half[(first + r) * mv + b] = half[(first + r) * mv + b] + grid[a * mv + b] * w;
                }
            }
        }
        let mut projection = vec![Vec3::ZERO; nu * nv];
        for (b, basis) in bases[1].iter().enumerate() {
            let first = basis.first() as usize;
            for c in 0..=pv {
                let w = basis.at(0, c);
                for i in 0..nu {
                    projection[i * nv + first + c] = projection[i * nv + first + c] + half[i * mv + b] * w;
                }
            }
        }
        Places {
            knots,
            counts,
            places,
            bases,
            grid,
            gram,
            projection,
        }
    }

    /// The largest distance of a point of `net` from the point of the Surface `value` at the same place of the square,
    /// in mm: at the places of the fit, and around every place that is higher than its neighbours and at least
    /// [`PEAK_SHARE`] of the highest at the highest point between them.
    ///
    /// # Cost
    /// O(p + 1) per place, and per place refined about 30 evaluations of both.
    fn deviation(&self, net: &NurbsSurface, value: impl Fn(f64, f64) -> Vec3) -> f64 {
        let ([mu, mv], [_, nv]) = ([self.places[0].len(), self.places[1].len()], self.counts);
        let (pu, pv) = (self.knots[0].degree(), self.knots[1].degree());
        let points = net.points();
        let mut gaps = Vec::with_capacity(mu * mv);
        for (a, basis) in self.bases[0].iter().enumerate() {
            let first = basis.first() as usize;
            let row: Vec<Vec3> = (0..nv)
                .map(|j| (0..=pu).fold(Vec3::ZERO, |sum, r| sum + points[(first + r) * nv + j] * basis.at(0, r)))
                .collect();
            for (b, across) in self.bases[1].iter().enumerate() {
                let start = across.first() as usize;
                let at = (0..=pv).fold(Vec3::ZERO, |sum, c| sum + row[start + c] * across.at(0, c));
                gaps.push(at.dist(self.grid[a * mv + b]));
            }
        }
        let largest = |a: f64, b: f64| {
            larger_exact(
                a,
                b,
                "distances of the same net from the same Surface, the largest of which counts",
            )
        };
        let highest = gaps.iter().copied().fold(0.0, largest);
        // Below the linear resolution the places differ by rounding, and no question asks for more.
        if classify(highest, LINEAR_RESOLUTION) != Comparison::Greater {
            return highest;
        }
        let above = |a: f64, b: f64| compare_exact(a, b, "neighbouring distances; a tie goes to the first place");
        let is_peak = |a: usize, b: usize| {
            let own = gaps[a * mv + b];
            let mut around = (a.saturating_sub(1)..=(a + 1).min(mu - 1))
                .flat_map(|i| (b.saturating_sub(1)..=(b + 1).min(mv - 1)).map(move |j| i * mv + j));
            above(own, highest * PEAK_SHARE) != Ordering::Less
                && around.all(|k| match k.cmp(&(a * mv + b)) {
                    Ordering::Less => above(own, gaps[k]) == Ordering::Greater,
                    Ordering::Equal | Ordering::Greater => above(own, gaps[k]) != Ordering::Less,
                })
        };
        let gap = |s: f64, t: f64| net.eval(s, t).dist(value(s, t));
        let highest_along = |d: usize, k: usize, f: &dyn Fn(f64) -> f64| {
            let places = &self.places[d];
            let (from, to) = (places[k.saturating_sub(1)], places[(k + 1).min(places.len() - 1)]);
            Extremum::maximize(f, from, to, (to - from) * PEAK_WIDTH)
        };
        let mut most = highest;
        for a in 0..mu {
            for b in (0..mv).filter(|&b| is_peak(a, b)) {
                let mut t = self.places[1][b];
                for _ in 0..PEAK_ROUNDS {
                    let (s, _) = highest_along(0, a, &|s| gap(s, t));
                    let (next, height) = highest_along(1, b, &|t| gap(s, t));
                    t = next;
                    most = largest(most, height);
                }
            }
        }
        most
    }

    /// The Surface at the place `a` of side `side` (counted along its direction in the square).
    fn on_side(&self, side: usize, a: usize) -> Vec3 {
        let (mu, mv) = (self.places[0].len(), self.places[1].len());
        match side {
            0 => self.grid[a * mv],
            1 => self.grid[(mu - 1) * mv + a],
            2 => self.grid[a * mv + mv - 1],
            3 => self.grid[a],
            _ => panic!("a square has four sides, got side {side}"),
        }
    }

    /// The least squares of the control points that are not `kept` against the places, the kept ones held: the normal
    /// equations of the tensor product restricted to the free control points, G_u(i, k) · G_v(j, l), with the
    /// projection less the share of the kept ones on the right, in the envelope of the order row by row.
    pub(crate) fn fit_free(&self, net: &mut [Vec3], kept: &[bool]) -> Result<(), FreeformFitError> {
        let [nu, nv] = self.counts;
        let (pu, pv) = (self.knots[0].degree(), self.knots[1].degree());
        let free: Vec<usize> = (0..nu * nv).filter(|&k| !kept[k]).collect();
        if free.is_empty() {
            return Ok(());
        }
        let mut number = vec![usize::MAX; nu * nv];
        for (r, &k) in free.iter().enumerate() {
            number[k] = r;
        }
        let first: Vec<usize> = free
            .iter()
            .enumerate()
            .map(|(r, &k)| {
                let (i, j) = (k / nv, k % nv);
                let lowest = i.saturating_sub(pu) * nv + j.saturating_sub(pv);
                free.partition_point(|&other| other < lowest).min(r)
            })
            .collect();
        let mut matrix = SymmetricEnvelope::zeros(first);
        let mut rhs = vec![Vec3::ZERO; free.len()];
        let (gu, gv) = (&self.gram[0], &self.gram[1]);
        for (r, &k) in free.iter().enumerate() {
            let (i, j) = (k / nv, k % nv);
            let mut right = self.projection[k];
            for ki in i.saturating_sub(pu)..(i + pu + 1).min(nu) {
                for lj in j.saturating_sub(pv)..(j + pv + 1).min(nv) {
                    let g = gu[i * nu + ki] * gv[j * nv + lj];
                    let other = ki * nv + lj;
                    if kept[other] {
                        right = right - net[other] * g;
                    } else if number[other] <= r {
                        matrix.add(r, number[other], g);
                    }
                }
            }
            rhs[r] = right;
        }
        let factor = matrix.cholesky().map_err(|_: SolveError| FreeformFitError::Singular)?;
        for (&k, point) in free.iter().zip(factor.solve_points(&rhs)) {
            net[k] = point;
        }
        Ok(())
    }
}

/// The base net B of a Face on a sides map (see the module): the conditions of its held pieces met pass by pass, the
/// rest the least squares to the Surface at the places of the square.
///
/// # Parameters
/// - `input`: the Surface, the sides map, the space and the conditions of the pieces.
///
/// # Returns
/// The net B with the control points its held pieces bind.
///
/// # Errors
/// [`FreeformFitError::Space`] for knots the kernel refuses; [`FreeformFitError::Map`] where the map folds or leaves
/// the Surface at a place; [`FreeformFitError::NoCommonTangentPlane`] and [`FreeformFitError::NoTarget`] where a
/// target of a held piece is undefined; [`FreeformFitError::Singular`] for a least squares without a unique solution;
/// [`FreeformFitError::Folds`] where B is not regular.
///
/// # Preconditions
/// `input.pieces[k]` has one entry per piece of side k of the map; a held piece has one or two Surfaces of the other
/// side, a free one none; the orders are at most [`FREEFORM_MAX_ORDER`].
///
/// # Cost
/// m_u · m_v evaluations of the Surface (m = spans · (4 (p + 1) − 1) + 1 per direction), none of them where the input has
/// a lattice; per pass a least squares of
/// the rows of the held sides (dense, at most the control points round the net) and one of the free control points,
/// O(N · b²) for N control points and the half bandwidth b = p_u · n_v + p_v; the proof of regularity of B.
pub fn freeform_base(input: &FreeformInput<'_>) -> Result<FreeformBase, FreeformFitError> {
    let knots = input.space.knots().map_err(FreeformFitError::Space)?;
    let orders: [Vec<Option<usize>>; SQUARE_SIDES] = [0, 1, 2, 3].map(|side| {
        input.pieces[side]
            .iter()
            .map(|piece| piece.as_ref().map(|held| held.order))
            .collect()
    });
    for (side, pieces) in input.pieces.iter().enumerate() {
        assert_eq!(
            pieces.len(),
            input.map.pieces(side).len(),
            "a condition per piece of side {side}"
        );
        for piece in pieces.iter().flatten() {
            assert!(
                piece.order <= FREEFORM_MAX_ORDER && (1..=2).contains(&piece.others.len()),
                "a held piece of an order up to {FREEFORM_MAX_ORDER} has one or two other sides"
            );
        }
    }
    let bound = freeform_bound(input.map, &orders, &knots);
    let at = Places::of(&knots);
    let grid = input.grid(&at[0], &at[1]).map_err(FreeformFitError::Map)?;
    let places = Places::with_grid(knots, at, grid);
    let [nu, nv] = places.counts;
    let mut net = vec![Vec3::ZERO; nu * nv];
    let mut kept = vec![false; nu * nv];
    let highest = orders.iter().flatten().flatten().max().copied();
    for m in 0..=highest.unwrap_or(0) {
        if highest.is_some() {
            fit_rows(input, &places, m, &bound, &mut net, &mut kept)?;
        }
        places.fit_free(&mut net, &kept)?;
    }
    let bound = bound.iter().map(Option::is_some).collect();
    FreeformBase::from_net(&places, net, bound, |s, t| input.point(s, t))
}

impl FreeformBase {
    /// Fit a free net to the rectangle `bounds` in the parameter frame `frame` of `surface`.
    /// The two unit intervals of the net run along the two sides from the low corner.
    ///
    /// # Preconditions
    /// The rectangle is finite with positive width and height.
    ///
    /// # Errors
    /// [`FreeformFitError::Space`] for an invalid net, [`FreeformFitError::Map`] outside the Surface domain,
    /// [`FreeformFitError::Singular`] for a failed solve and [`FreeformFitError::Folds`] for a singular result.
    ///
    /// # Cost
    /// A Surface evaluation per fit place and the unbound solve of [`freeform_base`].
    pub fn in_box(surface: &Surface, frame: Frame2, bounds: Box2, space: NetSpace) -> Result<Self, FreeformFitError> {
        let value = Self::rectangle(surface, frame, bounds).map_err(FreeformFitError::Map)?;
        let grid = |ss: &[f64], ts: &[f64]| {
            let places = ss.iter().flat_map(|&s| ts.iter().map(move |&t| (s, t)));
            places.map(|(s, t)| value(s, t)).collect()
        };
        Self::free(space, grid, &value)
    }

    /// Fit a free net to a Surface over the unit square, given by its points.
    ///
    /// # Parameters
    /// - `space`: the degree and the spans of the net.
    /// - `grid`: the points of the Surface at a grid of places, those along s and those along t, those of one s together.
    /// - `point`: the point of the Surface at one place, the same as `grid` gives there.
    ///
    /// # Errors
    /// [`FreeformFitError::Space`] for an invalid net, [`FreeformFitError::Singular`] for a failed solve and
    /// [`FreeformFitError::Folds`] for a singular result.
    ///
    /// # Cost
    /// The points at the places of the fit once and the unbound solve of [`freeform_base`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{FreeformBase, NetSpace};
    /// use pm_numerics::Vec3;
    ///
    /// let bowl = |s: f64, t: f64| Vec3::new(10.0 * s, 10.0 * t, s * s + t * t);
    /// let grid = |ss: &[f64], ts: &[f64]| ss.iter().flat_map(|&s| ts.iter().map(move |&t| bowl(s, t))).collect();
    /// let space = NetSpace { degree: [3, 3], spans: [1, 1] };
    /// let base = FreeformBase::free(space, grid, bowl).expect("a regular net");
    /// assert!(base.deviation < 1e-9);
    /// ```
    pub fn free(
        space: NetSpace,
        grid: impl Fn(&[f64], &[f64]) -> Vec<Vec3>,
        point: impl Fn(f64, f64) -> Vec3,
    ) -> Result<Self, FreeformFitError> {
        let knots = space.knots().map_err(FreeformFitError::Space)?;
        let at = Places::of(&knots);
        let grid = grid(&at[0], &at[1]);
        let places = Places::with_grid(knots, at, grid);
        let [nu, nv] = places.counts;
        let mut net = vec![Vec3::ZERO; nu * nv];
        let bound = vec![false; net.len()];
        places.fit_free(&mut net, &bound)?;
        Self::from_net(&places, net, bound, point)
    }

    /// The point of `surface` at a place (s, t) of the unit square laid on the rectangle `bounds` in its parameter frame
    /// `frame`, s along the first axis from the low corner.
    ///
    /// # Errors
    /// [`SquareMapError::OutsideSurface`] where the rectangle leaves the domain of the Surface.
    ///
    /// # Preconditions
    /// The rectangle is finite with positive width and height.
    ///
    /// # Cost
    /// The domain of the Surface once, then an evaluation per place.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::FreeformBase;
    /// use pm_geometry::{Frame, Frame2, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::WORLD));
    /// let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
    /// let bounds = Box2::new(Vec2::new(1.0, 2.0), Vec2::new(5.0, 4.0));
    /// let place = FreeformBase::rectangle(&plane, frame, bounds).expect("a plane goes on everywhere");
    /// assert!(place(0.5, 1.0).dist(Vec3::new(3.0, 4.0, 0.0)) < 1e-12);
    /// ```
    pub fn rectangle(
        surface: &Surface,
        frame: Frame2,
        bounds: Box2,
    ) -> Result<impl Fn(f64, f64) -> Vec3 + '_, SquareMapError> {
        let span = bounds.max - bounds.min;
        assert!(
            bounds.is_finite()
                && compare_parameters(span.x, 0.0) == Comparison::Greater
                && compare_parameters(span.y, 0.0) == Comparison::Greater,
            "a Freeform rectangle has finite positive extents"
        );
        let domain = Box2::from_points(bounds.corners().map(|p| frame.global(p)));
        if !surface.domain(domain).covers(domain) {
            return Err(SquareMapError::OutsideSurface);
        }
        Ok(move |s: f64, t: f64| {
            let uv = frame.global(bounds.min + Vec2::new(span.x * s, span.y * t));
            surface.eval(uv.x, uv.y)
        })
    }

    /// Check the regularity of the net solved at `places`, with one binding flag per control point, and measure its
    /// deviation from the Surface `value`.
    fn from_net(
        places: &Places,
        net: Vec<Vec3>,
        bound: Vec<bool>,
        value: impl Fn(f64, f64) -> Vec3,
    ) -> Result<Self, FreeformFitError> {
        let [u, v] = places.knots.clone();
        let surface = NurbsSurface::new(u, v, net, Vec::new()).map_err(|error| match error {
            NurbsError::Singular(_) => FreeformFitError::Folds,
            other => panic!("a net of a valid space with a point per basis function, refused: {other:?}"),
        })?;
        let deviation = places.deviation(&surface, value);
        Ok(FreeformBase {
            surface,
            bound,
            deviation,
        })
    }
}

/// Pass `m`: row m of every side that holds an order m or more, fitted to its targets in one least squares; the
/// control points bound at the order m are kept.
fn fit_rows(
    input: &FreeformInput<'_>,
    places: &Places,
    m: usize,
    bound: &[Option<usize>],
    net: &mut [Vec3],
    kept: &mut [bool],
) -> Result<(), FreeformFitError> {
    let counts = places.counts;
    let active: Vec<usize> = (0..SQUARE_SIDES)
        .filter(|&side| {
            let (_, across) = directions(side);
            places.knots[across].degree() >= m && input.pieces[side].iter().flatten().any(|piece| piece.order >= m)
        })
        .collect();
    // The unknowns: the control points of the rows m of the active sides that no earlier pass kept.
    let mut number = vec![usize::MAX; net.len()];
    let mut unknowns = Vec::new();
    for &side in &active {
        let (along, _) = directions(side);
        for q in 0..counts[along] {
            let k = row_point(side, m, q, counts);
            if !kept[k] && number[k] == usize::MAX {
                number[k] = unknowns.len();
                unknowns.push(k);
            }
        }
    }
    let n = unknowns.len();
    let mut matrix = SymmetricEnvelope::zeros(vec![0; n]);
    let mut rhs = vec![Vec3::ZERO; n];
    for &side in &active {
        let (along, across) = directions(side);
        let end = End::of(side);
        let p_along = places.knots[along].degree();
        // c(k, r): the derivative of order k into the square of the function of row r at the side.
        let ends = places.knots[across].basis(end.parameter(), m);
        let c = |k: usize, r: usize| {
            let function = end.function(r, counts[across]);
            let turned = if k % 2 == 1 { end.sign() } else { 1.0 };
            basis_value(&ends, k, function, places.knots[across].degree()) * turned
        };
        for (a, basis) in places.bases[along].iter().enumerate() {
            let x = places.places[along][a];
            let first = basis.first() as usize;
            let row = |r: usize| {
                (0..=p_along).fold(Vec3::ZERO, |sum, o| {
                    sum + net[row_point(side, r, first + o, counts)] * basis.at(0, o)
                })
            };
            let rows: Vec<Vec3> = (0..=m).map(row).collect();
            let own = |k: usize| {
                // The transverse direction follows the mapped Surface on both sides of the end of a
                // held interval. The position fit alone need not reproduce that direction.
                if k == 1 && m == 1 {
                    let [s, t] = if along == 0 {
                        [x, end.parameter()]
                    } else {
                        [end.parameter(), x]
                    };
                    let uv = input.map.point(s, t);
                    let d = input.map.derivatives(s, t)[across] * end.sign();
                    input.surface.derivatives(uv.x, uv.y, 1).image(d)
                } else {
                    (0..=k).fold(Vec3::ZERO, |sum, r| sum + rows[r] * c(k, r))
                }
            };
            let (piece, tau) = input.map.on_side(side, share_of(side, x));
            let target = match &input.pieces[side][piece] {
                Some(condition) if condition.order >= m => match m {
                    0 => condition.curve.eval(tau),
                    _ => matched(input, side, piece, tau, m, &(1..=m).map(own).collect::<Vec<_>>())?,
                },
                _ => match m {
                    0 => places.on_side(side, a),
                    _ => own(m),
                },
            };
            let lower = (0..m).fold(Vec3::ZERO, |sum, r| sum + rows[r] * c(m, r));
            let goal = (target - lower) * (1.0 / c(m, m));
            // The residual Σ_o N_o(x) P(side, m, first + o) − goal, the held control points moved to the goal.
            let mut right = goal;
            for o in 0..=p_along {
                let k = row_point(side, m, first + o, counts);
                if kept[k] {
                    right = right - net[k] * basis.at(0, o);
                }
            }
            for o in 0..=p_along {
                let k = row_point(side, m, first + o, counts);
                if kept[k] {
                    continue;
                }
                let r = number[k];
                rhs[r] = rhs[r] + right * basis.at(0, o);
                for o2 in 0..=p_along {
                    let k2 = row_point(side, m, first + o2, counts);
                    if !kept[k2] && number[k2] <= r {
                        matrix.add(r, number[k2], basis.at(0, o) * basis.at(0, o2));
                    }
                }
            }
        }
    }
    if n == 0 {
        return Ok(());
    }
    let factor = matrix.cholesky().map_err(|_: SolveError| FreeformFitError::Singular)?;
    let solved = factor.solve_points(&rhs);
    for (r, &k) in unknowns.iter().enumerate() {
        if bound[k] == Some(m) {
            net[k] = solved[r];
            kept[k] = true;
        }
    }
    Ok(())
}

/// The target of order `m` ≥ 1 of piece `piece` of side `side` at the parameter `tau` of its Edge, from the derivatives
/// `own` into the square. For m = 1 the derivative comes from the mapped Surface, otherwise from the previous net.
fn matched(
    input: &FreeformInput<'_>,
    side: usize,
    piece: usize,
    tau: f64,
    m: usize,
    own: &[Vec3],
) -> Result<Vec3, FreeformFitError> {
    let condition = input.pieces[side][piece]
        .as_ref()
        .expect("only a held piece asks for a match");
    let missing = FreeformFitError::NoTarget { side, piece };
    let turned = if input.map.pieces(side)[piece].reversed {
        -1.0
    } else {
        1.0
    };
    let tangent = (condition.curve.derivative(tau) * turned).normalized().ok_or(missing)?;
    let (normal, sides) = condition
        .target_normal(tau, m, input.lever)
        .map_err(|fault| match fault {
            NoNormal::Undefined => missing,
            NoNormal::FoldsBack => FreeformFitError::NoCommonTangentPlane { side, piece },
        })?;
    SurfaceDerivatives::matched_cross_derivative(m, own, tangent, normal, &sides[..condition.others.len()])
        .ok_or(missing)
}
