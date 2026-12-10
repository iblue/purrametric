//! The feet of followers on targets: where a point or a line touches a chain of curves (a path, a free curve) or a
//! chain of faces (a cam, a free surface), found by one rule for every mate that asks for one.
//!
//! At the start of a solve the target offers the follower the places from which a foot is searched ([`starts`]): of a
//! piece of a chain of curves every local minimum of the distance and its two ends, of a face of a chain of faces the
//! foot searched from the middle of each cell of the spans of its surface. The foot is the nearest of them; the others
//! within the linear resolution of it, at another contact, are as near and are branches of the solve. During the solve
//! the foot is followed locally from where the evaluation before left it ([`ChainFoot::follow`],
//! [`FaceFoot::follow`]), onto the neighbouring piece or face where it reaches a joint or a rim.
//!
//! Everything here is in the coordinates of the target's element.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CurveFoot, PreparedCurve};
use pm_geometry::{ChainPiece, CurveChain, CurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Minimum, NEWTON_MAX_STEPS, SolveError, Transform, Vec2, Vec3, classify,
    compare_exact, compare_with_tolerance, same_parameter,
};

/// A face of a chain of faces: its surface over the box of its parameters, whatever kind the surface is.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainFace {
    /// The surface.
    pub surface: Surface,
    /// The box of the parameters of the face.
    pub region: Box2,
    /// +1 if the normal of the surface points out of the material, −1 if into it.
    pub facing: f64,
}

/// A chain of faces: the cam of a cam mate, the one face of a free surface. Which face continues which is found where
/// a foot reaches a rim ([`FaceFoot::follow`]), so the order of the faces carries no meaning.
///
/// Invariant: at least one face, each with a finite, non-empty region. Established by [`FaceChain::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct FaceChain {
    /// The faces.
    faces: Vec<ChainFace>,
}

impl FaceChain {
    /// The chain of `faces`.
    ///
    /// # Preconditions
    /// `faces` is not empty; every region is finite and not empty.
    pub fn new(faces: Vec<ChainFace>) -> FaceChain {
        assert!(!faces.is_empty(), "a chain of faces has a face");
        assert!(
            faces.iter().all(|f| f.region.is_finite() && !f.region.is_empty()),
            "a face of a chain has a finite region"
        );
        FaceChain { faces }
    }

    /// The faces.
    pub fn faces(&self) -> &[ChainFace] {
        &self.faces
    }

    /// The chain moved by the rigid motion `motion`, each surface with its parameters.
    ///
    /// # Cost
    /// The image of every surface ([`SurfaceEval::transformed`]).
    pub fn transformed(&self, motion: &Transform) -> FaceChain {
        let faces = self
            .faces
            .iter()
            .map(|f| ChainFace {
                surface: f.surface.transformed(motion),
                region: f.region,
                facing: f.facing,
            })
            .collect();
        FaceChain { faces }
    }

    /// Another place of the chain than `here` (a face and its parameters) that holds the point `p` within the linear
    /// resolution: on another face, or on the same face at other parameters, across the seam of a face that spans a
    /// period of its surface. The first in the order of the faces and of the cells of their spans from whose middle the
    /// foot of `p` coincides with `p`.
    ///
    /// # Cost
    /// A search of the foot per cell of the faces until one holds `p`; one allocation per face.
    fn place_at(&self, p: Vec3, here: (usize, Vec2)) -> Option<(usize, Vec2)> {
        self.faces.iter().enumerate().find_map(|(i, face)| {
            cell_middles(face).into_iter().find_map(|c| {
                match face.surface.foot_within(p, c, face.region, LINEAR_RESOLUTION) {
                    Ok(Minimum::Stationary(uv) | Minimum::OnBounds(uv)) => {
                        let same = i == here.0 && same_parameter(uv.x, here.1.x) && same_parameter(uv.y, here.1.y);
                        (!same && face.surface.eval(uv.x, uv.y).coincides(p, LINEAR_RESOLUTION)).then_some((i, uv))
                    }
                    Err(_) => None,
                }
            })
        })
    }
}

/// The middles of the cells of the spans of the surface of `face` over its region ([`SurfaceEval::spans`]).
///
/// # Cost
/// The spans; one allocation of a point per cell.
fn cell_middles(face: &ChainFace) -> Vec<Vec2> {
    let (us, vs) = face.surface.spans(face.region);
    let mut middles = Vec::with_capacity(us.len().saturating_sub(1) * vs.len().saturating_sub(1));
    for u in us.windows(2) {
        for v in vs.windows(2) {
            middles.push(Vec2::new((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0));
        }
    }
    middles
}

/// What follows a target: a point (a vertex, the centre of a circle or a sphere), or a line (the axis of a cylinder).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Follows {
    /// A point.
    Point,
    /// A line.
    Line,
}

/// A follower where it lies, in the coordinates of the target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Follower {
    /// A point.
    Point(Vec3),
    /// The line through `origin` along the unit vector `direction`.
    Line {
        /// A point of the line.
        origin: Vec3,
        /// Its unit direction.
        direction: Vec3,
    },
}

impl Follower {
    /// The point of the follower at the parameter `t`: the point itself, or the point of the line `t` along it.
    pub fn at(&self, t: f64) -> Vec3 {
        match *self {
            Follower::Point(p) => p,
            Follower::Line { origin, direction } => origin + direction * t,
        }
    }

    /// True if the contacts at the target's points `a` and `b` are one: the points coincide within the linear
    /// resolution, or for a line, `b` is `a` moved along the line, as where the line touches along a ruling.
    fn same_contact(&self, a: Vec3, b: Vec3) -> bool {
        match *self {
            Follower::Point(_) => a.coincides(b, LINEAR_RESOLUTION),
            Follower::Line { direction, .. } => {
                (a + direction * (b - a).dot(direction)).coincides(b, LINEAR_RESOLUTION)
            }
        }
    }
}

/// The target of a foot.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Target<'a> {
    /// A chain of curves: a path, a free curve as a chain of its one piece.
    Curves(&'a CurveChain),
    /// A chain of faces: a cam, a free surface as a chain of its one face.
    Faces(&'a FaceChain),
}

/// A place of a target a foot may start from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Place {
    /// On a chain of curves: the piece and the parameter of its curve.
    Curve {
        /// The piece.
        piece: usize,
        /// The parameter.
        t: f64,
    },
    /// On a chain of faces: the face, the parameters of its surface, and the parameter of the follower's point (0 for
    /// a point).
    Face {
        /// The face.
        face: usize,
        /// The (u, v) of the foot.
        uv: Vec2,
        /// The parameter of the follower's point.
        t: f64,
    },
}

/// Why a foot has no start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FootFailure {
    /// No place of the target is nearest in isolation: the follower lies at a centre of curvature of the nearest.
    Ambiguous,
    /// The foot cannot be followed: the lengths of a path do not converge, or no search from a place converges.
    Lost,
}

/// Where a foot may start: the nearest place, and the places as near at other contacts, the nearest first.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Starts {
    /// The nearest place, on equal distances the first; also where the follower has no isolated start, for the check
    /// of a mate that moves nothing.
    pub nearest: Place,
    /// The places within the linear resolution of the nearest distance, one per contact, the nearest first; the
    /// failure instead.
    pub found: Result<Vec<Place>, FootFailure>,
}

/// The places the follower `follower` may start from on `target`: the nearest of the places the target offers it
/// (of each piece of a chain of curves every local minimum of the distance and its two ends; of each face of a chain
/// of faces the foot followed from the middle of each cell of its spans, for a line from the point of the line nearest
/// that middle), and the others as near at other contacts.
///
/// # Returns
/// [`Starts`]; its `found` is [`FootFailure::Ambiguous`] where the follower's point lies within the linear resolution
/// of a centre of curvature of the target at the nearest place (the places nearby as near and with other normals) and
/// [`FootFailure::Lost`] where no search converges, its `nearest` then the first place offered.
///
/// # Preconditions
/// A follower on a chain of curves is a point; `lever` > 0.
///
/// # Cost
/// On a chain of curves the feet of every piece ([`PreparedCurve::feet`]); on a chain of faces a search of the foot per
/// cell of the spans of every face. A few allocations.
pub(crate) fn starts(target: Target<'_>, follower: Follower, lever: f64) -> Starts {
    let found = places(target, follower, lever);
    let Some(nearest) = found.iter().reduce(|best, f| {
        match compare_exact(
            f.distance,
            best.distance,
            "the distances of the places of one follower on one target, the nearest of which is taken, the first of \
             equal",
        ) {
            Ordering::Less => f,
            Ordering::Equal | Ordering::Greater => best,
        }
    }) else {
        return Starts {
            nearest: first_place(target),
            found: Err(FootFailure::Lost),
        };
    };
    let nearest = *nearest;
    let mut kept: Vec<Offered> = Vec::new();
    for f in std::iter::once(nearest).chain(found) {
        let near = match compare_with_tolerance(f.distance, nearest.distance, LINEAR_RESOLUTION) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        if near && !kept.iter().any(|k| follower.same_contact(k.at, f.at)) {
            kept.push(f);
        }
    }
    let found = match is_isolated(target, follower, nearest.place) {
        true => Ok(kept.into_iter().map(|k| k.place).collect()),
        false => Err(FootFailure::Ambiguous),
    };
    Starts {
        nearest: nearest.place,
        found,
    }
}

/// A place a target offers a follower: the place, the target's point there and its distance from the follower's
/// point.
#[derive(Clone, Copy, Debug)]
struct Offered {
    place: Place,
    at: Vec3,
    distance: f64,
}

/// The places `target` offers `follower` ([`starts`]), with their points and distances.
fn places(target: Target<'_>, follower: Follower, lever: f64) -> Vec<Offered> {
    let mut found = Vec::new();
    match target {
        Target::Curves(chain) => {
            let Follower::Point(p) = follower else {
                unreachable!("a chain of curves is followed by a point, by the case tables")
            };
            for (piece, c) in chain.pieces().iter().enumerate() {
                let prepared = PreparedCurve::new(&c.curve, c.t0, c.t1);
                let feet = prepared.feet(p).into_iter().map(|(t, _)| t);
                for t in feet.chain([c.start_parameter(), c.end_parameter()]) {
                    let at = c.curve.eval(t);
                    found.push(Offered {
                        place: Place::Curve { piece, t },
                        at,
                        distance: p.dist(at),
                    });
                }
            }
        }
        Target::Faces(chain) => {
            for (face, f) in chain.faces().iter().enumerate() {
                for c in cell_middles(f) {
                    let t = match follower {
                        Follower::Point(_) => 0.0,
                        Follower::Line { origin, direction } => (f.surface.eval(c.x, c.y) - origin).dot(direction),
                    };
                    let mut foot = FaceFoot {
                        face,
                        uv: c,
                        t,
                        lost: false,
                        rim: false,
                    };
                    let contact = foot.follow(chain, follower, lever);
                    let minimum =
                        foot.rim || stationary(&chain.faces()[foot.face], foot.uv, contact.point) != Stationary::Other;
                    if !foot.lost && minimum {
                        found.push(Offered {
                            place: Place::Face {
                                face: foot.face,
                                uv: foot.uv,
                                t: foot.t,
                            },
                            at: contact.at,
                            distance: contact.point.dist(contact.at),
                        });
                    }
                }
            }
        }
    }
    found
}

/// The first place of `target`: the start of its first piece, the middle of its first face.
fn first_place(target: Target<'_>) -> Place {
    match target {
        Target::Curves(chain) => Place::Curve {
            piece: 0,
            t: chain.pieces()[0].start_parameter(),
        },
        Target::Faces(chain) => Place::Face {
            face: 0,
            uv: chain.faces()[0].region.center(),
            t: 0.0,
        },
    }
}

/// True if the foot of `follower` at `place` on `target` is isolated: the follower's point there does not lie within
/// the linear resolution of a centre of curvature of the target (on a curve [`CurveFoot::convexity`]; on a surface its
/// distance along the normal times a principal curvature is not 1 within the linear resolution times the curvature).
/// At a pole of the parameters of a surface, where the first fundamental form is degenerate, no centre of curvature is
/// known and the foot counts as isolated.
fn is_isolated(target: Target<'_>, follower: Follower, place: Place) -> bool {
    match (target, place) {
        (Target::Curves(chain), Place::Curve { piece, t }) => {
            let c = &chain.pieces()[piece];
            let p = follower.at(0.0);
            match c.curve.foot_near(p, c.t0, c.t1, t).convexity(p) {
                Comparison::Greater | Comparison::Less => true,
                Comparison::Within => false,
            }
        }
        (Target::Faces(chain), Place::Face { face, uv, t }) => {
            stationary(&chain.faces()[face], uv, follower.at(t)) != Stationary::Centre
        }
        (Target::Curves(_), Place::Face { .. }) | (Target::Faces(_), Place::Curve { .. }) => {
            unreachable!("a place is one of its target")
        }
    }
}

/// What a stationary point of the distance of a point from a surface is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stationary {
    /// A minimum: the point lies before every centre of curvature of the surface there.
    Minimum,
    /// The point lies at a centre of curvature within the linear resolution: the places nearby are as near.
    Centre,
    /// A saddle or a maximum: the point lies beyond a centre of curvature.
    Other,
}

/// What the foot at `uv` of `face` is for the point `q`, taken as stationary there: by the Hessian of the half squared
/// distance in coordinates orthonormal on the surface, 1 − d·k along each principal direction (d the distance of `q`
/// along the normal, k the principal curvature), each compared with 0 within the linear resolution times the
/// curvature (`q` within the linear resolution of the centre of curvature 1/k). At a pole of the parameters, where
/// the first fundamental form is degenerate, no centre of curvature is known and the foot counts as a minimum.
fn stationary(face: &ChainFace, uv: Vec2, q: Vec3) -> Stationary {
    let at = face.surface.derivatives(uv.x, uv.y, 2);
    let (Some(forms), Some(normal)) = (at.fundamental_forms(), at.normal()) else {
        return Stationary::Minimum;
    };
    let distance = (q - at.at(0, 0)).dot(normal);
    let principal = forms.principal();
    let sides = [principal.k1, principal.k2].map(|k| classify(1.0 - distance * k, LINEAR_RESOLUTION * k.abs()));
    match sides {
        [Comparison::Greater, Comparison::Greater] => Stationary::Minimum,
        [Comparison::Less, _] | [_, Comparison::Less] => Stationary::Other,
        [Comparison::Within, _] | [_, Comparison::Within] => Stationary::Centre,
    }
}

/// The state of the foot of a follower during a solve.
#[derive(Clone, Debug)]
pub(crate) enum Foot {
    /// On a chain of curves.
    Curve(ChainFoot),
    /// On a chain of faces.
    Face(FaceFoot),
}

impl Foot {
    /// The foot at `place` on `target`.
    ///
    /// # Preconditions
    /// `place` is a place of `target`.
    ///
    /// # Cost
    /// On a chain of curves the length of every piece ([`ChainFoot::new`]); O(1) on a chain of faces.
    pub fn at(target: Target<'_>, place: Place) -> Foot {
        match (target, place) {
            (Target::Curves(chain), Place::Curve { piece, t }) => Foot::Curve(ChainFoot::new(chain, (piece, t))),
            (Target::Faces(_), Place::Face { face, uv, t }) => Foot::Face(FaceFoot {
                face,
                uv,
                t,
                lost: false,
                rim: false,
            }),
            (Target::Curves(_), Place::Face { .. }) | (Target::Faces(_), Place::Curve { .. }) => {
                unreachable!("a place is one of its target")
            }
        }
    }

    /// True if the foot is lost ([`ChainFoot::lost`], [`FaceFoot::lost`]).
    pub fn is_lost(&self) -> bool {
        match self {
            Foot::Curve(foot) => foot.lost,
            Foot::Face(foot) => foot.lost,
        }
    }
}

/// The scratch of the evaluation of a solve: the feet of its followers, each in its slot.
#[derive(Clone, Debug, Default)]
pub(crate) struct Feet {
    /// The feet by their slots.
    slots: Vec<Foot>,
}

impl Feet {
    /// A new slot holding `foot`.
    pub fn push(&mut self, foot: Foot) -> usize {
        self.slots.push(foot);
        self.slots.len() - 1
    }

    /// The foot in the slot `slot`.
    pub fn get(&self, slot: usize) -> &Foot {
        &self.slots[slot]
    }

    /// Sets the foot in the slot `slot`.
    pub fn set(&mut self, slot: usize, foot: Foot) {
        self.slots[slot] = foot;
    }

    /// The foot on a chain of curves in the slot `slot`.
    ///
    /// # Preconditions
    /// The slot holds a foot on a chain of curves.
    pub fn on_curves(&mut self, slot: usize) -> &mut ChainFoot {
        match &mut self.slots[slot] {
            Foot::Curve(foot) => foot,
            Foot::Face(_) => unreachable!("a measure of a chain of curves has its foot on curves"),
        }
    }

    /// The foot on a chain of faces in the slot `slot`.
    ///
    /// # Preconditions
    /// The slot holds a foot on a chain of faces.
    pub fn on_faces(&mut self, slot: usize) -> &mut FaceFoot {
        match &mut self.slots[slot] {
            Foot::Face(foot) => foot,
            Foot::Curve(_) => unreachable!("a measure of a chain of faces has its foot on faces"),
        }
    }
}

/// The foot of a point on a chain of curves during a solve: where it is, and what its search keeps of the chain.
///
/// Invariant: `piece` is a piece of the chain and `t` lies in its range; `lengths` holds the length of the chain up to
/// the start of each piece and, last, its whole length. Established by [`ChainFoot::new`], kept by
/// [`ChainFoot::follow`].
#[derive(Clone, Debug)]
pub(crate) struct ChainFoot {
    /// The piece of the foot.
    pub piece: usize,
    /// The parameter of its curve.
    pub t: f64,
    /// The lengths of the chain up to the start of each piece, and its whole length.
    lengths: Vec<f64>,
    /// The length of a piece does not converge: the foot is lost.
    pub lost: bool,
}

impl ChainFoot {
    /// The foot at the place `start` (piece and parameter of its curve) of `chain`, with the lengths of its pieces;
    /// lost from the start where the length of a piece does not converge.
    ///
    /// # Cost
    /// The length of every piece; one allocation.
    pub fn new(chain: &CurveChain, start: (usize, f64)) -> ChainFoot {
        let mut lengths = Vec::with_capacity(chain.pieces().len() + 1);
        let mut sum = 0.0;
        let mut lost = false;
        lengths.push(sum);
        for piece in chain.pieces() {
            match piece.length() {
                Ok(length) => sum += length,
                Err(_) => lost = true,
            }
            lengths.push(sum);
        }
        ChainFoot {
            piece: start.0,
            t: start.1,
            lengths,
            lost,
        }
    }

    /// Follows the foot to the point `p` (in the coordinates of `chain`) from where it is: Newton on its piece
    /// ([`GeometricAlgorithmsCurve::foot_near`]); where the foot stops at an end of its piece across which the chain
    /// continues, on the neighbouring piece from its end there, until a piece holds the foot inside, the chain ends,
    /// or the foot would go back to the piece it came from (a corner whose both sides end nearest at it).
    ///
    /// # Returns
    /// The foot with the derivatives of its curve and the unit tangent there in the direction of travel.
    ///
    /// # Cost
    /// A local projection per piece visited, usually one; no allocation.
    pub fn follow(&mut self, chain: &CurveChain, p: Vec3) -> (CurveFoot, Vec3) {
        let pieces = chain.pieces();
        let mut came_from = None;
        loop {
            let piece = &pieces[self.piece];
            let foot = piece.curve.foot_near(p, piece.t0, piece.t1, self.t);
            self.t = foot.t;
            let at = |end: f64| {
                compare_exact(
                    foot.t,
                    end,
                    "the foot as the projection returns it, which is the end itself where it clamps",
                ) == Ordering::Equal
            };
            let next = if at(piece.end_parameter()) {
                self.neighbour(chain, true).map(|n| (n, pieces[n].start_parameter()))
            } else if at(piece.start_parameter()) {
                self.neighbour(chain, false).map(|n| (n, pieces[n].end_parameter()))
            } else {
                None
            };
            match next {
                Some((n, entry)) if came_from != Some(n) => {
                    came_from = Some(self.piece);
                    self.piece = n;
                    self.t = entry;
                }
                Some(_) | None => return (foot, travel_tangent(piece, &foot)),
            }
        }
    }

    /// The piece after (`forward`) or before the foot's piece along the chain; none at an end of an open chain.
    fn neighbour(&self, chain: &CurveChain, forward: bool) -> Option<usize> {
        let n = chain.pieces().len();
        match (forward, self.piece) {
            (true, i) if i + 1 < n => Some(i + 1),
            (false, i) if i > 0 => Some(i - 1),
            (true, _) => chain.is_closed().then_some(0),
            (false, _) => chain.is_closed().then_some(n - 1),
        }
    }

    /// The length of the chain from its start to the foot.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the length of the part of its piece does not converge.
    pub fn length(&self, chain: &CurveChain) -> Result<f64, SolveError> {
        let piece = &chain.pieces()[self.piece];
        let (from, to) = (piece.start_parameter(), self.t);
        let part = match compare_exact(from, to, "the start of a piece and a foot in its range, of one curve") {
            Ordering::Greater => piece.curve.length(to, from)?,
            Ordering::Less | Ordering::Equal => piece.curve.length(from, to)?,
        };
        Ok(self.lengths[self.piece] + part)
    }

    /// The length of the chain up to the start of the foot's piece.
    pub fn length_to_piece(&self) -> f64 {
        self.lengths[self.piece]
    }

    /// The length of the whole chain.
    pub fn total(&self) -> f64 {
        *self.lengths.last().expect("the lengths end with the whole length")
    }
}

/// The unit tangent of the piece `piece` at its foot `foot`, in the direction of travel; the derivative itself where it
/// vanishes, which no regular piece has.
fn travel_tangent(piece: &ChainPiece, foot: &CurveFoot) -> Vec3 {
    let tangent = foot.tangent.normalized().unwrap_or(foot.tangent);
    if piece.reversed { -tangent } else { tangent }
}

/// Where a follower touches a chain of faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Contact {
    /// The follower's point at the foot: the point, or the point of the line at the common normal.
    pub point: Vec3,
    /// The foot on the face.
    pub at: Vec3,
    /// The unit normal of the face there, out of its material.
    pub normal: Vec3,
}

/// The foot of a follower on a chain of faces during a solve.
///
/// Invariant: `face` is a face of the chain and `uv` lies in its region. Established by [`Foot::at`], kept by
/// [`FaceFoot::follow`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FaceFoot {
    /// The face of the foot.
    pub face: usize,
    /// The (u, v) of the foot on its surface.
    pub uv: Vec2,
    /// The parameter of the follower's point: of a line, the point at the common normal; 0 for a point.
    pub t: f64,
    /// The last search did not converge: the foot stays where it was and is lost.
    pub lost: bool,
    /// The last search ended on the rim of the face's box, which no other place of the chain continues.
    pub rim: bool,
}

impl FaceFoot {
    /// Follows the foot to `follower` from where it is. A point: Newton on the squared distance over the parameters of
    /// the face ([`Surface::foot_within`]); where it stops on the rim of the face's box, on the face of the chain that
    /// holds the rim point within the linear resolution, from the parameters of that point there, until a face holds
    /// the foot inside, no other face holds the rim point, or every face was visited. A line: Newton along the line on
    /// h(t), half the squared distance of its point from the faces, with h′ = (L(t) − S)·d and h″ = 1 − d·S′ from the
    /// speed S′ of the foot as the point runs along the line ([`pm_geometry::SurfaceDerivatives::foot_rate`]), the
    /// foot of the point followed at every step, until h′ lies within the linear resolution; at once where the line
    /// touches along a ruling (h′ = h″ = 0).
    ///
    /// Marks the foot lost where a search of a point does not converge, where the foot of a line has no rate, where h″
    /// times `lever` is not positive beyond the linear resolution while h′ is not 0 (the faces bend toward the line
    /// faster than it runs, no nearest place ahead), and where the steps of a Newton search are spent; clears it where
    /// the foot is found. At the rim of a face no other face continues, the foot stays on the rim.
    ///
    /// # Returns
    /// The contact at the foot, also where the foot is lost.
    ///
    /// # Preconditions
    /// `lever` > 0.
    ///
    /// # Cost
    /// A point: one search of the foot, and at a rim the search of [`FaceChain::face_at`]. A line: per Newton step one
    /// search of the foot of its point and the second derivatives there, usually a few steps. No allocation but at a
    /// rim.
    pub fn follow(&mut self, chain: &FaceChain, follower: Follower, lever: f64) -> Contact {
        self.lost = match follower {
            Follower::Point(p) => !self.follow_point(chain, p),
            Follower::Line { origin, direction } => !self.follow_line(chain, origin, direction, lever),
        };
        let face = &chain.faces()[self.face];
        Contact {
            point: follower.at(self.t),
            at: face.surface.eval(self.uv.x, self.uv.y),
            normal: face.surface.normal(self.uv.x, self.uv.y) * face.facing,
        }
    }

    /// The foot of the point `p` followed from where it is, across rims; false where a search does not converge.
    fn follow_point(&mut self, chain: &FaceChain, p: Vec3) -> bool {
        let mut crossed = 0;
        loop {
            let face = &chain.faces()[self.face];
            match face.surface.foot_within(p, self.uv, face.region, LINEAR_RESOLUTION) {
                Ok(Minimum::Stationary(uv)) => {
                    (self.uv, self.rim) = (uv, false);
                    return true;
                }
                Ok(Minimum::OnBounds(uv)) => {
                    (self.uv, self.rim) = (uv, true);
                    if crossed == chain.faces().len() {
                        return true;
                    }
                    crossed += 1;
                    match chain.place_at(face.surface.eval(uv.x, uv.y), (self.face, uv)) {
                        Some((next, entry)) => (self.face, self.uv) = (next, entry),
                        None => return true,
                    }
                }
                Err(_) => return false,
            }
        }
    }

    /// The foot of the line through `origin` along `direction` followed from where it is; false where it is lost.
    fn follow_line(&mut self, chain: &FaceChain, origin: Vec3, direction: Vec3, lever: f64) -> bool {
        for _ in 0..NEWTON_MAX_STEPS {
            let q = origin + direction * self.t;
            if !self.follow_point(chain, q) {
                return false;
            }
            let at = chain.faces()[self.face].surface.derivatives(self.uv.x, self.uv.y, 2);
            let slope = (q - at.at(0, 0)).dot(direction);
            match compare_with_tolerance(slope, 0.0, LINEAR_RESOLUTION) {
                Comparison::Within => return true,
                Comparison::Less | Comparison::Greater => {}
            }
            let Some(rate) = at.foot_rate(q, direction) else {
                return false;
            };
            let curvature = 1.0 - direction.dot(at.at(1, 0) * rate.x + at.at(0, 1) * rate.y);
            match classify(curvature * lever, LINEAR_RESOLUTION) {
                Comparison::Greater => self.t -= slope / curvature,
                Comparison::Within | Comparison::Less => return false,
            }
        }
        false
    }
}
