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
//! +x. The others are laid out across the joins of a spanning tree, breadth first from the origin: the motion that
//! takes the points of the join on the new patch onto those on the placed one. A join that does not fit within the sum
//! of the tolerances of the two sides means that the two developments of its edge differ.
//!
//! **Going around.** Every way around the patches gives a motion: a join outside the tree compares the placement its
//! patch has with the one the join would give it, and a patch that winds around its surface compares its development
//! with itself one period on. Such a motion within [`pm_numerics::LINEAR_RESOLUTION`] of the identity over the flat means the way
//! comes back (a hole); otherwise it goes around a band and is R or its inverse. All of them must agree: one R, or
//! [`FlatteningError::DevelopmentsDoNotFit`] naming every way that does not come back.
//!
//! **Turns.** Around a band the flat is a row of turns, copies of the main turn moved by Rᵏ. A translation R puts them
//! side by side without end; a rotation R about a centre c turns them about it, and the flat reaches half a revolution
//! from the origin to either side, where the cut, a ray from c, ends it.
//!
//! **One-to-one.** The flat must not lie over itself within its reach ([`FlatteningError::Overlaps`]); [`proof`]
//! proves it.

mod boundary;
mod layout;
mod pieces;
#[cfg(test)]
mod pieces_tests;
mod proof;
mod region;
#[cfg(test)]
mod tests;

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_geometry::{Development, PCurve, Surface, unroll};
use pm_numerics::{Box2, Motion2, Vec2, atan2, compare_exact};

pub use boundary::FlatCurve;
pub use layout::{JOIN_PARTS, SWEEP_PARTS};
pub use pieces::{CUT_TOLERANCE, FlatCrossing, FlatPiece, PiecesError};
pub use proof::{ANGLE_DISTANCE_RATIO, ANGLE_HALVINGS, PROBE_DEPTH, PROBE_OFFSET};
use region::PatchRegion;
pub use region::REGION_CHORD_SHARE;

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

/// The origin: the place on a patch that goes to (0, 0).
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

/// Why a set of patches has no flattening.
#[derive(Clone, Debug, PartialEq)]
pub enum FlatteningError {
    /// These patches cannot be unrolled ([`pm_geometry::DevelopmentError::NotDevelopable`]).
    NotDevelopable(Vec<usize>),
    /// The developments do not fit: every way named does not come back to itself or to its copy under R.
    DevelopmentsDoNotFit(Vec<FlatPath>),
    /// The join can only be laid out by a reflection: the patches have no two sides.
    Reflects(usize),
    /// The flat lies over itself: these patches come to lie over each other.
    Overlaps(Vec<usize>),
    /// The development of the patch could not be computed.
    NotComputed(usize),
}

/// How the flat goes around.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Turns {
    /// It does not: one turn.
    None,
    /// Around a band by a translation: the turns lie side by side without end.
    Beside(Motion2),
    /// Around a band by a rotation about `center`: the turns lie about it, out to half a revolution from the origin on
    /// either side.
    About {
        /// R.
        motion: Motion2,
        /// The fixed point of R.
        center: Vec2,
        /// The angle of R, unrolled: how far going once around turns the flat about the centre, beyond ±π where the
        /// turn of a cone is wider than half a revolution (2π · sin α).
        angle: f64,
    },
}

impl Turns {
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
}

/// The place of a point of the flat on the patches: the patch, the parameters on its surface (in the main turn of a
/// patch that winds), and the turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatPlace {
    /// The patch.
    pub patch: usize,
    /// The parameters on its surface.
    pub uv: Vec2,
    /// The turn: the point is Rᵗᵘʳⁿ of the point of the main turn.
    pub turn: i32,
    /// True if the parameters lie on the patch within the reach, false beyond it or beyond the reach, where the surface
    /// continues.
    pub on_patch: bool,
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
/// Per patch its development (16 bytes or a grid), its placement and the polylines of its loops in the parameter plane;
/// the curves of the boundary in the flat.
#[derive(Clone, Debug, PartialEq)]
pub struct Flattening {
    patches: Vec<FlatPatch>,
    joins: Vec<FlatJoin>,
    maps: Vec<PatchMap>,
    regions: Vec<PatchRegion>,
    turns: Turns,
    /// The box of the main turn in the plane.
    extent: Box2,
    /// The box of the image of each patch on the main turn.
    boxes: Vec<Box2>,
    /// The images of every lane on the main turn, in the order of the patches, loops and lanes.
    lanes: Vec<FlatCurve>,
    /// The curves of the boundary of the main turn in the plane: the images of the lanes that belong to no join.
    boundary: Vec<FlatCurve>,
}

impl Flattening {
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
    /// [`FlatteningError::NotDevelopable`] for patches that cannot be unrolled; [`FlatteningError::NotComputed`] where a
    /// development fails; [`FlatteningError::Reflects`] for a join that only a reflection lays out;
    /// [`FlatteningError::DevelopmentsDoNotFit`] for the ways that do not come back; [`FlatteningError::Overlaps`] where
    /// the flat lies over itself.
    ///
    /// # Preconditions
    /// At least one patch; the patches are connected through the joins and have a boundary (a lane that belongs to no
    /// join); every join names two lanes of the same edge, at the same parameters, and every lane that names a join is
    /// one of its sides; no patch reaches a point where its surface is singular; the origin lies on its patch.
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
        let lanes = boundary::flat_curves(&patches, &layout.maps)?;
        let boundary = lanes
            .iter()
            .filter(|c| patches[c.lane.0].loops[c.lane.1][c.lane.2].join.is_none())
            .cloned()
            .collect();
        let flattening = Flattening {
            patches,
            joins,
            maps: layout.maps,
            regions,
            turns: layout.turns,
            extent: layout.extent,
            boxes: layout.boxes,
            lanes,
            boundary,
        };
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

    /// How the flat goes around.
    pub fn turns(&self) -> Turns {
        self.turns
    }

    /// The box of the main turn in the plane.
    pub fn extent(&self) -> Box2 {
        self.extent
    }

    /// The images of every lane on the main turn, in the order of the patches, loops and lanes.
    pub fn lanes(&self) -> &[FlatCurve] {
        &self.lanes
    }

    /// The curves of the boundary of the main turn in the plane: the images of the lanes that belong to no join.
    pub fn boundary(&self) -> &[FlatCurve] {
        &self.boundary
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

    /// The largest strain of the flattening: zero, because every patch is unrolled.
    pub fn largest_strain(&self) -> f64 {
        0.0
    }

    /// Φ_f: the point of the flat at the parameters `uv` of patch `f`, on the turn their period copy puts it.
    ///
    /// # Preconditions
    /// `f` names a patch; `uv` lies in the domain of its development.
    pub fn point(&self, f: usize, uv: Vec2) -> Vec2 {
        self.maps[f].point(uv)
    }

    /// The point of the flat of the place `place`: Rᵗᵘʳⁿ ∘ Φ_f.
    pub fn point_of(&self, place: &FlatPlace) -> Vec2 {
        self.turns.power(place.turn).apply(self.point(place.patch, place.uv))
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

    /// The angle of `p` about the centre of a rotation R, unrolled about the angle of the origin: within (−π, π] of it
    /// inside the reach.
    fn angle_about(&self, center: Vec2, p: Vec2) -> f64 {
        let d = p - center;
        unroll(atan2(d.y, d.x), atan2(-center.y, -center.x), TAU)
    }

    /// The middle of the box of the loops of patch `f` in its parameter plane: a start for Newton on it.
    fn middle_of(&self, f: usize) -> Vec2 {
        self.regions[f].middle()
    }

    /// True if the point `p` of the flat lies within the reach: always without a rotation R; with one, less than half a
    /// revolution about its centre from the origin.
    pub fn reaches(&self, p: Vec2) -> bool {
        match self.turns {
            Turns::None | Turns::Beside(_) => true,
            Turns::About { center, .. } => {
                let origin = atan2(-center.y, -center.x);
                let off = self.angle_about(center, p) - origin;
                compare_exact(
                    off.abs(),
                    PI,
                    "the angle about the centre against the cut, which is the reach by definition",
                ) == Ordering::Less
            }
        }
    }

    /// The turns that may hold `p`, nearest first: the turn whose copy of the middle of the main turn is nearest, and
    /// one to each side.
    fn turn_candidates(&self, p: Vec2) -> Vec<i32> {
        let middle = self.extent.center();
        let k = match self.turns {
            Turns::None => return vec![0],
            Turns::Beside(r) => {
                let t = r.shift();
                ((p - middle).dot(t) / t.dot(t)).round() as i32
            }
            Turns::About { center, angle, .. } => {
                ((self.angle_about(center, p) - self.angle_about(center, middle)) / angle).round() as i32
            }
        };
        vec![k, k - 1, k + 1]
    }

    /// The place of the point `p` of the flat: on the turn and patch whose image holds it, or, beyond every patch or
    /// beyond the reach, on the patch nearest it on the nearest turn, where its surface continues.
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
            _ => self.regions[f].middle(),
        };
        let mut beyond: Option<FlatPlace> = None;
        for k in self.turn_candidates(p) {
            let q = self.turns.power(-k).apply(p);
            for &f in &order {
                let Some(uv) = self.maps[f].parameters(q, start(f)) else {
                    continue;
                };
                let (reduced, periods) = self.maps[f].reduced(uv);
                let place = FlatPlace {
                    patch: f,
                    uv: reduced,
                    turn: k + periods,
                    on_patch: self.reaches(p) && self.regions[f].holds(reduced),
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
}
