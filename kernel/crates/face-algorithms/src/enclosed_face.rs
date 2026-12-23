//! A face enclosed for the question whether it meets others ([`EnclosedFace`]).

use pm_geometric_algorithms::EnclosedSurface;
use pm_geometry::Curve;
use pm_numerics::Box3;
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;

use crate::face_face::tolerance;
use crate::{LaneIndex, classify};

/// A face with its box and its surface enclosed over its range ([`EnclosedSurface`]), both kept from one other face to
/// the next: for the pairs of few faces with many others most of which lie apart. An intersection per pair encloses
/// both surfaces anew.
///
/// Invariant: the box and the surface are those of the face, which does not change while this is used. Established by
/// [`EnclosedFace::new`].
///
/// # Cost
/// That of [`EnclosedSurface`] and, on the first trim query, [`LaneIndex`].
pub struct EnclosedFace<'w> {
    face: FaceRef<'w>,
    space: Box3,
    surface: EnclosedSurface<'w>,
    lanes: Option<LaneIndex>,
}

impl<'w> EnclosedFace<'w> {
    /// `face`, enclosed as far as it is asked.
    ///
    /// # Parameters
    /// - `face`: the face.
    ///
    /// # Returns
    /// The face, to be asked about others.
    ///
    /// # Cost
    /// The boxes of the face in space and in the parameter plane and the domain of its surface over the latter.
    pub fn new(face: FaceRef<'w>) -> EnclosedFace<'w> {
        EnclosedFace {
            face,
            lanes: None,
            space: face.space_box(),
            surface: EnclosedSurface::new(face.surface(), face.uv_box()),
        }
    }

    /// The face.
    pub fn face(&self) -> FaceRef<'w> {
        self.face
    }

    /// Whether the faces are proven to meet nowhere: their boxes are apart by more than the tolerance of the pair
    /// ([`crate::FaceAlgorithmsFaceRef::intersection_tolerance`]), or their trimmed Surfaces are
    /// ([`EnclosedSurface::is_apart_on`]). Two analytic surfaces are asked by their boxes only: whether they meet
    /// their closed forms tell faster.
    ///
    /// # Parameters
    /// - `other`: the other face.
    ///
    /// # Returns
    /// True where they meet nowhere; false where that is not proven, and
    /// [`crate::FaceAlgorithmsFaceRef::intersect`] tells.
    ///
    /// # Cost
    /// O(lanes of both faces) for the tolerance; where the boxes meet that of [`EnclosedSurface::is_apart_on`].
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::EnclosedFace;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // Two faces without a boundary on spheres of radius 1, 3 apart along z.
    /// let name = |n: u32| Name::numbered(None, Token::Face, n);
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, name(1));
    /// let shell = world.add_shell(body);
    /// let mut ball = |z: f64, n: u32| {
    ///     let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    ///     world.add_face(shell, Surface::Sphere(Sphere::new(frame, 1.0)), Facing::Outward, name(n), None, vec![])
    /// };
    /// let (below, above) = (ball(0.0, 2), ball(3.0, 3));
    /// let mut below = EnclosedFace::new(world.face(below));
    /// assert!(below.is_apart_from(&mut EnclosedFace::new(world.face(above))));
    /// ```
    pub fn is_apart_from(&mut self, other: &mut EnclosedFace<'_>) -> bool {
        let tol = tolerance(self.face, other.face);
        if !self.space.expanded(tol).intersects(&other.space) {
            return true;
        }
        let closed_forms = self.face.surface().is_analytic() && other.face.surface().is_analytic();
        let outside = |face, lanes: &mut Option<LaneIndex>, piece| {
            let index = lanes.get_or_insert_with(|| LaneIndex::new(face));
            classify::lies_beside(face, piece, tol, Some(index))
        };
        !closed_forms
            && self.surface.is_apart_on(
                &mut other.surface,
                tol,
                |piece| outside(self.face, &mut self.lanes, piece),
                |piece| outside(other.face, &mut other.lanes, piece),
            )
    }
    /// Whether `curve` over `range` is proven to lie farther than `tol` from the surface of the face over the range of
    /// the face ([`EnclosedSurface::is_apart_from_curve`]), its trim not asked.
    ///
    /// # Preconditions
    /// `range` is ordered and in the domain of the curve; `tol` ≥ 0.
    ///
    /// # Cost
    /// That of [`EnclosedSurface::is_apart_from_curve`].
    pub(crate) fn is_apart_from_curve(&mut self, curve: &Curve, range: (f64, f64), tol: f64) -> bool {
        self.surface.is_apart_from_curve(curve, range, tol)
    }
}
