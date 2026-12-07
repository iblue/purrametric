//! The geometry of other features as an operation sees it: values and one trait, no topology.

use std::collections::BTreeMap;

use pm_numerics::{Transform, Vec3};

use crate::ids::CageVertexId;

/// What an operation may ask of the model around the cage, through the layer that knows it.
///
/// An operation that needs geometry of other features (Pull onto Faces and Bodies, for instance) asks for it here. The
/// cage does not remember the geometry: an operation stores positions only.
pub trait GeometrySource {
    /// The point of the targets nearest to `point`, and the normal of the target there; empty if there is no target.
    ///
    /// # Parameters
    /// - `point`: the place to measure from, in model space.
    ///
    /// # Returns
    /// The nearest point and the unit normal of the target at it.
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)>;

    /// The point of the targets nearest to `point` as the vertex `vertex` of the cage sees them, and the normal there. The
    /// answer of [`GeometrySource::nearest`] for a source that sees the same targets from every vertex; a source that
    /// sees other targets from the images of a symmetric component ([`SeenSource`]) answers for the vertex.
    ///
    /// # Parameters
    /// - `vertex`: the vertex the answer is for, a vertex of the cage the operation runs on.
    /// - `point`: the place to measure from, in model space.
    fn nearest_for(&self, _vertex: CageVertexId, point: Vec3) -> Option<(Vec3, Vec3)> {
        self.nearest(point)
    }
}

/// The source without geometry: there is no target, so every question is answered with nothing.
///
/// # Examples
/// ```
/// use pm_numerics::Vec3;
/// use pm_subd::{GeometrySource, NoGeometry};
///
/// assert_eq!(NoGeometry.nearest(Vec3::X), None);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NoGeometry;

impl GeometrySource for NoGeometry {
    fn nearest(&self, _point: Vec3) -> Option<(Vec3, Vec3)> {
        None
    }
}

/// The targets of a source as the images of a symmetric component see them: the images of the targets under a group
/// element of each image, after a common motion into the frame of the operation.
///
/// Under a symmetry the targets an image sees are the images of the targets: a vertex that is the image `g` of a source
/// vertex is pulled to the image under `g` of the target of its source. The common motion `base` carries the targets into
/// the frame of the first element the operation names (the inverse of its group element), the motion `by_vertex[v]` is the
/// group element of the vertex `v`. Seen from `v` the targets are `by_vertex[v]` applied to `base` applied to the targets
/// of the source, and the point and the normal that a question gets back are mapped by the same motion.
///
/// Invariant: every motion is a rigid motion (a reflection allowed). Established by the symmetry runner that builds it.
///
/// # Cost
/// A transform (96 bytes) per image vertex; a question costs the question of the source and two applications of a motion.
///
/// # Examples
/// ```
/// use std::collections::BTreeMap;
/// use pm_numerics::{Transform, Vec3};
/// use pm_subd::{GeometrySource, SeenSource};
///
/// /// The plane z = 1, facing up.
/// struct Lid;
/// impl GeometrySource for Lid {
///     fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
///         Some((Vec3::new(point.x, point.y, 1.0), Vec3::Z))
///     }
/// }
///
/// // Seen without a motion the targets are the plane z = 1; mirrored at the plane z = 0 it is the plane z = -1, facing down.
/// let seen = SeenSource::new(&Lid, Transform::IDENTITY, BTreeMap::new());
/// assert_eq!(seen.nearest(Vec3::new(2.0, 3.0, 5.0)), Some((Vec3::new(2.0, 3.0, 1.0), Vec3::Z)));
/// let mirror = Transform::from_reflection(Vec3::ZERO, Vec3::Z);
/// let mirrored = SeenSource::new(&Lid, mirror, BTreeMap::new());
/// let (foot, normal) = mirrored.nearest(Vec3::new(2.0, 3.0, -5.0)).expect("a target");
/// assert!(foot.dist(Vec3::new(2.0, 3.0, -1.0)) < 1e-12 && normal.dist(-Vec3::Z) < 1e-12);
/// ```
pub struct SeenSource<'a> {
    inner: &'a dyn GeometrySource,
    base: Transform,
    by_vertex: BTreeMap<CageVertexId, Transform>,
}

impl<'a> SeenSource<'a> {
    /// The source seen through a common motion and a motion per vertex.
    ///
    /// # Parameters
    /// - `inner`: the source of the targets as they are in the model.
    /// - `base`: the motion that every vertex sees the targets through.
    /// - `by_vertex`: the motion of the vertices that have one in addition (the images of a symmetric component); a vertex
    ///   without an entry sees them through `base` alone.
    pub fn new(inner: &'a dyn GeometrySource, base: Transform, by_vertex: BTreeMap<CageVertexId, Transform>) -> Self {
        SeenSource { inner, base, by_vertex }
    }

    /// The answer of the source for the targets moved by `motion`.
    fn moved(&self, motion: &Transform, point: Vec3) -> Option<(Vec3, Vec3)> {
        let (foot, normal) = self.inner.nearest(motion.inverse().apply_point(point))?;
        Some((motion.apply_point(foot), motion.apply_direction(normal)))
    }
}

impl GeometrySource for SeenSource<'_> {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        self.moved(&self.base, point)
    }

    fn nearest_for(&self, vertex: CageVertexId, point: Vec3) -> Option<(Vec3, Vec3)> {
        match self.by_vertex.get(&vertex) {
            Some(image) => self.moved(&self.base.then(image), point),
            None => self.nearest(point),
        }
    }
}
