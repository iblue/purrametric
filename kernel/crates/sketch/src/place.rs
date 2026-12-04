//! Where a point of a Surface Sketch lies on its Faces: the Face, the parameters on its Surface and the turn. A Surface
//! Sketch is a planar sketch on the flattening of its Faces; the places are its memory of them, so that its points
//! stay where they were on the Faces when the Faces change and the flat is laid out anew.

use pm_numerics::Vec2;

/// A place on the Faces of a Surface Sketch: the Face and the parameters on its Surface. The origin of the sketch is
/// one; a point of the sketch has one together with its turn ([`PointPlace`]).
///
/// Invariant: `face` is the index of a reference among the Faces of the placement of the sketch, as its feature lists
/// them (a Face split upstream: any of its pieces, the one that holds `uv`); `uv` lies in the domain of the Surface of
/// that Face. Established by whoever makes the place, from a flattening or from a point the user picked.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePlace {
    /// The Face: the index of its reference among the Faces of the placement.
    pub face: u32,
    /// The parameters on the Face's Surface; on a Face that winds around its Surface, within the main turn.
    pub uv: Vec2,
}

/// The place of a point of a Surface Sketch on its Faces: where its image on the main turn lies, and the turn it lies
/// on.
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointPlace {
    /// Where the point of the main turn lies on the Faces.
    pub place: SurfacePlace,
    /// The turn: the point is that of the main turn moved by Rᵗᵘʳⁿ, R the motion by which the flat goes around.
    pub turn: i32,
}
