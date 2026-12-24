//! Where a point of a Surface Sketch lies on its Faces: the Face, the parameters on its Surface and the turn. A Surface
//! Sketch is a planar sketch on the flattening of its Faces; the places are its memory of them, so that its points
//! stay where they were on the Faces when the Faces change and the flat is laid out anew.
//!
//! **The Faces as the sketch sees them** ([`FacesLaidFlat`]): the feature hands them over with every regeneration, as
//! it hands over the frame, and the sketch keeps those of its last solve. From them it takes R (the motion by which
//! the flat goes around), the place of every point, the point of a place carried from other Faces, and the metric in
//! which it measures its lengths.
//!
//! **Carrying** ([`Sketch::laid_on`]): with p the position of a point and k its turn, q = R_old⁻ᵏ(p) is where it lay
//! on the old main turn. Its place gives the point q′ on the new main turn; of q′, R_new(q′) and R_new⁻¹(q′) the one
//! nearest q is taken, and R_newᵏ of it is the start value of the next solve. The main turn lies at the origin before
//! and after the change, so q and its new counterpart lie close even where R changed much. A point without a place
//! (beyond the reach of the old flat) or whose place has no point on the new Faces keeps its position, as in every
//! planar sketch; so does every point of a derivation, which the derivation places anew. A copy of a point on another
//! turn has no place of its own: it starts at its original moved by R_newᵏ.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::Arc;

use pm_geometric_algorithms::Turns;
use pm_geometry::{CarriedParameters, Frame, PlaneMetric};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Motion2, Vec2, Vec3, compare_with_tolerance};

use crate::entity::TurnCopy;
use crate::id::SketchPointId;
use crate::sketch::Sketch;

/// A place on the Faces of a Surface Sketch: the Face and the parameters on its Surface, in the form in which they are
/// carried to a Surface that replaces it ([`CarriedParameters`]). The origin of the sketch is one; a point of the
/// sketch has one together with its turn ([`PointPlace`]).
///
/// Invariant: `face` is the index of a reference among the Faces of the placement of the sketch, as its feature lists
/// them (a Face split upstream: any of its pieces, the one that holds the parameters); the parameters lie in the domain
/// of the Surface of that Face. Established by whoever makes the place, from a flattening or from a point the user
/// picked.
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePlace {
    /// The Face: the index of its reference among the Faces of the placement.
    pub face: u32,
    /// The parameters on the Face's Surface; on a Face that winds around its Surface, within the main turn.
    pub parameters: CarriedParameters,
}

/// The place of a point of a Surface Sketch on its Faces: where its image on the main turn lies, and the turn it lies
/// on.
///
/// # Cost
/// 80 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointPlace {
    /// Where the point of the main turn lies on the Faces.
    pub place: SurfacePlace,
    /// The turn: the point is that of the main turn moved by Rᵗᵘʳⁿ, R the motion by which the flat goes around.
    pub turn: i32,
}

/// The Faces of a Surface Sketch laid flat, as the sketch asks them. Implemented by the feature that places the
/// sketch; the sketch holds them as data, as it holds its frame.
pub trait FacesLaidFlat: fmt::Debug + Send + Sync {
    /// How the flat goes around: R, with a rotation also its centre and its angle unrolled; [`Turns::None`] where it
    /// does not.
    fn turns(&self) -> Turns;

    /// The place on the Faces of the point `p` of the flat: on the Face whose image holds it, or beyond every Face on
    /// the Surface of the nearest, where it continues; none where the Faces have no place for it (beyond the reach of
    /// the flat).
    fn place_of(&self, p: Vec2) -> Option<PointPlace>;

    /// The point of the main turn of the flat at `place`, a place taken on the Faces these replace (or on these), with
    /// its parameters carried to their Surfaces ([`pm_geometry::Surface::parameters_of`]); none where the Faces have
    /// no point there (the Face of the place is gone, or its parameters lie beyond what the flat lays out).
    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2>;

    /// The metric of the sketch on these Faces and beyond them, in which the sketch measures every length it holds: on
    /// the Faces their own, so that the length of a segment of the flat is that of its image on the Faces; beyond them
    /// (outside the Faces, over a hole, beyond the cut) the flat's own. None where it is the flat's own everywhere, as
    /// on Faces that unroll without strain.
    fn metric(&self) -> Option<Arc<dyn PlaneMetric>>;
}

/// What a Surface Sketch knows of its Faces: those of its last solve, or, in a sketch restored from its content until
/// its feature hands its Faces over, the places of its points and R as the content keeps them.
///
/// # Cost
/// 24 bytes inline, what it points to shared between the versions of a sketch; the kept places 80 bytes per point
/// on the heap, with the nodes of the map.
#[derive(Clone, Debug)]
pub(crate) enum FacesMemory {
    /// The Faces of the last solve, as the feature handed them over.
    Laid(Arc<dyn FacesLaidFlat>),
    /// The places of the points and R, as the content kept them.
    Kept(Arc<KeptPlaces>),
}

/// The places of the points of a Surface Sketch and R, as its content kept them.
///
/// Invariant: every point with a place is a point of the user of the sketch. Established by
/// [`Sketch::from_content`].
#[derive(Debug)]
pub(crate) struct KeptPlaces {
    /// R of the Faces the places were taken on.
    pub(crate) turn_motion: Option<Motion2>,
    /// The place of every point that had one, by point.
    pub(crate) places: BTreeMap<SketchPointId, PointPlace>,
}

impl Sketch {
    /// The Faces of a Surface Sketch as its feature handed them over with its last regeneration; none in every other
    /// sketch and in a Surface Sketch restored from its content before its feature handed them over.
    pub fn faces_laid_flat(&self) -> Option<&Arc<dyn FacesLaidFlat>> {
        match self.faces_memory()? {
            FacesMemory::Laid(faces) => Some(faces),
            FacesMemory::Kept(_) => None,
        }
    }

    /// How the flat of a Surface Sketch goes around, as its Faces laid flat give it; [`Turns::None`] in every other
    /// sketch and in a Surface Sketch restored from its content before its feature handed its Faces over.
    pub fn turns(&self) -> Turns {
        self.faces_laid_flat().map_or(Turns::None, |faces| faces.turns())
    }

    /// The metric of the sketch, in which it measures every length it holds: that of its Faces laid flat
    /// ([`FacesLaidFlat::metric`]); none where it is the flat's own everywhere: in every sketch but a Surface Sketch on
    /// Faces that do not unroll without strain, and in a Surface Sketch restored from its content before its feature
    /// handed its Faces over.
    ///
    /// # Cost
    /// One [`FacesLaidFlat::metric`].
    pub(crate) fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        self.faces_laid_flat()?.metric()
    }

    /// R of a Surface Sketch: the motion by which its flat goes around, none where it does not or in every other
    /// sketch.
    pub fn turn_motion(&self) -> Option<Motion2> {
        match self.faces_memory()? {
            FacesMemory::Laid(faces) => faces.turns().motion(),
            FacesMemory::Kept(kept) => kept.turn_motion,
        }
    }

    /// The place on its Faces of the point `id` of a Surface Sketch; none in every other sketch, for the origin, whose
    /// place the feature keeps, for a point of a derivation, which the derivation places, for a copy on another turn
    /// and a point of an instance of a pattern, which follow their originals, and for a point the Faces have no place
    /// for.
    ///
    /// # Preconditions
    /// `id` is a point of the sketch.
    ///
    /// # Cost
    /// One [`FacesLaidFlat::place_of`], or a lookup in what the content kept.
    pub fn place_of_point(&self, id: SketchPointId) -> Option<PointPlace> {
        let memory = self.faces_memory()?;
        if self.is_held(id) {
            return None;
        }
        match memory {
            FacesMemory::Laid(faces) => faces.place_of(self.point(id).position.xy()),
            FacesMemory::Kept(kept) => kept.places.get(&id).copied(),
        }
    }

    /// The Surface Sketch laid on the Faces `faces` in the frame `frame`, as its feature lays it at every regeneration:
    /// every point that has a place on the Faces of the last solve carried to its place on `faces` (module doc), as
    /// the start value of the next solve, which the caller runs with the derivations brought up to date. Where the
    /// Faces did not change, every point stays where it is.
    ///
    /// # Preconditions
    /// The sketch is a Surface Sketch; `frame` is right-handed.
    ///
    /// # Cost
    /// Per point a [`FacesLaidFlat::place_of`] on the old Faces and a [`FacesLaidFlat::point_at`] on `faces`.
    pub fn laid_on(&self, frame: Frame, faces: Arc<dyn FacesLaidFlat>) -> Sketch {
        assert!(self.boundary().is_some(), "only a Surface Sketch is laid on Faces");
        let old = self.turn_motion();
        let new = faces.turns().motion();
        let power = |motion: Option<Motion2>, k: i32| motion.map_or(Motion2::IDENTITY, |r| r.power(k));
        let mut moved = Vec::new();
        for (id, point) in self.points() {
            let Some(place) = self.place_of_point(id) else {
                continue;
            };
            let Some(carried) = faces.point_at(&place.place) else {
                continue;
            };
            let p = Vec2::new(point.position.x, point.position.y);
            let q = power(old, -place.turn).apply(p);
            let candidates = match new {
                None => vec![carried],
                Some(r) => vec![carried, r.apply(carried), r.inverse().apply(carried)],
            };
            let mut nearest = carried;
            for candidate in candidates {
                match compare_with_tolerance((candidate - q).length(), (nearest - q).length(), LINEAR_RESOLUTION) {
                    Comparison::Less => nearest = candidate,
                    // Halfway between two copies: the earlier, the carried point before its copies.
                    Comparison::Within | Comparison::Greater => {}
                }
            }
            let start = power(new, place.turn).apply(nearest);
            moved.push((id, Vec3::new(start.x, start.y, 0.0)));
        }
        let mut sketch = self.with_frame(frame);
        for (id, position) in moved {
            sketch.set_position(id, position);
        }
        if let Some(r) = new {
            let copies: Vec<(SketchPointId, TurnCopy<SketchPointId>)> =
                sketch.points().filter_map(|(id, p)| p.copy.map(|c| (id, c))).collect();
            for (id, copy) in copies {
                let original = sketch.point(copy.of).position;
                let start = r.power(copy.turn).apply(Vec2::new(original.x, original.y));
                sketch.set_position(id, Vec3::new(start.x, start.y, 0.0));
            }
        }
        let repeated: Vec<SketchPointId> = sketch
            .points()
            .filter(|(_, p)| p.instance.is_some())
            .map(|(id, _)| id)
            .collect();
        sketch.place_images(repeated, self);
        sketch.set_faces_memory(FacesMemory::Laid(faces));
        sketch
    }
}
