//! The state after a feature: the world with all bodies, their order, the index of names, the solved sketches, the
//! construction planes, the construction points and the construction curves.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_cache::Cache;
use pm_errors::{Bug, BugKind};
use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, Frame};
use pm_naming::{EntityKind, Evidence, Locator, Name, Relation};
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Range, Transform, Vec3, compare_exact, equal_exact};
use pm_sketch::{
    CurveOnFaces, EntityId, Region, RegionGap, Sketch, SketchError, SketchObject, SketchPath, SketchPiece,
    SketchRegions, SketchSpace,
};
use pm_topology::{BodyId, BodyKind, World};
use pm_trace::Module;

use crate::curves::CurveEntry;
use crate::drivers::renamed_in;
use crate::edge_piece::CutEdges;
use crate::error::{FeatureError, FeatureWarning};
use crate::freeform::FreeformFeatureReport;
use crate::index::{IndexEntry, NameIndex};
use crate::optimization::OptimizationReport;
use crate::plane_choice::{BasePlane, PlanePlace};
use crate::reference::Located;
use crate::sketch_piece::CutCurves;
use crate::surface_placement::{ImagePiece, SurfacePlacement};
use crate::surface_regions::SurfaceRegions;
use crate::thread::ThreadEntry;

/// Where a sketch lies in space: by its frame (a sketch in a plane or in space), or on its Faces (a Surface Sketch).
/// The one place that puts the points and curves of a sketch into space, for the sketches of a state
/// ([`SketchEntry::place`]) and for a sketch being edited.
///
/// # Cost
/// A reference, `Copy`.
#[derive(Clone, Copy, Debug)]
pub enum SketchPlace<'a> {
    /// The frame, which carries the coordinates of the sketch into the world.
    Frame(&'a Frame),
    /// The Faces laid flat: a point (x, y) of the sketch lies on the Faces where the flat puts it.
    Faces(&'a SurfacePlacement),
}

/// A sketch where its feature places it: in its frame, with the Faces laid flat that place it if it lies on Faces (a
/// Surface Sketch).
pub type PlacedSketch = (Sketch, Option<Arc<SurfacePlacement>>);

impl<'a> SketchPlace<'a> {
    /// The place of a sketch in `frame`, on the Faces `faces` where it is a Surface Sketch.
    pub fn of(frame: &'a Frame, faces: Option<&'a SurfacePlacement>) -> SketchPlace<'a> {
        match faces {
            None => SketchPlace::Frame(frame),
            Some(faces) => SketchPlace::Faces(faces),
        }
    }

    /// The map of the coordinates of the sketch into the world: its frame; none on Faces, which no frame carries.
    /// Whatever takes a sketch through its frame (its plane, its normal, its geometry moved as a whole) refuses a
    /// sketch without one.
    ///
    /// # Cost
    /// O(1).
    pub fn to_world(self) -> Option<Transform> {
        match self {
            SketchPlace::Frame(frame) => Some(frame.to_world()),
            SketchPlace::Faces(_) => None,
        }
    }

    /// The point `p` of the coordinates of the sketch in space: moved by the frame of a sketch in a plane or in space;
    /// on the Faces of a Surface Sketch its image there, none where it lies beyond them. The one place that puts a point
    /// of a sketch into space.
    ///
    /// # Cost
    /// O(1) through a frame; [`SurfacePlacement::point`] on Faces.
    pub fn point_in_space(self, p: Vec3) -> Option<Vec3> {
        match self {
            SketchPlace::Frame(frame) => Some(frame.to_world().apply_point(p)),
            SketchPlace::Faces(faces) => faces.point(p.xy()).map(|(at, _)| at),
        }
    }

    /// The curve `curve` of the sketch over [t0, t1] in space, in pieces with their ranges: the curve moved by the
    /// frame of a sketch in a plane or in space, one piece over the whole range; on the Faces of a Surface Sketch the
    /// pieces of its image ([`SurfacePlacement::curve_image`]), none of what lies beyond them; of a fixed curve converted
    /// from a Curve on the Faces, that Curve (`on_faces`). The one place that puts a curve of a sketch into space.
    ///
    /// # Parameters
    /// - `curve`: the curve, in the coordinates of the sketch.
    /// - `on_faces`: the Curve on the Faces the curve was converted from ([`pm_sketch::EntityGeometry::curve_on_faces`]
    ///   of its entity), none for every other curve; only a Surface Sketch has one.
    /// - `t0`, `t1`: the range.
    ///
    /// # Returns
    /// The pieces in space in the order along the curve, each with its range.
    ///
    /// # Errors
    /// Those of [`SurfacePlacement::curve_image`].
    ///
    /// # Preconditions
    /// t0 < t1; the curve is one of the sketch, in its coordinates; `on_faces` is the one of its entity.
    ///
    /// # Cost
    /// A clone of the curve through a frame; [`SurfacePlacement::curve_image`] on Faces.
    pub fn curve_in_space(
        self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
    ) -> Result<Vec<RangedCurve>, FeatureError> {
        Ok(self.placed_curve(curve, on_faces, t0, t1)?.pieces)
    }

    /// The curve `curve` of the sketch over [t0, t1] in space with a point on it for a label: the pieces of
    /// [`SketchPlace::curve_in_space`], and the point of them at the middle of what lies in space, by the parameter of
    /// the curve of the sketch. In a frame that is the image of the point at (t0 + t1)/2; on the Faces of a Surface
    /// Sketch the point of the image at half of the parameter its pieces cover, which is a point of the image also
    /// where the curve runs on the boundary of the Faces or leaves them.
    ///
    /// # Parameters
    /// As for [`SketchPlace::curve_in_space`].
    ///
    /// # Returns
    /// The pieces and the point; no point where there is no piece.
    ///
    /// # Errors
    /// Those of [`SketchPlace::curve_in_space`].
    ///
    /// # Preconditions
    /// As for [`SketchPlace::curve_in_space`].
    ///
    /// # Cost
    /// That of [`SketchPlace::curve_in_space`] and one evaluation of a curve.
    pub fn placed_curve(
        self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
    ) -> Result<PlacedCurve, FeatureError> {
        match self {
            SketchPlace::Frame(frame) => {
                let to_world = frame.to_world();
                Ok(PlacedCurve {
                    pieces: vec![(curve.transformed(&to_world), t0, t1)],
                    middle: Some(to_world.apply_point(curve.eval(Range::new(t0, t1).middle()))),
                })
            }
            SketchPlace::Faces(faces) => {
                let image = faces.curve_image(curve, on_faces, t0, t1)?;
                let middle = middle_of_image(&image);
                Ok(PlacedCurve {
                    pieces: image
                        .into_iter()
                        .map(|piece| (piece.curve, piece.t0, piece.t1))
                        .collect(),
                    middle,
                })
            }
        }
    }

    /// The box in `frame` (a transform from the world into the coordinates of the box) of the curves `curves` of the
    /// sketch, each with the Curve on the Faces it was converted from and its range, in space
    /// ([`SketchPlace::curve_in_space`]); none where an image cannot be formed.
    ///
    /// # Cost
    /// That of [`SketchPlace::curve_in_space`] and a box per piece.
    pub(crate) fn box_of_curves<'c>(
        self,
        curves: impl IntoIterator<Item = (&'c Curve, Option<&'c CurveOnFaces>, f64, f64)>,
        frame: &Transform,
    ) -> Option<Box3> {
        let mut found = Box3::empty();
        for (curve, on_faces, t0, t1) in curves {
            for (piece, a, b) in self.curve_in_space(curve, on_faces, t0, t1).ok()? {
                found = found.union(&piece.transformed(frame).bounding_box(a, b));
            }
        }
        Some(found)
    }

    /// The curve `curve` of the sketch over [t0, t1] in space taken whole, for whoever takes a curve whole (a path, a
    /// guide, Convert, Pierce): as [`SketchPlace::curve_in_space`], in pieces in the order along the curve, but on the
    /// Faces of a Surface Sketch only where the pieces of its image cover the whole range, a chain of Curves across the
    /// Edges it crosses.
    ///
    /// # Errors
    /// Those of [`SketchPlace::curve_in_space`]; [`SketchError::LeavesFaces`] with `name` where the image on the Faces
    /// does not cover the whole curve.
    ///
    /// # Preconditions
    /// As for [`SketchPlace::curve_in_space`].
    ///
    /// # Cost
    /// That of [`SketchPlace::curve_in_space`].
    pub fn whole_image(
        self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
        name: &Name,
    ) -> Result<Vec<RangedCurve>, FeatureError> {
        let faces = match self {
            SketchPlace::Frame(frame) => return Ok(vec![(curve.transformed(&frame.to_world()), t0, t1)]),
            SketchPlace::Faces(faces) => faces,
        };
        let pieces = faces.curve_image(curve, on_faces, t0, t1)?;
        if !Range::new(t0, t1).covered_by(pieces.iter().map(|p| p.range)) {
            return Err(FeatureError::Sketch(SketchError::LeavesFaces(name.clone())));
        }
        Ok(pieces.into_iter().map(|p: ImagePiece| (p.curve, p.t0, p.t1)).collect())
    }

    /// The curve `curve` of the sketch over [t0, t1] in space as one Curve, for whoever takes it whole: its image
    /// ([`SketchPlace::whole_image`]) where that is one piece; none where the image on the Faces of a Surface Sketch is
    /// a chain of Curves across Edges, which is no one Curve.
    ///
    /// # Errors
    /// Those of [`SketchPlace::whole_image`].
    ///
    /// # Preconditions
    /// As for [`SketchPlace::curve_in_space`].
    ///
    /// # Cost
    /// That of [`SketchPlace::curve_in_space`].
    pub fn whole_curve_in_space(
        self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
        name: &Name,
    ) -> Result<Option<RangedCurve>, FeatureError> {
        let mut pieces = self.whole_image(curve, on_faces, t0, t1, name)?;
        Ok(match pieces.len() {
            1 => pieces.pop(),
            _ => None,
        })
    }

    /// The whole image of an entity interval in the direction in which a path or contour traverses it.
    /// Both the order of the pieces and the travel along each piece follow `reversed`.
    ///
    /// # Preconditions
    /// The interval belongs to the entity `name` of `sketch` in this place.
    ///
    /// # Errors
    /// Those of [`SketchPlace::whole_image`].
    pub(crate) fn directed_image(
        self,
        sketch: &Sketch,
        name: &Name,
        curve: &Curve,
        t0: f64,
        t1: f64,
        reversed: bool,
    ) -> Result<impl Iterator<Item = ChainPiece>, FeatureError> {
        let mut image = self.whole_image(curve, sketch.curve_on_faces(name), t0, t1, name)?;
        if reversed {
            image.reverse();
        }
        Ok(image
            .into_iter()
            .map(move |(curve, a, b)| ChainPiece::new(curve, a, b, reversed)))
    }

    /// The path `path` of the sketch `sketch` in space, for a sweep and the guide of a loft: moved by the frame of a
    /// sketch in a plane or in space; on the Faces of a Surface Sketch the image of each of its pieces taken whole
    /// ([`SketchPlace::whole_image`], with the Curve on the Faces its entity was converted from) in the direction of
    /// travel, every piece of an image named after its entity, with the axis its curve turns about
    /// ([`Curve::turning_axis`]) as its direction, and the point where it starts as a corner (none for a closed path of
    /// one piece, as for a closed entity alone).
    ///
    /// # Errors
    /// Those of [`SketchPlace::whole_image`], naming the entity whose image is not whole.
    ///
    /// # Preconditions
    /// `path` is a path of `sketch`, in its coordinates; this is the place of `sketch`.
    ///
    /// # Cost
    /// A clone of every curve through a frame; on Faces a lookup of every entity and the image of every piece.
    pub fn path_in_space(self, path: &SketchPath, sketch: &Sketch) -> Result<SketchPath, FeatureError> {
        if let SketchPlace::Frame(frame) = self {
            return Ok(path.transformed(&frame.to_world()));
        }
        let (mut pieces, mut entities) = (Vec::new(), Vec::new());
        for (piece, name) in path.chain.pieces().iter().zip(&path.entities) {
            let image = self.directed_image(sketch, name, &piece.curve, piece.t0, piece.t1, piece.reversed)?;
            for part in image {
                entities.push(name.clone());
                pieces.push(part);
            }
        }
        Ok(SketchPath::in_space(
            CurveChain::new(pieces, path.chain.is_closed()),
            entities,
        ))
    }
}

/// A curve in space with the range of its parameter that is meant, from its start to its end.
pub(crate) type RangedCurve = (Curve, f64, f64);

/// A curve of a sketch put into space ([`SketchPlace::placed_curve`]).
///
/// Invariant: `middle` is a point of one of the `pieces`, none exactly where there is no piece. Established by
/// [`SketchPlace::placed_curve`].
///
/// # Cost
/// A curve with its range per piece and a point.
#[derive(Clone, Debug)]
pub struct PlacedCurve {
    /// The pieces in space in the order along the curve of the sketch, each with its range.
    pub pieces: Vec<(Curve, f64, f64)>,
    /// The point at the middle of what lies in space.
    pub middle: Option<Vec3>,
}

/// The point of the image `image` at half of the parameter of the curve of the flat its pieces cover, in their order;
/// none for no pieces.
fn middle_of_image(image: &[ImagePiece]) -> Option<Vec3> {
    let covered = |piece: &ImagePiece| piece.range.1 - piece.range.0;
    let half = image.iter().map(covered).sum::<f64>() / 2.0;
    let mut before = 0.0;
    for piece in image {
        // The running sum ends at the sum itself, so a piece reaches its half.
        let after = before + covered(piece);
        if compare_exact(
            after,
            half,
            "a running sum against half of the sum of the same terms in the same order",
        ) != Ordering::Less
        {
            return Some(piece.point_at(piece.range.0 + (half - before)));
        }
        before = after;
    }
    None
}

/// A solved sketch in a state, with its regions and the pieces of its curves, and for a Surface Sketch its Faces laid
/// flat.
///
/// Invariant: `sketch` is solved and its name is `name`; `regions` are the regions of `sketch`, in its plane or for a
/// spatial sketch in the planes of its flat contours ([`Region::plane`]), sorted by name, none for a Surface Sketch,
/// with `gaps` why curves of a spatial sketch bound none; `pieces`, once formed, are the pieces of the curves of `sketch`
/// ([`Sketch::pieces`]), which lie in its coordinates and so stay with a sketch moved to another frame; `faces` is
/// present exactly for a Surface Sketch ([`Sketch::boundary`]), its Faces laid flat, and the frame of `sketch` is
/// their frame, with `on_faces` its regions on them. Established by [`SketchEntry::new`] and
/// [`SketchEntry::on_faces`]; whoever changes the geometry of `sketch` makes a new entry.
///
/// # Cost
/// The sketch and its regions; the pieces are formed on first use ([`SketchEntry::pieces`]), so that a regeneration
/// that takes no piece does not pay for a second arrangement of the curves.
#[derive(Clone, Debug)]
pub struct SketchEntry {
    /// The name of the sketch feature, e.g. Sketch 1.
    pub name: Name,
    /// The solved sketch, in the frame the feature placed it in.
    pub sketch: Sketch,
    /// The regions with their names.
    pub regions: Vec<Region>,
    /// Why curves of a spatial sketch bound no regions; empty for every other sketch.
    pub gaps: Vec<RegionGap>,
    /// The pieces of the curves, by entity and along it, or why they cannot be formed; formed on first use.
    pieces: Cache<Result<Vec<SketchPiece>, SketchError>>,
    /// The Faces of a Surface Sketch laid flat; none for every other sketch.
    faces: Option<Arc<SurfacePlacement>>,
    /// The regions of a Surface Sketch on its Faces; none for every other sketch.
    on_faces: Option<Arc<SurfaceRegions>>,
}

impl SketchEntry {
    /// The entry of the solved sketch `sketch` of the sketch feature `name` with its regions; its pieces are formed
    /// on first use.
    ///
    /// # Preconditions
    /// `sketch` is solved; `regions` are its regions, sorted by name.
    ///
    /// # Cost
    /// O(1) besides the moves.
    pub fn new(name: Name, sketch: Sketch, regions: Vec<Region>) -> SketchEntry {
        SketchEntry {
            name,
            sketch,
            regions,
            gaps: Vec::new(),
            pieces: Cache::new(),
            faces: None,
            on_faces: None,
        }
    }

    /// The entry of the solved sketch `sketch` of the sketch feature `name` with the regions it has and why curves of it
    /// have none ([`Sketch::regions_with_gaps`]).
    ///
    /// # Preconditions
    /// `sketch` is solved and no Surface Sketch.
    ///
    /// # Errors
    /// That of the regions of a planar sketch.
    ///
    /// # Cost
    /// The regions of the sketch.
    pub fn with_its_regions(name: Name, sketch: Sketch) -> Result<SketchEntry, SketchError> {
        let SketchRegions { regions, gaps } = sketch.regions_with_gaps()?;
        Ok(SketchEntry {
            gaps,
            ..SketchEntry::new(name, sketch, regions)
        })
    }

    /// The sketch in whose plane a profile of the regions `regions` and the entities `entities` of this sketch lies, as
    /// an entry of its own: none where that is this sketch (a planar one, a Surface Sketch) or where the profile has
    /// no regions; for regions of a spatial sketch the sketch laid into their plane ([`Sketch::in_plane_of`]). Every
    /// feature that takes regions asks this one place and then works as on a planar sketch.
    ///
    /// # Errors
    /// Those of [`Sketch::in_plane_of`].
    ///
    /// # Cost
    /// O(1) for a sketch in a plane, else that of [`Sketch::in_plane_of`].
    pub(crate) fn in_plane_of(
        &self,
        regions: &[Name],
        entities: &[EntityId],
    ) -> Result<Option<SketchEntry>, SketchError> {
        if self.sketch.space() == SketchSpace::Planar || regions.is_empty() {
            return Ok(None);
        }
        let laid = self.sketch.in_plane_of(&self.regions, regions, entities)?;
        let of_plane = laid.regions()?;
        Ok(Some(SketchEntry::new(self.name.clone(), laid, of_plane)))
    }

    /// The motion that carries the coordinates of the loops of `region`, a region of this sketch, into the world.
    ///
    /// # Cost
    /// O(1).
    pub fn region_to_world(&self, region: &Region) -> Transform {
        region.plane.to_world().then(&self.sketch.frame().to_world())
    }

    /// Whether a feature made of `region` alone, a region of this sketch, starts out reversed (its `flip`) so that it
    /// goes the way a user expects: never for a sketch in a plane, whose normal the user chose. A region of a spatial
    /// sketch has a normal that serves its name, not the user; from it the feature goes up, to the side of +z of the
    /// world. Where the plane stands upright, within the linear resolution over the region, neither side is up: then
    /// to the side a sketch on the nearest base plane faces ([`BasePlane::nearest`]). It is asked once, when the
    /// feature is made, and stored there: a region that tilts later does not turn the feature over.
    ///
    /// # Cost
    /// O(1).
    pub fn starts_reversed(&self, region: &Region) -> bool {
        if self.sketch.space() == SketchSpace::Planar {
            return false;
        }
        let normal = self.region_to_world(region).apply_direction(Vec3::Z);
        match normal.side_within(Vec3::Z, region.bounding_box.diagonal(), LINEAR_RESOLUTION) {
            Comparison::Greater => false,
            Comparison::Less => true,
            Comparison::Within => {
                let faced = BasePlane::nearest(normal).normal();
                match normal.side_within(faced, region.bounding_box.diagonal(), LINEAR_RESOLUTION) {
                    Comparison::Greater => false,
                    Comparison::Less => true,
                    Comparison::Within => unreachable!("the normal of the nearest base plane is not across a normal"),
                }
            }
        }
    }

    /// The entry of a Surface Sketch: this one with the Faces it lies on, laid flat, and its regions on them.
    ///
    /// # Preconditions
    /// The sketch is a Surface Sketch ([`Sketch::boundary`]) in the frame of `faces`, without regions in its plane;
    /// `regions` are its regions on `faces`.
    ///
    /// # Cost
    /// O(1).
    pub fn on_faces(self, faces: Arc<SurfacePlacement>, regions: SurfaceRegions) -> SketchEntry {
        assert!(self.sketch.boundary().is_some(), "only a Surface Sketch lies on Faces");
        assert!(
            self.regions.is_empty(),
            "the regions of a Surface Sketch lie on its Faces, not in its plane"
        );
        SketchEntry {
            faces: Some(faces),
            on_faces: Some(Arc::new(regions)),
            ..self
        }
    }

    /// The regions of a Surface Sketch on its Faces; none for a sketch in a plane or in space.
    pub fn regions_on_faces(&self) -> Option<&SurfaceRegions> {
        self.on_faces.as_deref()
    }

    /// The number of regions of the sketch: in its plane, or on the Faces of a Surface Sketch. A region is found by its
    /// index among them ([`Located::Region`]).
    pub fn region_count(&self) -> usize {
        self.on_faces
            .as_ref()
            .map_or(self.regions.len(), |regions| regions.regions().len())
    }

    /// The name of the region `r` of the sketch, in its plane or on its Faces.
    ///
    /// # Preconditions
    /// `r` is below [`SketchEntry::region_count`].
    pub fn region_name(&self, r: usize) -> &Name {
        match &self.on_faces {
            Some(regions) => &regions.regions()[r].name,
            None => &self.regions[r].name,
        }
    }

    /// The Faces a Surface Sketch lies on, laid flat; none for a sketch in a plane or in space. Whatever places the
    /// sketch in the world asks this first: a Surface Sketch is placed by its Faces, not by its frame.
    pub fn faces(&self) -> Option<&SurfacePlacement> {
        self.faces.as_deref()
    }

    /// Where the sketch lies in space: by its frame, or on the Faces of a Surface Sketch. Whatever puts the sketch's
    /// geometry into space asks this.
    ///
    /// # Cost
    /// O(1).
    pub fn place(&self) -> SketchPlace<'_> {
        SketchPlace::of(self.sketch.frame(), self.faces.as_deref())
    }

    /// The frame of the plane of a sketch in a plane; none for a sketch in space and for a Surface Sketch, which lie in
    /// no plane.
    ///
    /// # Cost
    /// O(1).
    pub fn plane(&self) -> Option<&Frame> {
        match (self.sketch.space(), &self.faces) {
            (SketchSpace::Planar, None) => Some(self.sketch.frame()),
            (SketchSpace::Spatial, _) | (SketchSpace::Planar, Some(_)) => None,
        }
    }

    /// The Faces a Surface Sketch lies on, laid flat, shared; none for a sketch in a plane or in space.
    ///
    /// # Cost
    /// O(1), a count of the share.
    pub fn faces_shared(&self) -> Option<Arc<SurfacePlacement>> {
        self.faces.clone()
    }

    /// The pieces into which the sketch cuts its own curves ([`Sketch::pieces`]), by entity and along it. In a state
    /// what lies outside the sketch cuts them further ([`State::sketch_pieces`]).
    ///
    /// # Errors
    /// The error of [`Sketch::pieces`]: the arrangement of the curves with the point entities cannot be formed.
    ///
    /// # Cost
    /// On the first call that of [`Sketch::pieces`], afterwards one atomic load (and a clone of the error).
    pub fn pieces(&self) -> Result<&[SketchPiece], SketchError> {
        match self.pieces.get_or_build(|| self.sketch.pieces()) {
            Ok(pieces) => Ok(pieces),
            Err(error) => Err(error.clone()),
        }
    }
}

/// A construction plane in a state: a plane of its own with a name, on which sketches lie and from which further
/// planes are offset like from a base plane or a planar face.
///
/// Invariant: `frame` is the frame of a sketch on the plane by the rule of [`crate::ChosenPlane::frame`], its z axis
/// the normal of the plane; `parallel_to_z` is the decision that rule took for it. Established by the plane feature.
///
/// # Cost
/// A name, a frame, a flag and a place, about 140 bytes, shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct PlaneEntry {
    /// The name of the plane feature, e.g. Plane 1.
    pub name: Name,
    /// The frame of the plane: z its normal, the origin the projection of the origin of the world onto it.
    pub frame: Frame,
    /// Whether the normal counts as parallel to Z, as decided when the plane was made from its source.
    ///
    /// A sketch on the plane with `flip` needs the decision again: on a tilted plane the x axis turns with the normal
    /// (Z × (−n)), on one parallel to Z it does not; the frame alone does not tell which rule gave its x axis, since on
    /// a plane parallel to Z and on a tilted one whose horizontal direction is X (a normal in the plane of Y and Z)
    /// both give X. Taking it over keeps a sketch on a plane at offset 0 exactly where the same sketch on the source
    /// lies, flipped or not.
    pub parallel_to_z: bool,
    /// Where the plane is drawn; none for a plane made of no object with a place (e.g. offset from a base plane), which
    /// is drawn about the origin of its frame as a base plane is.
    pub place: Option<PlanePlace>,
}

/// A construction point in a state: a point of its own with a name, through which construction planes pass as through
/// a vertex.
///
/// Invariant: `position` is finite. Established by the point feature.
///
/// # Cost
/// A name and a point, about 40 bytes, shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct PointEntry {
    /// The name of the point feature, e.g. ConstructionPoint 1.
    pub name: Name,
    /// Where it lies in the world.
    pub position: Vec3,
}

/// The state after a feature: all bodies in one world (one family of IDs), their order as the user sees it, the
/// index of the names, the sketches solved so far, the construction planes and points, the cosmetic threads and the
/// patterns and
/// mirrors whose copies take the looks of their originals.
///
/// A body is a body as the user sees it and always one connected piece. Bodies may touch and overlap; the invariants
/// of the topology hold within a body. Solids and sheets stand in the same list. Bodies that arise from a body take
/// its place in the list, among each other in the order of their names; never by geometry (e.g. the centre of mass),
/// which would swap the order as soon as a parameter changes.
///
/// Invariants: `bodies` holds every body of `world` exactly once; `index` holds exactly the faces, edges and vertices
/// of `world` under the roots of their names; no two faces, edges, vertices or bodies carry the same name; every sketch
/// name occurs once in `sketches`, every plane name once in `planes`, every point name once in `points`, every curve
/// name once in `curves`, every creator at most once in `threads` and every feature at most once in `propagating`, each
/// in the order of their features; `features` names every feature that made the state once, in their order; `cut_edges`
/// and `cut_curves`, once formed, hold the pieces of the edges of `world` and of the curves of `sketches` as the other
/// fields are, `cut_curves` one entry per sketch. Established by [`State::empty`], by the naming at the end of every
/// feature, and for the pieces by every method that changes what they are formed from, which drops them.
///
/// # Cost
/// The world (seven arenas, clone O(1)), 4 bytes per body, the index (clone O(1)), a pointer per sketch, per plane, per
/// point and per curve, per thread and a name per feature and per propagating feature; once asked for, the pieces of
/// the edges and of the curves that are cut. Cloning is O(bodies + sketches + planes + points + curves + threads +
/// features) pointers and IDs.
#[derive(Clone, Debug)]
pub struct State {
    world: World,
    bodies: Vec<BodyId>,
    index: NameIndex,
    sketches: Vec<Arc<SketchEntry>>,
    planes: Vec<Arc<PlaneEntry>>,
    points: Vec<Arc<PointEntry>>,
    curves: Vec<Arc<CurveEntry>>,
    threads: Vec<Arc<ThreadEntry>>,
    /// The features that made this state, in their order, the one that is making it last.
    features: Vec<Name>,
    /// The pieces of the edges that something cuts, formed on first use.
    cut_edges: Cache<Arc<CutEdges>>,
    /// The pieces of the curves of every sketch, in the order of `sketches`, those of each formed on first use.
    cut_curves: Cache<Arc<[Cache<CutCurves>]>>,
    /// The patterns and mirrors so far whose copies take the looks of their originals, in the order of the features.
    propagating: Vec<Name>,
    /// What the feature that made this state said about it; nothing of the features before it.
    warnings: Vec<FeatureWarning>,
    /// What the Freeform that made this state reports for its page and its view; none where another feature made it.
    freeform: Option<Arc<FreeformFeatureReport>>,
    /// The result of the optimization that made this state, shared across undo and previews.
    optimization: Option<Arc<OptimizationReport>>,
    /// Whether every lookup of the index is checked against relating to every object ([`State::set_index_check`]).
    checks_index: bool,
}

impl State {
    /// The empty state before the first feature, on a new family of IDs. Fills a gap: a part needs the input of its
    /// first feature. The check of the index ([`State::set_index_check`]) is on in the tests of this crate and in the
    /// comparison run of the special cases (the feature `verify-special-cases`), off otherwise.
    pub fn empty() -> State {
        State {
            world: World::new(),
            bodies: Vec::new(),
            index: NameIndex::new(),
            sketches: Vec::new(),
            planes: Vec::new(),
            points: Vec::new(),
            curves: Vec::new(),
            threads: Vec::new(),
            features: Vec::new(),
            cut_edges: Cache::new(),
            cut_curves: Cache::new(),
            propagating: Vec::new(),
            warnings: Vec::new(),
            freeform: None,
            optimization: None,
            checks_index: cfg!(any(test, feature = "verify-special-cases")),
        }
    }

    /// What the feature that made this state said about it.
    pub fn warnings(&self) -> &[FeatureWarning] {
        &self.warnings
    }

    /// What the Freeform that made this state reports for its page and its view ([`crate::FreeformFeature`]); none
    /// where another feature made it.
    pub fn freeform(&self) -> Option<&FreeformFeatureReport> {
        self.freeform.as_deref()
    }

    /// Starts the state the feature `feature` makes with this state as its input: the feature is the last that made it,
    /// unless it is among them already (a seed that a pattern builds again), and it has said nothing about it yet: no
    /// warnings and no report.
    ///
    /// # Cost
    /// O(features).
    pub(crate) fn start_feature(&mut self, feature: &Name) {
        self.warnings.clear();
        self.freeform = None;
        self.optimization = None;
        if !self.features.contains(feature) {
            self.features.push(feature.clone());
            self.drop_pieces();
        }
    }

    /// The place of the feature `feature` among those that made this state; none for a feature that did not.
    ///
    /// # Cost
    /// O(features).
    pub(crate) fn order_of(&self, feature: &Name) -> Option<usize> {
        self.features.iter().position(|f| f == feature)
    }

    /// The pieces of the edges that something cuts, by edge ([`State::edge_pieces`]).
    ///
    /// # Cost
    /// On the first call after a change of the state that of forming them, afterwards one atomic load.
    pub(crate) fn cuts_of_edges(&self) -> &CutEdges {
        self.cut_edges.get_or_build(|| Arc::new(self.formed_edge_pieces()))
    }

    /// The pieces of the curves of the sketch `sketch` ([`State::sketch_pieces`]).
    ///
    /// # Preconditions
    /// The index is below the number of sketches.
    ///
    /// # Cost
    /// On the first call for the sketch after a change of the state that of forming them, afterwards two atomic loads.
    pub(crate) fn cuts_of_sketch(&self, sketch: u32) -> &CutCurves {
        let of_sketches = self
            .cut_curves
            .get_or_build(|| self.sketches.iter().map(|_| Cache::new()).collect());
        of_sketches[sketch as usize].get_or_build(|| self.formed_sketch_pieces(sketch))
    }

    /// Drops the pieces formed from the state as it was; every method that changes the world, the sketches, the names
    /// or the order of the features calls it.
    fn drop_pieces(&mut self) {
        self.cut_edges = Cache::new();
        self.cut_curves = Cache::new();
    }

    /// The structural fields and subdivision cage if an optimization made this state.
    ///
    /// # Cost
    /// O(1), without copying the fields.
    pub fn optimization(&self) -> Option<&OptimizationReport> {
        self.optimization.as_deref()
    }

    /// Retains the result with exactly the state holding its Body.
    pub(crate) fn set_optimization(&mut self, report: OptimizationReport) {
        self.optimization = Some(Arc::new(report));
    }

    /// Sets the report of the Freeform that makes this state.
    pub(crate) fn set_freeform(&mut self, report: FreeformFeatureReport) {
        self.freeform = Some(Arc::new(report));
    }

    /// Adds a warning of the feature that makes this state.
    pub(crate) fn warn(&mut self, warning: FeatureWarning) {
        self.warnings.push(warning);
    }

    /// The world with all bodies.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world, to write into while a feature regenerates.
    pub(crate) fn world_mut(&mut self) -> &mut World {
        self.drop_pieces();
        &mut self.world
    }

    /// The bodies, in the order the user sees them.
    pub fn bodies(&self) -> &[BodyId] {
        &self.bodies
    }

    /// Iterates over the Bodies of `kind` in the order of [`State::bodies`].
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None. With no matching Body the iterator is empty.
    ///
    /// # Cost
    /// One pass over the Bodies, without allocation.
    pub fn bodies_of(&self, kind: BodyKind) -> impl Iterator<Item = BodyId> + '_ {
        self.bodies
            .iter()
            .copied()
            .filter(move |&id| self.world.body(id).kind() == kind)
    }

    /// Replaces the order of the bodies, after naming.
    pub(crate) fn set_bodies(&mut self, bodies: Vec<BodyId>) {
        self.drop_pieces();
        self.bodies = bodies;
    }

    /// The index of the names of faces, edges and vertices.
    pub fn index(&self) -> &NameIndex {
        &self.index
    }

    /// The index, to update after naming.
    pub(crate) fn index_mut(&mut self) -> &mut NameIndex {
        self.drop_pieces();
        &mut self.index
    }

    /// The sketches solved so far, in the order of their features.
    pub fn sketches(&self) -> impl Iterator<Item = &SketchEntry> + '_ {
        self.sketches.iter().map(|s| &**s)
    }

    /// The solved sketch with this name, if there is one.
    ///
    /// # Cost
    /// O(sketches).
    pub fn sketch(&self, name: &Name) -> Option<&SketchEntry> {
        self.sketches.iter().find(|s| s.name == *name).map(|s| &**s)
    }

    /// The entry of the sketch with this index, shared.
    ///
    /// # Preconditions
    /// The index is below the number of sketches.
    pub(crate) fn shared_sketch(&self, index: u32) -> Arc<SketchEntry> {
        Arc::clone(&self.sketches[index as usize])
    }

    /// How far the entities that bound the region named `name` leave the plane they come nearest to, in mm, if that is
    /// why a spatial sketch of the state has it no longer: all of them are there and lie in no plane. None for every
    /// other name.
    ///
    /// # Cost
    /// The links of the name, O(sketches), and [`Sketch::deviation_from_plane`].
    pub(crate) fn off_plane(&self, name: &Name) -> Option<f64> {
        name.links().into_iter().find_map(|link| {
            let Evidence::Bounded(bounds) = &link.key().evidence else {
                return None;
            };
            let entry = self.sketch(link.feature())?;
            if entry.sketch.space() == SketchSpace::Planar {
                return None;
            }
            let mut entities: Vec<Name> = bounds.iter().map(|b| b.entity.clone()).collect();
            entities.dedup();
            entry.sketch.deviation_from_plane(&entities)
        })
    }

    /// The sketch with this index.
    ///
    /// # Preconditions
    /// The index is below the number of sketches.
    pub fn sketch_at(&self, index: u32) -> &SketchEntry {
        &self.sketches[index as usize]
    }

    /// Appends a solved sketch.
    ///
    /// # Preconditions
    /// No sketch of the state has its name.
    pub(crate) fn push_sketch(&mut self, entry: SketchEntry) {
        assert!(
            self.sketch(&entry.name).is_none(),
            "the sketch {} is solved once per state",
            entry.name.to_text()
        );
        self.drop_pieces();
        self.sketches.push(Arc::new(entry));
    }

    /// Moves the sketch named `name` by `motion`, a rigid motion or a reflection: its frame becomes the image of its
    /// frame, made right-handed again after a reflection ([`Frame::right_handed`]: the axes in the plane are the images,
    /// the normal the opposite of the image of the normal). The geometry in the plane of the sketch stays as it is, so
    /// everything the sketch places in space moves with it. Used for the copy of a feature of a pattern or a mirror.
    ///
    /// # Preconditions
    /// The state has a sketch named `name`, placed by its frame: a Surface Sketch lies on its Faces, which do not move
    /// with it.
    ///
    /// # Cost
    /// O(sketches) to find it and a clone of the sketch.
    pub(crate) fn move_sketch(&mut self, name: &Name, motion: &Transform) {
        self.drop_pieces();
        let entry = self
            .sketches
            .iter_mut()
            .find(|s| s.name == *name)
            .unwrap_or_else(|| panic!("the sketch {} to move is in the state", name.to_text()));
        assert!(
            entry.faces.is_none(),
            "the sketch {} to move lies in a frame, not on Faces",
            name.to_text()
        );
        let frame = entry.sketch.frame().transformed(motion).right_handed();
        let moved = SketchEntry {
            sketch: entry.sketch.with_frame(frame),
            ..(**entry).clone()
        };
        *entry = Arc::new(moved);
    }

    /// Renames variables of the part at once in the expressions the sketches keep. Nothing else of the state changes,
    /// so it stays the state its features give.
    ///
    /// # Parameters
    /// - `renames`: pairs (old name, new name).
    /// - `renamed`: the sketches renamed so far in other states of the part, each with what it became, so that states
    ///   that share a sketch share it afterwards; those of this state are added.
    ///
    /// # Cost
    /// O(constraints) per sketch no state before had, and a clone of each that names one of the variables.
    pub(crate) fn rename_variables(
        &mut self,
        renames: &[(&str, &str)],
        renamed: &mut Vec<(Arc<SketchEntry>, Arc<SketchEntry>)>,
    ) {
        for entry in &mut self.sketches {
            if let Some((_, became)) = renamed.iter().find(|(had, _)| Arc::ptr_eq(had, entry)) {
                *entry = became.clone();
                continue;
            }
            let became = match renamed_in(&entry.sketch, renames) {
                Some(sketch) => Arc::new(SketchEntry {
                    sketch,
                    ..(**entry).clone()
                }),
                None => entry.clone(),
            };
            renamed.push((entry.clone(), became.clone()));
            *entry = became;
        }
    }

    /// Solves the sketch named `name` again with other values of its dimensions, each by its name, for an instance of a
    /// pattern that varies them ([`Sketch::solved_with_values`]): the geometry derived from the model stays as it was
    /// derived, the regions are formed again; the pieces of its curves are formed again on first use.
    ///
    /// # Preconditions
    /// The state has a sketch named `name`.
    ///
    /// # Errors
    /// The error of the solve or of the regions.
    ///
    /// # Cost
    /// A solve of the sketch and its regions.
    pub(crate) fn solve_sketch_with(&mut self, name: &Name, values: &[(Name, f64)]) -> Result<(), SketchError> {
        self.drop_pieces();
        let entry = self
            .sketches
            .iter_mut()
            .find(|s| s.name == *name)
            .unwrap_or_else(|| panic!("the sketch {} to solve is in the state", name.to_text()));
        let sketch = entry.sketch.solved_with_values(values)?;
        *entry = Arc::new(SketchEntry::with_its_regions(name.clone(), sketch)?);
        Ok(())
    }

    /// Takes the sketches of `names` over from `other` as they are there, e.g. a sketch moved for a copy back to its
    /// place.
    ///
    /// # Preconditions
    /// Both states have a sketch of every name of `names`.
    ///
    /// # Cost
    /// O(sketches) per name.
    pub(crate) fn restore_sketches(&mut self, other: &State, names: &[Name]) {
        self.drop_pieces();
        for name in names {
            let original = other
                .sketches
                .iter()
                .find(|s| s.name == *name)
                .unwrap_or_else(|| panic!("the sketch {} to restore is in the other state", name.to_text()));
            let entry = self
                .sketches
                .iter_mut()
                .find(|s| s.name == *name)
                .unwrap_or_else(|| panic!("the sketch {} to restore is in the state", name.to_text()));
            *entry = Arc::clone(original);
        }
    }

    /// Whether the copies of the pattern or mirror `feature` take the looks of their originals (Propagate visual
    /// properties).
    ///
    /// # Cost
    /// O(such features).
    pub fn propagates(&self, feature: &Name) -> bool {
        self.propagating.contains(feature)
    }

    /// Notes that the copies of the pattern or mirror `feature` take the looks of their originals.
    pub(crate) fn propagate(&mut self, feature: Name) {
        if !self.propagates(&feature) {
            self.propagating.push(feature);
        }
    }

    /// The number of cosmetic threads.
    pub(crate) fn thread_count(&self) -> usize {
        self.threads.len()
    }

    /// Moves the cosmetic threads of the holes on `bodies` with them, after the bodies were moved by `motion` (a rigid
    /// motion or a reflection) keeping their names ([`ThreadEntry::moved_with`]).
    ///
    /// # Cost
    /// Per thread that of [`ThreadEntry::moved_with`]; an entry whose placements move is replaced.
    pub(crate) fn move_threads(&mut self, bodies: &[BodyId], motion: &Transform) {
        let moved: Vec<Option<ThreadEntry>> = self
            .threads
            .iter()
            .map(|entry| entry.moved_with(self, bodies, motion))
            .collect();
        for (slot, entry) in self.threads.iter_mut().zip(moved) {
            if let Some(entry) = entry {
                *slot = Arc::new(entry);
            }
        }
    }

    /// Drops the cosmetic threads after the first `count`, e.g. those a copy of a hole left.
    pub(crate) fn truncate_threads(&mut self, count: usize) {
        self.threads.truncate(count);
    }

    /// Puts `warnings` before the warnings of this state: those its feature gave before a part of it regenerated in
    /// a context of its own.
    pub(crate) fn prepend_warnings(&mut self, warnings: &[FeatureWarning]) {
        self.warnings.splice(0..0, warnings.iter().cloned());
    }

    /// The construction planes so far, in the order of their features.
    pub fn planes(&self) -> impl Iterator<Item = &PlaneEntry> + '_ {
        self.planes.iter().map(|p| &**p)
    }

    /// The construction plane with this name, if there is one.
    ///
    /// # Cost
    /// O(planes).
    pub fn plane(&self, name: &Name) -> Option<&PlaneEntry> {
        self.planes.iter().find(|p| p.name == *name).map(|p| &**p)
    }

    /// The construction plane with this index.
    ///
    /// # Preconditions
    /// The index is below the number of planes.
    pub fn plane_at(&self, index: u32) -> &PlaneEntry {
        &self.planes[index as usize]
    }

    /// Appends a construction plane.
    ///
    /// # Preconditions
    /// No plane of the state has its name.
    pub(crate) fn push_plane(&mut self, entry: PlaneEntry) {
        assert!(
            self.plane(&entry.name).is_none(),
            "the plane {} is made once per state",
            entry.name.to_text()
        );
        self.planes.push(Arc::new(entry));
    }

    /// The construction points so far, in the order of their features.
    pub fn points(&self) -> impl Iterator<Item = &PointEntry> + '_ {
        self.points.iter().map(|p| &**p)
    }

    /// The construction point with this index.
    ///
    /// # Preconditions
    /// The index is below the number of points.
    pub fn point_at(&self, index: u32) -> &PointEntry {
        &self.points[index as usize]
    }

    /// Appends a construction point.
    ///
    /// # Preconditions
    /// No point of the state has its name.
    pub(crate) fn push_point(&mut self, entry: PointEntry) {
        assert!(
            self.points.iter().all(|p| p.name != entry.name),
            "the point {} is made once per state",
            entry.name.to_text()
        );
        self.points.push(Arc::new(entry));
    }

    /// The construction curves so far, in the order of their features ([`State::curves`] reads them).
    pub(crate) fn curve_entries(&self) -> &[Arc<CurveEntry>] {
        &self.curves
    }

    /// Appends a construction curve.
    ///
    /// # Preconditions
    /// No curve of the state has its name.
    pub(crate) fn push_curve(&mut self, entry: CurveEntry) {
        assert!(
            self.curves.iter().all(|c| c.name() != entry.name()),
            "the curve {} is made once per state",
            entry.name().to_text()
        );
        self.curves.push(Arc::new(entry));
    }

    /// The cosmetic threads so far, in the order of the features that made them.
    pub fn threads(&self) -> impl Iterator<Item = &ThreadEntry> + '_ {
        self.threads.iter().map(|t| &**t)
    }

    /// Appends a cosmetic thread.
    ///
    /// # Preconditions
    /// No thread of the state has its creator: a feature makes at most one thread, and each copy of it one.
    pub(crate) fn push_thread(&mut self, entry: ThreadEntry) {
        assert!(
            self.threads.iter().all(|t| t.creator != entry.creator),
            "the feature {} makes one thread per state and copy",
            entry.creator.owner().to_text()
        );
        self.threads.push(Arc::new(entry));
    }

    /// Every object of the kind `kind` whose name the query of `name` admits ([`Name::query`]), which holds every
    /// object `name` relates to (not `Disjoint`): faces, edges and vertices through the index, bodies by walking the
    /// few bodies, sketches, planes, points and curves by walking them, entities, points, regions and pieces by walking
    /// the sketches whose names occur in `name`. Sorted by [`Located`], without duplicates. The candidates of a piece
    /// are the pieces and the entities that are their own only piece: those cut into pieces where they have cuts
    /// ([`Sketch::is_cut_into_pieces`]) that have none ([`State::sketch_pieces`]); a sketch whose pieces cannot be
    /// formed offers none of either ([`State::piece_failure`] tells why). The candidates of a piece of an edge are, per
    /// edge the index offers for `name`, its pieces ([`State::edge_pieces`]), or the edge itself where nothing cuts it,
    /// its own only piece.
    ///
    /// With the check of the index on ([`State::set_index_check`]), what the index offers is checked against relating
    /// `name` to every face, edge or vertex of the living bodies; an object it left out that `name` relates to raises
    /// [`BugKind::Inconsistent`].
    ///
    /// # Cost
    /// One lookup per key of the query for faces, edges and vertices ([`NameIndex::offered`]); O(bodies) for bodies;
    /// O(sketches) for sketches; O(planes) for planes; O(points) for points; O(curves) for curves; O(objects of the
    /// named sketches) for the objects of sketches; for pieces also the forming of the pieces of the named sketches on
    /// first use ([`State::sketch_pieces`]); for pieces of edges the lookup of the edges and their pieces. The check
    /// relates `name` to every object of the kind in the living bodies.
    pub fn candidates(&self, name: &Name, kind: EntityKind) -> Vec<Located> {
        let query = name.query();
        let shares = |other: &Name| query.admits_name(other);
        match kind {
            EntityKind::Face | EntityKind::Edge | EntityKind::Vertex => self.indexed(name, kind),
            EntityKind::EdgePiece => {
                let mut found = Vec::new();
                for edge in self.indexed(name, EntityKind::Edge) {
                    let Located::Edge(e) = edge else {
                        unreachable!("the index lists edges under the kind of an edge")
                    };
                    match self.edge_pieces(e).len() {
                        0 => found.push(edge),
                        n => found.extend((0..n).map(|p| Located::EdgePiece(e, sketch_index(p)))),
                    }
                }
                found.sort();
                found
            }
            EntityKind::Body => self
                .bodies
                .iter()
                .filter(|&&b| shares(self.world.body(b).name()))
                .map(|&b| Located::Body(b))
                .collect(),
            EntityKind::Sketch => (0..self.sketches.len())
                .filter(|&s| shares(&self.sketches[s].name))
                .map(|s| Located::Sketch(sketch_index(s)))
                .collect(),
            EntityKind::Plane => (0..self.planes.len())
                .filter(|&p| shares(&self.planes[p].name))
                .map(|p| Located::Plane(sketch_index(p)))
                .collect(),
            EntityKind::Point => (0..self.points.len())
                .filter(|&p| shares(&self.points[p].name))
                .map(|p| Located::Point(sketch_index(p)))
                .collect(),
            EntityKind::Curve => (0..self.curves.len())
                .filter(|&c| shares(self.curves[c].name()))
                .map(|c| Located::Curve(sketch_index(c)))
                .collect(),
            EntityKind::CurvePoint => {
                let mut found = Vec::new();
                for (c, entry) in self.curves.iter().enumerate() {
                    let points = entry.point_names().iter().enumerate();
                    found.extend(
                        points
                            .filter(|(_, point)| shares(point))
                            .map(|(p, _)| Located::CurvePoint(sketch_index(c), sketch_index(p))),
                    );
                }
                found
            }
            EntityKind::SketchEntity | EntityKind::SketchPoint | EntityKind::Region | EntityKind::SketchPiece => {
                let features = name.features();
                let mut found = Vec::new();
                for (s, entry) in self.sketches.iter().enumerate() {
                    if !features.contains(&entry.name) {
                        continue;
                    }
                    let s = sketch_index(s);
                    match kind {
                        EntityKind::Region => found.extend(
                            (0..entry.region_count())
                                .filter(|&r| shares(entry.region_name(r)))
                                .map(|r| Located::Region(s, sketch_index(r))),
                        ),
                        EntityKind::SketchPiece => {
                            let Ok(pieces) = self.sketch_pieces(s) else {
                                continue;
                            };
                            found.extend(
                                (0..pieces.len())
                                    .filter(|&p| shares(&pieces[p].name))
                                    .map(|p| Located::SketchPiece(s, sketch_index(p))),
                            );
                            found.extend(
                                entry
                                    .sketch
                                    .entities()
                                    .filter(|&(e, entity)| {
                                        shares(&entity.name)
                                            && entry.sketch.is_cut_into_pieces(e)
                                            && !pieces.iter().any(|p| p.entity == e)
                                    })
                                    .map(|(e, _)| Located::SketchEntity(s, e)),
                            );
                        }
                        EntityKind::SketchPoint => found.extend(
                            entry
                                .sketch
                                .points()
                                .filter(|(_, p)| shares(&p.name))
                                .map(|(p, _)| Located::SketchPoint(s, p)),
                        ),
                        // The remaining kind of this arm.
                        _ => found.extend(
                            entry
                                .sketch
                                .entities()
                                .filter(|(_, e)| shares(&e.name))
                                .map(|(e, _)| Located::SketchEntity(s, e)),
                        ),
                    }
                }
                found
            }
        }
    }

    /// Why the pieces of a sketch whose name occurs in `name` cannot be formed, for the first such sketch in the order
    /// of the sketches; none if they can be formed in all of them. A reference to a piece of such a sketch finds no
    /// candidate; this is the cause a feature reports.
    ///
    /// # Cost
    /// O(sketches), and the forming of the pieces of the named sketches on first use.
    pub fn piece_failure(&self, name: &Name) -> Option<SketchError> {
        let features = name.features();
        self.sketches
            .iter()
            .filter(|entry| features.contains(&entry.name))
            .find_map(|entry| entry.pieces().err())
    }

    /// The name of the object.
    ///
    /// # Preconditions
    /// The object lives in this state, and an edge or vertex has its name (every finished state names all of them).
    pub fn name_of(&self, object: Located) -> Name {
        match object {
            Located::Body(b) => self.world.body(b).name().clone(),
            Located::Face(f) => self.world.face(f).name().clone(),
            Located::Edge(e) => self
                .world
                .edge(e)
                .name()
                .expect("every edge of a finished state has a name")
                .clone(),
            Located::Vertex(v) => self
                .world
                .vertex(v)
                .name()
                .expect("every vertex of a finished state has a name")
                .clone(),
            Located::Sketch(s) => self.sketch_at(s).name.clone(),
            Located::SketchEntity(s, e) => self.sketch_at(s).sketch.entity(e).name.clone(),
            Located::SketchPoint(s, p) => self.sketch_at(s).sketch.point(p).name.clone(),
            Located::Region(s, r) => self.sketch_at(s).region_name(r as usize).clone(),
            Located::SketchPiece(s, p) => self.sketch_piece(s, p).name.clone(),
            Located::EdgePiece(e, p) => self.edge_piece(e, p).name.clone(),
            Located::Plane(p) => self.plane_at(p).name.clone(),
            Located::Point(p) => self.point_at(p).name.clone(),
            Located::Curve(c) => self.curve_at(c).name().clone(),
            Located::CurvePoint(c, p) => self.curve_at(c).point_names()[p as usize].clone(),
        }
    }

    /// The faces, edges or vertices (`kind`) the index offers for `name`, checked against relating `name` to every
    /// object of that kind of the living bodies if the check of the index is on.
    fn indexed(&self, name: &Name, kind: EntityKind) -> Vec<Located> {
        let found = self.index.candidates(name, kind);
        if self.checks_index {
            self.check_offered(name, kind, &found);
        }
        found
    }

    /// Raises [`BugKind::Inconsistent`] for an object of the kind `kind` of the living bodies that `name` relates to
    /// (not `Disjoint`) and that is not in `offered`, the answer of the index.
    ///
    /// # Preconditions
    /// `kind` is a face, an edge or a vertex; `offered` is sorted.
    ///
    /// # Cost
    /// A relation of `name` per object of the kind in the living bodies.
    fn check_offered(&self, name: &Name, kind: EntityKind, offered: &[Located]) {
        let world = &self.world;
        for &b in &self.bodies {
            let body = world.body(b);
            let objects: Vec<(Located, Option<&Name>)> = match kind {
                EntityKind::Face => body.faces().map(|f| (Located::Face(f.id()), Some(f.name()))).collect(),
                EntityKind::Edge => body.edges().map(|e| (Located::Edge(e.id()), e.name())).collect(),
                EntityKind::Vertex => body.vertices().map(|v| (Located::Vertex(v.id()), v.name())).collect(),
                other => panic!("the index holds faces, edges and vertices, not {other:?}"),
            };
            for (object, object_name) in objects {
                let Some(object_name) = object_name else {
                    continue;
                };
                if offered.binary_search(&object).is_ok() {
                    continue;
                }
                let related = name.relate(object_name, self).relation;
                if related != Relation::Disjoint {
                    let detail = format!(
                        "the index of names does not offer {} for the reference {}, which relates to it as {related:?}",
                        object_name.to_text(),
                        name.to_text()
                    );
                    Bug::raise(
                        BugKind::Inconsistent,
                        Module::Features,
                        vec![name.clone(), object_name.clone()],
                        detail,
                    );
                }
            }
        }
    }

    /// Turns the check of the index on or off for this state and the states made from it: every lookup of a face,
    /// an edge or a vertex compares what the index offers, the special case, with relating the name to every object of
    /// that kind, the general case ([`State::candidates`]). For tests: it costs a relation per object and lookup.
    pub fn set_index_check(&mut self, on: bool) {
        self.checks_index = on;
    }

    /// True if the check of the index is on ([`State::set_index_check`]).
    pub fn checks_index(&self) -> bool {
        self.checks_index
    }

    /// The living face, edge or vertex with exactly the name `name`, if there is one.
    ///
    /// # Cost
    /// One lookup in the index ([`NameIndex::offered`]).
    pub(crate) fn locate_indexed(&self, name: &Name) -> Option<Located> {
        if let Some(seed) = name.subd_seed() {
            return self.index.offered(seed).into_iter().find_map(|entry| {
                let Located::Face(id) = entry.located() else {
                    return None;
                };
                let chart = self.world.face(id);
                (chart.name() == seed && chart.model_face().name() == *name).then_some(Located::Face(id))
            });
        }
        self.index
            .offered(name)
            .into_iter()
            .map(IndexEntry::located)
            .find(|&l| self.name_of(l) == *name)
    }

    /// The living object of the kind `kind` with exactly the name `name`, if there is one: as [`State::locate`], but a
    /// face, an edge or a vertex is only looked up in the index and an entity or a point of a sketch only in the
    /// sketches, so that a name no such object has forms no pieces. Pieces are formed from what sources of these kinds
    /// resolve to.
    ///
    /// # Cost
    /// That of [`State::locate`], for a face, an edge or a vertex one lookup in the index, for an entity or a point one
    /// in every sketch.
    pub(crate) fn locate_of_kind(&self, name: &Name, kind: EntityKind) -> Option<Located> {
        let object = match kind {
            EntityKind::Face | EntityKind::Edge | EntityKind::Vertex => self.locate_indexed(name),
            EntityKind::SketchEntity | EntityKind::SketchPoint => (0..self.sketches.len())
                .map(sketch_index)
                .find_map(|s| self.locate_drawn(s, name)),
            EntityKind::Body
            | EntityKind::Sketch
            | EntityKind::Region
            | EntityKind::SketchPiece
            | EntityKind::EdgePiece
            | EntityKind::Plane
            | EntityKind::Point
            | EntityKind::Curve
            | EntityKind::CurvePoint => self.locate(name),
        };
        object.filter(|o| o.kind() == kind)
    }

    /// The entity or the point of the sketch `sketch` with exactly the name `name`, if there is one.
    ///
    /// # Cost
    /// One lookup in the index of the sketch.
    fn locate_drawn(&self, sketch: u32, name: &Name) -> Option<Located> {
        match self.sketch_at(sketch).sketch.object(name) {
            Ok(SketchObject::Entity(e)) => Some(Located::SketchEntity(sketch, e)),
            Ok(SketchObject::Point(p)) => Some(Located::SketchPoint(sketch, p)),
            Ok(SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_)) | Err(_) => None,
        }
    }

    /// The living object with exactly the name `name`, if there is one.
    ///
    /// # Cost
    /// One lookup in the index ([`NameIndex::offered`]), else O(bodies), else O(planes + points + curves), else for a
    /// name of the form of a piece of an edge the pieces of its edge ([`State::edge_pieces`]), else O(sketches) plus a
    /// lookup in the named sketches; for a name of the form of a piece of one of their curves the forming of its pieces
    /// on first use and O(pieces).
    pub fn locate(&self, name: &Name) -> Option<Located> {
        let in_index = self.locate_indexed(name);
        if in_index.is_some() {
            return in_index;
        }
        if let Some(&b) = self.bodies.iter().find(|&&b| self.world.body(b).name() == name) {
            return Some(Located::Body(b));
        }
        if let Some(p) = self.planes.iter().position(|p| p.name == *name) {
            return Some(Located::Plane(sketch_index(p)));
        }
        if let Some(p) = self.points.iter().position(|p| p.name == *name) {
            return Some(Located::Point(sketch_index(p)));
        }
        if let Some(c) = self.curves.iter().position(|c| c.name() == name) {
            return Some(Located::Curve(sketch_index(c)));
        }
        for (c, entry) in self.curves.iter().enumerate() {
            if let Some(p) = entry.point_names().iter().position(|p| p == name) {
                return Some(Located::CurvePoint(sketch_index(c), sketch_index(p)));
            }
        }
        // Before the sketches, whose pieces have names of the same form, so that a piece of an edge forms none of them.
        if let Some(piece) = self.locate_edge_piece(name) {
            return Some(piece);
        }
        let features = name.features();
        for (s, entry) in self.sketches.iter().enumerate() {
            let s = sketch_index(s);
            if entry.name == *name {
                return Some(Located::Sketch(s));
            }
            if !features.contains(&entry.name) {
                continue;
            }
            if let Some(drawn) = self.locate_drawn(s, name) {
                return Some(drawn);
            }
            if let Some(r) = (0..entry.region_count()).position(|r| entry.region_name(r) == name) {
                return Some(Located::Region(s, sketch_index(r)));
            }
            // Only a name of the form of a piece forms the pieces, so that looking for a lost region or entity does not.
            if let Some(piece) = self.locate_sketch_piece(s, name) {
                return Some(piece);
            }
        }
        None
    }

    /// The bounding box of the living object with exactly the name `name`, in the coordinate system of the location
    /// of `base` ([`State::frame_of`]). Empty if no object carries the name, for a sketch, which has no place of its
    /// own, and for a construction plane, which is unbounded. For matching (`box` in the pseudocode is a reserved word
    /// here).
    ///
    /// # Cost
    /// [`State::locate`] plus the box of the object.
    pub fn bounding_box(&self, name: &Name, base: &Name) -> Option<Box3> {
        let object = self.locate(name)?;
        self.box_of(object, &self.frame_of(base))
    }

    /// The box of an object in `frame` (a transform from the world into the coordinates of the box); empty for a
    /// sketch and for a construction plane: a plane is unbounded, and a box of the square the application draws would
    /// make matching depend on how large it is drawn. Regions and entities are carried from their sketch into the
    /// world first, a construction curve and its points are carried into `frame`.
    ///
    /// # Cost
    /// A box per face for a body (plus O(faces of the world) to find them), O(lanes) for a face, O(1) for an edge or
    /// a vertex, a box per segment for a region, the box of the curve over its range for a piece and of every piece for
    /// a construction curve, and for a piece of an edge also the pieces of its edge.
    pub(crate) fn box_of(&self, object: Located, frame: &Transform) -> Option<Box3> {
        match object {
            Located::Body(b) => Some(self.world.body(b).bounding_box(frame)),
            Located::Face(f) => Some(self.world.face(f).bounding_box(frame)),
            Located::Edge(e) => Some(self.world.edge(e).bounding_box(frame)),
            Located::Vertex(v) => Some(self.world.vertex(v).bounding_box(frame)),
            Located::Point(p) => Some(Box3::from_points([frame.apply_point(self.point_at(p).position)])),
            Located::Curve(c) => Some(self.curve_at(c).bounding_box(frame)),
            Located::CurvePoint(c, p) => Some(Box3::from_points([frame.apply_point(self.curve_point(c, p))])),
            Located::Sketch(_) | Located::Plane(_) => None,
            Located::SketchEntity(s, e) => {
                let entry = self.sketch_at(s);
                // The box of its curves: one, or the strokes of a text; of a point entity its points.
                match entry.sketch.entity_curves(e) {
                    Ok(curves) if !curves.is_empty() => {
                        let on_faces = entry.sketch.entity(e).geometry.curve_on_faces();
                        let ranged = curves
                            .iter()
                            .map(|n| (&n.curve.curve, on_faces, n.curve.t0, n.curve.t1));
                        entry.place().box_of_curves(ranged, frame)
                    }
                    Ok(_) => {
                        let points = entry.sketch.entity(e).geometry.points();
                        let at = |p| entry.place().point_in_space(entry.sketch.point(p).position);
                        Some(Box3::from_points(
                            points.into_iter().filter_map(at).map(|p| frame.apply_point(p)),
                        ))
                    }
                    Err(_) => None,
                }
            }
            Located::SketchPoint(s, p) => {
                let entry = self.sketch_at(s);
                let at = entry.place().point_in_space(entry.sketch.point(p).position)?;
                Some(Box3::from_points([frame.apply_point(at)]))
            }
            Located::Region(s, r) => {
                let entry = self.sketch_at(s);
                if let Some(regions) = entry.regions_on_faces() {
                    let faces = regions.regions()[r as usize].faces.iter();
                    let boxes = faces.map(|&(face, _)| regions.world().face(face).bounding_box(frame));
                    return Some(boxes.fold(Box3::empty(), |b, face| b.union(&face)));
                }
                let region = &entry.regions[r as usize];
                let segments = region.loops[0].segments.iter().map(|g| (&g.curve, None, g.t0, g.t1));
                let plane = region.plane.transformed(&entry.sketch.frame().to_world());
                SketchPlace::of(&plane, None).box_of_curves(segments, frame)
            }
            Located::SketchPiece(s, p) => {
                let entry = self.sketch_at(s);
                let piece = self.sketch_piece(s, p);
                let on_faces = entry.sketch.entity(piece.entity).geometry.curve_on_faces();
                entry
                    .place()
                    .box_of_curves([(&piece.curve, on_faces, piece.t0, piece.t1)], frame)
            }
            Located::EdgePiece(e, p) => {
                let piece = self.edge_piece(e, p);
                Some(
                    self.world
                        .edge(e)
                        .curve()
                        .transformed(frame)
                        .bounding_box(piece.t0, piece.t1),
                )
            }
        }
    }

    /// Whether `object` belongs to a Surface Sketch ([`Located::sketch`]), which lies on its Faces and has no frame:
    /// whatever carries the objects of a sketch into space by its frame refuses it as of the wrong kind.
    ///
    /// # Cost
    /// O(1).
    pub fn on_faces(&self, object: Located) -> bool {
        object.sketch().is_some_and(|s| self.sketch_at(s).faces().is_some())
    }

    /// The point of a vertex, a point of a sketch or a construction point in space ([`SketchPlace::point_in_space`]);
    /// none for another object.
    ///
    /// # Errors
    /// [`SketchError::LeavesFaces`] for a point of a Surface Sketch that lies beyond its Faces.
    ///
    /// # Cost
    /// O(1); on Faces that of [`SketchPlace::point_in_space`].
    pub fn point_of(&self, object: Located) -> Result<Option<Vec3>, FeatureError> {
        Ok(match object {
            Located::Vertex(v) => Some(self.world.vertex(v).point()),
            Located::SketchPoint(s, p) => {
                let entry = self.sketch_at(s);
                let point = entry.sketch.point(p);
                let at = entry.place().point_in_space(point.position);
                Some(at.ok_or_else(|| FeatureError::Sketch(SketchError::LeavesFaces(point.name.clone())))?)
            }
            Located::Point(p) => Some(self.point_at(p).position),
            Located::CurvePoint(c, p) => Some(self.curve_point(c, p)),
            _ => None,
        })
    }

    /// The one curve of an edge, of a piece of one, of an entity of a sketch, of a piece of one or of a construction
    /// curve of one piece in space, with its range, from the start of a line of a sketch to its end (of a piece over
    /// its range, in the direction of its edge or entity); none for another object, for a point entity, for an entity
    /// of a Surface Sketch whose image is a chain across Edges ([`SketchPlace::whole_curve_in_space`]) and for a
    /// construction curve of several pieces. Whatever takes every curve takes its pieces ([`State::curve_pieces`]).
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] if the entity gives no curve at its solved position, with
    /// [`SketchError::LeavesFaces`] if its image does not cover it; the errors of the image.
    ///
    /// # Cost
    /// O(1), a clone of a shared curve; for a piece of an edge also the pieces of its edge.
    pub fn curve_of(&self, object: Located) -> Result<Option<RangedCurve>, FeatureError> {
        match object {
            Located::SketchEntity(s, e) => {
                let entry = self.sketch_at(s);
                let Some(curve) = entry.sketch.entity_curve(e).map_err(FeatureError::Sketch)? else {
                    return Ok(None);
                };
                let entity = entry.sketch.entity(e);
                let on_faces = entity.geometry.curve_on_faces();
                entry
                    .place()
                    .whole_curve_in_space(&curve.curve, on_faces, curve.t0, curve.t1, &entity.name)
            }
            Located::SketchPiece(s, p) => {
                let entry = self.sketch_at(s);
                let piece = self.sketch_piece(s, p);
                let on_faces = entry.sketch.entity(piece.entity).geometry.curve_on_faces();
                entry
                    .place()
                    .whole_curve_in_space(&piece.curve, on_faces, piece.t0, piece.t1, &piece.name)
            }
            Located::Edge(e) => {
                let edge = self.world.edge(e);
                Ok(Some((edge.curve().clone(), edge.t0(), edge.t1())))
            }
            Located::EdgePiece(e, p) => {
                let piece = self.edge_piece(e, p);
                Ok(Some((self.world.edge(e).curve().clone(), piece.t0, piece.t1)))
            }
            Located::Curve(c) => Ok(match self.curve_at(c).chain().pieces() {
                [piece] => Some((piece.curve.clone(), piece.t0, piece.t1)),
                _ => None,
            }),
            _ => Ok(None),
        }
    }

    /// The coordinate system of the location of objects whose name derives from `base`: the frame of the sketch with
    /// the smallest name among those occurring in `base`, as a transform from the world into its coordinates. The
    /// identity if no sketch occurs (e.g. imported faces) or the sketch is not in this state.
    ///
    /// If the user turns the plane of a sketch or reverses its normal, the group turns with it, and left and right do
    /// not swap. The smallest name is stable: which sketches occur in a name does not change when pieces get new
    /// links.
    ///
    /// # Cost
    /// O(nodes of the name) plus O(sketches).
    pub fn frame_of(&self, base: &Name) -> Transform {
        base.smallest_sketch()
            .and_then(|s| self.sketch(&s))
            .map_or(Transform::IDENTITY, |entry| entry.sketch.frame().to_world().inverse())
    }

    /// True if all objects have the same geometry: the same surface (faces), curve (edges) or point (vertices), the
    /// same shared object or equal analytic data. Purely combinatorial, without tolerance. Objects of other
    /// kinds, or of mixed kinds, have the same geometry only if they are one object.
    ///
    /// # Cost
    /// One comparison of geometry per object.
    pub fn same_geometry(&self, objects: &[Located]) -> bool {
        let Some((&first, rest)) = objects.split_first() else {
            return true;
        };
        rest.iter().all(|&o| match (first, o) {
            (Located::Face(a), Located::Face(b)) => self.world.face(a).surface() == self.world.face(b).surface(),
            (Located::Edge(a), Located::Edge(b)) => self.world.edge(a).curve() == self.world.edge(b).curve(),
            (Located::Vertex(a), Located::Vertex(b)) => equal_exact(
                &self.world.vertex(a).point(),
                &self.world.vertex(b).point(),
                "the points of two vertices as the same geometry, the identity of a definition as for surfaces",
            ),
            (a, b) => a == b,
        })
    }
}

impl Locator for State {
    fn bounding_box(&self, name: &Name, base: &Name) -> Option<Box3> {
        State::bounding_box(self, name, base)
    }
}

/// An index into the sketches, the planes, the points, or the regions or pieces of a sketch as `u32`; a state has far
/// fewer.
pub(crate) fn sketch_index(i: usize) -> u32 {
    u32::try_from(i)
        .expect("a state has fewer than u32::MAX sketches, planes and points, and a sketch fewer regions and pieces")
}
