//! The placement of a Surface Sketch: the Faces it lies on, checked and laid flat, the frame of the sketch at the
//! origin, the boundary the sketch derives from them, and the images on the Faces of points and curves of the flat.
//!
//! **Patches.** Every resolved Face is a patch of the flattening ([`Flattening`]): its Surface, its loops (the lanes in
//! the parameter plane over the ranges of their Edges, run as the Face runs them), its facing (a Face against the
//! normal of its Surface mirrors the flat), and the period its loops wind around. A Face that several references
//! resolve to counts once, at the first.
//!
//! **Joins.** Two lanes of one Edge whose Faces are both patches join them where the Faces join smoothly along the
//! Edge: by the stored flag of the Edge, or by their normals along it with the size of the Faces as the lever
//! ([`OrientedLaneRef::meets_smoothly`]), as Thicken decides it. Every other lane bounds the flat.
//!
//! **Neighbours.** The Faces a set can take next ([`SurfacePlacement::smooth_neighbours`]) are those joined to it along
//! an Edge that meets smoothly, judged with the size of the Shells of the set as the lever. That lever is at least the
//! size of any set of their Faces, and a smaller lever only joins more, so every Face offered is one the placement
//! joins.
//!
//! **Checks**, in this order: every Face is joined to the Face of the origin through joins (`NotTangent` for the first
//! that is not, which also covers a Face of another Body); no Face reaches a pole of its Surface at which the Surface
//! is not smooth (`NoSmoothCover`, the apex of a cone); the flat has a boundary (`NoFlattening` for Faces closed in
//! themselves); a Face whose loops wind around both periods of its Surface lies on a Surface closed in both
//! directions, which is never developable (`NotDevelopable`). Then the errors of the flattening, named by their Faces:
//! a reflection is `NoFlattening` (a sheet without two sides).
//!
//! **Frame.** The tangent plane at the origin: its point on the Faces, x along S_u there, z the normal of its Face on
//! the side the Face faces, so that y = z × x, as the flat lays them out.
//!
//! **Boundary.** The images on the main turn of the lanes that join nothing, each the entity of its curve in the flat,
//! named after its Edge, with the points of its ends named after their Vertices ([`crate::derive::boundary_derived`]).
//! A Vertex that lies at two places of the flat (on both sides of where a band closes) gives a point at each, ranked in
//! the order the curves meet them. The ends of a ring Edge, which has no Vertices, are named by its start and end.
//!
//! **What lies on the Faces.** A curve in the parameter plane of a Face of the placement, which the placement knows by
//! its name and its Surface, is laid into the flat by the map of its patch ([`SurfacePlacement::laid_image`]); so are
//! the pieces of the image of a curve of another Surface Sketch on Faces of both
//! ([`SurfacePlacement::patch_of_theirs`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    FlatImage, FlatJoin, FlatLane, FlatOrigin, FlatPatch, FlatPiece, FlatPlace, Flattening, FlatteningError,
    PiecesError, Turns,
};
use pm_geometry::{Curve, Frame, PCurve, Plane, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, compare_with_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{Derived, DerivedKey, FacesLaidFlat, PointPlace, SurfacePlace};
use pm_topology::{Direction, FaceId, FaceRef, Facing, LaneId, LaneRef, ShellId};

use crate::derive::boundary_derived;
use crate::error::{FeatureError, ParameterError};
use crate::reference::ReferenceError;
use crate::state::State;

/// A Face of a Surface Sketch as its placement keeps it: its name and the reference among the Faces of the placement
/// it was resolved from.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedFace {
    /// The name of the Face.
    pub name: Name,
    /// The index of its reference among the Faces of the placement.
    pub reference: u32,
}

/// The piece of the image of a curve of the flat on one Face: the Curve on its Surface, exact where the flattening
/// gives an exact preimage, the analytic Curve wherever it is one ([`PCurve::analytic_on`]).
///
/// Invariant: `t0` < `t1`; the Curve runs along the curve of the flat: its point at t0 + |f| · (s − s0), for s in
/// `range` = (s0, s1) and f the rate of its parameter over that of the curve of the flat, is the image of the point of
/// the curve of the flat at s, moved back by the turn, within the accuracy of the fits (up to rounding where `exact`).
/// Established by [`SurfacePlacement::image`].
#[derive(Clone, Debug, PartialEq)]
pub struct ImagePiece {
    /// The patch: the index of the Face among [`SurfacePlacement::faces`].
    pub patch: usize,
    /// The turn the piece lies on.
    pub turn: i32,
    /// The range of the parameter of the curve of the flat.
    pub range: (f64, f64),
    /// The Curve on the Face.
    pub curve: Curve,
    /// The range of the parameter of `curve`, ascending.
    pub t0: f64,
    /// The end of the range of `curve`.
    pub t1: f64,
    /// True if the Curve is the exact image; false where it is fitted.
    pub exact: bool,
}

/// The Faces a set of Faces of a Surface Sketch can take next (module doc, Neighbours).
///
/// Invariant: no Face of the set is among them, and none twice; `adjacent` is the start of `reachable`. Established by
/// [`SurfacePlacement::smooth_neighbours`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SmoothNeighbours {
    /// The Faces joined to a Face of the set along a smooth Edge, in the order of the set and of the lanes of each Face.
    pub adjacent: Vec<FaceId>,
    /// Every Face joined to the set through a chain of smooth Edges, nearest first: `adjacent`, then the Faces one Edge
    /// farther, and so on.
    pub reachable: Vec<FaceId>,
}

/// The Faces of a Surface Sketch laid flat (module doc).
///
/// Invariant: one Face per patch of the flattening, in its order; `frame` is the tangent plane at the origin with x
/// along S_u and z the normal on the side the Face faces; `boundary` holds the images of the lanes of the flattening
/// that join nothing, and `boundary_keys` the key of each of their entities. Established by [`SurfacePlacement::new`].
///
/// # Cost
/// The flattening, a name and an index per Face, and the boundary yield; shared by the state behind an `Arc`.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfacePlacement {
    flattening: Flattening,
    faces: Vec<PlacedFace>,
    /// The patch of the origin.
    origin: usize,
    frame: Frame,
    boundary: Derived,
    /// The key of the entity of every curve of the boundary of the flat, in the order of [`Flattening::boundary`].
    boundary_keys: Vec<DerivedKey>,
}

impl SurfacePlacement {
    /// Lays the Faces `faces` of `state` flat from `origin` (module doc).
    ///
    /// # Parameters
    /// - `state`: the state the Faces live in.
    /// - `faces`: per reference of the placement, the Faces it resolved to.
    /// - `origin`: the place that goes to (0, 0); its `face` is the index of a reference in `faces`.
    ///
    /// # Returns
    /// The placement.
    ///
    /// # Errors
    /// [`FeatureError::Parameter`] with [`ParameterError::NotTangent`], [`ParameterError::NoSmoothCover`],
    /// [`ParameterError::NoFlattening`], [`ParameterError::NotDevelopable`],
    /// [`ParameterError::DevelopmentsDoNotFit`], [`ParameterError::FlatteningOverlaps`] or
    /// [`ParameterError::FlatteningFails`] (module doc); [`FeatureError::Reference`] with
    /// [`ReferenceError::Lost`] for the reference of the origin if none of its Faces holds the origin, its parameters
    /// carried to the Surface of each ([`pm_geometry::Surface::parameters_of`]).
    ///
    /// # Preconditions
    /// `origin.face` indexes `faces`; every reference resolved to at least one Face.
    ///
    /// # Cost
    /// O(lanes) to build the patches and joins, a normal comparison per Edge two Faces share without the smooth flag,
    /// a classification of the origin, a distance per pole of a Surface, and [`Flattening::new`].
    pub fn new(state: &State, faces: &[Vec<FaceId>], origin: &SurfacePlace) -> Result<SurfacePlacement, FeatureError> {
        let reference = origin.face as usize;
        assert!(reference < faces.len(), "the origin lies on a Face of the placement");
        let world = state.world();
        let mut placed: Vec<(FaceId, PlacedFace)> = Vec::new();
        for (r, hits) in faces.iter().enumerate() {
            assert!(!hits.is_empty(), "every reference of the Faces resolves to a Face");
            for &face in hits {
                if placed.iter().all(|(f, _)| *f != face) {
                    let entry = PlacedFace {
                        name: world.face(face).name().clone(),
                        reference: r as u32,
                    };
                    placed.push((face, entry));
                }
            }
        }
        let refs: Vec<FaceRef<'_>> = placed.iter().map(|(f, _)| world.face(*f)).collect();
        let (origin_patch, origin_uv) = placed
            .iter()
            .enumerate()
            .filter(|(_, (_, p))| p.reference as usize == reference)
            .map(|(f, (face, _))| (f, world.face(*face).surface().parameters_of(&origin.parameters)))
            .find(|&(f, uv)| !matches!(world.face(placed[f].0).classify(uv), Containment::Outside))
            .ok_or(FeatureError::Reference(reference, ReferenceError::Lost))?;
        let lever = refs
            .iter()
            .fold(Box3::empty(), |b, f| b.union(&f.space_box()))
            .diagonal();
        let (patches, joins) = patches_and_joins(&refs, lever);
        let names = |patches: &[usize]| -> Vec<Name> {
            let mut names: Vec<Name> = patches.iter().map(|&f| placed[f].1.name.clone()).collect();
            names.sort();
            names.dedup();
            names
        };
        if let Some(f) = unjoined(patches.len(), &joins, origin_patch) {
            return Err(parameter(ParameterError::NotTangent {
                face: placed[f].1.name.clone(),
            }));
        }
        for (f, face) in refs.iter().enumerate() {
            if let Some(point) = rough_pole(*face, lever) {
                return Err(parameter(ParameterError::NoSmoothCover {
                    face: placed[f].1.name.clone(),
                    point,
                }));
            }
        }
        let all: Vec<usize> = (0..patches.len()).collect();
        if patches
            .iter()
            .all(|p| p.loops.iter().flatten().all(|lane| lane.join.is_some()))
        {
            return Err(parameter(ParameterError::NoFlattening(names(&all))));
        }
        let doubly: Vec<usize> = (0..patches.len()).filter(|&f| winds_both_ways(refs[f])).collect();
        if !doubly.is_empty() {
            return Err(parameter(ParameterError::NotDevelopable(names(&doubly))));
        }
        let flat_origin = FlatOrigin {
            patch: origin_patch,
            uv: origin_uv,
        };
        let flattening = Flattening::new(patches, joins, flat_origin).map_err(|error| match error {
            FlatteningError::NotDevelopable(patches) => parameter(ParameterError::NotDevelopable(names(&patches))),
            FlatteningError::DevelopmentsDoNotFit(paths) => parameter(ParameterError::DevelopmentsDoNotFit(
                paths.iter().map(|path| names(&path.patches)).collect(),
            )),
            FlatteningError::Reflects(_) => parameter(ParameterError::NoFlattening(names(&all))),
            FlatteningError::Overlaps(patches) => parameter(ParameterError::FlatteningOverlaps(names(&patches))),
            FlatteningError::NotComputed(f) => parameter(ParameterError::FlatteningFails {
                face: placed[f].1.name.clone(),
            }),
        })?;
        let frame = origin_frame(refs[origin_patch], origin_uv);
        let (boundary, boundary_keys) = boundary_derived(state, &refs, &flattening)?;
        Ok(SurfacePlacement {
            flattening,
            faces: placed.into_iter().map(|(_, p)| p).collect(),
            origin: origin_patch,
            frame,
            boundary,
            boundary_keys,
        })
    }

    /// The Faces that the Faces `faces` of `state` can take next as the Faces of a Surface Sketch: those joined to them
    /// along a smooth Edge, and those joined to them through a chain of such Edges (module doc, Neighbours).
    ///
    /// # Returns
    /// The neighbours; none for no Faces.
    ///
    /// # Preconditions
    /// Every Face of `faces` lives in `state`.
    ///
    /// # Cost
    /// O(lanes of the Shells of `faces`) for their box; O(lanes of the Faces reached), each Edge not stored as smooth
    /// with the normals of [`OrientedLaneRef::meets_smoothly`]; a set of the Faces visited and a queue of them.
    pub fn smooth_neighbours(state: &State, faces: &[FaceId]) -> SmoothNeighbours {
        let world = state.world();
        let shells: BTreeSet<ShellId> = faces.iter().map(|&f| world.face(f).shell().id()).collect();
        let lever = shells
            .iter()
            .fold(Box3::empty(), |b, &s| b.union(&world.shell(s).space_box()))
            .diagonal();
        let mut seen: BTreeSet<FaceId> = faces.iter().copied().collect();
        let mut queue: VecDeque<FaceId> = faces.iter().copied().collect();
        let mut neighbours = SmoothNeighbours::default();
        // The set comes first in the queue: what its Faces reach is adjacent.
        let mut from_set = faces.len();
        while let Some(face) = queue.pop_front() {
            for lane in world.face(face).lanes() {
                let Some(partner) = lane.partner() else { continue };
                let other = partner.face().id();
                if !seen.contains(&other) && lane.meets_smoothly(partner, lever) {
                    seen.insert(other);
                    if from_set > 0 {
                        neighbours.adjacent.push(other);
                    }
                    neighbours.reachable.push(other);
                    queue.push_back(other);
                }
            }
            from_set = from_set.saturating_sub(1);
        }
        neighbours
    }

    /// The place on the Faces of reference `face` among `faces` nearest to `point` (e.g. the point under the pointer
    /// where the user opened the sketch): of each of its Faces the point of the Surface nearest to `point` over the box
    /// of its parameters, the nearest of them, and the first where two lie within the linear resolution of each other
    /// (the pieces of a Face split along an Edge, on one Surface).
    ///
    /// # Parameters
    /// - `state`: the state the Faces lie in.
    /// - `faces`: per reference among the Faces of the placement, the Faces it resolves to ([`crate::resolve_faces`]).
    /// - `face`: the index of the reference.
    /// - `point`: the point, in the coordinates of the part.
    ///
    /// # Returns
    /// The place, with `face` as its Face and the parameters as they are carried ([`pm_geometry::Surface::carried`]).
    ///
    /// # Preconditions
    /// `face` indexes `faces`, and its reference resolved to at least one Face of `state`; `point` is finite.
    ///
    /// # Cost
    /// A projection onto the Surface of each Face of the reference.
    pub fn place_near(state: &State, faces: &[Vec<FaceId>], face: u32, point: Vec3) -> SurfacePlace {
        assert!(point.is_finite(), "the origin lies near a finite point, not {point:?}");
        let hits = faces
            .get(face as usize)
            .unwrap_or_else(|| panic!("the origin lies on Face {face} of the {} of the placement", faces.len()));
        let mut nearest: Option<(Vec2, &Surface, f64)> = None;
        for &id in hits {
            let f = state.world().face(id);
            let (uv, distance) = f.surface().project(point, f.uv_box());
            let nearer = match nearest {
                None => true,
                Some((_, _, best)) => match compare_with_tolerance(distance, best, LINEAR_RESOLUTION) {
                    Comparison::Less => true,
                    // Both hold the point within the resolution: the first is kept.
                    Comparison::Within | Comparison::Greater => false,
                },
            };
            if nearer {
                nearest = Some((uv, f.surface(), distance));
            }
        }
        let (uv, surface, _) = nearest.expect("a reference of the Faces resolves to at least one Face");
        SurfacePlace {
            face,
            parameters: surface.carried(uv),
        }
    }

    /// The flattening of the Faces.
    pub fn flattening(&self) -> &Flattening {
        &self.flattening
    }

    /// The Faces, one per patch of the flattening, in its order.
    pub fn faces(&self) -> &[PlacedFace] {
        &self.faces
    }

    /// The frame of the sketch: the tangent plane of the Faces at the origin (module doc).
    pub fn frame(&self) -> Frame {
        self.frame
    }

    /// What the boundary derivation of the sketch yields now (module doc).
    pub fn boundary(&self) -> &Derived {
        &self.boundary
    }

    /// The key of the entity of the boundary derivation that is the image of the lane `lane` of the flattening,
    /// (patch, loop, lane); none for a lane of a join, which bounds nothing.
    ///
    /// # Cost
    /// O(curves of the boundary).
    pub fn boundary_key(&self, lane: (usize, usize, usize)) -> Option<&DerivedKey> {
        let i = self.flattening.boundary().iter().position(|curve| curve.lane == lane)?;
        Some(&self.boundary_keys[i])
    }

    /// The image of the point `p` of the flat on the Faces: the point of the Surface over its parameters, with its
    /// place; none where `p` lies beyond the Faces or beyond the reach of the flat.
    ///
    /// # Cost
    /// That of [`Flattening::place_of`] and one evaluation of the Surface.
    pub fn point(&self, p: Vec2) -> Option<(Vec3, FlatPlace)> {
        let place = self.flattening.place_of(p, None).filter(|place| place.on_patch)?;
        let surface = &self.flattening.patches()[place.patch].surface;
        Some((surface.eval(place.uv.x, place.uv.y), place))
    }

    /// The image on the Faces of the curve `curve` of the flat over `range`: its pieces on the Faces it crosses, in the
    /// order along it, cut at the Edges and at the cut ([`Flattening::pieces`]), each the Curve on its Surface, the
    /// analytic Curve wherever it is one. What lies beyond the Faces has no image.
    ///
    /// # Errors
    /// The error of [`Flattening::pieces`].
    ///
    /// # Preconditions
    /// As for [`Flattening::pieces`].
    ///
    /// # Cost
    /// That of [`Flattening::pieces`], and per piece O(1) for an analytic Curve.
    pub fn image(&self, curve: &PCurve, range: (f64, f64)) -> Result<Vec<ImagePiece>, PiecesError> {
        Ok(self
            .flattening
            .pieces(curve, range)?
            .into_iter()
            .map(|piece| self.image_piece(piece))
            .collect())
    }

    /// The image on the Faces of the curve `curve` of the sketch, which lies in the plane z = 0 of its coordinates,
    /// over [t0, t1]: [`SurfacePlacement::image`] of the curve in the flat.
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] where the image cannot be formed, naming the Face where a piece failed, the
    /// Face of the origin where no Face is to blame (the copy of the curve on another turn, the cut).
    ///
    /// # Preconditions
    /// The curve lies in z = 0 over [t0, t1], t0 < t1.
    ///
    /// # Cost
    /// That of [`SurfacePlacement::image`].
    pub fn curve_image(&self, curve: &Curve, t0: f64, t1: f64) -> Result<Vec<ImagePiece>, FeatureError> {
        Ok(self
            .flat_pieces(curve, t0, t1)?
            .into_iter()
            .map(|piece| self.image_piece(piece))
            .collect())
    }

    /// The pieces on the Faces of the curve `curve` of the sketch, which lies in the plane z = 0 of its coordinates,
    /// over [t0, t1], each with its curve in the parameter plane of its Face ([`Flattening::pieces`]).
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] where the pieces cannot be formed, naming the Face where a piece failed, the
    /// Face of the origin where no Face is to blame (the copy of the curve on another turn, the cut).
    ///
    /// # Preconditions
    /// The curve lies in z = 0 over [t0, t1], t0 < t1.
    ///
    /// # Cost
    /// That of [`Flattening::pieces`].
    pub(crate) fn flat_pieces(&self, curve: &Curve, t0: f64, t1: f64) -> Result<Vec<FlatPiece>, FeatureError> {
        let (flat, _) = curve.on_plane(&Plane::new(Frame::WORLD), t0, t1);
        self.flattening.pieces(&flat, (t0, t1)).map_err(|error| {
            let patch = match error {
                PiecesError::NotFitted(f) | PiecesError::NotCut(Some(f)) => f,
                PiecesError::CopyNotFitted | PiecesError::NotCut(None) => self.origin,
            };
            self.flattening_fails(patch)
        })
    }

    /// The failure to lay the Faces flat at patch `f`: [`ParameterError::FlatteningFails`] naming its Face.
    pub(crate) fn flattening_fails(&self, f: usize) -> FeatureError {
        parameter(ParameterError::FlatteningFails {
            face: self.faces[f].name.clone(),
        })
    }

    /// The patch of the Face named `face` whose Surface is `surface`: the Face as the placement laid it; none where
    /// the placement has no Face of that name, or its Face lies on another Surface (a Face changed since a curve on it
    /// was made, which then lies on it no longer).
    ///
    /// # Cost
    /// O(Faces) name comparisons and a comparison of the Surfaces.
    pub(crate) fn patch_of(&self, face: &Name, surface: &Surface) -> Option<usize> {
        let f = self.faces.iter().position(|placed| placed.name == *face)?;
        (self.flattening.patches()[f].surface == *surface).then_some(f)
    }

    /// The patch of this placement that is patch `patch` of the placement `theirs` of another Surface Sketch: the same
    /// Face on the same Surface ([`SurfacePlacement::patch_of`]); none where `theirs` has a Face this one has not.
    pub(crate) fn patch_of_theirs(&self, theirs: &SurfacePlacement, patch: usize) -> Option<usize> {
        self.patch_of(&theirs.faces[patch].name, &theirs.flattening.patches()[patch].surface)
    }

    /// The image in the flat of the curve `pcurve` in the parameter plane of patch `f` over `range`, on the main turn
    /// at its parameter `at` ([`Flattening::image_of`]).
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] naming the Face where the image cannot be fitted.
    ///
    /// # Preconditions
    /// As for [`Flattening::image_of`].
    ///
    /// # Cost
    /// That of [`Flattening::image_of`].
    pub(crate) fn laid_image(
        &self,
        f: usize,
        pcurve: &PCurve,
        range: (f64, f64),
        at: f64,
    ) -> Result<FlatImage, FeatureError> {
        self.flattening
            .image_of(f, pcurve, range, at)
            .map_err(|_| self.flattening_fails(f))
    }

    /// The point of the main turn at the parameters `uv` of patch `f`, in the plane z = 0 of the sketch
    /// ([`Flattening::point_on_main_turn`]).
    pub(crate) fn point_on_main_turn(&self, f: usize, uv: Vec2) -> Vec3 {
        self.flattening.point_on_main_turn(f, uv).with_z(0.0)
    }

    /// The point at the parameters `uv` of patch `patch` of the placement `theirs` of another Surface Sketch in this
    /// flat, on the main turn; none where `theirs` has that Face and this one has not.
    pub(crate) fn laid_point(&self, theirs: &SurfacePlacement, patch: usize, uv: Vec2) -> Option<Vec3> {
        Some(self.point_on_main_turn(self.patch_of_theirs(theirs, patch)?, uv))
    }

    /// The Curve on its Surface of one piece of the flat, run along the curve of the flat.
    fn image_piece(&self, piece: FlatPiece) -> ImagePiece {
        let surface = &self.flattening.patches()[piece.patch].surface;
        let (s0, s1) = piece.range;
        let (curve, scale, shift) = piece.pcurve.curve_on(surface);
        // The parameter of the Curve over that of the curve of the flat: t = factor · s + offset.
        let (factor, offset) = (scale * piece.scale, scale * piece.shift + shift);
        let (a, b) = (factor * s0 + offset, factor * s1 + offset);
        let (curve, t0, t1) = match compare_exact(
            factor,
            0.0,
            "the factors of a piece and of its analytic curve are not zero; their sign says whether the Curve runs \
             against the curve of the flat",
        ) {
            Ordering::Less => (curve.reversed(), -a, -b),
            Ordering::Equal | Ordering::Greater => (curve, a, b),
        };
        ImagePiece {
            patch: piece.patch,
            turn: piece.turn,
            range: piece.range,
            curve,
            t0,
            t1,
            exact: piece.exact,
        }
    }
}

impl FacesLaidFlat for SurfacePlacement {
    /// Those of the flattening ([`Flattening::turns`]).
    fn turns(&self) -> Turns {
        self.flattening.turns()
    }

    /// The place of [`Flattening::place_of`], on the reference of its Face, with its parameters as they are carried.
    ///
    /// # Cost
    /// That of [`Flattening::place_of`].
    fn place_of(&self, p: Vec2) -> Option<PointPlace> {
        let place = self.flattening.place_of(p, None)?;
        let surface = &self.flattening.patches()[place.patch].surface;
        Some(PointPlace {
            place: SurfacePlace {
                face: self.faces[place.patch].reference,
                parameters: surface.carried(place.uv),
            },
            turn: place.turn,
        })
    }

    /// The point of the flat at the parameters of `place` carried to the Surface of each Face of its reference: on the
    /// first Face that holds them (a Face split upstream: the piece that contains them), else on the first where the
    /// development reaches them, beyond the Face; none where no Face of the reference is left or none reaches them.
    ///
    /// # Cost
    /// Per Face of the reference a carrying of the parameters and a test of its region.
    fn point_at(&self, place: &SurfacePlace) -> Option<Vec2> {
        let mut beyond = None;
        for (f, face) in self.faces.iter().enumerate() {
            if face.reference != place.face {
                continue;
            }
            let uv = self.flattening.patches()[f].surface.parameters_of(&place.parameters);
            if !self.flattening.development(f).covers(uv) {
                continue;
            }
            if self.flattening.holds(f, uv) {
                return Some(self.flattening.point(f, uv));
            }
            beyond = beyond.or(Some((f, uv)));
        }
        beyond.map(|(f, uv)| self.flattening.point(f, uv))
    }
}

/// The error of a parameter of the feature.
fn parameter(error: ParameterError) -> FeatureError {
    FeatureError::Parameter(error)
}

/// The patches of the Faces `faces` and their joins (module doc), with `lever` for the smoothness of an Edge.
fn patches_and_joins(faces: &[FaceRef<'_>], lever: f64) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
    let mut at: BTreeMap<LaneId, (usize, usize, usize)> = BTreeMap::new();
    let mut patches: Vec<FlatPatch> = faces
        .iter()
        .enumerate()
        .map(|(f, face)| FlatPatch {
            surface: face.surface().clone(),
            against: face.facing() == Facing::Inward,
            loops: face
                .loops()
                .enumerate()
                .map(|(l, lp)| {
                    lp.lanes()
                        .enumerate()
                        .map(|(i, lane)| {
                            at.insert(lane.id(), (f, l, i));
                            flat_lane(lane)
                        })
                        .collect()
                })
                .collect(),
            winds: winding_axis(*face),
        })
        .collect();
    let mut joins = Vec::new();
    for face in faces {
        for lane in face.lanes() {
            let Some(partner) = lane.partner() else { continue };
            let (Some(&a), Some(&b)) = (at.get(&lane.id()), at.get(&partner.id())) else {
                continue;
            };
            if a < b && lane.meets_smoothly(partner, lever) {
                for (f, l, i) in [a, b] {
                    patches[f].loops[l][i].join = Some(joins.len());
                }
                joins.push(FlatJoin { sides: [a, b] });
            }
        }
    }
    (patches, joins)
}

/// The lane of a patch for `lane`: its curve in the parameter plane over the range of its Edge, in its direction.
fn flat_lane(lane: LaneRef<'_>) -> FlatLane {
    let edge = lane.edge();
    FlatLane {
        pcurve: lane.pcurve().clone(),
        range: (edge.t0(), edge.t1()),
        backwards: lane.direction() == Direction::Against,
        join: None,
    }
}

/// The direction (0 for u, 1 for v) of a period of the Surface of `face` that its loops wind around, none if they all
/// close in the parameter plane or wind around both ([`winds_both_ways`]).
fn winding_axis(face: FaceRef<'_>) -> Option<usize> {
    let (mut u, mut v) = (false, false);
    for lp in face.loops() {
        let (a, b) = lp.winding();
        u |= a != 0;
        v |= b != 0;
    }
    match (u, v) {
        (true, false) => Some(0),
        (false, true) => Some(1),
        (false, false) | (true, true) => None,
    }
}

/// True if the loops of `face` wind around both periods of its Surface.
fn winds_both_ways(face: FaceRef<'_>) -> bool {
    let (mut u, mut v) = (false, false);
    for lp in face.loops() {
        let (a, b) = lp.winding();
        u |= a != 0;
        v |= b != 0;
    }
    u && v
}

/// The first patch, in their order, that the joins do not connect to the patch `origin`; none if all are connected.
fn unjoined(count: usize, joins: &[FlatJoin], origin: usize) -> Option<usize> {
    let mut reached = vec![false; count];
    reached[origin] = true;
    let mut stack = vec![origin];
    while let Some(f) = stack.pop() {
        for join in joins {
            let [(a, ..), (b, ..)] = join.sides;
            for (from, to) in [(a, b), (b, a)] {
                if from == f && !reached[to] {
                    reached[to] = true;
                    stack.push(to);
                }
            }
        }
    }
    reached.iter().position(|r| !r)
}

/// The point of a pole of the Surface of `face` that the Face reaches and at which the Surface is not smooth over the
/// range of the Face along the pole, for the lever `lever` ([`Surface::is_smooth_at_pole`]); none if there is no such
/// pole. The Face reaches a pole where its distance to the point of the pole lies within the tolerance of its Edges.
fn rough_pole(face: FaceRef<'_>, lever: f64) -> Option<Vec3> {
    let surface = face.surface();
    let poles = surface.poles();
    if poles.is_empty() {
        return None;
    }
    let region = face.uv_box();
    poles.into_iter().find_map(|pole| {
        let along = pole.axis.index();
        let range = (region.min.component(along), region.max.component(along));
        if surface.is_smooth_at_pole(&pole, range, lever) {
            return None;
        }
        let uv = region.center().with_component(pole.across(), pole.at);
        let point = surface.eval(uv.x, uv.y);
        face.distance_below(point, face.largest_edge_tolerance()).map(|_| point)
    })
}

/// The frame at the place `uv` of `face`: the point there, x along S_u, z the normal of the Face (module doc).
fn origin_frame(face: FaceRef<'_>, uv: Vec2) -> Frame {
    let surface = face.surface();
    let along = surface
        .derivatives(uv.x, uv.y, 1)
        .at(1, 0)
        .normalized()
        .expect("S_u does not vanish at the origin, which lies on no pole of a Face that reaches one");
    Frame::new(surface.eval(uv.x, uv.y), face.normal(uv), along)
        .expect("S_u lies in the tangent plane, across the normal")
}
