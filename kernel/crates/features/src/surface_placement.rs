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
//! is not smooth (`NoSmoothCover`, the apex of a cone); the Faces glued along their joins have a boundary and no handle
//! (`NoFlattening` for Faces closed in themselves, and for a handle such as a torus with a hole, whose two ways around
//! both go around: [`pm_topology::World::genus_of_faces`]); a Face whose loops wind around both periods of its Surface
//! goes around two bands, which no row of copies under one motion lays out (`NoFlattening` naming it). Then the errors
//! of the flattening, named by their Faces: a reflection, and two independent ways that go around, are `NoFlattening`
//! (a sheet without two sides, two bands).
//!
//! **Origin.** A place like every other: on the first Face of its reference that holds it, else beyond the first whose
//! Surface goes on to it (a hole cut where the origin is, a Face that became shorter), from which the flat is laid out
//! all the same. It is lost where no Surface of the reference has data for it, and at the apex of a cone.
//!
//! **Frame.** The tangent plane at the origin: its point on the Surface, x along S_u there, z the normal of its Face on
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
//!
//! **Images.** The pieces on the Faces of a curve of the flat ([`SurfacePlacement::pieces`]), from which its image, the
//! regions and what another Surface Sketch converts are formed, are those of the flat ([`Flattening::pieces`]), each
//! the Curve on its Surface over its curve in the parameter plane. A fixed curve converted from a Curve on the Faces
//! ([`CurveOnFaces`]) is that Curve instead, one piece over any part of its range, where the Curve still lies under it
//! on these Faces: its Face is one of them on the same Surface, the Edges it names are Edges of that Face, and its
//! middle, laid flat, lies at the middle of the curve on some turn within the linear resolution. Where the Faces
//! changed so that it does not (a change upstream of the sketch, which lays it on the Faces again), the curve is one of
//! the flat like any other.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    FacesMetric, FlatCrossing, FlatImage, FlatJoin, FlatLane, FlatOrigin, FlatPatch, FlatPiece, FlatPlace, Flattening,
    FlatteningError, PiecesError, Turns,
};
use pm_geometry::{Curve, CurveEval, Frame, PCurve, PCurveEval, Plane, PlaneMetric, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, compare_exact, compare_with_tolerance, same_parameter,
};
use pm_oriented_geometry::SmoothNeighbours;
use pm_oriented_geometry::prelude::*;
use pm_sketch::{CurveOnFaces, Derived, DerivedKey, FacesLaidFlat, PointPlace, Sketch, SourceInUse, SurfacePlace};
use pm_topology::{Direction, EdgeId, FaceId, FaceRef, Facing, GenusError, LaneId, LaneRef, World};

use crate::derive::boundary_derived;
use crate::error::{FeatureError, ParameterError};
use crate::reference::{Located, ReferenceError};
use crate::state::State;

/// A Face of a Surface Sketch as its placement keeps it: its name, the reference among the Faces of the placement it
/// was resolved from, and the names of the Edges of its lanes.
///
/// Invariant: `edges` has a list per loop of the Face and a name per lane of the loop, in the order of the loops and
/// lanes of its patch. Established by [`SurfacePlacement::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedFace {
    /// The name of the Face.
    pub name: Name,
    /// The index of its reference among the Faces of the placement.
    pub reference: u32,
    /// Per loop, the name of the Edge of every lane.
    pub edges: Vec<Vec<Name>>,
}

/// A piece of a curve of a Surface Sketch on one of its Faces (module doc, Images): the piece as the flattening cuts
/// the curve, with its patch, its curve in the parameter plane, its ends and the lane it lies on, and for a fixed curve
/// converted from a Curve on the Faces that Curve.
///
/// Invariant: as [`FlatPiece`]; `curve`, where present, is (C, scale, shift) with the point of the Curve C at the
/// parameter scale · s + shift, for s in the range of the piece, that of the Surface of its patch at its curve in the
/// parameter plane at s, within the tolerance of an Edge; its `exact` is true. Established by
/// [`SurfacePlacement::pieces`].
///
/// # Cost
/// That of the [`FlatPiece`], and the Curve of a converted curve.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FacesPiece {
    /// The piece of the flat.
    pub(crate) flat: FlatPiece,
    /// The Curve a fixed curve was converted from with the map of the parameter of the curve of the flat onto its
    /// own; none for every other piece, whose Curve is that of its curve in the parameter plane on the Surface.
    pub(crate) curve: Option<(Curve, f64, f64)>,
}

/// The piece of the image of a curve of the flat on one Face: the Curve on its Surface, exact where the flattening
/// gives an exact preimage, the analytic Curve wherever it is one ([`PCurve::analytic_on`]); of a fixed curve converted
/// from a Curve on the Faces, that Curve (module doc, Images).
///
/// Invariant: `t0` < `t1`; the Curve runs along the curve of the flat: its point at t0 + |f| · (s − s0), for s in
/// `range` = (s0, s1) and f the rate of its parameter over that of the curve of the flat, is the image of the point of
/// the curve of the flat at s, within the accuracy of the fits (up to rounding where `exact`;
/// the Curve itself, of a converted curve). Established by [`SurfacePlacement::image`] and
/// [`SurfacePlacement::curve_image`].
#[derive(Clone, Debug, PartialEq)]
pub struct ImagePiece {
    /// The patch: the index of the Face among [`SurfacePlacement::faces`].
    pub patch: usize,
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

impl ImagePiece {
    /// The point of the Curve that is the image of the point of the curve of the flat at `s`.
    ///
    /// # Preconditions
    /// `s` lies in `range`, within the parameter resolution.
    ///
    /// # Cost
    /// One evaluation of the Curve.
    pub fn point_at(&self, s: f64) -> Vec3 {
        let at = Range::new(self.range.0, self.range.1).fraction_of(s);
        self.curve.eval(Range::new(self.t0, self.t1).at_fraction(at))
    }
}

/// The Faces of a Surface Sketch laid flat (module doc).
///
/// Invariant: one Face per patch of the flattening, in its order; `frame` is the tangent plane at the origin with x
/// along S_u and z the normal on the side the Face faces; `boundary` holds the images of the lanes of the flattening
/// that join nothing. Established by [`SurfacePlacement::new`].
///
/// # Cost
/// The flattening, a name and an index per Face, and the boundary yield; shared by the state behind an `Arc`.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfacePlacement {
    flattening: Arc<Flattening>,
    faces: Vec<PlacedFace>,
    /// The patch of the origin.
    origin: usize,
    frame: Frame,
    boundary: Derived,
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
    /// [`ParameterError::NoFlattening`], [`ParameterError::DevelopmentsDoNotFit`], [`ParameterError::FlatteningOverlaps`],
    /// [`ParameterError::FlatteningFolds`] or [`ParameterError::FlatteningFails`] (module doc); [`FeatureError::Reference`] with
    /// [`ReferenceError::Lost`] for the reference of the origin if none of its Surfaces has data for the origin, its
    /// parameters carried to it ([`pm_geometry::Surface::parameters_of`]), or if that lies at the apex of a cone or
    /// beyond it.
    ///
    /// # Preconditions
    /// `origin.face` indexes `faces`; every reference resolved to at least one Face.
    ///
    /// # Cost
    /// O(lanes) to build the patches and joins and a name per lane, a normal comparison per Edge two Faces share
    /// without the smooth flag, a classification of the origin, a distance per pole of a Surface, and
    /// [`Flattening::new`].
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
                        edges: world
                            .face(face)
                            .loops()
                            .map(|lp| {
                                lp.lanes()
                                    .map(|lane| state.name_of(Located::Edge(lane.edge().id())))
                                    .collect()
                            })
                            .collect(),
                    };
                    placed.push((face, entry));
                }
            }
        }
        let refs: Vec<FaceRef<'_>> = placed.iter().map(|(f, _)| world.face(*f)).collect();
        let places: Vec<(usize, Vec2)> = placed
            .iter()
            .enumerate()
            .filter(|(_, (_, p))| p.reference as usize == reference)
            .map(|(f, (face, _))| (f, world.face(*face).surface().parameters_of(&origin.parameters)))
            .filter(|&(f, uv)| refs[f].surface().evaluated_at(uv))
            .collect();
        let is_held = |&&(f, uv): &&(usize, Vec2)| !matches!(refs[f].classify(uv), Containment::Outside);
        let &(origin_patch, origin_uv) = places
            .iter()
            .find(is_held)
            .or(places.first())
            .ok_or(FeatureError::Reference(reference, ReferenceError::Lost))?;
        let lever = lever(&refs);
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
        // The Faces glued along their joins lie flat only as a surface with a boundary and without a handle, a way
        // around which would be the rim of nothing and go around together with the way across it.
        let joined: BTreeSet<EdgeId> = joins
            .iter()
            .map(|join| {
                let (f, l, i) = join.sides[0];
                refs[f].loop_at(l).lanes().nth(i).expect("a lane of a join").edge().id()
            })
            .collect();
        let face_ids: Vec<FaceId> = refs.iter().map(|f| f.id()).collect();
        match world.genus_of_faces(&face_ids, |e| joined.contains(&e), |l| l.surrounds_face()) {
            Ok((0, boundaries)) if boundaries > 0 => {}
            Ok(_) => return Err(parameter(ParameterError::NoFlattening(names(&all)))),
            Err(GenusError::UndecidedLoop(l)) => {
                let face = world.r#loop(l).face().id();
                let f = face_ids
                    .iter()
                    .position(|&id| id == face)
                    .expect("a loop of a Face of the set");
                return Err(parameter(ParameterError::FlatteningFails {
                    face: placed[f].1.name.clone(),
                }));
            }
            Err(GenusError::Characteristic(_)) => {
                return Err(parameter(ParameterError::FlatteningFails {
                    face: placed[origin_patch].1.name.clone(),
                }));
            }
        }
        let doubly: Vec<usize> = (0..patches.len()).filter(|&f| winds_both_ways(refs[f])).collect();
        if !doubly.is_empty() {
            return Err(parameter(ParameterError::NoFlattening(names(&doubly))));
        }
        let flat_origin = FlatOrigin {
            patch: origin_patch,
            uv: origin_uv,
        };
        let flattening = Flattening::shared(patches, joins, flat_origin).map_err(|error| match error {
            FlatteningError::DevelopmentsDoNotFit(paths) => parameter(ParameterError::DevelopmentsDoNotFit(
                paths.iter().map(|path| names(&path.patches)).collect(),
            )),
            FlatteningError::WaysGoAround(paths) => parameter(ParameterError::NoFlattening(names(
                &paths
                    .iter()
                    .flat_map(|path| path.patches.iter().copied())
                    .collect::<Vec<usize>>(),
            ))),
            FlatteningError::Reflects(_) => parameter(ParameterError::NoFlattening(names(&all))),
            FlatteningError::Overlaps(patches) => parameter(ParameterError::FlatteningOverlaps(names(&patches))),
            FlatteningError::Folds(patches) => parameter(ParameterError::FlatteningFolds(names(&patches))),
            FlatteningError::NotComputed(f) => parameter(ParameterError::FlatteningFails {
                face: placed[f].1.name.clone(),
            }),
            FlatteningError::OriginBeyondApex => FeatureError::Reference(reference, ReferenceError::Lost),
        })?;
        let frame = origin_frame(refs[origin_patch], origin_uv);
        let boundary = boundary_derived(state, &refs, &flattening, &[], &[])?;
        Ok(SurfacePlacement {
            flattening,
            faces: placed.into_iter().map(|(_, p)| p).collect(),
            origin: origin_patch,
            frame,
            boundary,
        })
    }

    /// The Faces that the Faces `faces` of `state` can take next as the Faces of a Surface Sketch: those joined to them
    /// along a smooth Edge, and those joined to them through a chain of such Edges (module doc, Neighbours): their
    /// smooth closure ([`OrientedWorld::smooth_closure`]).
    ///
    /// # Returns
    /// The neighbours; none for no Faces.
    ///
    /// # Preconditions
    /// Every Face of `faces` lives in `state`.
    ///
    /// # Cost
    /// That of [`OrientedWorld::smooth_closure`].
    pub fn smooth_neighbours(state: &State, faces: &[FaceId]) -> SmoothNeighbours {
        state.world().smooth_closure(faces)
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

    /// What the boundary derivation of a new sketch yields (module doc): every Edge on the main turn at its middle.
    /// [`SurfacePlacement::boundary_for`] for that of a sketch that has it already.
    pub fn boundary(&self) -> &Derived {
        &self.boundary
    }

    /// What the boundary derivation of the sketch `sketch` yields now: as [`SurfacePlacement::boundary`], every Edge
    /// the sketch has on the turn nearest to where the sketch has it ([`Sketch::turned_sources`]), with the wholes of
    /// the Edges the sketch uses that are in several pieces now ([`Derived::wholes`]).
    ///
    /// # Parameters
    /// - `sketch`: the sketch as it was solved last.
    /// - `state`: the state this placement was made in.
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] naming the Face of an Edge whose image on another turn cannot be fitted.
    ///
    /// # Preconditions
    /// The Faces of this placement live in `state` ([`SurfacePlacement::new`]).
    ///
    /// # Cost
    /// A clone of the boundary; where an Edge lies on another turn or one that is used is not there under its name, a
    /// name lookup per Face and the boundary derived again.
    pub(crate) fn boundary_for(&self, sketch: &Sketch, state: &State) -> Result<Derived, FeatureError> {
        let turned = sketch.turned_sources(sketch.boundary(), &self.boundary, &self.flattening.turns(), state);
        let in_use = sketch.boundary().map_or(Vec::new(), |id| sketch.sources_in_use(id));
        // An Edge in one piece under its name, one the sketch knows in several, or a Vertex.
        let is_there = |used: &SourceInUse| {
            let is_of_it = |key: &DerivedKey| matches!(&key.sources[..], [source] if *source == used.name);
            match self.boundary.entities.iter().filter(|e| is_of_it(&e.key)).count() {
                0 => self.boundary.points.iter().any(|p| is_of_it(&p.key)),
                1 => true,
                _ => used.ranked,
            }
        };
        if turned.is_empty() && in_use.iter().all(is_there) {
            return Ok(self.boundary.clone());
        }
        let faces: Vec<FaceRef<'_>> = self
            .faces
            .iter()
            .map(|placed| match state.locate(&placed.name) {
                Some(Located::Face(id)) => state.world().face(id),
                _ => panic!("the Faces of a placement live in the state it was made in"),
            })
            .collect();
        boundary_derived(state, &faces, &self.flattening, &turned, &in_use)
    }

    /// The image of the point `p` of the flat on the Faces, their Edges included: the point of the Surface over its
    /// parameters, with its place; none where `p` lies beyond the Faces or beyond the reach of the flat.
    ///
    /// # Cost
    /// That of [`Flattening::place_with_edges`] and one evaluation of the Surface.
    pub fn point(&self, p: Vec2) -> Option<(Vec3, FlatPlace)> {
        let place = self.flattening.place_with_edges(p)?;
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
            .map(|flat| self.image_piece(FacesPiece { flat, curve: None }))
            .collect())
    }

    /// The image on the Faces of the curve `curve` of the sketch, which lies in the plane z = 0 of its coordinates,
    /// over [t0, t1]: its pieces ([`SurfacePlacement::pieces`]), each its Curve on its Face run along the curve of the
    /// flat. The image of a fixed curve converted from a Curve on the Faces is that Curve over the range its parameter
    /// maps to; that of any other curve is [`SurfacePlacement::image`] of the curve in the flat.
    ///
    /// # Parameters
    /// - `curve`: the curve of the sketch.
    /// - `on_faces`: the Curve on the Faces the curve was converted from ([`pm_sketch::FixedCurveEntity::on_faces`]),
    ///   none for every other curve.
    /// - `t0`, `t1`: the range.
    ///
    /// # Returns
    /// The pieces of the image in the order along the curve; none of what lies beyond the Faces.
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] where the image cannot be formed, naming the Face where a piece failed, the
    /// Face of the origin where no Face is to blame (the copy of the curve on another turn, the cut).
    ///
    /// # Preconditions
    /// The curve lies in z = 0 over [t0, t1], t0 < t1; `on_faces` is kept for the curve over a range that holds
    /// [t0, t1].
    ///
    /// # Cost
    /// That of [`SurfacePlacement::pieces`], and per piece O(1) for an analytic Curve.
    pub fn curve_image(
        &self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
    ) -> Result<Vec<ImagePiece>, FeatureError> {
        Ok(self
            .pieces(curve, on_faces, t0, t1)?
            .into_iter()
            .map(|piece| self.image_piece(piece))
            .collect())
    }

    /// The pieces on the Faces of the curve `curve` of the sketch, which lies in the plane z = 0 of its coordinates,
    /// over [t0, t1] (module doc, Images): of a fixed curve converted from the Curve `on_faces` where that lies under
    /// it on these Faces, that Curve as one piece ([`SurfacePlacement::converted_piece`]); otherwise the pieces of the
    /// flat, each with its curve in the parameter plane of its Face ([`Flattening::pieces`]). The one place that cuts
    /// a curve of a Surface Sketch into its pieces on the Faces, for its image, its regions and its conversion into
    /// another Surface Sketch.
    ///
    /// # Parameters
    /// - `curve`: the curve of the sketch.
    /// - `on_faces`: the Curve on the Faces the curve was converted from, none for every other curve.
    /// - `t0`, `t1`: the range.
    ///
    /// # Returns
    /// The pieces in the order along the curve.
    ///
    /// # Errors
    /// [`ParameterError::FlatteningFails`] where the pieces of the flat cannot be formed, naming the Face where a piece
    /// failed, the Face of the origin where no Face is to blame (the copy of the curve on another turn, the cut).
    ///
    /// # Preconditions
    /// The curve lies in z = 0 over [t0, t1], t0 < t1; `on_faces` is kept for the curve over a range that holds
    /// [t0, t1].
    ///
    /// # Cost
    /// For a converted curve that of [`SurfacePlacement::converted_piece`]; otherwise that of [`Flattening::pieces`].
    pub(crate) fn pieces(
        &self,
        curve: &Curve,
        on_faces: Option<&CurveOnFaces>,
        t0: f64,
        t1: f64,
    ) -> Result<Vec<FacesPiece>, FeatureError> {
        if let Some(piece) = on_faces.and_then(|kept| self.converted_piece(curve, kept, t0, t1)) {
            return Ok(vec![piece]);
        }
        let (flat, _) = curve.on_plane(&Plane::new(Frame::WORLD), t0, t1);
        let pieces = self.flattening.pieces(&flat, (t0, t1)).map_err(|error| {
            let patch = match error {
                PiecesError::NotFitted(f) | PiecesError::NotCut(Some(f)) => f,
                PiecesError::CopyNotFitted | PiecesError::NotCut(None) => self.origin,
            };
            self.flattening_fails(patch)
        })?;
        Ok(pieces
            .into_iter()
            .map(|flat| FacesPiece { flat, curve: None })
            .collect())
    }

    /// The piece over [t0, t1] of the curve `curve` of the sketch that was converted from the Curve `kept` on the
    /// Faces: that Curve, on the patch of its Face, with its curve in the parameter plane, lying on the lane of the Edge
    /// it lies on, ending on the lanes of the Edges its ends cross where t0 and t1 are the ends of its range, on the
    /// turn on which its middle lies at the middle of the curve. None where the Curve does not lie under the curve on
    /// these Faces (module doc, Images).
    ///
    /// # Preconditions
    /// As for [`SurfacePlacement::pieces`].
    ///
    /// # Cost
    /// O(Faces + lanes of the Face) name comparisons, a comparison of the Surfaces, one evaluation of the curve, of its
    /// curve in the parameter plane and of the map of the patch, and the turns that may bring them together.
    fn converted_piece(&self, curve: &Curve, kept: &CurveOnFaces, t0: f64, t1: f64) -> Option<FacesPiece> {
        let f = self.patch_of(&kept.face, &kept.surface)?;
        let lies_on = match &kept.edge {
            Some(edge) => Some(self.lane_of_edge(f, edge)?),
            None => None,
        };
        let mut ends: [Option<FlatCrossing>; 2] = [None, None];
        for (k, (end, at)) in [(kept.range.0, t0), (kept.range.1, t1)].into_iter().enumerate() {
            if let Some((edge, t)) = &kept.ends[k] {
                let lane = self.lane_of_edge(f, edge)?;
                ends[k] = same_parameter(at, end).then_some(FlatCrossing { lane, t: *t });
            }
        }
        let (scale, shift) = kept.pcurve_map;
        let middle = (t0 + t1) / 2.0;
        let laid = self
            .flattening
            .point_on_main_turn(f, kept.pcurve.eval(scale * middle + shift));
        let turn = self
            .flattening
            .turns()
            .turn_onto(laid, curve.eval(middle).xy(), LINEAR_RESOLUTION)?;
        let flat = FlatPiece {
            range: (t0, t1),
            patch: f,
            turn,
            pcurve: kept.pcurve.clone(),
            scale,
            shift,
            exact: true,
            ends,
            lies_on,
        };
        let (curve_scale, curve_shift) = kept.curve_map;
        Some(FacesPiece {
            flat,
            curve: Some((kept.curve.clone(), curve_scale, curve_shift)),
        })
    }

    /// The Curve on the Faces that the piece `piece` of a curve of this placement gives a curve converted from it, kept
    /// over the range of the piece in the parameter of the curve it is a piece of: its Face, its Curve
    /// ([`SurfacePlacement::piece_curve`]) and its curve in the parameter plane, the Edge of the lane it lies on and
    /// those of the lanes its ends cross.
    ///
    /// # Preconditions
    /// `piece` is a piece of this placement ([`SurfacePlacement::pieces`]).
    ///
    /// # Cost
    /// The Curve of the piece and clones of the names.
    pub(crate) fn converted_from(&self, piece: &FacesPiece) -> CurveOnFaces {
        let flat = &piece.flat;
        let edge = |lane: (usize, usize, usize)| self.faces[lane.0].edges[lane.1][lane.2].clone();
        let (curve, scale, shift) = self.piece_curve(piece);
        CurveOnFaces {
            face: self.faces[flat.patch].name.clone(),
            surface: self.flattening.patches()[flat.patch].surface.clone(),
            curve,
            curve_map: (scale, shift),
            pcurve: flat.pcurve.clone(),
            pcurve_map: (flat.scale, flat.shift),
            range: flat.range,
            edge: flat.lies_on.map(edge),
            ends: flat
                .ends
                .map(|end| end.map(|crossing| (edge(crossing.lane), crossing.t))),
        }
    }

    /// The lane of patch `f` along the Edge named `edge`: (patch, loop, lane) of the first of its lanes along it; none
    /// where the Face has no lane along that Edge.
    ///
    /// # Cost
    /// O(lanes of the Face) name comparisons.
    fn lane_of_edge(&self, f: usize, edge: &Name) -> Option<(usize, usize, usize)> {
        self.faces[f]
            .edges
            .iter()
            .enumerate()
            .find_map(|(l, lanes)| lanes.iter().position(|name| name == edge).map(|i| (f, l, i)))
    }

    /// The PCurve of an original Lane in the same periodic copy as all the Loops of its patch.
    ///
    /// # Preconditions
    /// The Lane belongs to the Face of patch `f`.
    ///
    /// # Cost
    /// Constant except on periodic Faces with several Loops, where the Loop and Lane are located by position.
    pub(crate) fn lane_curve<'a>(&'a self, f: usize, lane: LaneRef<'a>) -> &'a PCurve {
        let patch = &self.flattening.patches()[f];
        if patch.loops.len() == 1 || !patch.surface.is_periodic() {
            return lane.pcurve();
        }
        let l = lane
            .face()
            .loops()
            .position(|lp| lp.id() == lane.r#loop().id())
            .expect("a Lane belongs to a Loop of its Face");
        &patch.loops[l][lane.position()].pcurve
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
    /// at its parameter `at`, a closed curve where it `closes` ([`Flattening::image_of`]).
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
        closes: bool,
    ) -> Result<FlatImage, FeatureError> {
        self.flattening
            .image_of(f, pcurve, range, at, closes)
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

    /// The Curve of the piece `piece` with the map of the parameter of the curve of the flat onto its own, (C, scale,
    /// shift): the Curve a fixed curve was converted from; for every other piece the Curve its curve in the parameter
    /// plane describes on the Surface of its patch, the analytic Curve wherever it is one ([`PCurve::curve_on`]).
    ///
    /// # Cost
    /// A clone of the Curve; that of [`PCurve::curve_on`] for a piece of the flat.
    fn piece_curve(&self, piece: &FacesPiece) -> (Curve, f64, f64) {
        if let Some(kept) = &piece.curve {
            return kept.clone();
        }
        let flat = &piece.flat;
        let (curve, scale, shift) = flat.pcurve.curve_on(&self.flattening.patches()[flat.patch].surface);
        (curve, scale * flat.scale, scale * flat.shift + shift)
    }

    /// The image of one piece on its Face: its Curve ([`SurfacePlacement::piece_curve`]), run along the curve of the
    /// flat.
    fn image_piece(&self, piece: FacesPiece) -> ImagePiece {
        let (s0, s1) = piece.flat.range;
        // The parameter of the Curve over that of the curve of the flat: t = factor · s + offset.
        let (curve, factor, offset) = self.piece_curve(&piece);
        let (a, b) = (factor * s0 + offset, factor * s1 + offset);
        let (curve, t0, t1) = match compare_exact(
            factor,
            0.0,
            "the factor of the map of a piece onto its Curve is not zero; its sign says whether the Curve runs against \
             the curve of the flat",
        ) {
            Ordering::Less => (curve.reversed(), -a, -b),
            Ordering::Equal | Ordering::Greater => (curve, a, b),
        };
        let flat = piece.flat;
        ImagePiece {
            patch: flat.patch,
            range: flat.range,
            curve,
            t0,
            t1,
            exact: flat.exact,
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
                return Some(self.flattening.point_on_main_turn(f, uv));
            }
            beyond = beyond.or(Some((f, uv)));
        }
        beyond.map(|(f, uv)| self.flattening.point_on_main_turn(f, uv))
    }

    /// The metric of the Faces laid flat ([`FacesMetric`]) where the flattening strains a Face, so that a length on
    /// the Faces is the length of its image; none where every Face unrolls, where it is the flat's own everywhere.
    fn metric(&self) -> Option<Arc<dyn PlaneMetric>> {
        self.flattening
            .largest_change()
            .map(|_| Arc::new(FacesMetric::new(self.flattening.clone())) as Arc<dyn PlaneMetric>)
    }
}

/// The error of a parameter of the feature.
fn parameter(error: ParameterError) -> FeatureError {
    FeatureError::Parameter(error)
}

/// The Faces `faces` of `world` as patches, in their order, and the joins between them (module doc, Patches and Joins),
/// with their size as the lever, without laying them flat: the Faces a feature after a Surface Sketch imprints the
/// images of the sketch into, as they are when it regenerates.
///
/// # Preconditions
/// Every Face of `faces` lives in `world`, each once.
///
/// # Cost
/// O(lanes), a copy of the curve in the parameter plane of every lane, and a normal comparison per Edge two of the
/// Faces share without the smooth flag.
pub(crate) fn patches_of(world: &World, faces: &[FaceId]) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
    let refs: Vec<FaceRef<'_>> = faces.iter().map(|&face| world.face(face)).collect();
    patches_and_joins(&refs, lever(&refs))
}

/// The size of the Faces `faces`, the diagonal of their box in space: the lever with which the smoothness of their
/// Edges and of the poles of their Surfaces is judged (module doc, Joins).
fn lever(faces: &[FaceRef<'_>]) -> f64 {
    faces
        .iter()
        .fold(Box3::empty(), |b, f| b.union(&f.space_box()))
        .diagonal()
}

/// The patches of the Faces `faces` and their joins (module doc), with `lever` for the smoothness of an Edge.
fn patches_and_joins(faces: &[FaceRef<'_>], lever: f64) -> (Vec<FlatPatch>, Vec<FlatJoin>) {
    let mut at: BTreeMap<LaneId, (usize, usize, usize)> = BTreeMap::new();
    let mut patches: Vec<FlatPatch> = faces
        .iter()
        .enumerate()
        .map(|(f, face)| {
            let layout = (face.surface().is_periodic() && face.loops().nth(1).is_some()).then(|| face.uv_layout());
            FlatPatch {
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
                                flat_lane(lane, layout.as_ref().map_or(Vec2::ZERO, |layout| layout.shifts[l]))
                            })
                            .collect()
                    })
                    .collect(),
                winds: winding_axis(*face),
            }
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

/// The Lane of a patch over the range of its Edge, shifted to the periodic copy of its Loop.
fn flat_lane(lane: LaneRef<'_>, shift: Vec2) -> FlatLane {
    let edge = lane.edge();
    FlatLane {
        pcurve: if pm_numerics::equal_exact(
            &shift,
            &Vec2::ZERO,
            "a shift by whole periods is exactly zero in the original copy",
        ) {
            lane.pcurve().clone()
        } else {
            lane.pcurve().shifted(shift)
        },
        range: (edge.t0(), edge.t1()),
        backwards: lane.direction() == Direction::Against,
        join: None,
        ring: edge.is_ring(),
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
        .u_direction(uv, face.uv_box().center(), LINEAR_RESOLUTION)
        .expect("S_u, at a pole S_uv, does not vanish at the origin on a smooth Face");
    Frame::new(surface.eval(uv.x, uv.y), face.normal(uv), along)
        .expect("S_u lies in the tangent plane, across the normal")
}
