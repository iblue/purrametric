//! Project Curve: a curve feature that projects curves of sketches or curve features along a direction onto Faces of
//! the part. Its curve is the part of the Faces that projects onto the source: every point of the Faces whose image
//! along the direction lies on the image of the source in the plane of the projection, and whose height over that
//! plane lies on the side of the sense ([`ProjectionSense`]). The operation of the projection
//! ([`OperationsWorld::projection`]) finds that set with the arrangement and orders it; this feature resolves the
//! source, the plane and the Faces, lays the source into the plane, names what the operation returns and puts the
//! curve into the state. The world does not change.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, JointKind, MeasuredChain, Plane};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec3, compare_with_tolerance, larger_exact, smaller_exact,
};
use pm_operations::prelude::*;
use pm_operations::{
    BoundaryChain, BoundaryCurve, PlanarError, ProfileContour, ProfileSegment, Projection, ProjectionError,
    ProjectionFace,
};
use pm_topology::{Direction, FaceId};

use crate::curves::{CurveEntry, CurveFailure, PieceOnFace, curve_piece_names};
use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind};
use crate::feature::FeatureHeader;
use crate::plane_choice::PlaneChoice;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::state::State;
use crate::tool::THROUGH_ALL_MARGIN;

/// Which Faces a projection projects onto.
#[derive(Clone, Debug, PartialEq)]
pub enum FaceScope {
    /// Every Face of every Body of the state, of solids and sheets.
    Every,
    /// The Faces the references resolve to, each with [`Need::Many`].
    Chosen(Vec<Reference>),
}

/// Which heights over the plane of a projection count: the sense of the direction against the normal of the plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProjectionSense {
    /// Every height: the Faces on both sides of the plane.
    Both,
    /// The heights along the normal of the plane, from the plane on.
    Along,
    /// The heights against the normal of the plane, from the plane on.
    Against,
}

/// What a regenerated projection reports for its page: its pieces and corners, its length and whether it closes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveReport {
    /// The number of pieces of the curve.
    pub pieces: usize,
    /// The number of its joints of the kind [`JointKind::Corner`].
    pub corners: usize,
    /// Its length, in mm; none where a length does not converge.
    pub length: Option<f64>,
    /// True if it returns to its start.
    pub closed: bool,
}

impl CurveReport {
    /// The report of the curve `entry`.
    ///
    /// # Cost
    /// The length of every piece ([`MeasuredChain::new`]).
    pub fn of(entry: &CurveEntry) -> CurveReport {
        let points = entry.point_names().len();
        CurveReport {
            pieces: entry.piece_names().len(),
            corners: (0..points)
                .filter(|&k| entry.joint(k) == Some(JointKind::Corner))
                .count(),
            length: MeasuredChain::new(entry.chain()).ok().map(|m| m.length()),
            closed: entry.chain().is_closed(),
        }
    }
}

/// A Project Curve feature: curves of sketches or curve features projected along the normal of a plane onto Faces.
///
/// Invariant: at least one reference of the source. Established by [`ProjectCurveFeature::new`].
///
/// # Cost
/// The header, the references and a few bytes: about 80 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectCurveFeature {
    header: FeatureHeader,
    hidden: bool,
    source: Vec<Reference>,
    along: Option<PlaneChoice>,
    faces: FaceScope,
    sense: ProjectionSense,
}

impl ProjectCurveFeature {
    /// The kinds of objects the source takes: entities of sketches and construction curves.
    pub const SOURCE_KINDS: [EntityKind; 2] = [EntityKind::SketchEntity, EntityKind::Curve];

    /// A Project Curve named `name` (e.g. ProjectCurve 1, drawn with [`crate::Part::new_feature_name`]), not
    /// suppressed and shown.
    ///
    /// # Parameters
    /// - `source`: the references to the curves to project, which join into one chain.
    /// - `along`: the plane whose normal is the direction of the projection; none for the plane of the source.
    /// - `faces`: the Faces projected onto.
    /// - `sense`: which heights over the plane count.
    ///
    /// # Preconditions
    /// At least one reference of the source.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{FaceScope, ProjectCurveFeature, ProjectionSense};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let line = Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::Line, 1);
    /// let source = vec![Reference::restore(EntityKind::SketchEntity, line)];
    /// let name = Name::numbered(None, Token::ProjectCurve, 1);
    /// let feature = ProjectCurveFeature::new(name, source, None, FaceScope::Every, ProjectionSense::Both);
    /// assert_eq!(feature.references().len(), 1);
    /// ```
    pub fn new(
        name: Name,
        source: Vec<Reference>,
        along: Option<PlaneChoice>,
        faces: FaceScope,
        sense: ProjectionSense,
    ) -> ProjectCurveFeature {
        assert!(!source.is_empty(), "a projection has a source");
        ProjectCurveFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            source,
            along,
            faces,
            sense,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// True if the curve is hidden: the views of the application do not show it. Hiding changes no state.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the curve or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// The references to the curves to project.
    pub fn source(&self) -> &[Reference] {
        &self.source
    }

    /// The plane whose normal is the direction; none for the plane of the source.
    pub fn along(&self) -> Option<&PlaneChoice> {
        self.along.as_ref()
    }

    /// The Faces projected onto.
    pub fn faces(&self) -> &FaceScope {
        &self.faces
    }

    /// Which heights over the plane count.
    pub fn sense(&self) -> ProjectionSense {
        self.sense
    }

    /// The references, in the order of the fields: the source, the plane (where it is a reference), the chosen Faces.
    pub fn references(&self) -> Vec<&Reference> {
        let faces: &[Reference] = match &self.faces {
            FaceScope::Every => &[],
            FaceScope::Chosen(faces) => faces,
        };
        self.source
            .iter()
            .chain(self.along.as_ref().and_then(PlaneChoice::reference))
            .chain(faces)
            .collect()
    }

    /// Replaces reference number `index` in the order of [`ProjectCurveFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let faces: &mut [Reference] = match &mut self.faces {
            FaceScope::Every => &mut [],
            FaceScope::Chosen(faces) => faces,
        };
        let slot = self
            .source
            .iter_mut()
            .chain(self.along.as_mut().and_then(PlaneChoice::reference_mut))
            .chain(faces)
            .nth(index)
            .unwrap_or_else(|| panic!("a Project Curve has no reference {index}"));
        *slot = reference;
    }

    /// The index of the first reference of the chosen Faces.
    fn first_face(&self) -> usize {
        self.source.len() + usize::from(self.along.as_ref().and_then(PlaneChoice::reference).is_some())
    }

    /// The plane of the projection in `input` and the source chain: the chosen plane, or the plane of the source.
    ///
    /// # Errors
    /// See [`ProjectCurveFeature::regenerate`], steps 1 and 2.
    fn plane_and_source(&self, ctx: &mut Regeneration<'_>) -> Result<(Plane, BoundaryChain), FeatureError> {
        let mut hits: Vec<Located> = Vec::new();
        for index in 0..self.source.len() {
            for hit in ctx.resolve_among(index, &Self::SOURCE_KINDS, Need::Many)?.hits {
                if !hits.contains(&hit) {
                    hits.push(hit);
                }
            }
        }
        let input = ctx.input();
        let chain = input.curve_chain(&hits, CurveFailure::of_chain)?;
        let all = input.boundary_curves(&hits)?;
        let tol_of = |source: &Name| {
            all.iter()
                .find(|c| c.source == *source)
                .map_or(LINEAR_RESOLUTION, |c| c.tol)
        };
        let curves: Vec<BoundaryCurve> = chain
            .chain
            .pieces()
            .iter()
            .zip(&chain.sources)
            .map(|(piece, source)| BoundaryCurve {
                curve: piece.curve.clone(),
                t0: piece.t0,
                t1: piece.t1,
                tol: tol_of(source),
                source: source.clone(),
            })
            .collect();
        let plane = match &self.along {
            Some(choice) => {
                let index = self.source.len();
                let chosen = choice.chosen(input, |_| ctx.resolve_among(index, &PlaneChoice::KINDS, Need::One))?;
                Plane::new(chosen.frame(false))
            }
            None => {
                let mut planes: Vec<Plane> = Vec::new();
                for hit in &hits {
                    if let Located::SketchEntity(s, _) = hit {
                        let plane = Plane::new(*input.sketch_at(*s).sketch.frame());
                        if !planes.contains(&plane) {
                            planes.push(plane);
                        }
                    }
                }
                BoundaryCurve::plane_of(&curves, &planes).map_err(|error| match error {
                    PlanarError::NotPlanar(_) => FeatureError::Curve(CurveFailure::ProjectionNoDirection {
                        sources: chain.sources.clone(),
                    }),
                    other => panic!("the plane of curves fails only by not being planar, got {other:?}"),
                })?
            }
        };
        Ok((plane, chain))
    }

    /// The Faces projected onto, in `ctx`'s input.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve.
    fn chosen_faces(&self, ctx: &mut Regeneration<'_>) -> Result<Vec<FaceId>, FeatureError> {
        match &self.faces {
            FaceScope::Every => Ok(ctx.input().world().faces().iter().map(|(f, _)| f).collect()),
            FaceScope::Chosen(faces) => {
                let first = self.first_face();
                ctx.resolve_faces(first..first + faces.len())
            }
        }
    }

    /// The direction of the projection in the input of `ctx` and a place on the source to show it at: the middle of the
    /// first piece of the source and the normal of the plane of the projection, reversed for
    /// [`ProjectionSense::Against`]; none where the source or the plane does not resolve. For the arrow of the preview.
    ///
    /// # Cost
    /// The resolution of the source and of the plane.
    pub(crate) fn direction(&self, ctx: &mut Regeneration<'_>) -> Option<(Vec3, Vec3)> {
        let (plane, source) = self.plane_and_source(ctx).ok()?;
        let piece = &source.chain.pieces()[0];
        Some((
            piece.curve.eval((piece.t0 + piece.t1) / 2.0),
            self.signed(plane.frame().z()),
        ))
    }

    /// `normal` in the sense of the projection: reversed for [`ProjectionSense::Against`].
    fn signed(&self, normal: Vec3) -> Vec3 {
        match self.sense {
            ProjectionSense::Against => -normal,
            ProjectionSense::Both | ProjectionSense::Along => normal,
        }
    }

    /// Regenerates the projection:
    ///
    /// 1. **Source:** every reference of the source resolved with [`Need::Many`] to entities of sketches and
    ///    construction curves, double hits removed, joined into one chain ([`State::curve_chain`]).
    /// 2. **Plane:** the chosen plane ([`PlaneChoice`]), else the plane of the source by the rule of the planar faces
    ///    ([`BoundaryCurve::plane_of`]): the first plane of a sketch of the source that holds every piece, else the
    ///    plane through the pieces; none is [`CurveFailure::ProjectionNoDirection`]. The direction d is its normal.
    /// 3. **Image:** every piece moved onto the plane along d ([`Curve::projected_along`]); a piece whose image has no
    ///    exact form (a Curve on a Surface, the helix) is fitted first ([`GeometricAlgorithmsCurve::fitted`]) and its
    ///    fit moved. A piece whose tangent lies along d somewhere ([`CurveEval::tangent_along`]) or whose image is not
    ///    provably regular there is [`CurveFailure::SourceAlongDirection`].
    /// 4. **Heights:** the extent of the boxes of the Faces along d over the plane, grown by
    ///    [`THROUGH_ALL_MARGIN`] on both sides; with [`ProjectionSense::Along`] cut to the heights from 0 on, with
    ///    [`ProjectionSense::Against`] to those up to 0; none left is [`CurveFailure::ProjectionMisses`].
    /// 5. **Projection** ([`OperationsWorld::projection`]): the chain of pieces on the Faces, in the order of the
    ///    source and the height; its errors as the [`CurveFailure`] of the same name.
    /// 6. **Curve:** the pieces as a chain ([`CurveEntry::new`]), each named after the curve and the evidence around it
    ///    ([`curve_piece_names`]): its Face, its piece of the source, and at each end the Edges and Vertices of the
    ///    Faces there and the pieces of the source over a corner; each point with the tolerance of its group; each
    ///    piece on its Face with its curve there. A joint that turns back is [`CurveFailure::TurnsBack`].
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`FeatureError::Curve`] with the failures above and those of the chain of the
    /// source ([`CurveFailure::of_chain`]); [`FeatureError::Operation`] with the error of the profile of the image.
    ///
    /// # Cost
    /// The resolutions, a fit per piece of the source without an exact image, and the projection.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (plane, source) = self.plane_and_source(ctx)?;
        let faces = self.chosen_faces(ctx)?;
        let contour = image(&plane, &source)?;
        let input = ctx.input();
        let heights = self.heights(input, &plane, &faces)?;
        let names = &source.sources;
        let projection = ctx
            .operation(OperationKind::Projection, |world| {
                world.projection(&plane, &contour, heights, &faces)
            })
            .map_err(|error| projection_failure(ctx.input(), names, error))?;
        let name = self.header.name().clone();
        let closed = source.chain.is_closed();
        let entry = entry(ctx.input(), &name, &projection, names, closed)?;
        ctx.state_mut().push_curve(entry);
        Ok(())
    }

    /// The heights over `plane` the projection takes (step 4 of [`ProjectCurveFeature::regenerate`]).
    ///
    /// # Errors
    /// [`CurveFailure::ProjectionMisses`] for no Face or no height on the side of the sense.
    fn heights(&self, input: &State, plane: &Plane, faces: &[FaceId]) -> Result<(f64, f64), FeatureError> {
        let misses = || FeatureError::Curve(CurveFailure::ProjectionMisses);
        if faces.is_empty() {
            return Err(misses());
        }
        let world = input.world();
        let bounds = faces.iter().fold(Box3::empty(), |b, &f| {
            b.union(&world.face(f).bounding_box(&Transform::IDENTITY))
        });
        let d = plane.frame().z();
        let offset = plane.frame().origin().dot(d);
        let (lo, hi) = bounds.extent_along(d);
        let (lo, hi) = (lo - offset, hi - offset);
        match self.sense {
            ProjectionSense::Both => Ok((lo - THROUGH_ALL_MARGIN, hi + THROUGH_ALL_MARGIN)),
            ProjectionSense::Along => match compare_with_tolerance(hi, 0.0, THROUGH_ALL_MARGIN) {
                Comparison::Less | Comparison::Within => Err(misses()),
                Comparison::Greater => Ok((
                    larger_exact(
                        lo - THROUGH_ALL_MARGIN,
                        0.0,
                        "the lower end of the range, the plane or below it: continuous in both, no side decided",
                    ),
                    hi + THROUGH_ALL_MARGIN,
                )),
            },
            ProjectionSense::Against => match compare_with_tolerance(lo, 0.0, THROUGH_ALL_MARGIN) {
                Comparison::Greater | Comparison::Within => Err(misses()),
                Comparison::Less => Ok((
                    lo - THROUGH_ALL_MARGIN,
                    smaller_exact(
                        hi + THROUGH_ALL_MARGIN,
                        0.0,
                        "the upper end of the range, the plane or above it: continuous in both, no side decided",
                    ),
                )),
            },
        }
    }
}

/// The image of the source in `plane` along its normal, as a contour: one segment per piece in the direction of the
/// source, named after its piece (step 3 of [`ProjectCurveFeature::regenerate`]).
///
/// # Errors
/// [`CurveFailure::SourceAlongDirection`] for a piece whose tangent lies along the normal, or whose image is not
/// provably regular.
fn image(plane: &Plane, source: &BoundaryChain) -> Result<ProfileContour, FeatureError> {
    let d = plane.frame().z();
    let along = |name: &Name, at: Vec3| {
        FeatureError::Curve(CurveFailure::SourceAlongDirection {
            source: name.clone(),
            at,
        })
    };
    let onto = |p: Vec3| p + d * plane.distance_along(p, d);
    let chain = &source.chain;
    let mut segments = Vec::with_capacity(chain.pieces().len());
    for (piece, name) in chain.pieces().iter().zip(&source.sources) {
        if let Some(t) = piece.curve.tangent_along(d, piece.t0, piece.t1) {
            return Err(along(name, piece.curve.eval(t)));
        }
        let middle = piece.curve.eval((piece.t0 + piece.t1) / 2.0);
        let exact = match piece.curve.projected_along(d, plane) {
            Some(found) => Some(found),
            None => {
                let (fit, _) = piece
                    .curve
                    .fitted(piece.t0, piece.t1, false)
                    .map_err(|_| along(name, middle))?;
                Curve::Nurbs(Arc::new(fit)).projected_along(d, plane)
            }
        };
        let (curve, scale, shift) = exact.ok_or_else(|| along(name, middle))?;
        segments.push(ProfileSegment {
            curve,
            t0: scale * piece.t0 + shift,
            t1: scale * piece.t1 + shift,
            direction: if piece.reversed {
                Direction::Against
            } else {
                Direction::Along
            },
            name: name.clone(),
        });
    }
    let pieces = chain.pieces();
    let closed = chain.is_closed();
    let mut corners: Vec<Vec3> = match (closed, pieces) {
        (true, [_]) => Vec::new(),
        _ => pieces.iter().map(|p| onto(p.start())).collect(),
    };
    if !closed {
        corners.push(onto(pieces[pieces.len() - 1].end()));
    }
    let names = &source.sources;
    Ok(ProfileContour {
        segments,
        corners,
        ends: (!closed).then(|| [names[0].clone(), names[names.len() - 1].clone()]),
    })
}

/// The failure of the feature for the error of the projection: the Faces by their names, the segments by the names of
/// their pieces of the source.
fn projection_failure(input: &State, sources: &[Name], error: ProjectionError) -> FeatureError {
    let face = |f: FaceId| input.world().face(f).name().clone();
    let faces = |fs: Vec<FaceId>| fs.into_iter().map(face).collect();
    FeatureError::Curve(match error {
        ProjectionError::Profile(error) => {
            return FeatureError::Operation(OperationFailure {
                operation: OperationKind::Projection,
                error: OperationError::Profile(error),
                objects: sources.to_vec(),
                position: None,
            });
        }
        ProjectionError::Misses => CurveFailure::ProjectionMisses,
        ProjectionError::Several { faces: fs, count, at } => CurveFailure::ProjectionSeveral {
            faces: faces(fs),
            count,
            at,
        },
        ProjectionError::Branches { faces: fs, at } => CurveFailure::ProjectionBranches { faces: faces(fs), at },
        ProjectionError::FaceOnSheet { face: f, source } => CurveFailure::FaceOnProjection {
            face: face(f),
            source: sources[source].clone(),
        },
        ProjectionError::SourceOverlaps { sources: [a, b] } => CurveFailure::SourceImageOverlaps {
            sources: vec![sources[a].clone(), sources[b].clone()],
        },
        ProjectionError::Intersection { faces: fs } => CurveFailure::ProjectionFailed {
            faces: fs
                .into_iter()
                .map(|f| match f {
                    ProjectionFace::Source(k) => sources[k].clone(),
                    ProjectionFace::Face(f) => face(f),
                })
                .collect(),
        },
    })
}

/// The curve of the projection named `name` (step 6 of [`ProjectCurveFeature::regenerate`]).
///
/// # Errors
/// [`CurveFailure::TurnsBack`].
fn entry(
    input: &State,
    name: &Name,
    projection: &Projection,
    sources: &[Name],
    closed_source: bool,
) -> Result<CurveEntry, FeatureError> {
    let world = input.world();
    let count = projection.pieces.len();
    let n = sources.len();
    // The pieces of the source at corner c: the one that ends there and the one that starts there.
    let around_corner = |c: usize| -> Vec<Name> {
        let mut names = Vec::new();
        if c > 0 || closed_source {
            names.push(sources[(c + n - 1) % n].clone());
        }
        if c < n {
            names.push(sources[c].clone());
        }
        names
    };
    let bounds: Vec<Vec<Name>> = projection
        .pieces
        .iter()
        .map(|piece| {
            let mut evidence = vec![world.face(piece.face).name().clone(), sources[piece.source].clone()];
            for end in &piece.ends {
                evidence.extend(end.bounds.iter().cloned());
                evidence.extend(end.corner.map(around_corner).unwrap_or_default());
            }
            evidence.sort();
            evidence.dedup();
            evidence
        })
        .collect();
    let boxes = projection
        .pieces
        .iter()
        .map(|piece| piece.curve.bounding_box(piece.t0, piece.t1))
        .collect();
    let pieces = curve_piece_names(name, name, bounds, boxes);
    let chain = CurveChain::new(
        projection
            .pieces
            .iter()
            .map(|piece| ChainPiece::new(piece.curve.clone(), piece.t0, piece.t1, false))
            .collect(),
        projection.closed,
    );
    let mut tolerances: Vec<f64> = projection.pieces.iter().map(|piece| piece.ends[0].tol).collect();
    if !projection.closed {
        tolerances.push(projection.pieces[count - 1].ends[1].tol);
    }
    let on = projection
        .pieces
        .iter()
        .map(|piece| {
            piece.pcurve.as_ref().map(|pcurve| {
                let face = world.face(piece.face);
                PieceOnFace {
                    face: face.name().clone(),
                    surface: face.surface().clone(),
                    pcurve: pcurve.clone(),
                }
            })
        })
        .collect();
    CurveEntry::new(name.clone(), chain, pieces, tolerances, on).map_err(FeatureError::Curve)
}
