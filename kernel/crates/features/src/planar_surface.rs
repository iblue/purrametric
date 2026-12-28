//! The planar surface feature: planar faces bounded by curves that close in one plane
//! ([`OperationsWorld::planar_faces`]). What is chosen is the boundary: regions and curves of sketches, edges of
//! bodies and pieces of either, also mixed. The faces lie in the plane through the boundary, whichever planes its
//! sketches lie on. Every face is a new sheet; nothing is joined to the bodies whose edges were chosen.
//!
//! | Chosen | Adds to the boundary |
//! |---|---|
//! | a region of a sketch | the loops of the profile of the chosen regions of its sketch, adjacent ones united |
//! | a curve of a sketch | the whole entity |
//! | a piece of a curve of a sketch | the curve over the range of the piece |
//! | an edge of a body | the curve of the edge between its vertices, with its tolerance |
//! | a piece of an edge | the curve of the edge over the range of the piece, with the tolerance of the edge |

use std::sync::Arc;

use pm_geometry::Plane;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{AgainstCurve, BoundaryCurve, PlanarCell, PlanarError, PlanarSide, ProfileLoop};
use pm_sketch::SketchError;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind};
use crate::feature::FeatureHeader;
use crate::held_references::feature_accessors;
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::state::SketchEntry;
use crate::tool::{EdgeNames, profile_loops};

/// Planar faces bounded by chosen curves.
///
/// Invariant: at least one reference. Established by [`PlanarSurfaceFeature::new`].
///
/// # Cost
/// The header and a pointer per reference: about 50 bytes plus 8 per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarSurfaceFeature {
    header: FeatureHeader,
    boundary: Vec<Reference>,
}

feature_accessors!(
    /// The references: the boundary.
    PlanarSurfaceFeature { boundary }
);

impl PlanarSurfaceFeature {
    /// The kinds a reference of the boundary resolves to: regions and curves of sketches, pieces of the curves, edges
    /// of bodies, pieces of them and construction curves.
    pub const KINDS: [EntityKind; 6] = [
        EntityKind::Region,
        EntityKind::SketchEntity,
        EntityKind::SketchPiece,
        EntityKind::Edge,
        EntityKind::EdgePiece,
        EntityKind::Curve,
    ];

    /// The feature named `name` (e.g. PlanarSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `boundary`: references to the regions and curves of sketches, to the edges of bodies and to pieces of curves
    ///   and edges that bound the faces, in the order they were chosen: the first of them tells which way the faces
    ///   face.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::PlanarSurfaceFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::PlanarSurface, 1);
    /// let region = Reference::restore(EntityKind::Region, Name::numbered(None, Token::Region, 1));
    /// let planar = PlanarSurfaceFeature::new(name.clone(), vec![region.clone()]);
    /// assert_eq!(planar.header().name(), &name);
    /// assert_eq!(planar.boundary(), &[region][..]);
    /// ```
    pub fn new(name: Name, boundary: Vec<Reference>) -> PlanarSurfaceFeature {
        assert!(
            !boundary.is_empty(),
            "a planar surface is bounded by at least one curve"
        );
        PlanarSurfaceFeature {
            header: FeatureHeader::new(name),
            boundary,
        }
    }

    /// The references to what bounds the faces, each resolved with [`Need::Many`] to one of
    /// [`PlanarSurfaceFeature::KINDS`].
    pub fn boundary(&self) -> &[Reference] {
        &self.boundary
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving:** every reference with [`Need::Many`] to one of [`PlanarSurfaceFeature::KINDS`], double hits
    ///    removed.
    /// 2. **The boundary:** per sketch the loops of the profiles of its chosen regions
    ///    ([`pm_sketch::Sketch::profiles`]), carried into space; every chosen curve of a sketch as a whole and every
    ///    chosen piece of one over its range, every chosen edge or piece of one with its curve, its range and the
    ///    tolerance of the edge, and every piece of a chosen construction curve ([`crate::State::curve_pieces`]), as
    ///    curves still to be joined.
    /// 3. **The plane and the side** ([`PlanarSide`]): the faces lie in the plane through the boundary. Where that
    ///    is the plane of a chosen sketch, the first that holds the whole boundary, they face along its normal.
    ///    Otherwise the loop of the new face runs against the first lane of the first chosen edge, or of the edge the
    ///    first chosen piece belongs to: the face continues the face of that lane, like a lid, e.g. on an arc of a body
    ///    closed by its chord from a sketch on another plane. Without an edge the faces face along the normal of the
    ///    plane through the curves.
    /// 4. **The faces** ([`OperationsWorld::planar_faces`]): the curves are joined into loops, the loops nested, and
    ///    every outer contour becomes a sheet `Body()` of one face `Face(sources of its outer contour)`; every edge is
    ///    `Copy(source)`. A stretch of the regions several entities share is a source of each
    ///    ([`pm_sketch::SketchSegment::name`]): its edge is named once per entity, merged, `Merged(Copy(a), Copy(b))`,
    ///    and the face once per choice of one entity per such stretch ([`crate::Creator::created_for_each`]).
    /// 5. **Naming** at the end of the feature, as for every feature: the vertices, and what tells same-named sheets,
    ///    faces and edges apart.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve, with [`ReferenceError::WrongKind`] for an
    /// object of a Surface Sketch, which lies on its Faces and in no plane; [`FeatureError::Sketch`] for a chosen point
    /// entity ([`SketchError::WrongEntityKind`]), an entity without a valid curve and the errors of the profiles of
    /// the regions; [`FeatureError::Operation`] with the error of the operation and the curves it names (each entity
    /// of a stretch several share): a chain that stays open, more than two curves at a point, curves that cross, a
    /// loop without an area, curves that lie in no common plane or on one line.
    ///
    /// # Cost
    /// The resolutions, the profiles of the regions, and the operation: O(n²) for n curves.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let mut hits: Vec<Located> = Vec::new();
        for index in 0..self.boundary.len() {
            for hit in ctx.resolve_among(index, &Self::KINDS, Need::Many)?.hits {
                if ctx.input().on_faces(hit) {
                    return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
                }
                if !hits.contains(&hit) {
                    hits.push(hit);
                }
            }
        }
        // The regions per sketch, in the order the sketches are first hit; the loose curves in the order chosen.
        // Regions of a spatial sketch are a group per plane, with the first of them by its index.
        let mut regions: Vec<(u32, u32, Vec<Name>)> = Vec::new();
        let mut curves: Vec<BoundaryCurve> = Vec::new();
        // What tells the side: the planes of the chosen sketches, in the order the sketches are first hit, and the
        // first lane of the first chosen edge.
        let mut sketches: Vec<u32> = Vec::new();
        let mut against: Option<AgainstCurve> = None;
        let state = ctx.input();
        for &hit in &hits {
            let source = state.name_of(hit);
            if let Located::Region(sketch, _) | Located::SketchEntity(sketch, _) | Located::SketchPiece(sketch, _) = hit
                && !sketches.contains(&sketch)
            {
                sketches.push(sketch);
            }
            match hit {
                Located::Region(sketch, r) => {
                    let of_sketch = &state.sketch_at(sketch).regions;
                    let plane_of = |r: u32| &of_sketch[r as usize];
                    let joined = regions
                        .iter_mut()
                        .find(|(s, first, _)| *s == sketch && plane_of(*first).shares_plane(plane_of(r)));
                    match joined {
                        Some((_, _, names)) => names.push(source),
                        None => regions.push((sketch, r, vec![source])),
                    }
                }
                Located::SketchEntity(..) | Located::SketchPiece(..) | Located::Curve(_) => {
                    let pieces = state
                        .curve_pieces(hit)?
                        .ok_or_else(|| FeatureError::Sketch(SketchError::WrongEntityKind(source.clone())))?;
                    curves.extend(pieces);
                }
                Located::Edge(edge) | Located::EdgePiece(edge, _) => {
                    let (curve, t0, t1) = state.curve_of(hit)?.expect("an edge and a piece of one have a curve");
                    let edge = state.world().edge(edge);
                    if against.is_none() {
                        let lane = edge.lanes().next().expect("an edge of a body has a lane");
                        against = Some(AgainstCurve {
                            curve: curves.len(),
                            direction: lane.direction(),
                        });
                    }
                    curves.push(BoundaryCurve {
                        curve,
                        t0,
                        t1,
                        tol: edge.tolerance(),
                        source,
                    });
                }
                _ => panic!(
                    "a reference of the boundary resolves to a region, a curve of a sketch, an edge, a piece of either \
                     or a construction curve"
                ),
            }
        }
        // The sketch each group of regions lies in: a spatial one laid into their plane.
        let mut placed: Vec<(u32, Arc<SketchEntry>, &[Name])> = Vec::new();
        for (sketch, _, names) in &regions {
            let laid = state.sketch_at(*sketch).in_plane_of(names, &[]);
            let entry = laid
                .map_err(FeatureError::Sketch)?
                .map_or_else(|| state.shared_sketch(*sketch), Arc::new);
            placed.push((*sketch, entry, names));
        }
        // Of a spatial sketch the planes of its regions come before the plane z = 0 of its frame, which the contours of
        // its curves are measured by.
        let mut planes: Vec<Plane> = Vec::new();
        for &sketch in &sketches {
            let of_regions = placed.iter().filter(|(s, _, _)| *s == sketch);
            planes.extend(of_regions.map(|(_, entry, _)| Plane::new(*entry.sketch.frame())));
            planes.push(Plane::new(*state.sketch_at(sketch).sketch.frame()));
        }
        let side = PlanarSide { planes, against };
        let mut loops: Vec<ProfileLoop> = Vec::new();
        for (_, entry, names) in &placed {
            let place = entry.sketch.frame().to_world();
            for profile in entry.sketch.profiles(names).map_err(FeatureError::Sketch)? {
                loops.extend(profile_loops(&profile.loops, &place));
            }
        }
        // The names of the pieces of entities of the regions, merged where a stretch lies on several; the name of every
        // other source is that of a curve or an edge as it is.
        let mut pieces: Vec<&Name> = loops.iter().flat_map(|l| l.segments.iter().map(|s| &s.name)).collect();
        pieces.sort();
        let kind = |source: &Name| match pieces.binary_search(&source) {
            Ok(_) => EdgeNames::Entities,
            Err(_) => EdgeNames::Edges,
        };
        let creator = ctx.creator().clone();
        let name = |cell: PlanarCell<'_>| match cell {
            PlanarCell::Body => creator.created(Token::Body, Vec::new()),
            PlanarCell::Face(of_contour) => {
                let places: Vec<&[Name]> = of_contour.iter().map(|s| kind(s).sources(s)).collect();
                creator.created_for_each(Token::Face, Name::one_of_each_as_sets(&places))
            }
            PlanarCell::Edge(source) => {
                creator.created_for_each(Token::Copy, Name::one_of_each(&[kind(source).sources(source)]))
            }
        };
        ctx.operation(OperationKind::PlanarFaces, |world| {
            world.planar_faces(side, &loops, &curves, name)
        })
        .map(|_| ())
        .map_err(|error| {
            let position = match &error {
                PlanarError::NotClosed(open) => Some(open.at),
                PlanarError::NotAChain(_)
                | PlanarError::Crosses(..)
                | PlanarError::NoArea(_)
                | PlanarError::NotPlanar(_) => None,
            };
            let named: Vec<&Name> = match &error {
                PlanarError::NotClosed(open) => open.sources(),
                PlanarError::NoArea(source) => vec![source],
                PlanarError::NotAChain(of_chain) => of_chain.iter().collect(),
                PlanarError::Crosses(first, second) => vec![first, second],
                PlanarError::NotPlanar(source) => source.iter().collect(),
            };
            let objects = named
                .into_iter()
                .flat_map(|n| kind(n).sources(n).iter().cloned())
                .collect();
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::PlanarFaces,
                error: OperationError::Planar(error),
                objects,
                position,
            })
        })
    }
}
