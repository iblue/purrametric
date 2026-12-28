//! The meowNURBS feature: a sheet of one face on the fairest NURBS surface through a closed boundary of edges of
//! bodies, curves of sketches and pieces of either, meeting the face beside each boundary edge of a sheet with the
//! continuity chosen for that piece. Its fairing decides the surface: meowNURBS ([`OperationsWorld::meow_fill`], the
//! default), drawn toward optional guides by a strength, or the thin plate of the earlier application's fill
//! ([`OperationsWorld::thin_plate_fill`]), which takes no guides. The fill is a new sheet; nothing is joined to the
//! bodies whose edges were chosen.
//!
//! | Chosen | Adds |
//! |---|---|
//! | an edge of a body, in the boundary | the edge, with its continuity |
//! | a piece of an edge, in the boundary | the edge over the range of the piece, with its continuity |
//! | a curve of a sketch, in the boundary | the whole entity, met in position |
//! | a piece of a curve of a sketch, in the boundary | the curve over the range of the piece, met in position |
//! | an edge, a curve of a sketch or a piece of either, as a guide | its curve between its ends |

use std::cmp::Ordering;

use pm_expression::NumberKind;
use pm_geometric_algorithms::{Fairing, NetSpace};
use pm_geometry::Continuity;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, compare_exact};
use pm_operations::prelude::*;
use pm_operations::{
    BoundaryCurve, Faired, MeowCell, MeowError, MeowGuide, MeowPiece, MeowSheet, MeowSource, MissedPiece, NetFailure,
};
use pm_sketch::SketchError;

use crate::error::{FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::freeform::check_space;
use crate::held_references::{feature_accessors, holds_references};
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// A piece of the boundary of a meowNURBS feature: the reference to an edge or a curve of a sketch and the continuity
/// asked for along it.
///
/// Invariant: none beyond its fields.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowBoundary {
    /// The edge or the curve of a sketch.
    pub piece: Reference,
    /// The continuity with the face beside the piece; above G0 it holds only along a boundary edge of a sheet.
    pub continuity: Continuity,
}

holds_references!(MeowBoundary { piece });

/// A meowNURBS fill through chosen edges and curves.
///
/// Invariant: at least one piece of the boundary. Established by [`MeowNurbsFeature::new`]. That the strength lies in
/// 0 to 1, that a fill by the thin plate has no guides, and the space of a chosen net is checked when it regenerates.
///
/// # Cost
/// The header, the strength, the fairing, a pointer and a level per piece and a pointer per guide: about 60 bytes plus
/// 16 per piece and 8 per guide.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowNurbsFeature {
    header: FeatureHeader,
    boundary: Vec<MeowBoundary>,
    guides: Vec<Reference>,
    strength: f64,
    fairing: Fairing,
    net: Option<NetSpace>,
}

feature_accessors!(
    /// The references: the pieces of the boundary, then the guides.
    MeowNurbsFeature { boundary, guides }
);

impl MeowNurbsFeature {
    /// The kinds a reference of the boundary or of a guide resolves to: curves of sketches, pieces of them, edges of
    /// bodies, pieces of them and construction curves.
    pub const KINDS: [EntityKind; 5] = [
        EntityKind::SketchEntity,
        EntityKind::SketchPiece,
        EntityKind::Edge,
        EntityKind::EdgePiece,
        EntityKind::Curve,
    ];

    /// The feature named `name` (e.g. MeowNurbs 1, drawn with [`crate::Part::new_feature_name`]), not suppressed,
    /// faired by meowNURBS ([`MeowNurbsFeature::with_fairing`] for the thin plate).
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `boundary`: the pieces of the boundary, each an edge of a body or a curve of a sketch with its continuity, in
    ///   the order chosen.
    /// - `guides`: references to the edges and curves of sketches the fill is drawn toward; empty for none.
    /// - `strength`: how strongly the guides draw the fill, 0 to 1 (e.g. [`pm_operations::MEOW_STRENGTH_DEFAULT`]).
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one piece of the boundary.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Continuity;
    /// use pm_features::{MeowBoundary, MeowNurbsFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::MeowNurbs, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    /// let piece = MeowBoundary { piece: edge, continuity: Continuity::G1 };
    /// let meow = MeowNurbsFeature::new(name.clone(), vec![piece.clone()], Vec::new(), 0.5);
    /// assert_eq!(meow.header().name(), &name);
    /// assert_eq!((meow.boundary(), meow.guides(), meow.strength()), (&[piece][..], &[][..], 0.5));
    /// ```
    pub fn new(name: Name, boundary: Vec<MeowBoundary>, guides: Vec<Reference>, strength: f64) -> MeowNurbsFeature {
        assert!(
            !boundary.is_empty(),
            "a meowNURBS fill is bounded by at least one piece"
        );
        MeowNurbsFeature {
            header: FeatureHeader::new(name),
            boundary,
            guides,
            strength,
            fairing: Fairing::MeowNurbs,
            net: None,
        }
    }

    /// The same feature on a net of the space `net`, or without one on the net the fill is solved on.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Continuity;
    /// use pm_geometric_algorithms::NetSpace;
    /// use pm_features::{MeowBoundary, MeowNurbsFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::MeowNurbs, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    /// let piece = MeowBoundary { piece: edge, continuity: Continuity::G1 };
    /// let net = NetSpace { degree: [5, 3], spans: [1, 1] };
    /// let meow = MeowNurbsFeature::new(name, vec![piece], Vec::new(), 0.5);
    /// assert_eq!(meow.net(), None);
    /// assert_eq!(meow.with_net(Some(net)).net(), Some(net));
    /// ```
    pub fn with_net(mut self, net: Option<NetSpace>) -> MeowNurbsFeature {
        self.net = net;
        self
    }

    /// The degree and spans of the net the fill lies on, U along the first piece; none for the net it is solved on.
    pub fn net(&self) -> Option<NetSpace> {
        self.net
    }

    /// The same feature faired by `fairing`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Continuity;
    /// use pm_features::{Fairing, MeowBoundary, MeowNurbsFeature};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::MeowNurbs, 1);
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 1));
    /// let piece = MeowBoundary { piece: edge, continuity: Continuity::G1 };
    /// let meow = MeowNurbsFeature::new(name, vec![piece], Vec::new(), 0.5);
    /// assert_eq!(meow.fairing(), Fairing::MeowNurbs);
    /// assert_eq!(meow.with_fairing(Fairing::ThinPlate).fairing(), Fairing::ThinPlate);
    /// ```
    pub fn with_fairing(mut self, fairing: Fairing) -> MeowNurbsFeature {
        self.fairing = fairing;
        self
    }

    /// What the fill is faired by.
    pub fn fairing(&self) -> Fairing {
        self.fairing
    }

    /// The numbers the feature has, to read or write: the strength of the fairing, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        vec![(
            FeatureParameter::Strength,
            NumberSlot::Real(NumberKind::Percent, &mut self.strength),
        )]
    }

    /// The pieces of the boundary, each resolved with [`Need::Many`] to one of [`MeowNurbsFeature::KINDS`].
    pub fn boundary(&self) -> &[MeowBoundary] {
        &self.boundary
    }

    /// The references to the guides, each resolved with [`Need::Many`] to one of [`MeowNurbsFeature::KINDS`].
    pub fn guides(&self) -> &[Reference] {
        &self.guides
    }

    /// How strongly the guides draw the fill, 0 to 1.
    pub fn strength(&self) -> f64 {
        self.strength
    }

    /// Regenerates the feature:
    ///
    /// 1. **Checking** the strength: 0 to 1, a number; a fill by the thin plate has no guides; the space of a chosen net
    ///    as that of a Freeform.
    /// 2. **The boundary:** every piece resolved with [`Need::Many`] to curves of sketches, edges and pieces of
    ///    either, double hits removed (the first keeps its continuity). An edge becomes [`MeowSource::Edge`] over its
    ///    range and a piece of one over the range of the piece, a curve of a sketch its whole entity in space and a
    ///    piece of one the curve over its range ([`MeowSource::Curve`] named after the entity or the piece, at the
    ///    linear resolution).
    /// 3. **The guides:** every reference resolved the same way, each hit its curve between its ends.
    /// 4. **The fill** ([`OperationsWorld::meow_fill`], by the thin plate [`OperationsWorld::thin_plate_fill`], on a
    ///    chosen net [`OperationsWorld::net_fill`]): a sheet `Body()` of one face `Face(sources of its boundary)`; every
    ///    edge is `Copy(source)`. A gap of the boundary that the fill closed by itself is a warning, and so is what a
    ///    chosen net misses per piece.
    /// 5. **Naming** at the end of the feature, as for every feature: the vertices.
    ///
    /// # Errors
    /// [`ParameterError::StrengthOutOfRange`] for a strength outside 0 to 1; [`ParameterError::GuidesWithThinPlate`]
    /// for guides of a fill by the thin plate; those of the space of a chosen net; [`FeatureError::Reference`] for a
    /// reference that does not resolve; [`FeatureError::Sketch`] for a point entity in the boundary
    /// ([`SketchError::WrongEntityKind`]) and for an entity without a valid curve; [`ParameterError::GuideNotCurve`]
    /// for a point entity as a guide; [`FeatureError::Operation`] with the error of the operation
    /// ([`OperationError::Meow`]) and the pieces it names: a chain that stays open, more than two pieces at a point.
    ///
    /// # Cost
    /// The resolutions, a clone of a shared curve per piece and guide, and the operation.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let strength = self.strength;
        let in_range = strength.is_finite()
            && compare_exact(strength, 0.0, "a strength as given, checked against its range") != Ordering::Less
            && compare_exact(strength, 1.0, "a strength as given, checked against its range") != Ordering::Greater;
        if !in_range {
            return Err(FeatureError::Parameter(ParameterError::StrengthOutOfRange { strength }));
        }
        if self.fairing == Fairing::ThinPlate && !self.guides.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::GuidesWithThinPlate));
        }
        if let Some(net) = self.net {
            check_space(net).map_err(FeatureError::Parameter)?;
        }
        let mut hits: Vec<(Located, Continuity)> = Vec::new();
        for (index, piece) in self.boundary.iter().enumerate() {
            for hit in ctx.resolve_among(index, &Self::KINDS, Need::Many)?.hits {
                if !hits.iter().any(|&(h, _)| h == hit) {
                    hits.push((hit, piece.continuity));
                }
            }
        }
        let mut guide_hits: Vec<Located> = Vec::new();
        for g in 0..self.guides.len() {
            for hit in ctx
                .resolve_among(self.boundary.len() + g, &Self::KINDS, Need::Many)?
                .hits
            {
                if !guide_hits.contains(&hit) {
                    guide_hits.push(hit);
                }
            }
        }
        let state = ctx.input();
        let mut pieces: Vec<MeowPiece> = Vec::with_capacity(hits.len());
        for &(hit, continuity) in &hits {
            let source = state.name_of(hit);
            if let Located::Curve(_) = hit {
                let curves = state.curve_pieces(hit)?.expect("a construction curve has pieces");
                pieces.extend(curves.into_iter().map(|curve| MeowPiece {
                    source: MeowSource::Curve(curve),
                    continuity,
                }));
                continue;
            }
            let source = match hit {
                Located::Edge(_) | Located::EdgePiece(..) => {
                    let (_, t0, t1) = state.curve_of(hit)?.expect("an edge and a piece of one have a curve");
                    let (Located::Edge(edge) | Located::EdgePiece(edge, _)) = hit else {
                        unreachable!("the arm takes edges and pieces of them")
                    };
                    MeowSource::Edge { edge, t0, t1, source }
                }
                Located::SketchEntity(..) | Located::SketchPiece(..) => {
                    let (curve, t0, t1) = state
                        .curve_of(hit)?
                        .ok_or_else(|| FeatureError::Sketch(SketchError::WrongEntityKind(source.clone())))?;
                    MeowSource::Curve(BoundaryCurve {
                        curve,
                        t0,
                        t1,
                        tol: LINEAR_RESOLUTION,
                        source,
                    })
                }
                _ => panic!(
                    "a piece of the boundary resolves to a curve of a sketch, an edge, a piece of either or a \
                     construction curve"
                ),
            };
            pieces.push(MeowPiece { source, continuity });
        }
        let mut guides: Vec<MeowGuide> = Vec::with_capacity(guide_hits.len());
        for &hit in &guide_hits {
            let curves = state.curve_pieces(hit)?.ok_or_else(|| {
                FeatureError::Parameter(ParameterError::GuideNotCurve {
                    guide: state.name_of(hit),
                })
            })?;
            guides.extend(curves.into_iter().map(|c| MeowGuide {
                curve: c.curve,
                t0: c.t0,
                t1: c.t1,
            }));
        }
        let creator = ctx.creator().clone();
        let name = |cell: MeowCell<'_>| match cell {
            MeowCell::Body => creator.created(Token::Body, Vec::new()),
            MeowCell::Face(sources) => creator.created(Token::Face, sources.to_vec()),
            MeowCell::Edge(source) => creator.created(Token::Copy, vec![source.clone()]),
        };
        let faired = match self.fairing {
            Fairing::MeowNurbs => Faired::MeowNurbs {
                guides: &guides,
                strength,
            },
            Fairing::ThinPlate => Faired::ThinPlate,
        };
        let whole = |sheet: MeowSheet| (sheet.gaps, Vec::new());
        let filled = ctx.operation(OperationKind::MeowFill, |world| match (self.net, self.fairing) {
            (Some(net), _) => world
                .net_fill(&pieces, faired, net, name)
                .map(|fill| (fill.gaps, fill.missed)),
            (None, Fairing::MeowNurbs) => world.meow_fill(&pieces, &guides, strength, name).map(whole),
            (None, Fairing::ThinPlate) => world.thin_plate_fill(&pieces, name).map(whole),
        });
        let (gaps, missed) = filled.map_err(|error| {
            let (objects, position) = match &error {
                MeowError::NotClosed(open) => (open.sources().into_iter().cloned().collect(), Some(open.at)),
                MeowError::OverGap(gap, _) => (gap.between.to_vec(), Some(gap.at)),
                MeowError::NotAChain(sources) => (sources.clone(), None),
                MeowError::Net(NetFailure::OffPiece { source, .. }) => (source.iter().cloned().collect(), None),
                MeowError::TooManyChains | MeowError::Fill(_) | MeowError::Net(_) => (Vec::new(), None),
            };
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::MeowFill,
                error: OperationError::Meow(error),
                objects,
                position,
            })
        })?;
        for gap in gaps {
            ctx.warn(FeatureWarning::BoundaryGapClosed(gap));
        }
        for MissedPiece {
            source,
            order,
            measured,
        } in missed
        {
            ctx.warn(FeatureWarning::ContinuityMissed {
                edge: source,
                order,
                measured,
            });
        }
        Ok(())
    }
}
