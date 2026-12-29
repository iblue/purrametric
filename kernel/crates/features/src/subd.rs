//! The Subd feature: the bodies of the surface of a control cage ([`Cage`]). The cage is the model and the bodies are
//! its image: the feature holds one cage the way a sketch feature holds its sketch, edited on its own and converted
//! when the feature regenerates. Nothing of the bodies is edited, and nothing of the cage is derived from them.
//!
//! | The cage | Creates |
//! |---|---|
//! | no face | nothing; the feature does not fail |
//! | one component, closed | a solid |
//! | one component with a boundary | a sheet |
//! | several components | a body per component |
//!
//! The feature has references only in its stored matches ([`SubdMatch`]), consumes nothing and creates only new bodies. It is mirrored, patterned and
//! transformed as a body. Regenerated anew in the copy of a pattern or the image of a mirror it holds the cage moved by
//! the motion of the copy, with the faces of the cage reversed under a reflection ([`SubdFeature::moved`]).

use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::NoSides;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Transform;
use pm_operations::SubdCell;
use pm_operations::prelude::*;
use pm_subd::{
    Cage, CageError, CageOp, Element, Expansion, MatchContinuity, MatchParameters, NoGeometry, SubdError, SubdFaces,
};
use pm_trace::Module;

use crate::CopyOf;
use crate::curves::ChainFailure;
use crate::error::{FeatureError, OperationKind};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;
use crate::subd_geometry::{SUBD_CURVE_KINDS, SurfaceTargets};

/// Why the cage of a Subd feature does not convert into bodies: [`SubdError`] with the elements of the cage as names
/// (`Subd 1 / Face 12`).
///
/// The cage stays editable for every one of these: positions that fold or collapse the surface are no invariant of the
/// cage. Every variant carries data only; the text for the user comes from the application.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SubdFailure {
    /// A surface of a face is not regular: its normal vanishes or turns over within a cell. The faces of the cage the
    /// cells of the surface lie over, in ascending order of their handles.
    Fold {
        /// The faces of the cage.
        faces: Vec<Name>,
    },
    /// A cell has no extent: the vertices of a face of the cage coincide. The faces, in ascending order of their handles.
    Degenerate {
        /// The faces of the cage.
        faces: Vec<Name>,
    },
    /// A closed component has a volume within the tolerance of zero for its size, so it has no inside.
    ZeroVolume {
        /// The face of the component with the smallest handle.
        face: Name,
    },
    /// The fan of a vertex has a number of cells that no cap covers: a vertex inside the surface with two edges, a dart
    /// with fewer than three faces around it, or a corner with a closed ring of the largest valence.
    FanUnsupported {
        /// The vertex of the cage.
        vertex: Name,
    },
    /// More than two of the curves a tool of the cage takes end at one point. The curves whose ends meet there, sorted.
    NotAChain {
        /// The curves, as the sketches and bodies name them.
        curves: Vec<Name>,
    },
    /// A tool of the cage takes one chain of curves and the curves chosen make none or several. The first curve of each
    /// chain.
    NotOneChain {
        /// The first curve of each chain.
        chains: Vec<Name>,
    },
    /// A Match with G1 asks for the surface beside its target, and the target is no Edge with exactly one Face (a curve of
    /// a sketch, an Edge between two Faces).
    NoFaceBeside {
        /// The target.
        target: Name,
    },
    /// From Faces takes a Face with four sides, or a band between two rims, and this Face has neither.
    FaceWithoutSides {
        /// The Face.
        face: Name,
        /// Why.
        reason: NoSides,
    },
    /// Vertices of the chain of a stored Match are no longer in the cage.
    MatchChainGone {
        /// The position of the Match among the stored ones.
        index: usize,
        /// The vertices of its chain that the cage no longer has, by the names they had.
        vertices: Vec<Name>,
    },
    /// A stored Match failed on the cage.
    Match {
        /// The position of the Match among the stored ones.
        index: usize,
        /// Why the tool failed.
        error: CageError,
        /// The elements of the cage the error names.
        elements: Vec<Name>,
    },
}

impl SubdFailure {
    /// The failure of a tool of the cage whose curves do not join into the chains it takes:
    /// [`SubdFailure::NotAChain`] for a branch, [`SubdFailure::NotOneChain`] for none or several chains.
    pub fn of_chain(failure: ChainFailure) -> FeatureError {
        FeatureError::Subd(match failure {
            ChainFailure::Branch(curves) => SubdFailure::NotAChain { curves },
            ChainFailure::NotOne(chains) => SubdFailure::NotOneChain { chains },
        })
    }
}

/// A Match the feature keeps and applies again whenever it regenerates, so that the boundary of the cage follows its
/// target: the chain of vertices as they were numbered, the references to the curves of the target, and the continuity.
///
/// Invariant: `target` has at least one reference, each resolved with [`Need::Many`] to curves of sketches, edges or
/// pieces of either ([`SUBD_CURVE_KINDS`]). Established by whoever stores it: the session when the cage is finished.
///
/// # Cost
/// A number per vertex of the chain and a pointer per reference.
#[derive(Clone, Debug, PartialEq)]
pub struct SubdMatch {
    /// The numbers of the vertices of the chain, in order.
    pub chain: Vec<u32>,
    /// The references to the curves of the target.
    pub target: Vec<Reference>,
    /// Whether the surface only follows the target or leaves it tangent to the surface beside it.
    pub continuity: MatchContinuity,
}

holds_references!(SubdMatch { target });

/// A checked cage and the ordered matches recorded by its editor. The session keeps the
/// original vertex numbers of each match even when a later operation removes that vertex.
/// A part file checks the cage before restoring this definition.
#[derive(Clone, Debug)]
pub struct SubdDefinition {
    /// The unexpanded cage before reevaluating matches.
    pub cage: Arc<Cage>,
    /// Matches applied in order before symmetry expansion.
    pub matches: Vec<SubdMatch>,
}

holds_references!(SubdDefinition { matches });

/// A control cage converted into bodies.
///
/// Invariant: `cage` meets its invariants ([`Cage::check`]): the application checks a cage it reads from a file and
/// every cage an operation returns is checked. Established by whoever builds the feature.
///
/// # Cost
/// A header, the face option and a definition. Clones share the cage in O(1) and copy the match list
/// in time and space linear in its references and chain lengths.
#[derive(Clone, Debug)]
pub struct SubdFeature {
    header: FeatureHeader,
    definition: SubdDefinition,
    faces: SubdFaces,
}

feature_accessors!(
    /// The references of the feature: the targets of its matches, those of the first match first.
    SubdFeature { definition }
);

impl SubdFeature {
    /// A Subd feature named `name` (e.g. Subd 1, drawn with [`crate::Part::new_feature_name`]) with the cage `cage`
    /// and the option `faces`, not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `cage`: the cage, empty for a feature just inserted.
    /// - `faces`: whether the rectangles of cells may reach across the edges of the cage.
    ///
    /// # Preconditions
    /// `cage` meets its invariants ([`Cage::check`]).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_features::SubdFeature;
    /// use pm_naming::{Name, Token};
    /// use pm_subd::{Cage, SubdFaces};
    ///
    /// let name = Name::numbered(None, Token::Subd, 1);
    /// let subd = SubdFeature::new(name.clone(), Arc::new(Cage::new()), SubdFaces::Merged);
    /// assert_eq!(subd.header().name(), &name);
    /// assert!(subd.cage().is_empty());
    /// ```
    pub fn new(name: Name, cage: Arc<Cage>, faces: SubdFaces) -> SubdFeature {
        SubdFeature {
            header: FeatureHeader::new(name),
            definition: SubdDefinition {
                cage,
                matches: Vec::new(),
            },
            faces,
        }
    }

    /// The matches the feature applies to its cage when it regenerates, in the order they are applied.
    pub fn matches(&self) -> &[SubdMatch] {
        &self.definition.matches
    }

    /// The same feature with other matches.
    pub fn with_matches(&self, matches: Vec<SubdMatch>) -> SubdFeature {
        Self {
            header: self.header.clone(),
            definition: SubdDefinition {
                cage: self.cage().clone(),
                matches,
            },
            faces: self.faces,
        }
    }

    /// The cage.
    pub fn cage(&self) -> &Arc<Cage> {
        &self.definition.cage
    }

    /// Whether the rectangles of cells may reach across the edges of the cage.
    pub fn faces(&self) -> SubdFaces {
        self.faces
    }

    /// The same feature with another option.
    pub fn with_faces(&self, faces: SubdFaces) -> SubdFeature {
        SubdFeature { faces, ..self.clone() }
    }

    /// The same feature with another cage.
    ///
    /// # Preconditions
    /// `cage` meets its invariants ([`Cage::check`]).
    pub fn with_cage(&self, cage: Arc<Cage>) -> SubdFeature {
        let mut feature = self.clone();
        feature.definition.cage = cage;
        feature
    }

    /// The feature with its cage moved by `motion`, a rigid motion or a reflection ([`Cage::moved`]): the position of
    /// every vertex is the image of its position, the planes and axes of the symmetries of its components are the
    /// images of theirs, and under a reflection every component is turned over (its faces reversed), so that the faces
    /// of the image run counter-clockwise seen from outside again. Numbers, tags and the option stay, so the names of
    /// the elements of the cage and of what the feature creates are those of the original.
    ///
    /// # Parameters
    /// - `motion`: a similarity.
    ///
    /// # Cost
    /// O(elements log elements) ([`Cage::moved`]).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_features::SubdFeature;
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let name = Name::numbered(None, Token::Subd, 1);
    /// let mut subd = SubdFeature::new(name, Arc::new(cage), SubdFaces::Merged);
    /// // The image in the plane x = 0: the box on the other side, still of positive volume.
    /// subd.moved(&Transform::from_reflection(Vec3::ZERO, Vec3::X));
    /// assert!((subd.cage().signed_volume() - 1.0).abs() < 1e-12);
    /// ```
    pub fn moved(&mut self, motion: &Transform) {
        self.definition.cage = Arc::new(self.cage().moved(motion));
    }

    /// Regenerates the feature:
    ///
    /// 1. **The cage** has no face: nothing is created and the feature does not fail.
    /// 2. **The surface:** the layout of the cage, expanded if it has symmetric components (kept with the cage for as
    ///    long as only positions change, for a cage without symmetry), and its complex with the option of the feature
    ///    ([`pm_subd::Layout::surface`]).
    /// 3. **The bodies** ([`OperationsWorld::subd_bodies`]), a solid or a sheet per component of the cage, named by
    ///    the elements of the cage (an image of an element of a symmetric component under the element g of its group is
    ///    the copy of the element with the instance g): `Body(F)` with F the face of the component with the smallest
    ///    number, `Patch(F, V)`
    ///    for a face on a rectangle of cells, `VertexCap(F, V)` for a face on a cell of the cap of a vertex and
    ///    `FaceCap(F, V)` for one on a cell of the cap of the centre of a face that is not a quad, with F and V the face
    ///    and the vertex of the smallest cell of the face. Edges and vertices are named at the end of the feature, as
    ///    for every feature.
    ///
    /// # Errors
    /// [`FeatureError::Subd`] with the faces and vertices of the cage by their names: a surface that folds, a face
    /// whose vertices coincide, a closed component without volume, a vertex whose fan no cap covers, a band that
    /// closes with a shift.
    ///
    /// # Cost
    /// The layout when the connectivity or the tags of the cage changed since the last regeneration, the surface and
    /// the bodies: O(faces of the complex).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        if self.cage().is_empty() {
            return Ok(());
        }
        let feature = ctx.feature().clone();
        let matched = self.definition.matched(ctx, &mut 0)?;
        let expansion = SubdDefinition::expansion(&matched);
        // The surface is that of the expanded cage; a cage without symmetry is its own and keeps its layout.
        let cage: &Cage = expansion.as_ref().map_or(&matched, |expansion| expansion.cage());
        let element_name = |element: Element| Self::element_name(&matched, &feature, expansion.as_ref(), element);
        let refuse = |error: SubdError| FeatureError::Subd(Self::failure(&element_name, error));
        let layout = cage.layout(self.faces).map_err(refuse)?;
        let complex = layout.surface(&cage.positions()).map_err(refuse)?;
        let creator = ctx.creator().clone();
        let face_name = |number: u32| {
            let id = cage
                .face_by_number(number)
                .expect("the key of a face of the complex is the number of a face of the cage");
            element_name(Element::Face(id))
        };
        let vertex_name = |number: u32| {
            let id = cage
                .vertex_by_number(number)
                .expect("the key of a face of the complex is the number of a vertex of the cage");
            element_name(Element::Vertex(id))
        };
        let name = |cell: SubdCell| match cell {
            SubdCell::Body(component) => {
                let first = &complex.faces()[complex.components()[component].faces.start];
                creator.created(Token::Body, vec![face_name(first.key.face)])
            }
            SubdCell::Face(index) => {
                let face = &complex.faces()[index];
                let role = match face.kind {
                    pm_subd::FaceKind::Rectangle => Token::Patch,
                    pm_subd::FaceKind::Cap { vertex } | pm_subd::FaceKind::CornerFrame { vertex } => match vertex {
                        pm_subd::CapVertex::Vertex(_) => Token::VertexCap,
                        pm_subd::CapVertex::FacePoint(_) => Token::FaceCap,
                    },
                };
                creator.created(role, vec![face_name(face.key.face), vertex_name(face.key.corner)])
            }
        };
        ctx.operation(OperationKind::SubdBodies, |world| world.subd_bodies(&complex, name));
        Ok(())
    }
}

impl SubdDefinition {
    /// The evaluated cage for geometry consumers that do not need to name symmetry images.
    /// The reference cursor advances by the number of matched targets.
    ///
    /// # Errors
    /// The failures of [`Self::matched`].
    pub(crate) fn evaluated(
        &self,
        ctx: &mut Regeneration<'_>,
        next_reference: &mut usize,
    ) -> Result<Arc<Cage>, FeatureError> {
        if self.matches.is_empty() && self.cage.symmetries().is_empty() {
            return Ok(self.cage.clone());
        }
        let matched = self.matched(ctx, next_reference)?;
        let expanded = Self::expansion(&matched);
        Ok(Arc::new(expanded.map_or(matched, |e| e.cage().clone())))
    }

    /// The cage with the stored matches applied, in the order stored (step 1 of [`SubdFeature::regenerate`]).
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a target that does not resolve; [`SubdFailure::MatchChainGone`] for a chain
    /// with vertices the cage no longer has; the failures of [`State::curve_chain`] and [`State::faces_beside`] for the
    /// target; [`SubdFailure::Match`] where the tool fails.
    ///
    /// # Cost
    /// The resolution of the targets and the tool of every match; none for a feature without matches.
    fn matched(&self, ctx: &mut Regeneration<'_>, next_reference: &mut usize) -> Result<Cage, FeatureError> {
        let mut cage = Cage::clone(&self.cage);
        for (index, stored) in self.matches.iter().enumerate() {
            let mut hits: Vec<Located> = Vec::new();
            for _ in &stored.target {
                for hit in ctx.resolve_among(*next_reference, &SUBD_CURVE_KINDS, Need::Many)?.hits {
                    if !hits.contains(&hit) {
                        hits.push(hit);
                    }
                }
                *next_reference += 1;
            }
            let missing: Vec<Name> = stored
                .chain
                .iter()
                .filter(|&&number| cage.vertex_by_number(number).is_none())
                .map(|&number| Name::numbered(Some(ctx.feature().clone()), Token::CageVertex, number))
                .collect();
            if !missing.is_empty() {
                return Err(FeatureError::Subd(SubdFailure::MatchChainGone {
                    index,
                    vertices: missing,
                }));
            }
            let chain = stored
                .chain
                .iter()
                .map(|&number| cage.vertex_by_number(number).expect("the chain was checked above"))
                .collect();
            let input = ctx.input();
            let parameters = MatchParameters {
                chain,
                target: input.curve_chain(&hits, SubdFailure::of_chain)?.chain,
                continuity: stored.continuity,
            };
            let applied = match stored.continuity {
                MatchContinuity::G0 => cage.apply(&CageOp::Match(parameters), &NoGeometry),
                MatchContinuity::G1 => {
                    let beside = input.faces_beside(&hits)?;
                    cage.apply(&CageOp::Match(parameters), &SurfaceTargets::of_faces(input, beside))
                }
            };
            cage = match applied {
                Ok(applied) => applied.cage,
                Err(error) => {
                    let elements = error
                        .elements()
                        .into_iter()
                        .map(|element| cage.name_of(ctx.feature(), element))
                        .collect();
                    return Err(FeatureError::Subd(SubdFailure::Match { index, error, elements }));
                }
            };
        }
        Ok(cage)
    }

    /// The expansion of `cage` if it has symmetric components: the cage the surface is made of.
    ///
    /// # Preconditions
    /// The cage meets its invariants, the symmetric ones included, so that it expands.
    fn expansion(cage: &Cage) -> Option<Expansion> {
        if cage.symmetries().is_empty() {
            return None;
        }
        match cage.expansion() {
            Ok(expansion) => Some(expansion),
            Err(error) => Bug::raise(
                BugKind::Check,
                Module::Features,
                Vec::new(),
                format!("the expansion of a cage that meets its invariants failed: {error:?}"),
            ),
        }
    }
}

impl SubdFeature {
    /// The name of an element of the cage the surface is made of (the expanded cage), in the feature `feature`: the name
    /// of its source in the cage, and for an image of it under the element `g` of the symmetry group other than the
    /// first the copy of that name with the instance `g`, as the copies of a pattern are named.
    fn element_name(cage: &Cage, feature: &Name, expansion: Option<&Expansion>, element: Element) -> Name {
        let Some(expansion) = expansion else {
            return cage.name_of(feature, element);
        };
        let (source, image) = expansion.source(element);
        let name = cage.name_of(feature, source);
        if image == 0 {
            return name;
        }
        let instance = Name::numbered(Some(feature.clone()), Token::Instance, image);
        CopyOf {
            owner: feature.clone(),
            instance: Some(instance),
        }
        .copied(&name)
    }

    /// The error of the conversion with the elements of the cage the surface is made of as names, by `name_of`.
    fn failure(name_of: &dyn Fn(Element) -> Name, error: SubdError) -> SubdFailure {
        let faces = |ids: Vec<pm_subd::CageFaceId>| -> Vec<Name> {
            ids.into_iter().map(|id| name_of(Element::Face(id))).collect()
        };
        match error {
            SubdError::Fold { faces: ids } => SubdFailure::Fold { faces: faces(ids) },
            SubdError::Degenerate { faces: ids } => SubdFailure::Degenerate { faces: faces(ids) },
            SubdError::ZeroVolume { face } => SubdFailure::ZeroVolume {
                face: name_of(Element::Face(face)),
            },
            SubdError::FanUnsupported { vertex } => SubdFailure::FanUnsupported {
                vertex: name_of(Element::Vertex(vertex)),
            },
            SubdError::Empty => Bug::raise(
                BugKind::ImpossibleFailure,
                Module::Features,
                Vec::new(),
                "the layout of a cage with a face reported that the cage has no face".to_string(),
            ),
        }
    }
}
