//! The Split Line feature: Faces split along curves that lie on them. The curves are those of a Surface Sketch, whose
//! Faces, as they are when the feature regenerates, are split as the regions of the sketch split them; or a line of the
//! Surface of one Face, along which u or v is constant.

use pm_expression::NumberKind;
use pm_geometry::ParameterAxis;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::ParameterCutError;
use pm_operations::prelude::*;
use pm_topology::EdgeId;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::held_references::{feature_accessors, holds_references};
use crate::parameter::{FeatureParameter, NumberSlot, check_share};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::sketch_feature::faces_in_input;
use crate::surface_regions::PiecesUnderRegions;

/// A line of the Surface of a Face along which one of its parameters is constant.
///
/// Invariant: none beyond its fields; the share is checked when the feature regenerates, so that one outside [0, 1] from
/// a variable fails there with its value.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceLine {
    /// The Face.
    pub face: Reference,
    /// The parameter that is constant on the line, in which its place is given: for U the line runs in v.
    pub held: ParameterAxis,
    /// The share of the range of the Face in that parameter at which the line lies, from 0 (its least value) to 1 (its
    /// largest).
    pub share: f64,
}

/// What a Split Line splits along.
#[derive(Clone, Debug, PartialEq)]
pub enum SplitAlong {
    /// The curves of a Surface Sketch, on its Faces.
    Sketch(Reference),
    /// A line of the Surface of a Face.
    SurfaceLine(SurfaceLine),
}

holds_references!(SplitAlong:
    SplitAlong::Sketch(sketch) => [sketch],
    SplitAlong::SurfaceLine(SurfaceLine { face, .. }) => [face],
);

/// Faces split along curves that lie on them.
///
/// Invariant: one reference; its kind is checked when the feature regenerates. Established by
/// [`SplitLineFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct SplitLineFeature {
    header: FeatureHeader,
    along: SplitAlong,
}

feature_accessors!(
    /// The references: the sketch, or the Face of the line.
    SplitLineFeature { along }
);

impl SplitLineFeature {
    /// The feature named `name` (e.g. Split Line 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `along`: the reference to the Surface Sketch whose curves split its Faces, or the line of the Surface of a Face
    ///   that splits it.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{SplitAlong, SplitLineFeature, SurfaceLine};
    /// use pm_geometry::ParameterAxis;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::SplitLine, 1);
    /// let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Extrude, 1));
    /// let along = SplitAlong::SurfaceLine(SurfaceLine { face, held: ParameterAxis::U, share: 0.5 });
    /// let feature = SplitLineFeature::new(name.clone(), along.clone());
    /// assert_eq!((feature.header().name(), feature.along()), (&name, &along));
    /// ```
    pub fn new(name: Name, along: SplitAlong) -> SplitLineFeature {
        SplitLineFeature {
            header: FeatureHeader::new(name),
            along,
        }
    }

    /// What the feature splits along: the Surface Sketch, or the line of the Surface of a Face, whose reference is
    /// resolved with [`Need::One`].
    pub fn along(&self) -> &SplitAlong {
        &self.along
    }

    /// The numbers the feature has, to read or write: the share at which a line of the Surface lies.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.along {
            SplitAlong::Sketch(_) => Vec::new(),
            SplitAlong::SurfaceLine(line) => vec![(
                FeatureParameter::Share,
                NumberSlot::Real(NumberKind::Percent, &mut line.share),
            )],
        }
    }

    /// Regenerates the feature. Along a Surface Sketch:
    ///
    /// 1. **Resolving** the sketch with [`Need::One`]; it is a Surface Sketch.
    /// 2. **The Faces** as they are in the input of this feature ([`faces_in_input`]), with the images the sketch drew
    ///    with its own flat; where nothing changed them since the sketch, the pieces under its regions are the regions.
    /// 3. **Splitting** ([`PiecesUnderRegions::split`]): the images between pieces under two different regions of the
    ///    sketch, or under a region and under none, are imprinted into the Faces, the boundary of the Faces of the
    ///    sketch included where a Face extends beyond it; a curve with an end inside the Faces, one on an Edge of the
    ///    Faces, and an Edge made since the sketch split nothing.
    /// 4. **Naming:** every new Edge is named, in the role [`Token::SplitLine`], after the entities lying on it, or, on
    ///    the boundary of the Faces of the sketch along a join, which no entity lies on, after the Edge of that join.
    ///
    /// Along a line of the Surface of a Face: the Face is resolved with [`Need::One`] and cut
    /// ([`OperationsWorld::cut_along_parameter`]); every new Edge is named, in the role [`Token::SplitLine`], after the
    /// Face. The line may leave the Face in one piece, cut open.
    ///
    /// The pieces of the Faces and of their Edges, the new Vertices, and new Edges of one name are named at the end of
    /// the feature, as for every feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with index 0 for a reference of another kind or one that does not resolve. For a
    /// Surface Sketch, that for a sketch that is none ([`ReferenceError::WrongKind`]) and those of [`faces_in_input`];
    /// those of [`PiecesUnderRegions::split`]; [`ParameterError::NothingSplit`] where no curve splits a Face, also where
    /// no Face of the sketch is left with its Surface. For a line, [`ParameterError::ShareOutOfRange`],
    /// [`ParameterError::LineCutsNothing`] where no stretch of it lies inside the Face, and
    /// [`OperationError::ParameterCut`].
    ///
    /// # Cost
    /// The resolutions of the sketch and its Faces, and [`PiecesUnderRegions::split`]; or that of the Face, and
    /// [`OperationsWorld::cut_along_parameter`].
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        match &self.along {
            SplitAlong::Sketch(_) => split_along_sketch(ctx),
            SplitAlong::SurfaceLine(line) => split_along_line(ctx, line.held, line.share),
        }
    }
}

/// Splits the Faces of the Surface Sketch that reference 0 of the feature of `ctx` names along its curves
/// ([`SplitLineFeature::regenerate`]).
fn split_along_sketch(ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
    let resolution = ctx.resolve(0, EntityKind::Sketch, Need::One)?;
    let [Located::Sketch(index)] = resolution.hits[..] else {
        panic!("a reference to a sketch resolved with Need::One resolves to one sketch");
    };
    let input = ctx.input();
    let entry = input.sketch_at(index);
    let (Some(placement), Some(regions)) = (entry.faces(), entry.regions_on_faces()) else {
        return Err(FeatureError::Reference(0, ReferenceError::WrongKind));
    };
    let faces = faces_in_input(ctx, entry, 0)?;
    let creator = ctx.creator().clone();
    let split = ctx.operation(OperationKind::Imprint, |world| {
        let edges = PiecesUnderRegions::split(world, input.world(), &faces, placement, &entry.sketch, regions)?;
        for (edge, after) in &edges {
            world
                .edge_mut(*edge)
                .set_name(creator.created(Token::SplitLine, after.clone()));
        }
        Ok(edges.len())
    })?;
    if split == 0 {
        return Err(FeatureError::Parameter(ParameterError::NothingSplit {
            sketch: entry.name.clone(),
        }));
    }
    Ok(())
}

/// Cuts the Face that reference 0 of the feature of `ctx` names along the line of its Surface at the share `share` of
/// its range in `held` ([`SplitLineFeature::regenerate`]).
fn split_along_line(ctx: &mut Regeneration<'_>, held: ParameterAxis, share: f64) -> Result<(), FeatureError> {
    check_share(share)?;
    let [Located::Face(face)] = ctx.resolve(0, EntityKind::Face, Need::One)?.hits[..] else {
        panic!("a reference to a Face resolved with Need::One resolves to one Face");
    };
    let name = ctx.input().name_of(Located::Face(face));
    let cut: Result<Vec<EdgeId>, ParameterCutError> = ctx.operation(OperationKind::ParameterCut, |world| {
        world.cut_along_parameter(face, held, share)
    });
    let edges = cut.map_err(|error| {
        let position = match &error {
            ParameterCutError::AtPole => None,
            ParameterCutError::IntersectionFailed(why) => Some(why.near()),
            ParameterCutError::Crowded(crowded) => Some(crowded.position(ctx.state().world())),
        };
        FeatureError::Operation(OperationFailure {
            operation: OperationKind::ParameterCut,
            error: OperationError::ParameterCut(Box::new(error)),
            objects: vec![name.clone()],
            position,
        })
    })?;
    if edges.is_empty() {
        return Err(FeatureError::Parameter(ParameterError::LineCutsNothing { face: name }));
    }
    let edge_name = ctx.created(Token::SplitLine, vec![name]);
    let world = ctx.state_mut().world_mut();
    for edge in edges {
        world.edge_mut(edge).set_name(edge_name.clone());
    }
    Ok(())
}
