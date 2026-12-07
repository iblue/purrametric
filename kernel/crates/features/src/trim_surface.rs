//! The trim surface feature: sheets of the part trimmed at a tool, a body or a plane, of which the pieces on one side
//! of the tool remain. It creates no faces, only pieces of existing ones, which keep their names; the tool stays as it
//! is.

use pm_geometry::{Plane, Surface};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Box2, Vec2, Vec3};
use pm_operations::BoolOp;
use pm_operations::prelude::*;
use pm_oriented_geometry::faces_space_box;
use pm_topology::{BodyId, BodyKind, Facing, World};

use crate::error::{FeatureError, OperationKind, ParameterError};
use crate::feature::FeatureHeader;
use crate::plane_choice::{ChosenPlane, PlaneChoice};
use crate::reference::Need;
use crate::regeneration::Regeneration;

/// What a trim surface feature trims at.
#[derive(Clone, Debug, PartialEq)]
pub enum TrimTool {
    /// Bodies of the part: a sheet, in front of which lies the side its normals point to, or a solid, in front of
    /// which lies its outside.
    Bodies(Vec<Reference>),
    /// A plane: a base plane, a planar face or a construction plane. In front of it lies the side its normal points
    /// to.
    Plane(PlaneChoice),
}

/// Which pieces of a trimmed sheet remain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TrimKeep {
    /// The pieces in front of the tool: on the side the normals of a sheet or a plane point to, outside a solid.
    Front,
    /// The pieces behind the tool: on the side the normals of a sheet or a plane point away from, inside a solid.
    Behind,
}

/// Sheets of the part trimmed at a tool.
///
/// Invariant: none beyond its fields; that there is a sheet to trim and a tool that cuts it is checked when it
/// regenerates.
///
/// # Cost
/// The header, the tool, a flag and a pointer per sheet: about 80 bytes plus 8 per body.
#[derive(Clone, Debug, PartialEq)]
pub struct TrimSurfaceFeature {
    header: FeatureHeader,
    targets: Vec<Reference>,
    tool: TrimTool,
    keep: TrimKeep,
}

impl TrimSurfaceFeature {
    /// The feature named `name` (e.g. TrimSurface 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `targets`: references to the sheets to trim.
    /// - `tool`: what they are trimmed at.
    /// - `keep`: which pieces of them remain.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BasePlane, PlaneChoice, TrimKeep, TrimSurfaceFeature, TrimTool};
    /// use pm_naming::{Name, Token};
    ///
    /// let name = Name::numbered(None, Token::TrimSurface, 1);
    /// let tool = TrimTool::Plane(PlaneChoice::Base(BasePlane::Right));
    /// let trim = TrimSurfaceFeature::new(name.clone(), Vec::new(), tool.clone(), TrimKeep::Front);
    /// assert_eq!(trim.header().name(), &name);
    /// assert_eq!((trim.tool(), trim.keep()), (&tool, TrimKeep::Front));
    /// assert!(trim.targets().is_empty());
    /// ```
    pub fn new(name: Name, targets: Vec<Reference>, tool: TrimTool, keep: TrimKeep) -> TrimSurfaceFeature {
        TrimSurfaceFeature {
            header: FeatureHeader::new(name),
            targets,
            tool,
            keep,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The sheets to trim.
    pub fn targets(&self) -> &[Reference] {
        &self.targets
    }

    /// What they are trimmed at.
    pub fn tool(&self) -> &TrimTool {
        &self.tool
    }

    /// Which pieces of them remain.
    pub fn keep(&self) -> TrimKeep {
        self.keep
    }

    /// The references of the tool: its bodies, or the face or construction plane of [`PlaneChoice::On`].
    fn tool_references(&self) -> Vec<&Reference> {
        match &self.tool {
            TrimTool::Bodies(bodies) => bodies.iter().collect(),
            TrimTool::Plane(plane) => plane.reference().into_iter().collect(),
        }
    }

    /// The references: those of the tool (its bodies, or the face or construction plane of [`PlaneChoice::On`]), then
    /// the sheets to trim.
    pub fn references(&self) -> Vec<&Reference> {
        self.tool_references().into_iter().chain(&self.targets).collect()
    }

    /// Replaces reference number `index` in the order of [`TrimSurfaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let of_tool = self.tool_references().len();
        let slot = if index < of_tool {
            match &mut self.tool {
                TrimTool::Bodies(bodies) => bodies.get_mut(index),
                TrimTool::Plane(plane) => plane.reference_mut(),
            }
        } else {
            self.targets.get_mut(index - of_tool)
        };
        *slot.unwrap_or_else(|| panic!("the trim has no reference at {index}")) = reference;
    }

    /// Regenerates the trim:
    ///
    /// 1. **Resolving:** the tool, its bodies by the common rules ([`Regeneration::resolve_bodies`]) or the plane
    ///    chosen in the input ([`PlaneChoice`]), and the sheets to trim by the common rules; at least one sheet and,
    ///    of bodies, one tool; every body to trim a sheet; no body both trimmed and tool.
    /// 2. **Trimming** every sheet in the order of their names by one boolean ([`Regeneration::boolean`]) with a tool
    ///    of its own, which the boolean uses up: copies of the bodies of the tool, or a flat sheet in the plane that
    ///    reaches beyond the box of the sheet on every side by the diagonal of that box, its normal that of the plane.
    ///    The boolean subtracts for [`TrimKeep::Front`] and intersects for [`TrimKeep::Behind`], so that a sheet keeps
    ///    the pieces in front of or behind a tool sheet, outside or inside a tool solid.
    /// 3. **Naming** at the end of the feature, as for every feature: the pieces keep the names of their faces, and a
    ///    sheet cut into several pieces is told apart there.
    ///
    /// A sheet no tool cuts would stay whole or go as a whole, by the side of the tool it lies on; the feature fails
    /// instead, since nothing was trimmed. A cut shows in an edge among those the boolean reports
    /// ([`pm_operations::BooleanResult::edges`]) that bounds one face of the result and whose name is none of the edges
    /// that bounded one face of the sheet before: a new edge, which has no name yet, or an edge along which the tool
    /// parted two faces.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for the tool or a sheet; [`ParameterError::NotPlanarFace`] for a plane chosen on a
    /// curved face; [`ParameterError::TooFewBodies`] without a sheet or without a body of the tool;
    /// [`ParameterError::NotSheet`] for a solid to trim; [`ParameterError::BodyInBothRoles`];
    /// [`ParameterError::NothingTrimmed`] with the sheets no tool cuts; [`FeatureError::Operation`] with the error of
    /// a boolean, e.g. for a tool sheet that ends in a sheet it should trim.
    ///
    /// # Cost
    /// The resolutions; per sheet a copy of every body of the tool, or a sheet of one face, and a boolean per tool.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let of_tool = self.tool_references().len();
        let tool = match &self.tool {
            TrimTool::Bodies(_) => {
                let bodies = ctx.resolve_bodies(0..of_tool)?;
                if bodies.is_empty() {
                    return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
                }
                Tool::Bodies(bodies)
            }
            TrimTool::Plane(plane) => {
                Tool::Plane(plane.chosen(ctx.input(), |_| ctx.resolve_among(0, &PlaneChoice::KINDS, Need::One))?)
            }
        };
        let targets = ctx.resolve_bodies(of_tool..of_tool + self.targets.len())?;
        if targets.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::TooFewBodies { count: 0 }));
        }
        let world = ctx.input().world();
        if let Some((name, _)) = targets.iter().find(|(_, b)| world.body(*b).kind() != BodyKind::Sheet) {
            return Err(FeatureError::Parameter(ParameterError::NotSheet { body: name.clone() }));
        }
        if let Tool::Bodies(bodies) = &tool
            && let Some((name, _)) = targets.iter().find(|(_, t)| bodies.iter().any(|(_, w)| w == t))
        {
            return Err(FeatureError::Parameter(ParameterError::BodyInBothRoles {
                body: name.clone(),
            }));
        }
        let op = match self.keep {
            TrimKeep::Front => BoolOp::Subtract,
            TrimKeep::Behind => BoolOp::Intersect,
        };
        let mut uncut = Vec::new();
        for (name, target) in &targets {
            let tools: Vec<BodyId> = match &tool {
                Tool::Bodies(bodies) => bodies
                    .iter()
                    .map(|&(_, body)| ctx.state_mut().world_mut().copy_body(body))
                    .collect(),
                Tool::Plane(plane) => vec![sheet_across(ctx, plane, *target)],
            };
            let rim = rim_names(ctx.state().world(), *target);
            let result = ctx.boolean(*target, &tools, op)?;
            // A cut leaves a boundary the sheet did not have: an edge of a piece that remains, the boundary of the
            // piece, whose name is none of those of the rim before. A new edge has no name before the end of the
            // feature, and the pieces of an edge keep its name; without such a boundary the sheet is whole, or nothing
            // of it is left.
            let world = ctx.state().world();
            let cut = result.edges.iter().any(|&edge| {
                let edge = world.edge(edge);
                edge.lanes().count() == 1 && edge.name().is_none_or(|name| rim.binary_search(name).is_err())
            });
            if result.bodies.is_empty() || !cut {
                uncut.push(name.clone());
            }
        }
        if uncut.is_empty() {
            Ok(())
        } else {
            Err(FeatureError::Parameter(ParameterError::NothingTrimmed(uncut)))
        }
    }
}

/// The names of the edges of the rim of the sheet `body`, those that bound one face, sorted and each once.
///
/// # Cost
/// O(edges of the body · log), one clone of a name per rim edge.
fn rim_names(world: &World, body: BodyId) -> Vec<Name> {
    let mut names: Vec<Name> = world
        .body(body)
        .edges()
        .filter(|edge| edge.lanes().count() == 1)
        .filter_map(|edge| edge.name().cloned())
        .collect();
    names.sort();
    names.dedup();
    names
}

/// The resolved tool of a trim.
enum Tool {
    /// Bodies, with their names.
    Bodies(Vec<(Name, BodyId)>),
    /// A plane.
    Plane(ChosenPlane),
}

/// A flat sheet of one face in `plane`, its normal that of the plane, that reaches beyond the box of the body `across`
/// on every side by the diagonal of that box: a tool that divides the body wherever the plane meets it. Named `Face()`
/// and `Body()` of the feature; the boolean that trims with it uses it up.
///
/// # Cost
/// The box of the body, O(its faces), and a sheet of one face.
fn sheet_across(ctx: &mut Regeneration<'_>, plane: &ChosenPlane, across: BodyId) -> BodyId {
    let frame = plane.frame(false);
    let extent = faces_space_box(ctx.state().world().body(across).faces());
    let reach = extent.diagonal();
    let on_plane = |corner: Vec3| {
        let from_origin = corner - frame.origin();
        Vec2::new(from_origin.dot(frame.x()), from_origin.dot(frame.y()))
    };
    let region = Box2::from_points(extent.corners().into_iter().map(on_plane)).expanded(reach);
    let corners = vec![
        region.min,
        Vec2::new(region.max.x, region.min.y),
        region.max,
        Vec2::new(region.min.x, region.max.y),
    ];
    let (face, body) = (
        ctx.created(Token::Face, Vec::new()),
        ctx.created(Token::Body, Vec::new()),
    );
    ctx.operation(OperationKind::SurfaceSheet, |world| {
        world.surface_sheet(
            Surface::Plane(Plane::new(frame)),
            &[corners],
            Facing::Outward,
            face,
            body,
        )
    })
    .expect("the corners of a box grown by its diagonal on every side lie apart")
}
