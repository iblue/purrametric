//! The rib feature: material grown from chains of a sketch in its plane, to one side, up to the bodies that close it
//! off, as a slab of a thickness about the plane, united with the bodies.
//!
//! **The rule.** The rib of a chain is the space on one side of the chain, in a slab of the thickness about the plane
//! of its sketch, that the chain and the bodies enclose:
//!
//! 1. **Chains:** the contours of the chosen curves ([`pm_sketch::Sketch::contours`]); the front of a chain lies right
//!    of it seen from +z. The material side is the front, or the back with `flip`.
//! 2. **Reach:** a disc in the plane of the sketch about the centre of the box, seen along the normal, of the bodies of
//!    the scope and the chains, with half the diagonal of that box grown by [`THROUGH_ALL_MARGIN`] as its radius. Its
//!    boundary lies outside every body.
//! 3. **Growth areas:** the areas of the reach on the material side of the chain extended straight at its ends to the
//!    circle ([`SketchContour::beside`]).
//! 4. **Slab:** each area swept across the plane from −b to f along its normal ([`ThinWall::distances`]), its side
//!    faces left apart: `Side(E)` along an entity E of the chain, `Side(P)` along the extension at the end point P,
//!    `Side(Boundary(entities))` along the circle, `Start(entities)` and `End(entities)` the caps.
//! 5. **Ribs:** the slab less the bodies of the scope falls into pieces; a piece borders the chain if it has a piece
//!    of a face `Side(E)`, and is closed off if it has none of `Side(Boundary(…))`. The pieces that border the chain
//!    and are closed off are its ribs; one that borders it and is open is left out with the warning
//!    [`FeatureWarning::RibPartlyOpen`]; the others go. No piece that borders the chain fails the feature with
//!    [`ParameterError::RibWithin`], no rib with [`ParameterError::RibOpen`].
//! 6. **Result:** the faces of every rib side by side on one surface merged, and the ribs of all chains united with
//!    the bodies of the scope (`Add`).
//!
//! The reach plays no part in a rib: a piece the bodies enclose never reaches its circle, and a piece they do not
//! enclose always does. Which pieces border the chain and which reach the circle is read from the names of their
//! faces: a piece of a slab keeps, on every face, the name of the face of the slab it is a piece of.

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Box2, Transform, Vec3};
use pm_sketch::{ContourSide, Sketch, SketchContour};
use pm_topology::BodyId;

use crate::error::{FeatureError, FeatureWarning, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::regeneration::Regeneration;
use crate::state::State;
use crate::tool::{
    OnFaces, SideFaces, THROUGH_ALL_MARGIN, ThinWall, Tool, ToolOperation, bodies_box, marker, outside_solids, prism,
    resolve_profile,
};

/// Material grown from chains of a sketch in its plane up to the bodies, added to them.
///
/// Invariant: at least one reference of the profile. Established by [`RibFeature::new`]. That the thicknesses are
/// above 0 and that the scope is not empty is checked when it regenerates, so that the parameters of a page can be
/// invalid while the user types.
///
/// # Cost
/// The header, the wall, the flag and a pointer per reference: about 80 bytes plus 8 per curve and per body.
#[derive(Clone, Debug, PartialEq)]
pub struct RibFeature {
    header: FeatureHeader,
    profile: Vec<Reference>,
    wall: ThinWall,
    flip: bool,
    scope: Vec<Reference>,
}

impl RibFeature {
    /// The feature named `name` (e.g. Rib 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `profile`: references to the curves of one planar sketch whose chains the ribs grow from.
    /// - `wall`: the thickness about the plane of the sketch: its front along the normal of the sketch, its back
    ///   against it.
    /// - `flip`: whether the ribs grow to the back of the chains (left of them seen from +z) instead of their front.
    /// - `scope`: references to the solids the ribs are added to and that close them off.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference of the profile.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{RibFeature, ThinWall};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::Rib, 1);
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let line = Reference::restore(EntityKind::SketchEntity, Name::numbered(Some(sketch), Token::Line, 1));
    /// let body = Reference::restore(EntityKind::Body, Name::numbered(None, Token::Body, 1));
    /// let rib = RibFeature::new(name.clone(), vec![line.clone()], ThinWall::Symmetric(6.0), false, vec![body.clone()]);
    /// assert_eq!(rib.header().name(), &name);
    /// assert_eq!((rib.profile(), rib.scope()), (&[line][..], &[body][..]));
    /// assert_eq!((rib.wall(), rib.flip()), (ThinWall::Symmetric(6.0), false));
    /// ```
    pub fn new(name: Name, profile: Vec<Reference>, wall: ThinWall, flip: bool, scope: Vec<Reference>) -> RibFeature {
        assert!(!profile.is_empty(), "a rib grows from at least one curve");
        RibFeature {
            header: FeatureHeader::new(name),
            profile,
            wall,
            flip,
            scope,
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

    /// The references of the curves, each resolved with [`crate::Need::Many`] to entities of a sketch.
    pub fn profile(&self) -> &[Reference] {
        &self.profile
    }

    /// The thickness about the plane of the sketch.
    pub fn wall(&self) -> ThinWall {
        self.wall
    }

    /// Whether the ribs grow to the back of the chains instead of their front.
    pub fn flip(&self) -> bool {
        self.flip
    }

    /// The references of the solids the ribs are added to, each resolved with [`crate::Need::Many`] to bodies.
    pub fn scope(&self) -> &[Reference] {
        &self.scope
    }

    /// The numbers the feature has, to read or write: the thickness, and for two sides the second one
    /// ([`ThinWall`]).
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        self.wall.numbers()
    }

    /// The references: the curves, then the bodies of the scope.
    pub fn references(&self) -> Vec<&Reference> {
        self.profile.iter().chain(&self.scope).collect()
    }

    /// What the ribs do with their tools, the addition to the bodies of the scope, and the index of the first
    /// reference of the scope among [`RibFeature::references`].
    pub(crate) fn tool_operation(&self) -> (ToolOperation, usize) {
        (ToolOperation::Add(self.scope.clone()), self.profile.len())
    }

    /// Replaces reference number `index` in the order of [`RibFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        let curves = self.profile.len();
        let slot = if index < curves {
            self.profile.get_mut(index)
        } else {
            self.scope.get_mut(index - curves)
        };
        *slot.unwrap_or_else(|| panic!("the rib has no reference at {index}")) = reference;
    }

    /// Takes the feature into a mirror image, for its copy under a reflection: the sketch moves into the mirror image
    /// with the opposite normal, so the thickness in front of the plane and the one behind it change places
    /// (`Front` ↔ `Back`, the two of `TwoSides` exchanged, `Symmetric` stays). The side the ribs grow to lies in the
    /// plane, in the coordinates of the sketch, and stays.
    pub(crate) fn reflect(&mut self) {
        self.wall = match self.wall {
            ThinWall::Front(t) => ThinWall::Back(t),
            ThinWall::Back(t) => ThinWall::Front(t),
            ThinWall::Symmetric(t) => ThinWall::Symmetric(t),
            ThinWall::TwoSides { front, back } => ThinWall::TwoSides {
                front: back,
                back: front,
            },
        };
    }

    /// Regenerates the feature by the rule of the module:
    ///
    /// 1. **Profile:** the curves resolved, all entities of one planar sketch ([`resolve_profile`]).
    /// 2. **Scope:** the solids resolved ([`ToolOperation::resolve_scope`]).
    /// 3. **Thickness:** every thickness above 0 ([`ThinWall::check`]); the slab runs from −b to f along the normal of
    ///    the sketch ([`ThinWall::distances`]).
    /// 4. **Chains:** the contours of the curves ([`pm_sketch::Sketch::contours`]).
    /// 5. **Reach:** the disc of step 2 of the module.
    /// 6. **Per chain:** the growth areas on its material side ([`SketchContour::beside`]); per area the slab
    ///    ([`prism`], its sides apart); the slab less copies of the bodies of the scope whose boxes meet it, which keep
    ///    the names of their faces ([`outside_solids`]); of the pieces the ribs, by the names of their faces; each rib
    ///    with its faces side by side on one surface merged.
    /// 7. **Result:** the ribs of all chains united with the bodies of the scope ([`ToolOperation::apply`]).
    ///
    /// # Postconditions
    /// On success, the bodies of the scope united with the ribs; every face of a rib that remains is named
    /// `Side(E)`, `Side(P)`, `Start(entities)` or `End(entities)`, or by several of them where faces on one surface
    /// were merged.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a curve or a body that does not resolve, with [`crate::ReferenceError::WrongKind`]
    /// for a curve of a Surface Sketch or an object that is no curve of a sketch;
    /// [`ParameterError::ProfileFromDifferentSketches`] for curves of several sketches; [`ParameterError::ProfileInSpace`]
    /// for curves of a 3D Sketch; [`ParameterError::EmptyScope`], [`ParameterError::NotSolid`];
    /// [`ParameterError::LengthNotPositive`] for a thickness not above 0; [`ParameterError::RibWithin`] and
    /// [`ParameterError::RibOpen`] with the entities of a chain; [`ParameterError::NoContact`] with the entities of a
    /// chain whose rib touches no body of the scope; [`FeatureError::Sketch`] with the errors of the chains and their
    /// areas (e.g. [`pm_sketch::SketchError::NotAChain`], [`pm_sketch::SketchError::BelowMinimumSize`]);
    /// [`FeatureError::Operation`] with the errors of the sweeps and the booleans.
    ///
    /// # Warnings
    /// [`FeatureWarning::RibPartlyOpen`] with the entities of a chain where a piece that borders it is left out.
    ///
    /// # Cost
    /// The resolutions; per chain of n pieces the arrangement of n + 3 curves; per growth area a prism, copies of the
    /// k bodies of the scope whose boxes meet it and one boolean, then a pass over the faces of every piece; one union
    /// of all ribs with the bodies. The booleans dominate: the slab crosses the whole part in its plane, so each costs
    /// about two sections through the bodies.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let chosen = resolve_profile(
            ctx,
            0..self.profile.len(),
            &[EntityKind::SketchEntity],
            OnFaces::Refused,
        )?;
        let (operation, first) = self.tool_operation();
        let targets = operation.resolve_scope(ctx, first)?;
        self.wall.check().map_err(FeatureError::Parameter)?;
        let entry = ctx.input().sketch_at(chosen.sketch);
        let sketch = &entry.sketch;
        let contours = sketch.contours(&[], &chosen.entities).map_err(FeatureError::Sketch)?;
        let frame = *sketch.frame();
        let reach = reach(ctx.input(), &targets, &frame, &contours);
        let side = if self.flip {
            ContourSide::Back
        } else {
            ContourSide::Front
        };
        let slab = Slab {
            frame,
            distances: self.wall.distances(),
            reach,
            side,
        };
        let mut ribs = Vec::new();
        for contour in &contours {
            ribs.extend(slab.ribs(ctx, sketch, contour, &targets)?);
        }
        operation.apply(ctx, &targets, &ribs)
    }
}

/// How the ribs of the chains of one sketch grow: the plane, the thickness about it, the reach and the side.
struct Slab {
    /// The frame of the sketch in space.
    frame: Frame,
    /// The thicknesses (f, b) in front of the plane, along its normal, and behind it ([`ThinWall::distances`]).
    distances: (f64, f64),
    /// The disc in the plane of the sketch, in its coordinates, within which the ribs grow.
    reach: Circle,
    /// The side of the chains the ribs grow to.
    side: ContourSide,
}

impl Slab {
    /// The ribs of the chain `contour` of `sketch` among the solids `targets` (steps 3 to 5 of the module), each
    /// with its faces side by side on one surface merged, as tools of `Add` with the entities of the chain.
    ///
    /// # Errors
    /// [`ParameterError::RibWithin`] where no piece borders the chain, [`ParameterError::RibOpen`] where pieces
    /// border it and none is closed off, with the entities of the chain; those of [`SketchContour::beside`] as
    /// [`FeatureError::Sketch`]; those of the sweep and the boolean.
    ///
    /// # Cost
    /// The areas; per area a prism, a copy of every body whose box meets it, one boolean and a pass over the faces of
    /// the pieces.
    fn ribs(
        &self,
        ctx: &mut Regeneration<'_>,
        sketch: &Sketch,
        contour: &SketchContour,
        targets: &[BodyId],
    ) -> Result<Vec<Tool>, FeatureError> {
        let areas = contour
            .beside(sketch, self.side, &self.reach)
            .map_err(FeatureError::Sketch)?;
        let along: Vec<Name> = contour
            .segments
            .iter()
            .map(|s| ctx.created(Token::Side, vec![s.entity.clone()]))
            .collect();
        let beyond = ctx.created(Token::Side, vec![contour.reach_boundary(sketch)]);
        let (front, back) = self.distances;
        let normal = self.frame.z();
        let (mut ribs, mut bordering, mut open) = (Vec::new(), false, false);
        for area in &areas {
            let slab = prism(ctx, area, &self.frame, normal, (-back, front), SideFaces::Apart)?.body;
            let bounds = ctx.state().world().body(slab).bounding_box(&Transform::IDENTITY);
            let meeting: Vec<BodyId> = targets
                .iter()
                .copied()
                .filter(|&b| {
                    ctx.state()
                        .world()
                        .body(b)
                        .bounding_box(&Transform::IDENTITY)
                        .intersects(&bounds)
                })
                .collect();
            let pieces = if meeting.is_empty() {
                vec![slab]
            } else {
                outside_solids(ctx, slab, &meeting, None, None)?
            };
            for piece in pieces {
                let world = ctx.state().world();
                let has = |named: &dyn Fn(&Name) -> bool| {
                    world.body(piece).faces().any(|f| f.name().parts().iter().any(named))
                };
                let borders = has(&|part| along.contains(part));
                let reaches = has(&|part| *part == beyond);
                bordering |= borders;
                open |= borders && reaches;
                if borders && !reaches {
                    ribs.push(piece);
                } else {
                    ctx.state_mut().world_mut().remove_body(piece);
                }
            }
        }
        let entities = || contour.sources.clone();
        if !bordering {
            return Err(FeatureError::Parameter(ParameterError::RibWithin(entities())));
        }
        if ribs.is_empty() {
            return Err(FeatureError::Parameter(ParameterError::RibOpen(entities())));
        }
        if open {
            ctx.warn(FeatureWarning::RibPartlyOpen { entities: entities() });
        }
        Ok(ribs
            .into_iter()
            .map(|rib| {
                ctx.merge_swept(rib);
                Tool {
                    body: rib,
                    marker: marker(ctx, rib, &contour.sources),
                    regions: contour.sources.clone(),
                }
            })
            .collect())
    }
}

/// The reach of the chains `contours` of the sketch in `frame` among the bodies `targets` of `state` (step 2 of the
/// module): the disc in the plane of the sketch, in its coordinates, about the centre of the box of the bodies and the
/// chains seen along the normal, with half the diagonal of that box grown by [`THROUGH_ALL_MARGIN`] as its radius.
///
/// # Preconditions
/// At least one contour.
///
/// # Cost
/// A box per face of every body and per segment of the chains.
fn reach(state: &State, targets: &[BodyId], frame: &Frame, contours: &[SketchContour]) -> Circle {
    let bounds = contours.iter().fold(
        bodies_box(state, targets, &frame.to_world().inverse()),
        |bounds, contour| bounds.union(&contour.bounding_box()),
    );
    assert!(!bounds.is_empty(), "a rib has at least one chain");
    let flat = Box2::new(bounds.min.xy(), bounds.max.xy());
    let centre = Frame::new(flat.center().with_z(0.0), Vec3::Z, Vec3::X).expect("the z and x axes are not parallel");
    Circle::new(centre, flat.diagonal() / 2.0 + THROUGH_ALL_MARGIN)
}
