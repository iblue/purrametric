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
//! The feature has no references, consumes nothing and creates only new bodies. It is mirrored, patterned and
//! transformed as a body. Regenerated anew in the copy of a pattern or the image of a mirror it holds the cage moved by
//! the motion of the copy, with the faces of the cage reversed under a reflection ([`SubdFeature::moved`]).

use std::sync::Arc;

use pm_errors::{Bug, BugKind};
use pm_naming::{Name, Reference, Token};
use pm_numerics::Transform;
use pm_operations::SubdCell;
use pm_operations::prelude::*;
use pm_subd::{Cage, CageBuilder, CageOp, Element, FlipParameters, NoGeometry, SubdError, SubdFaces};
use pm_trace::Module;

use crate::error::{FeatureError, OperationKind};
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;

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
    /// A group of cells closes on itself with a shift, so that it is no tensor-product surface of periodic
    /// directions. The faces of the cage the group lies over, in ascending order of their handles.
    TwistedBand {
        /// The faces of the cage.
        faces: Vec<Name>,
    },
}

/// A control cage converted into bodies.
///
/// Invariant: `cage` meets its invariants ([`Cage::check`]): the application checks a cage it reads from a file and
/// every cage an operation returns is checked. Established by whoever builds the feature.
///
/// # Cost
/// The header, a pointer to the cage and the option: 40 bytes; the cage is shared (a clone is a pointer copy, and a
/// cage clones in O(1)), so a list of features stays compact and the history of the open cage shares what an edit does
/// not change.
#[derive(Clone, Debug)]
pub struct SubdFeature {
    header: FeatureHeader,
    cage: Arc<Cage>,
    faces: SubdFaces,
}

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
            cage,
            faces,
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

    /// The cage.
    pub fn cage(&self) -> &Arc<Cage> {
        &self.cage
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
        SubdFeature { cage, ..self.clone() }
    }

    /// The references of the feature: none.
    pub fn references(&self) -> Vec<&Reference> {
        Vec::new()
    }

    /// Replaces reference number `index`: the feature has none.
    ///
    /// # Preconditions
    /// Never called: a Subd feature has no references.
    pub(crate) fn set_reference(&mut self, index: usize, _reference: Reference) {
        panic!("the Subd feature has no reference at {index}");
    }

    /// The feature with its cage moved by `motion`, a rigid motion or a reflection: the position of every vertex is
    /// the image of its position, and under a reflection every component is turned over (its faces reversed), so that
    /// the faces of the image run counter-clockwise seen from outside again. Numbers, tags and the option stay, so the
    /// names of the elements of the cage and of what the feature creates are those of the original.
    ///
    /// # Parameters
    /// - `motion`: a similarity.
    ///
    /// # Cost
    /// O(vertices) for the positions, and for a reflection the reversal of the faces.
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
        let mut builder = CageBuilder::new(&self.cage);
        for (id, vertex) in self.cage.vertices() {
            builder.set_position(id, motion.apply_point(vertex.position()));
        }
        let moved = builder.finish().cage;
        let cage = if motion.is_mirror() {
            let flip = CageOp::Flip(FlipParameters {
                faces: moved.faces().map(|(id, _)| id).collect(),
            });
            moved
                .apply(&flip, &NoGeometry)
                .expect("turning over the components of a cage moves no vertex and cannot fail")
                .cage
        } else {
            moved
        };
        self.cage = Arc::new(cage);
    }

    /// Regenerates the feature:
    ///
    /// 1. **The cage** has no face: nothing is created and the feature does not fail.
    /// 2. **The surface:** the layout of the cage (kept with the cage for as long as only positions change) and its
    ///    complex with the option of the feature ([`pm_subd::Layout::surface`]).
    /// 3. **The bodies** ([`OperationsWorld::subd_bodies`]), a solid or a sheet per component of the cage, named by
    ///    the elements of the cage: `Body(F)` with F the face of the component with the smallest number, `Patch(F, V)`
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
        let cage = &self.cage;
        if cage.is_empty() {
            return Ok(());
        }
        let feature = ctx.feature().clone();
        let refuse = |error: SubdError| FeatureError::Subd(self.failure(&feature, error));
        let layout = cage.layout(self.faces).map_err(&refuse)?;
        let complex = layout.surface(&cage.positions()).map_err(&refuse)?;
        let creator = ctx.creator().clone();
        let face_name = |number: u32| {
            let id = cage
                .face_by_number(number)
                .expect("the key of a face of the complex is the number of a face of the cage");
            cage.name_of(&feature, Element::Face(id))
        };
        let vertex_name = |number: u32| {
            let id = cage
                .vertex_by_number(number)
                .expect("the key of a face of the complex is the number of a vertex of the cage");
            cage.name_of(&feature, Element::Vertex(id))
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

    /// The error of the conversion with the elements of the cage as names, in the feature `feature`.
    fn failure(&self, feature: &Name, error: SubdError) -> SubdFailure {
        let cage = &self.cage;
        let faces = |ids: Vec<pm_subd::CageFaceId>| -> Vec<Name> {
            ids.into_iter()
                .map(|id| cage.name_of(feature, Element::Face(id)))
                .collect()
        };
        match error {
            SubdError::Fold { faces: ids } => SubdFailure::Fold { faces: faces(ids) },
            SubdError::Degenerate { faces: ids } => SubdFailure::Degenerate { faces: faces(ids) },
            SubdError::ZeroVolume { face } => SubdFailure::ZeroVolume {
                face: cage.name_of(feature, Element::Face(face)),
            },
            SubdError::FanUnsupported { vertex } => SubdFailure::FanUnsupported {
                vertex: cage.name_of(feature, Element::Vertex(vertex)),
            },
            SubdError::TwistedBand { faces: ids } => SubdFailure::TwistedBand { faces: faces(ids) },
            SubdError::Empty => Bug::raise(
                BugKind::ImpossibleFailure,
                Module::Features,
                vec![feature.clone()],
                "the layout of a cage with a face reported that the cage has no face".to_string(),
            ),
        }
    }
}
