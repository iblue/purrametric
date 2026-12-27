//! Duplicate: a copy of the selected faces as a new component.

use std::collections::BTreeMap;

use pm_geometry::Motion;
use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{check_motion, distinct, moved, require_faces};
use crate::source::GeometrySource;

/// The parameters of the tool Duplicate: a copy of the selected faces as a new component, moved by a motion.
///
/// Every vertex of the faces is copied once, at the image of its position under the motion, with its corner tag (the
/// copy is not frozen); every face is copied with the copies of its vertices in the same order; every edge of the
/// copied faces has a copy with the same tag, so the copy has the creases of the original and its own boundary.
/// The copy shares no element with the cage. A motion that mirrors turns the copy inside out: use Mirror
/// ([`MirrorParameters`](crate::MirrorParameters)) to reflect.
///
/// # Under symmetry
///
/// Builds and moves ([`SymmetryClass::BuildsAndMoves`](crate::SymmetryClass::BuildsAndMoves)): the building part is the
/// copy of the faces where they are, the moving part is the motion, applied to the copies. On a cage with a symmetric
/// component the building part runs on the expanded cage (the copy has the images of the faces) and the motion runs on
/// the domain as a move of the copies; [`DuplicateParameters::parts`] gives the two.
#[derive(Clone, Debug, PartialEq)]
pub struct DuplicateParameters {
    /// The faces to copy; repeats count once. At least one.
    pub faces: Vec<CageFaceId>,
    /// The motion of the copy; it must be usable ([`Motion::is_usable`]).
    pub motion: Motion,
}

impl DuplicateParameters {
    /// The two parts of a duplication: the building part, which copies the faces where they are, and the motion of the
    /// copies, which moves the vertices of the faces the building part leaves selected.
    ///
    /// Together they are the duplication: the building part followed by the motion of the vertices of its selection
    /// gives the cage the duplication gives, bit for bit.
    ///
    /// # Errors
    /// [`CageError::ValueOutOfRange`] with [`Parameter::Motion`](crate::Parameter::Motion) for a motion with no usable
    /// numbers.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{DuplicateParameters, Motion};
    ///
    /// let shift = Motion::Translation { offset: Vec3::Z };
    /// let duplicate = DuplicateParameters { faces: Vec::new(), motion: shift };
    /// let (build, motion) = duplicate.parts().expect("a usable motion");
    /// assert_eq!(build.motion, Motion::Translation { offset: Vec3::ZERO });
    /// assert_eq!(motion, shift);
    /// ```
    pub fn parts(&self) -> Result<(DuplicateParameters, Motion), CageError> {
        check_motion(&self.motion)?;
        let build = DuplicateParameters {
            motion: Motion::Translation { offset: Vec3::ZERO },
            ..self.clone()
        };
        Ok((build, self.motion))
    }
}

/// Runs the tool Duplicate. The copies of the faces are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces and the motion.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face; [`CageError::ValueOutOfRange`] with
/// [`Parameter::Motion`](crate::Parameter::Motion) for a motion with no usable numbers;
/// [`CageError::PositionOutsideModel`] if a copy lies outside the model space.
///
/// # Cost
/// O(size of the copy · log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &DuplicateParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    check_motion(&parameters.motion)?;
    require_faces(cage, &parameters.faces);
    let faces = distinct(&parameters.faces);
    if faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let elements = Elements {
        faces: faces.clone(),
        ..Elements::default()
    };
    let map = parameters.motion.map();
    let mut builder = CageBuilder::new(cage);
    let mut copies: BTreeMap<CageVertexId, CageVertexId> = BTreeMap::new();
    for vertex in cage.vertices_of(&elements) {
        let original = cage.vertex(vertex);
        let copy = builder.add_vertex(map.apply(original.position()));
        builder.set_corner(copy, original.is_corner());
        copies.insert(vertex, copy);
    }
    let mut selection = Elements::default();
    for &face in &faces {
        let corners: Vec<CageVertexId> = cage.face(face).corners().iter().map(|v| copies[v]).collect();
        selection.faces.push(builder.add_face(&corners));
    }
    for &face in &faces {
        let corners = cage.face(face).corners();
        for (k, &from) in corners.iter().enumerate() {
            let to = corners[(k + 1) % corners.len()];
            let original = builder.edge_between(from, to).expect("a side of a face is an edge");
            let tag = cage.edge(original).sharpness();
            let copy = builder
                .edge_between(copies[&from], copies[&to])
                .expect("a side of a copied face is an edge");
            builder.set_sharpness(copy, tag);
        }
    }
    let built = builder.finish();
    moved(built.cage, built.created, selection)
}
