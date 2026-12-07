//! The tools that set up and remove the symmetry of a component: Mirror Symmetry, Radial Symmetry and Clear Symmetry.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::{Frame, Plane};

use crate::builder::Built;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageFaceId;
use crate::ops::Outcome;
use crate::ops::support::{checked, require_faces};
use crate::source::GeometrySource;
use crate::symmetry::expand::Pairing;
use crate::symmetry::fold::fold;
use crate::symmetry::{Symmetry, SymmetryKind};

/// The parameters of the tool Mirror Symmetry: the components of the given faces become symmetric at up to three planes.
///
/// One side of every plane is kept, the side its normal points to: the component is cut at the planes, what lies on the
/// other side is deleted, and the vertices on a plane are put exactly onto it. The other sides are the images of the
/// kept one, welded at the planes. A component that is symmetric already is expanded first: whether the other side
/// existed before does not matter, it is replaced by the image.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)) by the tool itself: it expands the components it
/// replaces, folds or leaves them as they are, and moves no vertex but onto a bounding plane, so no image enters the
/// domain. It is never run on an expanded cage.
#[derive(Clone, Debug, PartialEq)]
pub struct MirrorSymmetryParameters {
    /// A face of each component; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
    /// One to three mutually perpendicular planes; the normal of each points to the side that is kept.
    pub planes: Vec<Plane>,
}

/// The parameters of the tool Radial Symmetry: the components of the given faces become symmetric about an axis.
///
/// One sector is kept, the wedge from the first half-plane of the frame to its turn by 2π / `count`; the component is
/// cut at the two half-planes, what lies outside is deleted, and every vertex on the second half-plane is put at the
/// exact turn of its partner on the first. The other sectors are the turns of the kept one.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)) by the tool itself: it expands the components it
/// replaces, folds or leaves them as they are, and moves no vertex but onto a bounding plane, so no image enters the
/// domain. It is never run on an expanded cage.
#[derive(Clone, Debug, PartialEq)]
pub struct RadialSymmetryParameters {
    /// A face of each component; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
    /// The axis: the z axis of the frame, with its origin on it; its x axis points along the first half-plane.
    pub axis: Frame,
    /// The number of sectors, 2 to [`RADIAL_COUNT_MAX`](crate::RADIAL_COUNT_MAX).
    pub count: u32,
}

/// The parameters of the tool Clear Symmetry: the images of the components of the given faces become cage of their own.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)) by the tool itself: it expands the components it
/// replaces, folds or leaves them as they are, and moves no vertex but onto a bounding plane, so no image enters the
/// domain. It is never run on an expanded cage.
#[derive(Clone, Debug, PartialEq)]
pub struct ClearSymmetryParameters {
    /// A face of each component; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
}

/// Runs the tool Mirror Symmetry. The faces of the components left are selected.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face; the errors of [`SymmetryKind::mirror`]; [`CageError::NothingKept`] if
/// nothing of a component lies on the kept side; [`CageError::Frozen`] if a frozen vertex would have to move onto a
/// plane; [`CageError::SymmetryNotExpandable`] if the images do not fit the domain (an edge on a plane that two faces of
/// the domain share).
///
/// # Cost
/// O(elements log elements) for the cage, times the size of the group if the component was symmetric.
pub(crate) fn run_mirror(
    cage: &Cage,
    parameters: &MirrorSymmetryParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let kind = SymmetryKind::mirror(&parameters.planes)?;
    establish(cage, &parameters.faces, kind)
}

/// Runs the tool Radial Symmetry. The faces of the components left are selected.
///
/// # Errors
/// As [`run_mirror`], with the errors of [`SymmetryKind::radial`] and [`CageError::SymmetryBroken`] for a vertex on one
/// half-plane without a partner on the other.
pub(crate) fn run_radial(
    cage: &Cage,
    parameters: &RadialSymmetryParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let kind = SymmetryKind::radial(parameters.axis, parameters.count)?;
    establish(cage, &parameters.faces, kind)
}

/// Runs the tool Clear Symmetry. The faces of the images are selected, and are what the tool created.
///
/// # Errors
/// [`CageError::TooFewElements`] for no face; [`CageError::NoSymmetry`] naming the face of a component without symmetry.
///
/// # Cost
/// The expansion: O(elements log elements) times the size of the group.
pub(crate) fn run_clear(
    cage: &Cage,
    parameters: &ClearSymmetryParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_faces(cage, &parameters.faces);
    if parameters.faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let topology = cage.try_topology()?;
    let symmetric = symmetries_of_components(cage)?;
    let mut cleared: BTreeSet<usize> = BTreeSet::new();
    for &face in &parameters.faces {
        let component = topology.component_of(topology.face_index(face).expect("the cage holds the face"));
        match symmetric.get(&component) {
            Some(&k) => {
                cleared.insert(k);
            }
            None => return Err(CageError::NoSymmetry(face)),
        }
    }
    let expansion = cage.expansion_of(&|k| cleared.contains(&k), true)?;
    let created = expansion.images();
    let selection = Elements {
        faces: created.faces.clone(),
        ..Elements::default()
    };
    checked(
        Built {
            cage: expansion.into_cage(),
            created,
        },
        selection,
    )
}

/// The index of the symmetry of every symmetric component of the cage, by the component's number in the topology.
fn symmetries_of_components(cage: &Cage) -> Result<BTreeMap<usize, usize>, CageError> {
    let topology = cage.try_topology()?;
    let mut found = BTreeMap::new();
    for (k, symmetry) in cage.symmetries().iter().enumerate() {
        let anchor = cage
            .face_by_number(symmetry.component())
            .ok_or(CageError::SymmetryAnchorMissing(symmetry.component()))?;
        found.insert(
            topology.component_of(topology.face_index(anchor).expect("the cage holds the anchor")),
            k,
        );
    }
    Ok(found)
}

/// Makes the components of the faces symmetric with the given group: the components are expanded if they are symmetric
/// already, then folded.
fn establish(cage: &Cage, faces: &[CageFaceId], kind: SymmetryKind) -> Result<Outcome, CageError> {
    require_faces(cage, faces);
    if faces.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let symmetric = symmetries_of_components(cage)?;
    let topology = cage.try_topology()?;
    let components: BTreeSet<usize> = faces
        .iter()
        .map(|&face| topology.component_of(topology.face_index(face).expect("the cage holds the face")))
        .collect();
    let replaced: BTreeSet<usize> = components.iter().filter_map(|c| symmetric.get(c).copied()).collect();
    let expansion = cage.expansion_of(&|k| replaced.contains(&k), true)?;
    let expanded = expansion.cage().clone();
    // The faces of the components, in the expanded cage; the domain faces keep their handles.
    let target = expanded.try_topology()?;
    let wanted: BTreeSet<usize> = faces
        .iter()
        .map(|&face| target.component_of(target.face_index(face).expect("a domain face is in the expanded cage")))
        .collect();
    let labels: BTreeMap<CageFaceId, usize> = target
        .face_ids()
        .iter()
        .copied()
        .filter(|&face| wanted.contains(&target.component_of(target.face_index(face).expect("a face"))))
        .map(|face| (face, 0))
        .collect();
    let old: BTreeSet<u32> = expanded.symmetries.iter().map(Symmetry::component).collect();
    let folded = fold(
        expanded,
        &labels,
        &[Symmetry::new(0, kind)],
        &cage.numbers.counters,
        Pairing::Establish,
    )?;
    let fresh: Vec<u32> = folded
        .symmetries
        .iter()
        .map(Symmetry::component)
        .filter(|anchor| !old.contains(anchor))
        .collect();
    if fresh.is_empty() {
        return Err(CageError::NothingKept(faces[0]));
    }
    // What is new: every element whose number the cage did not have.
    let created = folded.created_since(&cage.numbers.counters);
    let selection = folded.faces_of_components_of(&fresh);
    checked(Built { cage: folded, created }, selection)
}

impl Cage {
    /// The elements whose numbers are not below the counters `base`: what was made since a cage that had them.
    pub(crate) fn created_since(&self, base: &pm_naming::NameCounters) -> Elements {
        use crate::cage::ElementKind;
        let (v, e, f) = (
            base.peek(ElementKind::Vertex.token()),
            base.peek(ElementKind::Edge.token()),
            base.peek(ElementKind::Face.token()),
        );
        Elements {
            vertices: self
                .vertices()
                .filter(|(_, x)| x.number() >= v)
                .map(|(id, _)| id)
                .collect(),
            edges: self
                .edges()
                .filter(|(_, x)| x.number() >= e)
                .map(|(id, _)| id)
                .collect(),
            faces: self
                .faces()
                .filter(|(_, x)| x.number() >= f)
                .map(|(id, _)| id)
                .collect(),
        }
    }

    /// The faces of the components that the faces with these numbers belong to.
    fn faces_of_components_of(&self, anchors: &[u32]) -> Elements {
        let topology = self.topology();
        let components: BTreeSet<usize> = anchors
            .iter()
            .filter_map(|&number| self.face_by_number(number))
            .map(|face| topology.component_of(topology.face_index(face).expect("a face of the cage")))
            .collect();
        Elements {
            faces: topology
                .face_ids()
                .iter()
                .copied()
                .filter(|&face| components.contains(&topology.component_of(topology.face_index(face).expect("a face"))))
                .collect(),
            ..Elements::default()
        }
    }
}
