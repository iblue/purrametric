//! The fold: a symmetric component, expanded and changed by an operation, is cut back to its fundamental domain.

use std::collections::{BTreeMap, BTreeSet};

use pm_naming::NameCounters;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify, equal_exact};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Element, ElementKind, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId};
use crate::ops::slice::{SliceKeep, slice_scoped};
use crate::ops::support::checked;
use crate::symmetry::Symmetry;
use crate::symmetry::expand::{Pairing, pair_halves};
use crate::symmetry::group::{Group, Site, signed_distance};

/// Folds every symmetric component of `cage` into the fundamental domain of its symmetry.
///
/// A component of `cage` is symmetric if some of its faces are labelled with a symmetry; the components that no face of
/// is labelled are not touched. The fold of a component cuts it at the bounding planes of the domain and keeps the
/// inside ([`fold_scope`]); the elements that did not exist before the operation (the images, what the operation made
/// and what the cuts made) get the next numbers of `base` in the order of the numbers they had; every component that is
/// left is named by the number of its smallest face.
///
/// # Parameters
/// - `cage`: the cage after the operation, without symmetries.
/// - `labels`: for the faces that belong to a symmetric component, the index of their symmetry in `symmetries`.
/// - `symmetries`: the symmetries of the cage before the operation.
/// - `base`: the counters of the cage before the operation: the numbers of elements it had are below them.
/// - `pairing`: how strictly the half-planes of a radial symmetry must be paired.
///
/// # Errors
/// [`CageError::SymmetryConflict`] if a component has faces of two symmetries that differ; [`CageError::Frozen`] if the
/// fold would move a frozen vertex; the failures of [`fold_scope`].
///
/// # Cost
/// O(elements log elements) for the cage, plus the cuts.
pub(crate) fn fold(
    cage: Cage,
    labels: &BTreeMap<CageFaceId, usize>,
    symmetries: &[Symmetry],
    base: &NameCounters,
    pairing: Pairing,
) -> Result<Cage, CageError> {
    let mut scopes: Vec<(usize, BTreeSet<CageFaceId>)> = Vec::new();
    {
        let topology = cage.try_topology()?;
        let mut by_component: BTreeMap<usize, (BTreeSet<usize>, BTreeSet<CageFaceId>)> = BTreeMap::new();
        for &face in topology.face_ids() {
            let component = topology.component_of(topology.face_index(face).expect("a face of the index"));
            let entry = by_component.entry(component).or_default();
            entry.1.insert(face);
            if let Some(&label) = labels.get(&face) {
                entry.0.insert(label);
            }
        }
        for (labelled, faces) in by_component.into_values() {
            let Some(&first) = labelled.iter().next() else {
                continue;
            };
            if labelled
                .iter()
                .any(|&other| symmetries[other].kind() != symmetries[first].kind())
            {
                return Err(CageError::SymmetryConflict(
                    *faces.iter().next().expect("a component has a face"),
                ));
            }
            scopes.push((first, faces));
        }
    }
    let mut cage = cage;
    let mut folded: Vec<(usize, BTreeSet<CageFaceId>)> = Vec::new();
    for (label, scope) in scopes {
        let group = symmetries[label].kind().group();
        let (next, remaining) = fold_scope(cage, scope, &group, pairing)?;
        cage = next;
        folded.push((label, remaining));
    }
    let mut cage = cage.renumbered(base);
    let mut entries: Vec<Symmetry> = std::mem::take(&mut cage.symmetries);
    if !folded.is_empty() {
        let topology = cage.try_topology()?;
        for (label, remaining) in &folded {
            let mut by_component: BTreeMap<usize, u32> = BTreeMap::new();
            for &face in remaining {
                let component = topology.component_of(topology.face_index(face).expect("a face of the index"));
                let number = cage.face(face).number();
                by_component
                    .entry(component)
                    .and_modify(|smallest| *smallest = (*smallest).min(number))
                    .or_insert(number);
            }
            entries.extend(
                by_component
                    .into_values()
                    .map(|anchor| Symmetry::new(anchor, symmetries[*label].kind().clone())),
            );
        }
    }
    entries.sort_by_key(Symmetry::component);
    cage.symmetries = entries;
    Ok(cage)
}

/// Folds one symmetric scope (whole components) into the fundamental domain of a group.
///
/// In order: the scope is sliced at every bounding plane, keeping the side of the domain; the faces that have a corner
/// strictly outside, or that lie in a bounding plane, are deleted; every vertex within the linear resolution of a
/// bounding plane or the axis is put exactly onto it; for a radial symmetry every vertex on the second half-plane is
/// put at the exact turn of its partner on the first, and the tags of the two sides of the seam are made equal.
///
/// # Parameters
/// - `cage`: the cage, without symmetries.
/// - `scope`: the faces of the components to fold.
/// - `group`: the group and its domain.
/// - `pairing`: how strictly the half-planes of a radial symmetry must be paired.
///
/// # Returns
/// The folded cage and the faces of the scope that are left.
///
/// # Errors
/// [`CageError::SymmetryBroken`] for a vertex on a half-plane of a radial symmetry without a partner;
/// [`CageError::Frozen`] if the snapping would move a frozen vertex; the failures of the slice.
pub(crate) fn fold_scope(
    cage: Cage,
    scope: BTreeSet<CageFaceId>,
    group: &Group,
    pairing: Pairing,
) -> Result<(Cage, BTreeSet<CageFaceId>), CageError> {
    let mut cage = cage;
    let mut scope = scope;
    for plane in group.bounds() {
        let sliced = slice_scoped(&cage, Some(&scope), plane, SliceKeep::Front)?;
        scope.retain(|&face| sliced.cage.try_face(face).is_some());
        scope.extend(sliced.created.faces.iter().copied());
        cage = sliced.cage;
    }
    // What lies outside, and what lies in a bounding plane, goes.
    let doomed: Vec<CageFaceId> = scope
        .iter()
        .copied()
        .filter(|&face| {
            let corners = cage.face(face).corners();
            let outside = corners
                .iter()
                .any(|&corner| group.site(cage.vertex(corner).position()) == Site::Outside);
            let in_plane = group.bounds().iter().any(|plane| {
                corners.iter().all(|&corner| {
                    classify(
                        signed_distance(plane, cage.vertex(corner).position()),
                        LINEAR_RESOLUTION,
                    ) == Comparison::Within
                })
            });
            outside || in_plane
        })
        .collect();
    if !doomed.is_empty() {
        let mut builder = CageBuilder::new(&cage);
        let mut touched: BTreeSet<CageVertexId> = BTreeSet::new();
        for &face in &doomed {
            touched.extend(cage.face(face).corners());
            builder.remove_face(face);
            scope.remove(&face);
        }
        let touched: Vec<CageVertexId> = touched.into_iter().collect();
        builder.split_vertices(&touched, &[]);
        cage = checked(builder.finish(), Elements::default())?.cage;
    }
    let vertices: BTreeSet<CageVertexId> = scope
        .iter()
        .flat_map(|&face| cage.face(face).corners().iter().copied())
        .collect();
    let mut builder = CageBuilder::new(&cage);
    let mut sites: BTreeMap<CageVertexId, Site> = BTreeMap::new();
    for &vertex in &vertices {
        let vertex_data = cage.vertex(vertex);
        let site = group.site(vertex_data.position());
        if site == Site::Outside {
            return Err(CageError::SymmetryVertexOutside(vertex));
        }
        let snapped = group.snapped(site, vertex_data.position());
        if !equal_exact(
            &snapped,
            &vertex_data.position(),
            "a vertex already on its plane is returned as it is by the snap, bit for bit",
        ) {
            if vertex_data.is_frozen() {
                return Err(CageError::Frozen(vertex));
            }
            builder.set_position(vertex, snapped);
        }
        sites.insert(vertex, site);
    }
    cage = builder.finish().cage;
    let vertex_list: Vec<CageVertexId> = vertices.into_iter().collect();
    let (by_second, _) = pair_halves(&cage, group, &vertex_list, &sites, pairing)?;
    if !by_second.is_empty() {
        let turn = group.transform(1);
        let mut builder = CageBuilder::new(&cage);
        for (&second, &first) in &by_second {
            let placed = turn.apply_point(cage.vertex(first).position());
            if !equal_exact(
                &placed,
                &cage.vertex(second).position(),
                "a vertex that is already the exact turn of its partner stays",
            ) {
                if cage.vertex(second).is_frozen() {
                    return Err(CageError::Frozen(second));
                }
                builder.set_position(second, placed);
            }
            let (corner, frozen) = (
                cage.vertex(first).is_corner() || cage.vertex(second).is_corner(),
                cage.vertex(first).is_frozen() || cage.vertex(second).is_frozen(),
            );
            builder.set_corner(first, corner);
            builder.set_corner(second, corner);
            builder.set_frozen(first, frozen);
            builder.set_frozen(second, frozen);
        }
        // The two sides of the seam are one edge in the expanded cage: they carry the sharper of their tags.
        let seam: Vec<_> = cage
            .edges()
            .filter(|(_, edge)| edge.vertices().iter().all(|end| by_second.contains_key(end)))
            .map(|(id, edge)| (id, edge.vertices(), edge.sharpness()))
            .collect();
        for (second_edge, [a, b], tag) in seam {
            if let Some(first_edge) = builder.edge_between(by_second[&a], by_second[&b]) {
                let sharper = tag.sharper(builder.cage().edge(first_edge).sharpness());
                builder.set_sharpness(first_edge, sharper);
                builder.set_sharpness(second_edge, sharper);
            }
        }
        cage = builder.finish().cage;
    }
    Ok((cage, scope))
}

impl Cage {
    /// The cage with the elements whose numbers are not below the counters of `base` numbered anew: in ascending order
    /// of their old numbers they get the numbers `base` hands out next, and the counters of the cage become those.
    ///
    /// The elements of the cage `base` is from keep their numbers; what an operation on an expanded cage made, and what
    /// the images are that survive the fold, is numbered as if the operation had run on the domain alone, whatever
    /// numbers the expansion used up.
    ///
    /// # Parameters
    /// - `base`: the counters of the cage the operation started from.
    ///
    /// # Preconditions
    /// No number of an element of the cage that is below `base` belongs to an element that was not in that cage.
    pub(crate) fn renumbered(mut self, base: &NameCounters) -> Cage {
        let mut counters = base.clone();
        for kind in [ElementKind::Vertex, ElementKind::Edge, ElementKind::Face] {
            let first = base.peek(kind.token());
            let mut fresh: Vec<(u32, Element)> = match kind {
                ElementKind::Vertex => self
                    .vertices()
                    .filter(|(_, v)| v.number() >= first)
                    .map(|(id, v)| (v.number(), Element::Vertex(id)))
                    .collect(),
                ElementKind::Edge => self
                    .edges()
                    .filter(|(_, e)| e.number() >= first)
                    .map(|(id, e)| (e.number(), Element::Edge(id)))
                    .collect(),
                ElementKind::Face => self
                    .faces()
                    .filter(|(_, f)| f.number() >= first)
                    .map(|(id, f)| (f.number(), Element::Face(id)))
                    .collect(),
            };
            fresh.sort_by_key(|&(number, _)| number);
            for &(old, _) in &fresh {
                match kind {
                    ElementKind::Vertex => {
                        self.numbers.vertices.remove(&old);
                    }
                    ElementKind::Edge => {
                        self.numbers.edges.remove(&old);
                    }
                    ElementKind::Face => {
                        self.numbers.faces.remove(&old);
                    }
                }
            }
            for (_, element) in fresh {
                let number = counters.next(kind.token());
                match element {
                    Element::Vertex(id) => {
                        self.vertices.get_mut(id).number = number;
                        self.numbers.vertices.set(number, id);
                    }
                    Element::Edge(id) => {
                        self.edges.get_mut(id).number = number;
                        self.numbers.edges.set(number, id);
                    }
                    Element::Face(id) => {
                        self.faces.get_mut(id).number = number;
                        self.numbers.faces.set(number, id);
                    }
                }
            }
        }
        self.numbers.counters = counters;
        self
    }
}
