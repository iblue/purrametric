//! Running an operation on a cage with symmetric components: what an operation moves, it moves in the domain, and the
//! images follow from the fold.
//!
//! Which way an operation runs follows from its [`SymmetryClass`]: an operation that only moves vertices runs on the
//! domain alone; one that builds and then moves what it built by a parameter runs its building part on the expanded cage
//! and its moving part on the domain; every other operation runs on the expanded cage with its elements and geometry
//! carried into the frame of its first element; one that moves a whole component in place is refused.

use std::collections::BTreeMap;

use pm_numerics::equal_exact;

use crate::apply::{Applied, CageOp};
use crate::builder::CageBuilder;
use crate::cage::{Cage, Element, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::surviving;
use crate::ops::transform::{TransformParameters, TransformSpace};
use crate::source::GeometrySource;
use crate::symmetry::expand::{Pairing, pair_halves};
use crate::symmetry::fold::fold;
use crate::symmetry::group::Site;
use crate::symmetry::transport::Transport;
use crate::symmetry::{Expansion, SymmetryClass};

impl Cage {
    /// Applies an operation to a cage that has symmetric components; see [`Cage::apply_images`].
    ///
    /// # Preconditions
    /// The cage has a symmetry and the operation is not a tool of the symmetry itself.
    pub(crate) fn apply_symmetric(
        &self,
        op: &CageOp,
        images: &[u32],
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let view = self.symmetric_view()?;
        let named = op.elements();
        let touches = named.iter().any(|&element| view.symmetry_of(element).is_some()) || op.acts_on_whole_cage();
        if !touches {
            if let Some((element, _)) = named.into_iter().zip(images).find(|&(_, &image)| image != 0) {
                return Err(CageError::NoSuchImage(element));
            }
            return self.apply_plain(op, context);
        }
        match op.symmetry_class() {
            SymmetryClass::Refused => {
                let face = named
                    .iter()
                    .find_map(|&element| match element {
                        Element::Face(face) if view.symmetry_of(element).is_some() => Some(face),
                        Element::Vertex(_) | Element::Edge(_) | Element::Face(_) => None,
                    })
                    .expect("an operation that touches a symmetric component by its faces names one");
                Err(CageError::SymmetricComponent(face))
            }
            SymmetryClass::MovesOnly => {
                let mut transport = Transport::carrier(&view, named.first().copied(), images)?;
                let carried = op.carried(&mut transport)?;
                let seen = transport.seen(op, context);
                self.apply_on_domain(op, &carried, &view, seen.as_ref().map_or(context, |s| s))
            }
            SymmetryClass::BuildsAndMoves | SymmetryClass::Carried => {
                let expansion = self.expansion()?;
                self.apply_on_expansion(op, images, &expansion, context)
            }
        }
    }

    /// Runs the operation, carried to the domain, on the domain alone and folds the result.
    ///
    /// A vertex stays on what it lies on: a vertex on a bounding plane or on the axis keeps its place on it, and the two
    /// copies of a vertex on the half-planes of a radial symmetry are one vertex (see [`Cage::keep_sites`]).
    pub(crate) fn apply_on_domain(
        &self,
        op: &CageOp,
        carried: &CageOp,
        view: &Expansion,
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let Outcome {
            cage,
            created,
            selection,
            deviation,
        } = self.run_operation(carried, context)?;
        let cage = self.restore_frozen(cage)?;
        let cage = self.keep_sites(cage, view)?;
        let folded = fold(
            cage.with_symmetries(Vec::new()),
            view.face_labels(),
            &self.symmetries,
            &self.numbers.counters,
            Pairing::Fold,
        )?;
        self.conclude(op, folded, created, selection, deviation, &|element| element)
    }

    /// Runs the operation, carried into the frame of its first element, on the expanded cage and folds the result. An
    /// operation that builds and then moves runs its building part there, and its moving part on the folded result.
    pub(crate) fn apply_on_expansion(
        &self,
        op: &CageOp,
        images: &[u32],
        expansion: &Expansion,
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let named = op.elements();
        let mut transport = Transport::carrier(expansion, named.first().copied(), images)?;
        let carried = op.carried(&mut transport)?;
        // What the operation asks the targets sees them as the images of the vertices it places see them.
        let seen = transport.seen(op, context);
        let context = seen.as_ref().map_or(context, |s| s);
        let Some((build, motion)) = carried.displacement_parts()? else {
            return self.run_on_expansion(op, &carried, expansion, context);
        };
        let built = self.run_on_expansion(op, &build, expansion, context)?;
        let vertices = built.cage.vertices_of(&built.selection);
        if vertices.is_empty() {
            return Ok(built);
        }
        let displace = CageOp::Transform(TransformParameters {
            elements: Elements {
                vertices,
                ..Elements::default()
            },
            motion,
            soft: None,
            space: TransformSpace::World,
        });
        let moved = built.cage.apply(&displace, context)?;
        Ok(Applied {
            created: surviving(&moved.cage, built.created),
            selection: moved.selection,
            cage: moved.cage,
            deviation: built.deviation,
        })
    }

    /// Runs an operation that is carried already on the expanded cage and folds the result.
    fn run_on_expansion(
        &self,
        op: &CageOp,
        carried: &CageOp,
        expansion: &Expansion,
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        let source = |element: Element| expansion.source_element(element);
        let expanded = expansion.cage();
        let Outcome {
            cage,
            created,
            selection,
            deviation,
        } = expanded
            .run_operation(carried, context)
            .map_err(|error| error.with_sources(&source))?;
        let cage = expanded
            .restore_frozen(cage)
            .map_err(|error| error.with_sources(&source))?;
        let folded = fold(
            cage,
            expansion.face_labels(),
            &self.symmetries,
            &self.numbers.counters,
            Pairing::Fold,
        )
        .map_err(|error| error.with_sources(&source))?;
        self.conclude(op, folded, created, selection, deviation, &source)
    }

    /// The elements of the domain an operation that only moves vertices moves for the elements it names: each carried into
    /// the frame of the first, an element carried to an image standing for its source.
    ///
    /// # Parameters
    /// - `elements`: the elements named.
    /// - `images`: the image of each, in the order vertices, edges, faces; 0 for those beyond the list.
    /// - `view`: this cage's symmetric components ([`Cage::symmetric_view`]).
    ///
    /// # Errors
    /// [`CageError::NoSuchImage`] for an image that is not an element of the group, and for one other than 0 of an element
    /// of no symmetric component.
    pub(crate) fn carried_to_domain(
        &self,
        elements: &Elements,
        images: &[u32],
        view: &Expansion,
    ) -> Result<Elements, CageError> {
        let named = (elements.vertices.iter().map(|&id| Element::Vertex(id)))
            .chain(elements.edges.iter().map(|&id| Element::Edge(id)))
            .chain(elements.faces.iter().map(|&id| Element::Face(id)));
        let mut first = None;
        for (at, element) in named.enumerate() {
            first = first.or(Some(element));
            if images.get(at).is_some_and(|&image| image != 0) && view.symmetry_of(element).is_none() {
                return Err(CageError::NoSuchImage(element));
            }
        }
        Transport::carrier(view, first, images)?.element_set(elements)
    }

    /// The shares of a motion the vertices of the domain take, with one share for the two copies of a vertex on the
    /// half-planes of a radial symmetry: that of the copy on the first half-plane, or, where only the copy on the second
    /// has one, that one (see [`Cage::keep_sites`], which places the copies so).
    ///
    /// # Parameters
    /// - `shares`: vertices of this cage with their shares, in ascending order of the handles.
    /// - `view`: this cage's symmetric components ([`Cage::symmetric_view`]).
    ///
    /// # Cost
    /// O(vertices of the symmetric components · log).
    pub(crate) fn with_shares_of_partners(
        &self,
        shares: Vec<(CageVertexId, f64)>,
        view: &Expansion,
    ) -> Result<Vec<(CageVertexId, f64)>, CageError> {
        let mut by_vertex: BTreeMap<CageVertexId, f64> = shares.into_iter().collect();
        for k in 0..self.symmetries.len() {
            let group = view.group(k);
            let vertices = view.sources_of(k);
            let sites: BTreeMap<CageVertexId, Site> = vertices
                .iter()
                .map(|&vertex| (vertex, group.site(self.vertex(vertex).position())))
                .collect();
            let (by_second, _) = pair_halves(self, group, &vertices, &sites, Pairing::Fold)?;
            for (second, first) in by_second {
                if let Some(share) = by_vertex.get(&first).or(by_vertex.get(&second)).copied() {
                    by_vertex.insert(first, share);
                    by_vertex.insert(second, share);
                }
            }
        }
        Ok(by_vertex.into_iter().collect())
    }

    /// The result of an operation on the domain of this cage with the moved vertices kept on what they lay on.
    ///
    /// A vertex that lay on a bounding plane, on the axis or on a half-plane stays there: it is put onto what it lay on,
    /// so that a displacement along the normal of a plane is dropped, and on a half-plane the distance from the axis and
    /// the position along it change, not the angle. The two copies of a vertex on the two half-planes of a radial
    /// symmetry are one vertex of the whole cage: if the copy on the first half-plane moved, the copy on the second is
    /// placed at its turn (so the first decides when both moved); if only the second moved, the first is placed at its
    /// turn back. The fold then makes the turn exact.
    ///
    /// # Parameters
    /// - `moved`: the cage an operation made from this one, of which the vertices may have moved.
    /// - `view`: this cage's symmetric components ([`Cage::symmetric_view`]).
    ///
    /// # Errors
    /// [`CageError::SymmetryAnchorMissing`] and the other errors of the symmetric components.
    ///
    /// # Cost
    /// O(vertices of the symmetric components · log).
    fn keep_sites(&self, moved: Cage, view: &Expansion) -> Result<Cage, CageError> {
        let mut builder = CageBuilder::new(&moved);
        let same = |a: &pm_numerics::Vec3, b: &pm_numerics::Vec3| {
            equal_exact(a, b, "a vertex an operation did not move keeps its bits")
        };
        for k in 0..self.symmetries.len() {
            let group = view.group(k);
            let vertices: Vec<CageVertexId> = view
                .sources_of(k)
                .into_iter()
                .filter(|&vertex| moved.try_vertex(vertex).is_some())
                .collect();
            let before = |vertex: CageVertexId| self.vertex(vertex).position();
            let sites: BTreeMap<CageVertexId, Site> = vertices
                .iter()
                .map(|&vertex| (vertex, group.site(before(vertex))))
                .collect();
            let mut now: BTreeMap<CageVertexId, pm_numerics::Vec3> = BTreeMap::new();
            for &vertex in &vertices {
                let after = moved.vertex(vertex).position();
                if same(&after, &before(vertex)) {
                    continue;
                }
                let kept = group.constrained(sites[&vertex], after);
                now.insert(vertex, kept);
                builder.set_position(vertex, kept);
            }
            let (by_second, _) = pair_halves(self, group, &vertices, &sites, Pairing::Fold)?;
            let (turn, turn_back) = (group.transform(1), group.transform(group.inverse(1)));
            for (&second, &first) in &by_second {
                match (now.get(&first), now.get(&second)) {
                    (Some(&at), _) => builder.set_position(second, turn.apply_point(at)),
                    (None, Some(&at)) => builder.set_position(first, turn_back.apply_point(at)),
                    (None, None) => {}
                }
            }
        }
        Ok(builder.finish().cage)
    }

    /// The result of an operation on a symmetric cage once it is folded: frozen vertices back, the symmetry checked, the
    /// elements that are gone dropped from what was created and selected.
    fn conclude(
        &self,
        op: &CageOp,
        folded: Cage,
        created: Elements,
        selection: Elements,
        deviation: Option<f64>,
        source: &dyn Fn(Element) -> Element,
    ) -> Result<Applied, CageError> {
        let folded = self.restore_frozen(folded)?;
        // What the user can cause: a domain that cannot be expanded. The other invariants are the operation's to keep.
        folded.check_symmetries().map_err(|error| error.with_sources(source))?;
        let created = surviving(&folded, created);
        let selection = surviving(&folded, selection);
        self.finish(op, folded, created, selection, deviation)
    }
}
