//! The expansion: the domain of every symmetric component and its images under the group, welded where they share a
//! vertex on a bounding plane, as one cage, with the source and the image of every element.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, total_order_key};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Element, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};
use crate::symmetry::group::{Group, Site, SymmetryKind};

/// A cage with the symmetric components expanded, and where every element of it comes from.
///
/// The domain elements of the expanded cage have the handles they have in the cage that was expanded; the images are
/// new elements. The element of the expanded cage that the group element `g` maps the source `s` to is the image `g`
/// of `s`; where several group elements give the same place (a vertex on a bounding plane is its own image under the
/// reflection at it) they are one element, whose image is the smallest of the group elements.
///
/// Invariant: `cage` is a valid cage without symmetries; for every source of a symmetric component `images` has a
/// list with one entry per group element, entry 0 being the source itself; `origin` maps every element that is not a
/// domain element to its source and the smallest image that gives it. Established by [`Cage::expansion`].
///
/// # Cost
/// The domain once more per element of the group beyond the first: for a cage of n elements in components with a group
/// of size G about G n elements, which also consume G n ids of the arena family of the cage.
#[derive(Clone, Debug)]
pub struct Expansion {
    cage: Cage,
    groups: Vec<Group>,
    vertex_images: BTreeMap<CageVertexId, Vec<CageVertexId>>,
    edge_images: BTreeMap<CageEdgeId, Vec<CageEdgeId>>,
    face_images: BTreeMap<CageFaceId, Vec<CageFaceId>>,
    /// The symmetry (index into the symmetries of the cage) a source element belongs to.
    label: BTreeMap<Element, usize>,
    origin: BTreeMap<Element, (Element, u32)>,
    /// For every face of the expanded cage in a symmetric component, the symmetry it belongs to.
    face_label: BTreeMap<CageFaceId, usize>,
    /// The symmetries that are not expanded, by their index.
    unexpanded: Vec<usize>,
    /// False for a view that only says which elements are in symmetric components and has no image beyond the first.
    with_images: bool,
}

impl Expansion {
    /// The expanded cage.
    pub fn cage(&self) -> &Cage {
        &self.cage
    }

    /// True if the expansion holds the images; false for the view of [`Cage::symmetric_view`], which only knows which
    /// elements are in symmetric components.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::Cage;
    ///
    /// assert!(Cage::new().expansion().expect("nothing to expand").has_images());
    /// assert!(!Cage::new().symmetric_view().expect("nothing to view").has_images());
    /// ```
    pub fn has_images(&self) -> bool {
        self.with_images
    }

    /// The elements of the expanded cage that are images and no domain elements.
    ///
    /// # Cost
    /// O(images).
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane};
    /// # use pm_numerics::Vec3;
    /// # use pm_subd::{Anchor, BoxParameters, Cage, CageOp, Element, MirrorSymmetryParameters, NoGeometry, Placement};
    /// # let boxed = BoxParameters {
    /// #     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    /// #     length: 2.0,
    /// #     width: 2.0,
    /// #     height: 2.0,
    /// #     faces: [2, 1, 1],
    /// # };
    /// # let whole = Cage::new().apply(&CageOp::Box(boxed), &NoGeometry).expect("a box").cage;
    /// # let face = whole.faces().next().expect("a face").0;
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// # let mirror = MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] };
    /// # let half = whole.apply(&CageOp::MirrorSymmetry(mirror), &NoGeometry).expect("symmetric").cage;
    /// let vertex = half.vertices().find(|(_, v)| v.position().x > 0.5).expect("a vertex of the domain").0;
    /// let expansion = half.expansion().expect("expandable");
    /// let images = expansion.images();
    /// assert_eq!(images.faces.len(), expansion.cage().face_count() - half.face_count());
    /// ```
    pub fn images(&self) -> Elements {
        let mut images = Elements::default();
        for element in self.origin.keys() {
            match *element {
                Element::Vertex(v) => images.vertices.push(v),
                Element::Edge(e) => images.edges.push(e),
                Element::Face(f) => images.faces.push(f),
            }
        }
        images
    }

    /// The expanded cage, consumed.
    pub fn into_cage(self) -> Cage {
        self.cage
    }

    /// The source of an element of the expanded cage and the image of the source it is.
    ///
    /// # Parameters
    /// - `element`: an element of the expanded cage.
    ///
    /// # Returns
    /// A domain element is its own source with the image 0.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Element};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::ZERO);
    /// let cage = builder.finish().cage;
    /// let expansion = cage.expansion().expect("no symmetry, nothing to expand");
    /// assert_eq!(expansion.source(Element::Vertex(a)), (Element::Vertex(a), 0));
    /// ```
    pub fn source(&self, element: Element) -> (Element, u32) {
        self.origin.get(&element).copied().unwrap_or((element, 0))
    }

    /// The element of the expanded cage that is the image `image` of `source`.
    ///
    /// # Parameters
    /// - `source`: an element of the cage that was expanded.
    /// - `image`: the group element.
    ///
    /// # Returns
    /// Empty if the source is not in a symmetric component and `image` is not 0, or `image` is not below the size of
    /// the group of its component.
    ///
    /// # Cost
    /// O(log elements).
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane};
    /// # use pm_numerics::Vec3;
    /// # use pm_subd::{Anchor, BoxParameters, Cage, CageOp, Element, MirrorSymmetryParameters, NoGeometry, Placement};
    /// # let boxed = BoxParameters {
    /// #     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    /// #     length: 2.0,
    /// #     width: 2.0,
    /// #     height: 2.0,
    /// #     faces: [2, 1, 1],
    /// # };
    /// # let whole = Cage::new().apply(&CageOp::Box(boxed), &NoGeometry).expect("a box").cage;
    /// # let face = whole.faces().next().expect("a face").0;
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// # let mirror = MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] };
    /// # let half = whole.apply(&CageOp::MirrorSymmetry(mirror), &NoGeometry).expect("symmetric").cage;
    /// let vertex = half.vertices().find(|(_, v)| v.position().x > 0.5).expect("a vertex of the domain").0;
    /// let expansion = half.expansion().expect("expandable");
    /// let image = expansion.image(Element::Vertex(vertex), 1).expect("the mirror image");
    /// assert_eq!(expansion.source(image), (Element::Vertex(vertex), 1));
    /// assert_eq!(expansion.image(Element::Vertex(vertex), 2), None, "a mirror has two elements");
    /// ```
    pub fn image(&self, source: Element, image: u32) -> Option<Element> {
        let at = image as usize;
        match source {
            Element::Vertex(v) => match self.vertex_images.get(&v) {
                Some(list) => list.get(at).map(|&id| Element::Vertex(id)),
                None => (image == 0).then_some(source),
            },
            Element::Edge(e) => match self.edge_images.get(&e) {
                Some(list) => list.get(at).map(|&id| Element::Edge(id)),
                None => (image == 0).then_some(source),
            },
            Element::Face(f) => match self.face_images.get(&f) {
                Some(list) => list.get(at).map(|&id| Element::Face(id)),
                None => (image == 0).then_some(source),
            },
        }
    }

    /// The distinct elements of the expanded cage that are images of `source`, in ascending order of their handles.
    ///
    /// # Cost
    /// O(size of the group log).
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane};
    /// # use pm_numerics::Vec3;
    /// # use pm_subd::{Anchor, BoxParameters, Cage, CageOp, Element, MirrorSymmetryParameters, NoGeometry, Placement};
    /// # let boxed = BoxParameters {
    /// #     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    /// #     length: 2.0,
    /// #     width: 2.0,
    /// #     height: 2.0,
    /// #     faces: [2, 1, 1],
    /// # };
    /// # let whole = Cage::new().apply(&CageOp::Box(boxed), &NoGeometry).expect("a box").cage;
    /// # let face = whole.faces().next().expect("a face").0;
    /// # let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// # let mirror = MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] };
    /// # let half = whole.apply(&CageOp::MirrorSymmetry(mirror), &NoGeometry).expect("symmetric").cage;
    /// let vertex = half.vertices().find(|(_, v)| v.position().x > 0.5).expect("a vertex of the domain").0;
    /// let expansion = half.expansion().expect("expandable");
    /// // A vertex off the plane and its mirror image.
    /// assert_eq!(expansion.orbit(Element::Vertex(vertex)).len(), 2);
    /// // A vertex on the plane is its own image.
    /// let on_plane = half.vertices().find(|(_, v)| v.position().x == 0.0).expect("a vertex on the plane").0;
    /// assert_eq!(expansion.orbit(Element::Vertex(on_plane)), vec![Element::Vertex(on_plane)]);
    /// ```
    pub fn orbit(&self, source: Element) -> Vec<Element> {
        let list: Vec<Element> = match source {
            Element::Vertex(v) => self
                .vertex_images
                .get(&v)
                .map_or_else(|| vec![source], |l| l.iter().map(|&id| Element::Vertex(id)).collect()),
            Element::Edge(e) => self
                .edge_images
                .get(&e)
                .map_or_else(|| vec![source], |l| l.iter().map(|&id| Element::Edge(id)).collect()),
            Element::Face(f) => self
                .face_images
                .get(&f)
                .map_or_else(|| vec![source], |l| l.iter().map(|&id| Element::Face(id)).collect()),
        };
        let set: BTreeSet<Element> = list.into_iter().collect();
        set.into_iter().collect()
    }

    /// The group of the symmetric component a source element lies in; empty for an element of no symmetric component.
    pub fn group_of(&self, source: Element) -> Option<&Group> {
        self.label.get(&source).map(|&k| &self.groups[k])
    }

    /// The index among the symmetries of the cage of the symmetry a source element belongs to.
    pub(crate) fn symmetry_of(&self, source: Element) -> Option<usize> {
        self.label.get(&source).copied()
    }

    /// The vertices of the cage that was expanded that lie in the component of the symmetry with this index, in ascending
    /// order of their handles.
    pub(crate) fn sources_of(&self, symmetry: usize) -> Vec<CageVertexId> {
        self.label
            .iter()
            .filter_map(|(&element, &label)| match element {
                Element::Vertex(vertex) if label == symmetry => Some(vertex),
                Element::Vertex(_) | Element::Edge(_) | Element::Face(_) => None,
            })
            .collect()
    }

    /// The faces of the expanded cage that belong to an expanded component, with their symmetry.
    pub(crate) fn face_labels(&self) -> &BTreeMap<CageFaceId, usize> {
        &self.face_label
    }

    /// The group of the symmetry with this index among the symmetries of the cage.
    pub(crate) fn group(&self, symmetry: usize) -> &Group {
        &self.groups[symmetry]
    }

    /// The same element as an element of the cage that was expanded: its source.
    pub(crate) fn source_element(&self, element: Element) -> Element {
        self.source(element).0
    }
}

impl Cage {
    /// The cage with every symmetric component expanded: the domain and its images, welded where they share a vertex on
    /// a bounding plane (for a radial symmetry the vertices on the second half-plane are the turned vertices of the
    /// first).
    ///
    /// # Returns
    /// The expanded cage with the source and the image of every element. A cage without symmetry expands to itself.
    ///
    /// # Preconditions
    /// The cage meets the invariants other than the symmetry invariant ([`Cage::check`] checks that one by calling this).
    ///
    /// # Errors
    /// [`CageError::SymmetryAnchorMissing`] for a symmetry whose anchor is no face, [`CageError::SymmetryOverlap`] for
    /// two symmetries in one component, [`CageError::SymmetryVertexOutside`], [`CageError::SymmetryVertexOffPlane`],
    /// [`CageError::SymmetryFaceInPlane`] and [`CageError::SymmetryBroken`] for a domain that does not lie in its
    /// fundamental domain as the invariant demands, [`CageError::SymmetryNotExpandable`] if the expanded cage violates
    /// an invariant, naming the element of the domain it comes from.
    ///
    /// # Cost
    /// O(G n log n) for the symmetric components of n elements in a group of size G.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, MirrorSymmetryParameters, NoGeometry, Placement};
    ///
    /// // A box across the plane x = 0, made symmetric: the half with x ≥ 0 is kept and mirrored back.
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     height: 2.0,
    ///     faces: [2, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let face = cage.faces().next().expect("a face").0;
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let op = CageOp::MirrorSymmetry(MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] });
    /// let half = cage.apply(&op, &NoGeometry).expect("symmetric").cage;
    /// assert!(half.face_count() < cage.face_count());
    /// let expanded = half.expansion().expect("expandable");
    /// assert_eq!(expanded.cage().face_count(), cage.face_count());
    /// ```
    pub fn expansion(&self) -> Result<Expansion, CageError> {
        self.expansion_of(&|_| true, true)
    }

    /// The cage itself with the knowledge of which of its elements lie in symmetric components, as an [`Expansion`]
    /// that holds no image beyond the first of an element.
    ///
    /// # Errors
    /// [`CageError::SymmetryAnchorMissing`] and [`CageError::SymmetryOverlap`], as [`Cage::expansion`].
    ///
    /// # Cost
    /// O(elements), without the ids and the memory of the images.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Element};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::ZERO);
    /// let cage = builder.finish().cage;
    /// // No symmetry: nothing is in a symmetric component and no element has an image beyond the first.
    /// let view = cage.symmetric_view().expect("a view");
    /// assert_eq!(view.group_of(Element::Vertex(a)).map(|g| g.size()), None);
    /// assert_eq!(view.image(Element::Vertex(a), 1), None);
    /// ```
    pub fn symmetric_view(&self) -> Result<Expansion, CageError> {
        self.expansion_of(&|_| true, false)
    }

    /// The expansion of the symmetries that `which` accepts (by their index among the symmetries); the others stay
    /// symmetries of the expanded cage. Without `images` only the labels of the elements are made.
    pub(crate) fn expansion_of(&self, which: &dyn Fn(usize) -> bool, images: bool) -> Result<Expansion, CageError> {
        let mut expansion = Expansion {
            cage: self.clone(),
            groups: Vec::new(),
            vertex_images: BTreeMap::new(),
            edge_images: BTreeMap::new(),
            face_images: BTreeMap::new(),
            label: BTreeMap::new(),
            origin: BTreeMap::new(),
            face_label: BTreeMap::new(),
            unexpanded: Vec::new(),
            with_images: images,
        };
        if self.symmetries.is_empty() {
            return Ok(expansion);
        }
        let topology = self.try_topology()?;
        let mut builder = CageBuilder::new(self);
        let mut claimed: BTreeMap<usize, usize> = BTreeMap::new();
        for (k, symmetry) in self.symmetries.iter().enumerate() {
            let group = symmetry.kind().group();
            expansion.groups.push(group.clone());
            let anchor = self
                .face_by_number(symmetry.component())
                .ok_or(CageError::SymmetryAnchorMissing(symmetry.component()))?;
            let component = topology.component_of(topology.face_index(anchor).expect("the cage holds its faces"));
            if claimed.insert(component, k).is_some() {
                return Err(CageError::SymmetryOverlap(anchor));
            }
            if !which(k) {
                expansion.unexpanded.push(k);
                continue;
            }
            let faces: Vec<CageFaceId> = topology
                .face_ids()
                .iter()
                .copied()
                .filter(|&face| {
                    topology.component_of(topology.face_index(face).expect("a face of the index")) == component
                })
                .collect();
            if images {
                expand_component(self, &mut builder, &mut expansion, k, &group, &faces)?;
            } else {
                label_component(self, &mut expansion, k, &faces);
            }
        }
        if !images {
            return Ok(expansion);
        }
        let mut cage = builder.finish().cage;
        // The symmetries that are not expanded stay; the others are gone.
        cage.symmetries = expansion
            .unexpanded
            .iter()
            .map(|&k| self.symmetries[k].clone())
            .collect();
        if let Err(violation) = cage.check() {
            let failure = violation.into_failure();
            let element = match failure {
                CageError::NotManifold(element) => Some(element),
                CageError::Orientation(edge) => Some(Element::Edge(edge)),
                CageError::ValenceTooHigh(vertex) => Some(Element::Vertex(vertex)),
                CageError::FaceTooManyCorners(face) => Some(Element::Face(face)),
                _ => None,
            };
            let source = element.map(|e| expansion.source_element(e));
            let fallback = Element::Face(
                self.face_by_number(self.symmetries[0].component())
                    .expect("the anchors were found"),
            );
            return Err(CageError::SymmetryNotExpandable(source.unwrap_or(fallback)));
        }
        expansion.cage = cage;
        Ok(expansion)
    }
}

/// Adds the images of one symmetric component to the builder and records them.
fn expand_component(
    cage: &Cage,
    builder: &mut CageBuilder,
    expansion: &mut Expansion,
    symmetry: usize,
    group: &Group,
    faces: &[CageFaceId],
) -> Result<(), CageError> {
    let size = group.size();
    let vertices: Vec<CageVertexId> = faces
        .iter()
        .flat_map(|&face| cage.face(face).corners().iter().copied())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let mut sites: BTreeMap<CageVertexId, Site> = BTreeMap::new();
    for &vertex in &vertices {
        let site = group.site(cage.vertex(vertex).position());
        match site {
            Site::Outside => return Err(CageError::SymmetryVertexOutside(vertex)),
            Site::Interior => {}
            Site::Planes(_) | Site::Axis | Site::First | Site::Second => {
                if !group.is_exact(site, cage.vertex(vertex).position()) {
                    return Err(CageError::SymmetryVertexOffPlane(vertex));
                }
            }
        }
        sites.insert(vertex, site);
    }
    for &face in faces {
        let corners = cage.face(face).corners();
        let positions: Vec<_> = corners.iter().map(|&corner| cage.vertex(corner).position()).collect();
        let lies_in = group.face_is_an_image(&positions);
        if lies_in {
            return Err(CageError::SymmetryFaceInPlane(face));
        }
    }

    // The partners of a radial symmetry: the vertices on the second half-plane and their turned partners.
    let (partner_of_second, second_of_first) = pair_halves(cage, group, &vertices, &sites, Pairing::Check)?;

    // The two copies of a pair carry the same tags (checked by the pairing), so a vertex has its own.
    let flags = |vertex: CageVertexId| (cage.vertex(vertex).is_corner(), cage.vertex(vertex).is_frozen());

    // The images of the vertices: first those that are not on the second half-plane, then those that are.
    let mut table: BTreeMap<CageVertexId, Vec<CageVertexId>> = BTreeMap::new();
    for &vertex in &vertices {
        if partner_of_second.contains_key(&vertex) {
            continue;
        }
        let position = cage.vertex(vertex).position();
        let (corner, frozen) = flags(vertex);
        builder.set_corner(vertex, corner);
        builder.set_frozen(vertex, frozen);
        let mut images = vec![vertex; size as usize];
        for element in 1..size {
            let canonical = group.canonical(sites[&vertex], element);
            images[element as usize] = if canonical == 0 {
                vertex
            } else if canonical != element {
                images[canonical as usize]
            } else if let (1, Some(&second)) = (element, second_of_first.get(&vertex)) {
                second
            } else {
                let image = builder.add_vertex(group.transform(element).apply_point(position));
                builder.set_corner(image, corner);
                builder.set_frozen(image, frozen);
                expansion
                    .origin
                    .insert(Element::Vertex(image), (Element::Vertex(vertex), element));
                image
            };
        }
        table.insert(vertex, images);
    }
    for (&second, &first) in &partner_of_second {
        let (corner, frozen) = flags(second);
        builder.set_corner(second, corner);
        builder.set_frozen(second, frozen);
        let images: Vec<CageVertexId> = (0..size).map(|k| table[&first][((k + 1) % size) as usize]).collect();
        table.insert(second, images);
    }

    // The images of the faces, in the order of the elements of the group.
    let mut face_images: BTreeMap<CageFaceId, Vec<CageFaceId>> = faces.iter().map(|&f| (f, vec![f])).collect();
    for element in 1..size {
        for &face in faces {
            let mut corners: Vec<CageVertexId> = cage
                .face(face)
                .corners()
                .iter()
                .map(|corner| table[corner][element as usize])
                .collect();
            if group.reverses_orientation(element) {
                corners.reverse();
            }
            let image = builder.add_face(&corners);
            expansion
                .origin
                .insert(Element::Face(image), (Element::Face(face), element));
            face_images.get_mut(&face).expect("listed above").push(image);
        }
    }

    // The images of the edges, with the sharper tag where two edges are one.
    let topology = cage.topology();
    let edges: Vec<CageEdgeId> = faces
        .iter()
        .flat_map(|&face| {
            let index = topology.face_index(face).expect("a face of the cage");
            topology
                .face_half_edges(index)
                .map(|half_edge| topology.edge_id(topology.edge(half_edge)))
                .collect::<Vec<_>>()
        })
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let mut edge_images: BTreeMap<CageEdgeId, Vec<CageEdgeId>> = BTreeMap::new();
    for &edge in &edges {
        let [a, b] = cage.edge(edge).vertices();
        let tag = cage.edge(edge).sharpness();
        let mut images = Vec::with_capacity(size as usize);
        for element in 0..size {
            let (ia, ib) = (table[&a][element as usize], table[&b][element as usize]);
            let image = builder
                .edge_between(ia, ib)
                .expect("the faces of an image have the edge of its sides");
            let sharper = builder.cage().edge(image).sharpness().sharper(tag);
            builder.set_sharpness(image, sharper);
            if cage.try_edge(image).is_none() {
                expansion
                    .origin
                    .entry(Element::Edge(image))
                    .or_insert((Element::Edge(edge), element));
            }
            images.push(image);
        }
        edge_images.insert(edge, images);
    }

    for (&vertex, images) in &table {
        expansion.label.insert(Element::Vertex(vertex), symmetry);
        expansion.vertex_images.insert(vertex, images.clone());
    }
    for (&edge, images) in &edge_images {
        expansion.label.insert(Element::Edge(edge), symmetry);
        expansion.edge_images.insert(edge, images.clone());
    }
    for (&face, images) in &face_images {
        expansion.label.insert(Element::Face(face), symmetry);
        for &image in images {
            expansion.face_label.insert(image, symmetry);
        }
        expansion.face_images.insert(face, images.clone());
    }
    Ok(())
}

/// A map from vertex to vertex, and its inverse: the pairs of a radial symmetry as (second → first, first → second).
pub(crate) type Pairs = (
    BTreeMap<CageVertexId, CageVertexId>,
    BTreeMap<CageVertexId, CageVertexId>,
);

/// How strictly the vertices on the two half-planes of a radial symmetry must be paired.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Pairing {
    /// Every vertex on a half-plane has its partner on the other, and the partners are exact turns of each other: what
    /// the tool Radial Symmetry establishes.
    Establish,
    /// A vertex without a partner is an ordinary vertex of the seam (the faces beside the other half-plane were
    /// deleted); partners are placed exactly by the fold afterwards.
    Fold,
    /// As `Fold`, and the partners must be exact turns of each other and agree in their tags: the invariant of a cage
    /// with the symmetry.
    Check,
}

/// The vertices of a radial symmetry on the second half-plane paired with their partners on the first.
///
/// The partner of a vertex on the second half-plane is the vertex on the first that lies nearest to its turn back, within
/// the linear resolution; a vertex is the partner of one vertex at most.
///
/// # Returns
/// The partner on the first half-plane of every vertex on the second, and the inverse map. Empty for a mirror symmetry.
///
/// # Errors
/// [`CageError::SymmetryBroken`], for [`Pairing::Establish`], for a vertex on one half-plane that has no partner on the
/// other or shares its partner; for [`Pairing::Check`] for a pair that is not an exact turn or whose copies differ in their corner or frozen tag.
pub(crate) fn pair_halves(
    cage: &Cage,
    group: &Group,
    vertices: &[CageVertexId],
    sites: &BTreeMap<CageVertexId, Site>,
    pairing: Pairing,
) -> Result<Pairs, CageError> {
    let mut by_second = BTreeMap::new();
    let mut by_first = BTreeMap::new();
    if !matches!(group.kind(), SymmetryKind::Radial { .. }) {
        return Ok((by_second, by_first));
    }
    let position = |vertex: CageVertexId| cage.vertex(vertex).position();
    let firsts: Vec<CageVertexId> = vertices.iter().copied().filter(|v| sites[v] == Site::First).collect();
    let seconds: Vec<CageVertexId> = vertices.iter().copied().filter(|v| sites[v] == Site::Second).collect();
    // The first vertices ordered along x, to find those near a point without looking at all of them.
    let mut ordered: Vec<(i64, CageVertexId)> = firsts.iter().map(|&v| (total_order_key(position(v).x), v)).collect();
    ordered.sort();
    let turn_back = group.transform(group.inverse(1));
    let turn = group.transform(1);
    for &second in &seconds {
        let target: Vec3 = turn_back.apply_point(position(second));
        let from = total_order_key(target.x - LINEAR_RESOLUTION);
        let start = ordered.partition_point(|&(key, _)| key < from);
        let mut best: Option<(f64, CageVertexId)> = None;
        for &(_, first) in &ordered[start..] {
            if compare_with_tolerance(position(first).x, target.x, LINEAR_RESOLUTION) == Comparison::Greater {
                break;
            }
            if !position(first).coincides(target, LINEAR_RESOLUTION) {
                continue;
            }
            let distance = position(first).dist(target);
            // The nearest wins; vertices equally near within the resolution keep the one met first (smaller x, then id).
            let nearer = best
                .is_none_or(|(held, _)| compare_with_tolerance(distance, held, LINEAR_RESOLUTION) == Comparison::Less);
            if nearer {
                best = Some((distance, first));
            }
        }
        let partner = best
            .map(|(_, first)| first)
            .filter(|first| !by_first.contains_key(first));
        let Some(first) = partner else {
            if pairing == Pairing::Establish {
                return Err(CageError::SymmetryBroken(second));
            }
            continue;
        };
        if pairing == Pairing::Check {
            let (a, b) = (cage.vertex(first), cage.vertex(second));
            let exact = bitwise_equal(&turn.apply_point(position(first)), &position(second));
            if !exact || a.is_corner() != b.is_corner() || a.is_frozen() != b.is_frozen() {
                return Err(CageError::SymmetryBroken(second));
            }
        }
        by_first.insert(first, second);
        by_second.insert(second, first);
    }
    if pairing == Pairing::Establish
        && let Some(&unpaired) = firsts.iter().find(|first| !by_first.contains_key(first))
    {
        return Err(CageError::SymmetryBroken(unpaired));
    }
    Ok((by_second, by_first))
}

/// True if two positions are the same bits.
pub(crate) fn bitwise_equal(a: &Vec3, b: &Vec3) -> bool {
    pm_numerics::equal_exact(
        a,
        b,
        "a vertex on the second half-plane is placed at the exact turn of its partner by the fold",
    )
}

/// Records which elements are in a symmetric component, without making the images: every element is its own image 0.
fn label_component(cage: &Cage, expansion: &mut Expansion, symmetry: usize, faces: &[CageFaceId]) {
    let topology = cage.topology();
    for &face in faces {
        expansion.label.insert(Element::Face(face), symmetry);
        expansion.face_label.insert(face, symmetry);
        expansion.face_images.insert(face, vec![face]);
        let index = topology.face_index(face).expect("a face of the cage");
        for half_edge in topology.face_half_edges(index) {
            let vertex = topology.vertex_id(topology.origin(half_edge));
            let edge = topology.edge_id(topology.edge(half_edge));
            expansion.label.insert(Element::Vertex(vertex), symmetry);
            expansion.vertex_images.insert(vertex, vec![vertex]);
            expansion.label.insert(Element::Edge(edge), symmetry);
            expansion.edge_images.insert(edge, vec![edge]);
        }
    }
}
