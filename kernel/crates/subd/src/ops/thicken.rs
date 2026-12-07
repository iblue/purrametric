//! Thicken: a copy of a component offset along the normal of the surface, joined to the original by walls.

use std::collections::BTreeMap;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::complex::Complex;
use crate::error::{CageError, Parameter};
use crate::fans::sector_cells;
use crate::ids::{CageFaceId, CageVertexId, VertexIndex};
use crate::layout::Layout;
use crate::ops::extrude::mean_direction;
use crate::ops::flip::faces_of_components;
use crate::ops::limit::{layout_of, no_surface};
use crate::ops::region::{WallRuns, add_walls, copy_tags};
use crate::ops::support::require_faces;
use crate::ops::{Outcome, finite};
use crate::sharpness::Sharpness;
use crate::source::GeometrySource;

/// The parameters of the tool Thicken: components are copied along the normal of their surface, and the copy is joined to
/// the original.
///
/// For every component that one of the given faces belongs to, every vertex is copied to its position plus `distance`
/// along the normal of the surface there ([`Layout::limit_normal`]; where the surface has several normals at the vertex
/// (a corner whose sector is made of frames, a vertex of several sectors) the mean of the normals of its sectors, each the
/// mean of the normals of its cells). The copy is a component of its own.
///
/// **Orientation.** With `with_sides` the two sheets bound a thickness, and the one farther along the normals (the copy
/// for a positive distance, the original for a negative one) keeps the orientation of the original surface, so that its
/// faces point away from the thickness; the other sheet is reversed (a positive distance reverses the faces of the original,
/// which keep their handles and numbers). A closed result then faces outward for either sign of the distance: a sheet
/// closed by sides has a positive signed volume, a closed component copied outward is a shell with the outer sheet facing
/// outward and the inner one inward. Without sides the copy is an offset copy that faces as its original, and the original
/// is untouched.
///
/// With `both_sides` the original moves by half the distance against the normal and the copy by half of it along the
/// normal, so that the middle surface stays; the sheet at the half distance along the normal is the outer one. With
/// `with_sides` a quad joins every boundary edge of the original to its copy, which closes a sheet into one closed
/// component; the edges of the rims, on the original and on the copy, become creases so that the wall has sharp edges to
/// both sheets, and the edges between the vertices and their copies are smooth. Without sides nothing changes at the rim.
///
/// The copy keeps the tags of its original: every edge of the copy has the sharpness of its original (a rim that gets a wall
/// is a crease as said), every vertex the corner tag of its original; the copies are not frozen. A closed component has no
/// boundary and gets no wall: the result is two closed components.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, ThickenParameters};
///
/// let plane = CageOp::Plane(PlaneParameters {
///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
///     length: 2.0,
///     width: 2.0,
///     faces: [2, 2],
/// });
/// let sheet = Cage::new().apply(&plane, &NoGeometry).expect("a plane").cage;
/// let face = sheet.faces().next().map(|(id, _)| id).expect("a face");
/// let op = CageOp::Thicken(ThickenParameters { faces: vec![face], distance: 1.0, both_sides: false, with_sides: true });
/// let slab = sheet.apply(&op, &NoGeometry).expect("a sheet is thickened").cage;
/// // The sheet, its copy and a quad per boundary edge: one closed component.
/// assert_eq!(slab.face_count(), 4 + 4 + 8);
/// assert!(slab.topology().is_component_closed(0));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct ThickenParameters {
    /// A face of each component to thicken; two faces of one component count once. At least one.
    pub faces: Vec<CageFaceId>,
    /// The distance of the copy from the original, in millimetres; any finite number that is not within the linear
    /// resolution of 0. With `both_sides` the original and the copy are half of it away from the middle surface, each on
    /// its side.
    pub distance: f64,
    /// Whether the thickness is shared between the two sides of the surface.
    pub both_sides: bool,
    /// Whether the boundary edges are joined by a wall of quads.
    pub with_sides: bool,
}

/// The unit normal of the surface at a vertex, or nothing where the surface has no direction at all.
///
/// Where the surface has a normal at the vertex ([`Layout::limit_normal`]) that is it. Where it has none, the normal of
/// each sector is the mean of the normals of its cells at the vertex, and the normal of the vertex the mean of those of its
/// sectors; a mean that cancels has no direction.
///
/// # Preconditions
/// `vertex` is a vertex of the cage the layout was built from, `complex` is the complex of the layout.
///
/// # Cost
/// One evaluation of a surface per cell of the vertex.
fn normal_at(cage: &Cage, layout: &Layout, complex: &Complex, vertex: VertexIndex) -> Option<Vec3> {
    if let Some(normal) = layout.limit_normal(complex, vertex) {
        return Some(normal);
    }
    let topology = cage.topology();
    let sectors = cage.sectors(vertex);
    let mut sum = Vec3::ZERO;
    for sector in &sectors {
        let cells = sector_cells(topology, vertex, sector);
        let mut sector_sum = Vec3::ZERO;
        for &cell in &cells {
            sector_sum = sector_sum + layout.cell_normal(complex, cell as usize)?;
        }
        sum = sum + mean_direction(sector_sum, cells.len())?;
    }
    mean_direction(sum, sectors.len())
}

/// Runs the tool Thicken. The faces of the copy are selected.
///
/// The copy's vertices are created in the order of the handles of the vertices of the components, its faces in the order of
/// the handles of their originals, then the walls in the order of the boundary half-edges.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces, the distance and the options.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the faces.
///
/// # Errors
/// [`CageError::EmptySelection`] for no face; [`CageError::NotFinite`] for a distance that is not finite;
/// [`CageError::ValueOutOfRange`] with [`Parameter::Offset`] for a distance within the linear resolution of 0;
/// [`CageError::NoSurface`] where the cage has no surface; [`CageError::NoNormal`] for a vertex at which the surface has no
/// direction; [`CageError::PositionOutsideModel`] if a place leaves the model space, and the violations of
/// [`Cage::check`] a result can have (a vertex with more edges than the valence limit).
///
/// # Cost
/// The layout of the cage (kept with its version), the surface of the cage (a conversion), and O(size of the components)
/// for the copy.
pub(crate) fn run(
    cage: &Cage,
    parameters: &ThickenParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let distance = finite(parameters.distance, Parameter::Offset)?;
    if classify(distance, LINEAR_RESOLUTION) == Comparison::Within {
        return Err(CageError::ValueOutOfRange(Parameter::Offset));
    }
    if parameters.faces.is_empty() {
        return Err(CageError::EmptySelection);
    }
    require_faces(cage, &parameters.faces);
    let faces = faces_of_components(cage, &parameters.faces);
    let elements = Elements {
        faces: faces.clone(),
        ..Elements::default()
    };
    let vertices = cage.vertices_of(&elements);

    let layout = layout_of(cage)?;
    let complex = layout.surface(&cage.positions()).map_err(|error| no_surface(&error))?;
    let topology = cage.topology();
    let (below, above) = if parameters.both_sides {
        (-distance / 2.0, distance / 2.0)
    } else {
        (0.0, distance)
    };
    let mut builder = CageBuilder::new(cage);
    let mut copies: BTreeMap<VertexIndex, CageVertexId> = BTreeMap::new();
    for &vertex in &vertices {
        let index = topology.vertex_index(vertex).expect("the cage holds the vertex");
        let normal = normal_at(cage, &layout, &complex, index).ok_or(CageError::NoNormal(vertex))?;
        let original = cage.vertex(vertex);
        let copy = builder.add_vertex(original.position() + normal * above);
        builder.set_corner(copy, original.is_corner());
        copies.insert(index, copy);
        if parameters.both_sides {
            builder.set_position(vertex, original.position() + normal * below);
        }
    }
    let image = |vertex: VertexIndex| copies[&vertex];

    // With sides the sheet farther along the normals keeps the orientation of the original surface, the other is reversed.
    let outer_is_copy = classify(distance, LINEAR_RESOLUTION) == Comparison::Greater;
    let reverse_original = parameters.with_sides && outer_is_copy;
    let reverse_copy = parameters.with_sides && !outer_is_copy;
    if reverse_original {
        for &face in &faces {
            let mut corners = cage.face(face).corners().to_vec();
            corners.reverse();
            builder.replace_face(face, &corners);
        }
    }
    let mut selection = Elements::default();
    for &face in &faces {
        let mut corners: Vec<CageVertexId> = cage
            .face(face)
            .corners()
            .iter()
            .map(|&corner| image(topology.vertex_index(corner).expect("the cage holds the vertex")))
            .collect();
        if reverse_copy {
            corners.reverse();
        }
        selection.faces.push(builder.add_face(&corners));
    }
    let sides = faces
        .iter()
        .flat_map(|&face| topology.face_half_edges(topology.face_index(face).expect("the cage holds the face")))
        .collect::<Vec<_>>();
    copy_tags(cage, &mut builder, sides.iter().copied(), &|vertex| image(vertex));

    if parameters.with_sides {
        let boundary: Vec<_> = sides.iter().copied().filter(|&h| topology.twin(h).is_none()).collect();
        add_walls(
            &mut builder,
            topology,
            &boundary,
            &|vertex| image(vertex),
            if reverse_original {
                WallRuns::WithHalfEdge
            } else {
                WallRuns::AgainstHalfEdge
            },
        );
        for &h in &boundary {
            let (a, b) = (topology.origin(h), topology.target(h));
            for (from, to) in [(topology.vertex_id(a), topology.vertex_id(b)), (image(a), image(b))] {
                let rim = builder.edge_between(from, to).expect("a rim edge joins its two ends");
                builder.set_sharpness(rim, Sharpness::Crease);
            }
        }
    }
    Outcome::checked(builder.finish(), selection)
}
