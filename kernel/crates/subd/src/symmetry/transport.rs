//! Carrying an operation into the frame of a symmetric element.
//!
//! An operation that runs on the expanded cage (every one but those that only move vertices) names elements by their
//! sources and the image the caller means, and has parameters that are geometry. Running it takes two steps, both done by
//! one traversal of the operation ([`CageOp::carried`]), the same one that lists the elements it names
//! ([`CageOp::elements`]):
//!
//! 1. The operation is **carried** into the frame of the first element it names: if that is the image `g` of its source,
//!    every element it names that lies in the same symmetric component is replaced by the element whose image is
//!    `g⁻¹` times its own, and every parameter that is geometry is mapped by `g⁻¹`. The first element is then its
//!    source, in the domain. An operation that only moves vertices is carried the same way to the domain alone, where an
//!    element carried to an image stands for its source.
//! 2. An element that the operation names as a **set** (what it works on, each element alone) is replaced by all images
//!    of its source, so that a selection that reaches across a bounding plane is one selection on one cage, without a
//!    seam. An element that it names as part of a **structure** (a chain, a loop, the elements of a weld, the edge of
//!    an Insert Loop) stays the element it is.
//!
//! Which parameters are geometry: points, vectors, directions, planes, lines, frames and motions are mapped. Lengths,
//! distances, ratios, counts, steps, strengths, sharpnesses and angles about an axis that is mapped with them are not;
//! the angle of a rotation, the ratio of a slide along a chain (to the left of it for a positive one) and the position
//! counted from the first end of an edge are senses: a reflection reverses the sense of a rotation and of left and right,
//! and the first end of the mapped edge may be the other end of its source.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::{CurveChain, Frame, Line, Plane};
use pm_numerics::{Mat3, Transform, Vec3, equal_exact};

use crate::apply::CageOp;
use crate::cage::Element;
use crate::cage::Elements;
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};
use crate::ops::bevel::BevelParameters;
use crate::ops::bridge::{BridgeParameters, BridgeSide};
use crate::ops::circularize::CircularizeParameters;
use crate::ops::collapse::CollapseParameters;
use crate::ops::cone::ConeParameters;
use crate::ops::crease::CreaseParameters;
use crate::ops::cuboid::BoxParameters;
use crate::ops::cylinder::CylinderParameters;
use crate::ops::delete::DeleteParameters;
use crate::ops::detach::DetachParameters;
use crate::ops::disc::DiscParameters;
use crate::ops::dissolve::DissolveParameters;
use crate::ops::duplicate::DuplicateParameters;
use crate::ops::extrude::{EdgeDirection, ExtrudeDirection, ExtrudeEdgesParameters, ExtrudeFacesParameters};
use crate::ops::extrude_curves::ExtrudeCurvesParameters;
use crate::ops::face::{FaceParameters, FacePoint};
use crate::ops::fill_hole::{FillHoleParameters, HoleFill};
use crate::ops::flatten::FlattenParameters;
use crate::ops::flip::FlipParameters;
use crate::ops::freeze::FreezeParameters;
use crate::ops::insert_loop::{InsertLoopParameters, LoopSpacing};
use crate::ops::insert_point::{CagePoint, InsertPointParameters};
use crate::ops::inset::InsetParameters;
use crate::ops::interpolate::InterpolateParameters;
use crate::ops::loft::LoftParameters;
use crate::ops::match_chain::MatchParameters;
use crate::ops::mirror::MirrorParameters;
use crate::ops::motion::Motion;
use crate::ops::offset_edges::{OffsetEdgesParameters, OffsetSide};
use crate::ops::pipe::PipeParameters;
use crate::ops::plane::PlaneParameters;
use crate::ops::pull::{PullMode, PullParameters};
use crate::ops::quadball::QuadballParameters;
use crate::ops::revolve::RevolveParameters;
use crate::ops::set_position::{Coordinate, SetPositionParameters};
use crate::ops::sharpness::SharpnessParameters;
use crate::ops::slice::SliceParameters;
use crate::ops::slide::{SlideParameters, SlideTarget};
use crate::ops::smooth::SmoothParameters;
use crate::ops::sphere::SphereParameters;
use crate::ops::spin::SpinEdgeParameters;
use crate::ops::stitch::StitchParameters;
use crate::ops::straighten::StraightenParameters;
use crate::ops::subdivide::SubdivideParameters;
use crate::ops::sweep::{SweepParameters, SweepRail};
use crate::ops::thicken::ThickenParameters;
use crate::ops::torus::TorusParameters;
use crate::ops::transform::{TransformParameters, TransformSpace};
use crate::ops::unweld::UnweldParameters;
use crate::ops::weld::{WeldByDistanceParameters, WeldParameters};
use crate::source::{GeometrySource, SeenSource};
use crate::symmetry::Expansion;
use crate::symmetry::manage::{ClearSymmetryParameters, MirrorSymmetryParameters, RadialSymmetryParameters};

/// How an operation treats the images of a symmetric component: what it moves, it moves in the domain, and the images
/// follow from the fold.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SymmetryClass {
    /// The operation only moves vertices: it runs on the domain alone, a vertex on a bounding plane stays on it, and the
    /// two copies of a vertex on the half-planes of a radial symmetry move together. No image takes part.
    MovesOnly,
    /// The operation builds and then moves what it built by geometry given as a parameter (a fixed direction and a
    /// distance, a motion): its building part runs on the expanded cage with nothing moved, and its moving part runs on
    /// the domain as a move of what the building part left selected. An extrusion that follows the normals, or leaves the
    /// surface, has no moving part of its own and is [`SymmetryClass::Carried`].
    BuildsAndMoves,
    /// The operation runs on the expanded cage with its elements and geometry carried into the frame of the first
    /// element. No image can enter the domain: the operation moves nothing by a parameter, what it builds follows from
    /// the faces it works on (so it is the same on every image), or it adds what the caller placed.
    Carried,
    /// The operation is refused on a symmetric component: it moves the whole component in place.
    Refused,
}

/// What a traversal of an operation does with the elements and the geometry it meets.
enum Mode<'a> {
    /// Only lists the elements, in the order of the traversal; geometry is left as it is.
    Collect(Vec<Element>),
    /// Carries into the frame of the first element, on the expanded cage.
    Carry(&'a Expansion),
}

/// One traversal of an operation: lists its elements or carries it ([`CageOp::carried`]).
///
/// Invariant: `carry` is the map by which geometry is carried (the identity when listing, and when the first element is
/// in no symmetric component or is a source); `images` holds the image the caller means of each element the traversal
/// meets, in the order it meets them, and elements beyond the list are the sources.
pub(crate) struct Transport<'a> {
    mode: Mode<'a>,
    images: &'a [u32],
    cursor: usize,
    carry: Transform,
    reverses: bool,
    base: u32,
    symmetry: Option<usize>,
}

impl<'a> Transport<'a> {
    /// A traversal that lists the elements.
    pub(crate) fn collector() -> Transport<'static> {
        Transport {
            mode: Mode::Collect(Vec::new()),
            images: &[],
            cursor: 0,
            carry: Transform::IDENTITY,
            reverses: false,
            base: 0,
            symmetry: None,
        }
    }

    /// A traversal that carries an operation into the frame of its first element.
    ///
    /// # Parameters
    /// - `expansion`: the expansion the operation runs on; one without images ([`Cage::symmetric_view`]
    ///   (crate::Cage::symmetric_view)) carries to the domain alone.
    /// - `first`: the first element the operation names, empty if it names none.
    /// - `images`: the image of every element, in the order of [`CageOp::elements`].
    ///
    /// # Errors
    /// [`CageError::NoSuchImage`] if the image of the first element is not an element of its group.
    pub(crate) fn carrier(
        expansion: &'a Expansion,
        first: Option<Element>,
        images: &'a [u32],
    ) -> Result<Transport<'a>, CageError> {
        let mut transport = Transport {
            mode: Mode::Carry(expansion),
            images,
            cursor: 0,
            carry: Transform::IDENTITY,
            reverses: false,
            base: 0,
            symmetry: None,
        };
        if let Some(first) = first
            && let Some(symmetry) = expansion.symmetry_of(first)
        {
            let group = expansion.group(symmetry);
            let base = images.first().copied().unwrap_or(0);
            if base >= group.size() {
                return Err(CageError::NoSuchImage(first));
            }
            transport.symmetry = Some(symmetry);
            transport.base = base;
            transport.carry = *group.transform(group.inverse(base));
            transport.reverses = group.reverses_orientation(base);
        }
        Ok(transport)
    }

    /// The elements met, for a traversal that lists them.
    pub(crate) fn into_elements(self) -> Vec<Element> {
        match self.mode {
            Mode::Collect(elements) => elements,
            Mode::Carry(_) => Vec::new(),
        }
    }

    fn next_image(&mut self) -> u32 {
        let image = self.images.get(self.cursor).copied().unwrap_or(0);
        self.cursor += 1;
        image
    }

    /// The element of the expanded cage that a named source element is carried to.
    fn carried(&mut self, source: Element) -> Result<Element, CageError> {
        let named = self.next_image();
        let expansion = match &mut self.mode {
            Mode::Collect(elements) => {
                elements.push(source);
                return Ok(source);
            }
            Mode::Carry(expansion) => *expansion,
        };
        let image = match (expansion.symmetry_of(source), self.symmetry) {
            (Some(symmetry), Some(first)) if symmetry == first => {
                let group = expansion.group(symmetry);
                if named >= group.size() {
                    return Err(CageError::NoSuchImage(source));
                }
                group.product(group.inverse(self.base), named)
            }
            _ => named,
        };
        match expansion.image(source, image) {
            Some(element) => Ok(element),
            None if expansion.has_images() => Err(CageError::NoSuchImage(source)),
            // A traversal to the domain alone: what an operation moves, it moves in the domain, so an element carried to
            // an image stands for its source.
            None => Ok(source),
        }
    }

    /// An element named as part of a structure: carried, and no more.
    pub(crate) fn vertex(&mut self, vertex: CageVertexId) -> Result<CageVertexId, CageError> {
        match self.carried(Element::Vertex(vertex))? {
            Element::Vertex(carried) => Ok(carried),
            other => unreachable!("a vertex is carried to a vertex, got {other:?}"),
        }
    }

    /// See [`Transport::vertex`].
    pub(crate) fn edge(&mut self, edge: CageEdgeId) -> Result<CageEdgeId, CageError> {
        match self.carried(Element::Edge(edge))? {
            Element::Edge(carried) => Ok(carried),
            other => unreachable!("an edge is carried to an edge, got {other:?}"),
        }
    }

    /// See [`Transport::vertex`].
    pub(crate) fn face(&mut self, face: CageFaceId) -> Result<CageFaceId, CageError> {
        match self.carried(Element::Face(face))? {
            Element::Face(carried) => Ok(carried),
            other => unreachable!("a face is carried to a face, got {other:?}"),
        }
    }

    /// A list of vertices that is a structure: each carried.
    pub(crate) fn vertex_list(&mut self, vertices: &[CageVertexId]) -> Result<Vec<CageVertexId>, CageError> {
        vertices.iter().map(|&v| self.vertex(v)).collect()
    }

    /// A list of faces that is a structure: each carried.
    pub(crate) fn face_list(&mut self, faces: &[CageFaceId]) -> Result<Vec<CageFaceId>, CageError> {
        faces.iter().map(|&f| self.face(f)).collect()
    }

    /// The images of the sources of the elements, for a set: every element replaced by all images of its source.
    fn closed(&mut self, elements: &[Element]) -> Result<Vec<Element>, CageError> {
        let mut closed: BTreeSet<Element> = BTreeSet::new();
        for &source in elements {
            let carried = self.carried(source)?;
            match &self.mode {
                Mode::Collect(_) => {
                    closed.insert(carried);
                }
                Mode::Carry(expansion) => {
                    let (origin, _) = expansion.source(carried);
                    closed.extend(expansion.orbit(origin));
                }
            }
        }
        match &self.mode {
            // A listing keeps the order and the repeats of the operation.
            Mode::Collect(_) => Ok(elements.to_vec()),
            Mode::Carry(_) => Ok(closed.into_iter().collect()),
        }
    }

    /// Vertices named as a set.
    pub(crate) fn vertices(&mut self, vertices: &[CageVertexId]) -> Result<Vec<CageVertexId>, CageError> {
        let elements: Vec<Element> = vertices.iter().map(|&v| Element::Vertex(v)).collect();
        Ok(self
            .closed(&elements)?
            .into_iter()
            .filter_map(|e| match e {
                Element::Vertex(v) => Some(v),
                Element::Edge(_) | Element::Face(_) => None,
            })
            .collect())
    }

    /// Edges named as a set.
    pub(crate) fn edges(&mut self, edges: &[CageEdgeId]) -> Result<Vec<CageEdgeId>, CageError> {
        let elements: Vec<Element> = edges.iter().map(|&e| Element::Edge(e)).collect();
        Ok(self
            .closed(&elements)?
            .into_iter()
            .filter_map(|e| match e {
                Element::Edge(edge) => Some(edge),
                Element::Vertex(_) | Element::Face(_) => None,
            })
            .collect())
    }

    /// Faces named as a set.
    pub(crate) fn faces(&mut self, faces: &[CageFaceId]) -> Result<Vec<CageFaceId>, CageError> {
        let elements: Vec<Element> = faces.iter().map(|&f| Element::Face(f)).collect();
        Ok(self
            .closed(&elements)?
            .into_iter()
            .filter_map(|e| match e {
                Element::Face(face) => Some(face),
                Element::Vertex(_) | Element::Edge(_) => None,
            })
            .collect())
    }

    /// Vertices, edges and faces named as a set.
    pub(crate) fn element_set(&mut self, elements: &Elements) -> Result<Elements, CageError> {
        Ok(Elements {
            vertices: self.vertices(&elements.vertices)?,
            edges: self.edges(&elements.edges)?,
            faces: self.faces(&elements.faces)?,
        })
    }

    /// An edge with a position counted from its first end, carried: the position is counted from the first end of the
    /// carried edge, which is the other end of its source when the two edges disagree about which end is first.
    pub(crate) fn edge_at(&mut self, edge: CageEdgeId, ratio: f64) -> Result<(CageEdgeId, f64), CageError> {
        let named_image = self.images.get(self.cursor).copied().unwrap_or(0);
        let carried = self.edge(edge)?;
        let Mode::Carry(expansion) = &self.mode else {
            return Ok((carried, ratio));
        };
        let first_source = |image: Option<Element>| match image {
            Some(Element::Edge(e)) => {
                let [first, _] = expansion.cage().edge(e).vertices();
                Some(expansion.source(Element::Vertex(first)).0)
            }
            _ => None,
        };
        let named = first_source(expansion.image(Element::Edge(edge), named_image));
        let now = first_source(Some(Element::Edge(carried)));
        let flipped = matches!((named, now), (Some(a), Some(b)) if a != b);
        Ok((carried, if flipped { 1.0 - ratio } else { ratio }))
    }

    /// The targets of an operation that reads them, as the vertices it places see them: the targets carried into the frame
    /// of the first element the operation names, and for the vertices that are images of a symmetric component the images
    /// of those under their group element ([`SeenSource`]). Empty if the operation reads no targets, or the carry is the
    /// identity and no vertex is an image: the source as it is then answers for every vertex.
    ///
    /// # Parameters
    /// - `op`: the operation, as the caller gave it.
    /// - `context`: the source of the targets in the model.
    ///
    /// # Cost
    /// O(images) for the table of the group elements of the image vertices.
    pub(crate) fn seen<'c>(&self, op: &CageOp, context: &'c dyn GeometrySource) -> Option<SeenSource<'c>> {
        if !op.reads_targets() {
            return None;
        }
        let Mode::Carry(expansion) = &self.mode else {
            return None;
        };
        let mut by_vertex = BTreeMap::new();
        if expansion.has_images() {
            for &vertex in &expansion.images().vertices {
                let (source, image) = expansion.source(Element::Vertex(vertex));
                if let Some(group) = expansion.group_of(source) {
                    by_vertex.insert(vertex, *group.transform(image));
                }
            }
        }
        let carried = !equal_exact(
            &self.carry,
            &Transform::IDENTITY,
            "a carry that is no motion is the identity of the constructor, bit for bit",
        );
        (carried || !by_vertex.is_empty()).then(|| SeenSource::new(context, self.carry, by_vertex))
    }

    /// A chain of curves, carried.
    pub(crate) fn chain(&self, chain: &CurveChain) -> CurveChain {
        chain.transformed(&self.carry)
    }

    /// Chains of curves, carried.
    pub(crate) fn chains(&self, chains: &[CurveChain]) -> Vec<CurveChain> {
        chains.iter().map(|chain| self.chain(chain)).collect()
    }

    /// A point, carried.
    pub(crate) fn point(&self, point: Vec3) -> Vec3 {
        self.carry.apply_point(point)
    }

    /// A vector or a direction, carried.
    pub(crate) fn vector(&self, vector: Vec3) -> Vec3 {
        self.carry.apply_vector(vector)
    }

    /// A number whose sense a reflection reverses, carried.
    pub(crate) fn sense(&self, value: f64) -> f64 {
        if self.reverses { -value } else { value }
    }

    /// True if the carry reverses the orientation of space.
    pub(crate) fn reverses(&self) -> bool {
        self.reverses
    }

    /// A frame, carried.
    pub(crate) fn frame(&self, frame: &Frame) -> Frame {
        frame.transformed(&self.carry)
    }

    /// A plane, carried with its normal: the image of the normal is the normal of the image.
    pub(crate) fn plane(&self, plane: &Plane) -> Plane {
        let frame = plane.frame();
        let carried = Frame::new(
            self.carry.apply_point(frame.origin()),
            self.carry.apply_direction(frame.z()),
            self.carry.apply_direction(frame.x()),
        )
        .expect("the image of a frame under a rigid motion is a frame");
        Plane::new(carried)
    }

    /// A line, carried.
    pub(crate) fn line(&self, line: &Line) -> Line {
        Line::new(
            self.carry.apply_point(line.origin()),
            self.carry.apply_direction(line.direction()),
        )
    }

    /// A motion, carried: p ↦ carry · motion · carry⁻¹. The angle of a rotation changes its sign under a reflection.
    pub(crate) fn motion(&self, motion: &Motion) -> Motion {
        match *motion {
            Motion::Translation { offset } => Motion::Translation {
                offset: self.vector(offset),
            },
            Motion::Rotation { pivot, axis, angle } => Motion::Rotation {
                pivot: self.point(pivot),
                axis: self.carry.apply_direction(axis),
                angle: self.sense(angle),
            },
            Motion::Scaling { frame, factors } => Motion::Scaling {
                frame: self.frame(&frame),
                factors,
            },
        }
    }

    /// A motion given in coordinates ([`TransformSpace::Normal`]), carried: its points are carried and its coordinates,
    /// factors and angle stay, since the frames they refer to are those of the sources.
    pub(crate) fn motion_points(&self, motion: &Motion) -> Motion {
        match *motion {
            Motion::Translation { .. } => *motion,
            Motion::Rotation { pivot, axis, angle } => Motion::Rotation {
                pivot: self.point(pivot),
                axis,
                angle,
            },
            Motion::Scaling { frame, factors } => Motion::Scaling {
                frame: Frame::from_axes(self.point(frame.origin()), frame.x(), frame.y(), frame.z()),
                factors,
            },
        }
    }

    /// The coordinates a Set Position sets, carried: the world axis of a coordinate becomes the axis the carry turns it
    /// to, with the sign of that turn, if the carry maps the axes of the world onto axes.
    ///
    /// # Errors
    /// [`CageError::NotMappable`] with [`Parameter::Coordinate`] if the carry turns a world axis into no axis.
    pub(crate) fn coordinates(
        &self,
        coordinates: &[Option<Coordinate>; 3],
    ) -> Result<[Option<Coordinate>; 3], CageError> {
        let linear: Mat3 = self.carry.linear();
        let mut carried: [Option<Coordinate>; 3] = [None; 3];
        for (axis, coordinate) in coordinates.iter().enumerate() {
            let Some(coordinate) = coordinate else { continue };
            let image = linear.column(axis);
            let components = [image.x, image.y, image.z];
            // The column of a map of axes onto axes has one entry of ±1 and two zeros, bit for bit for the maps of the
            // groups of the symmetries about axes of the world.
            let target = components.iter().position(|&c| {
                equal_exact(
                    &c.abs(),
                    &1.0,
                    "the carry of an axis onto an axis has the entry 1 exactly",
                )
            });
            let Some(target) = target else {
                return Err(CageError::NotMappable(Parameter::Coordinate));
            };
            if components.iter().enumerate().any(|(k, &c)| {
                k != target && !equal_exact(&c, &0.0, "the other entries of a column onto an axis are 0")
            }) {
                return Err(CageError::NotMappable(Parameter::Coordinate));
            }
            let sign = components[target];
            let shift = [
                self.carry.translation().x,
                self.carry.translation().y,
                self.carry.translation().z,
            ][target];
            carried[target] = Some(match *coordinate {
                Coordinate::Value(value) => Coordinate::Value(sign * value + shift),
                Coordinate::Mean => Coordinate::Mean,
            });
        }
        Ok(carried)
    }
}

impl CageOp {
    /// The elements the operation names, in the order of its parameters: what an expanded-cage caller gives an image for
    /// each of in [`Cage::apply_images`](crate::Cage::apply_images). A list of elements counts each element once as
    /// often as it occurs; an operation that names none (a primitive) lists none.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, CageOp, DeleteParameters, Element, Elements};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&corners);
    /// let op = CageOp::Delete(DeleteParameters { elements: Elements { faces: vec![face], ..Elements::default() } });
    /// assert_eq!(op.elements(), vec![Element::Face(face)]);
    /// ```
    pub fn elements(&self) -> Vec<Element> {
        let mut transport = Transport::collector();
        self.carried(&mut transport)
            .expect("listing the elements of an operation does not fail");
        transport.into_elements()
    }

    /// True for the operations that ask the geometry source for targets: Pull and Match.
    pub(crate) fn reads_targets(&self) -> bool {
        matches!(self, CageOp::Pull(_) | CageOp::Match(_))
    }

    /// How the operation treats the images of a symmetric component. See [`SymmetryClass`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{CageOp, Elements, Motion, SymmetryClass, TransformParameters, TransformSpace};
    ///
    /// let op = CageOp::Transform(TransformParameters {
    ///     elements: Elements::default(),
    ///     motion: Motion::Translation { offset: Vec3::X },
    ///     soft: None,
    ///     space: TransformSpace::World,
    /// });
    /// assert_eq!(op.symmetry_class(), SymmetryClass::MovesOnly);
    /// ```
    pub fn symmetry_class(&self) -> SymmetryClass {
        match self {
            CageOp::Transform(_)
            | CageOp::Slide(_)
            | CageOp::Smooth(_)
            | CageOp::Flatten(_)
            | CageOp::Straighten(_)
            | CageOp::Circularize(_)
            | CageOp::SetPosition(_)
            | CageOp::Match(_) => SymmetryClass::MovesOnly,
            // Each vertex goes to the nearest point of the targets to its own position, which no other vertex enters.
            CageOp::Pull(p) if p.mode == PullMode::Cage => SymmetryClass::MovesOnly,
            CageOp::Duplicate(_) | CageOp::ExtrudeFaces(_) | CageOp::ExtrudeEdges(_) => SymmetryClass::BuildsAndMoves,
            CageOp::Mirror(_) => SymmetryClass::Refused,
            CageOp::Box(_)
            | CageOp::Plane(_)
            | CageOp::Weld(_)
            | CageOp::WeldByDistance(_)
            | CageOp::Stitch(_)
            | CageOp::Unweld(_)
            | CageOp::Delete(_)
            | CageOp::Dissolve(_)
            | CageOp::Collapse(_)
            | CageOp::SpinEdge(_)
            | CageOp::Detach(_)
            | CageOp::Flip(_)
            | CageOp::Crease(_)
            | CageOp::Uncrease(_)
            | CageOp::Sharpness(_)
            | CageOp::Freeze(_)
            | CageOp::Unfreeze(_)
            | CageOp::Face(_)
            | CageOp::Inset(_)
            | CageOp::InsertLoop(_)
            | CageOp::InsertPoint(_)
            | CageOp::Subdivide(_)
            | CageOp::FillHole(_)
            | CageOp::Bridge(_)
            | CageOp::OffsetEdges(_)
            | CageOp::Bevel(_)
            | CageOp::Slice(_)
            | CageOp::MirrorSymmetry(_)
            | CageOp::RadialSymmetry(_)
            | CageOp::ClearSymmetry(_)
            | CageOp::ImportMesh(_)
            | CageOp::Interpolate(_)
            | CageOp::Pull(_)
            | CageOp::Thicken(_)
            | CageOp::Disc(_)
            | CageOp::Cylinder(_)
            | CageOp::Cone(_)
            | CageOp::Sphere(_)
            | CageOp::Quadball(_)
            | CageOp::Torus(_) => SymmetryClass::Carried,
            // The tools that take Curves and Surfaces add a component of their own.
            CageOp::ExtrudeCurves(_)
            | CageOp::Revolve(_)
            | CageOp::Sweep(_)
            | CageOp::Pipe(_)
            | CageOp::Loft(_)
            | CageOp::FromFaces(_) => SymmetryClass::Carried,
        }
    }

    /// True for the operations that act on every face of the cage without naming one: they touch the symmetric
    /// components as much as any other.
    pub(crate) fn acts_on_whole_cage(&self) -> bool {
        matches!(self, CageOp::Slice(_))
    }

    /// The two parts of an operation that builds and then moves what it built by geometry given as a parameter: the
    /// operation with the displacement taken out, and the motion that displaces the vertices of what the first part
    /// leaves selected. Empty for every other operation, and for an extrusion that follows the normals.
    ///
    /// # Errors
    /// What the parts of the parameter types report ([`DuplicateParameters::parts`],
    /// [`ExtrudeFacesParameters::parts`], [`ExtrudeEdgesParameters::parts`]).
    pub(crate) fn displacement_parts(&self) -> Result<Option<(CageOp, Motion)>, CageError> {
        Ok(match self {
            CageOp::Duplicate(p) => {
                let (build, motion) = p.parts()?;
                Some((CageOp::Duplicate(build), motion))
            }
            CageOp::ExtrudeFaces(p) => p.parts()?.map(|(build, motion)| (CageOp::ExtrudeFaces(build), motion)),
            CageOp::ExtrudeEdges(p) => p.parts()?.map(|(build, motion)| (CageOp::ExtrudeEdges(build), motion)),
            CageOp::Box(_)
            | CageOp::Plane(_)
            | CageOp::Weld(_)
            | CageOp::WeldByDistance(_)
            | CageOp::Stitch(_)
            | CageOp::Unweld(_)
            | CageOp::Delete(_)
            | CageOp::Dissolve(_)
            | CageOp::Collapse(_)
            | CageOp::SpinEdge(_)
            | CageOp::Detach(_)
            | CageOp::Flip(_)
            | CageOp::Mirror(_)
            | CageOp::Crease(_)
            | CageOp::Uncrease(_)
            | CageOp::Sharpness(_)
            | CageOp::Freeze(_)
            | CageOp::Unfreeze(_)
            | CageOp::Transform(_)
            | CageOp::Slide(_)
            | CageOp::Smooth(_)
            | CageOp::Flatten(_)
            | CageOp::Straighten(_)
            | CageOp::Circularize(_)
            | CageOp::SetPosition(_)
            | CageOp::Face(_)
            | CageOp::Inset(_)
            | CageOp::InsertLoop(_)
            | CageOp::InsertPoint(_)
            | CageOp::Subdivide(_)
            | CageOp::FillHole(_)
            | CageOp::Bridge(_)
            | CageOp::OffsetEdges(_)
            | CageOp::Bevel(_)
            | CageOp::Slice(_)
            | CageOp::MirrorSymmetry(_)
            | CageOp::RadialSymmetry(_)
            | CageOp::ClearSymmetry(_)
            | CageOp::ImportMesh(_)
            | CageOp::Interpolate(_)
            | CageOp::Pull(_)
            | CageOp::Thicken(_)
            | CageOp::Disc(_)
            | CageOp::Cylinder(_)
            | CageOp::Cone(_)
            | CageOp::Sphere(_)
            | CageOp::Quadball(_)
            | CageOp::Torus(_)
            | CageOp::ExtrudeCurves(_)
            | CageOp::Revolve(_)
            | CageOp::Sweep(_)
            | CageOp::Pipe(_)
            | CageOp::Loft(_)
            | CageOp::Match(_)
            | CageOp::FromFaces(_) => None,
        })
    }

    /// True for the tools that set up or remove the symmetry of a component: they work on the domain and its symmetry
    /// themselves and are not run on an expanded cage.
    pub(crate) fn is_symmetry_tool(&self) -> bool {
        matches!(
            self,
            CageOp::MirrorSymmetry(_) | CageOp::RadialSymmetry(_) | CageOp::ClearSymmetry(_)
        )
    }

    /// The operation with every element and every geometric parameter carried by a traversal. See the module for what
    /// is carried and how.
    ///
    /// # Errors
    /// [`CageError::NoSuchImage`] for an image that an element does not have, [`CageError::NotMappable`] for a parameter
    /// that cannot be carried.
    pub(crate) fn carried(&self, t: &mut Transport<'_>) -> Result<CageOp, CageError> {
        Ok(match self {
            CageOp::Box(p) => CageOp::Box(BoxParameters {
                placement: crate::Placement {
                    frame: t.frame(&p.placement.frame),
                    ..p.placement
                },
                ..*p
            }),
            CageOp::Plane(p) => CageOp::Plane(PlaneParameters {
                placement: crate::Placement {
                    frame: t.frame(&p.placement.frame),
                    ..p.placement
                },
                ..*p
            }),
            CageOp::Weld(p) => CageOp::Weld(WeldParameters {
                vertices: t.vertex_list(&p.vertices)?,
                target: p.target,
            }),
            CageOp::WeldByDistance(p) => CageOp::WeldByDistance(WeldByDistanceParameters {
                vertices: t.vertices(&p.vertices)?,
                distance: p.distance,
            }),
            CageOp::Stitch(p) => CageOp::Stitch(StitchParameters {
                first: t.vertex_list(&p.first)?,
                second: t.vertex_list(&p.second)?,
                position: p.position,
            }),
            CageOp::Unweld(p) => CageOp::Unweld(UnweldParameters {
                edges: t.edges(&p.edges)?,
            }),
            CageOp::Delete(p) => CageOp::Delete(DeleteParameters {
                elements: t.element_set(&p.elements)?,
            }),
            CageOp::Dissolve(p) => CageOp::Dissolve(DissolveParameters {
                edges: t.edges(&p.edges)?,
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Collapse(p) => CageOp::Collapse(CollapseParameters {
                edges: t.edges(&p.edges)?,
            }),
            CageOp::SpinEdge(p) => CageOp::SpinEdge(SpinEdgeParameters { edge: t.edge(p.edge)? }),
            CageOp::Duplicate(p) => CageOp::Duplicate(DuplicateParameters {
                faces: t.faces(&p.faces)?,
                motion: t.motion(&p.motion),
            }),
            CageOp::Detach(p) => CageOp::Detach(DetachParameters {
                faces: t.faces(&p.faces)?,
            }),
            CageOp::Flip(p) => CageOp::Flip(FlipParameters {
                faces: t.faces(&p.faces)?,
            }),
            CageOp::Mirror(p) => CageOp::Mirror(MirrorParameters {
                faces: t.faces(&p.faces)?,
                plane: t.plane(&p.plane),
            }),
            CageOp::Crease(p) => CageOp::Crease(CreaseParameters {
                edges: t.edges(&p.edges)?,
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Uncrease(p) => CageOp::Uncrease(CreaseParameters {
                edges: t.edges(&p.edges)?,
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Sharpness(p) => CageOp::Sharpness(SharpnessParameters {
                edges: t.edges(&p.edges)?,
                steps: p.steps,
            }),
            CageOp::Freeze(p) => CageOp::Freeze(FreezeParameters {
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Unfreeze(p) => CageOp::Unfreeze(FreezeParameters {
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Transform(p) => CageOp::Transform(TransformParameters {
                elements: t.element_set(&p.elements)?,
                motion: match p.space {
                    TransformSpace::World => t.motion(&p.motion),
                    TransformSpace::Normal => t.motion_points(&p.motion),
                },
                soft: p.soft,
                space: p.space,
            }),
            CageOp::Slide(p) => CageOp::Slide(SlideParameters {
                target: match &p.target {
                    SlideTarget::Chain(chain) => SlideTarget::Chain(t.vertex_list(chain)?),
                    SlideTarget::Vertex { vertex, edge } => SlideTarget::Vertex {
                        vertex: t.vertex(*vertex)?,
                        edge: t.edge(*edge)?,
                    },
                },
                // To the left of a chain for a positive ratio: a reflection swaps left and right. Along an edge from
                // its vertex the direction is the same in the image.
                ratio: match p.target {
                    SlideTarget::Chain(_) => t.sense(p.ratio),
                    SlideTarget::Vertex { .. } => p.ratio,
                },
            }),
            CageOp::Smooth(p) => CageOp::Smooth(SmoothParameters {
                vertices: t.vertices(&p.vertices)?,
                strength: p.strength,
                steps: p.steps,
            }),
            CageOp::Flatten(p) => CageOp::Flatten(FlattenParameters {
                vertices: t.vertices(&p.vertices)?,
                plane: p.plane.as_ref().map(|plane| t.plane(plane)),
            }),
            CageOp::Straighten(p) => CageOp::Straighten(StraightenParameters {
                vertices: t.vertices(&p.vertices)?,
                line: p.line.as_ref().map(|line| t.line(line)),
            }),
            CageOp::Circularize(p) => CageOp::Circularize(CircularizeParameters {
                loop_vertices: t.vertex_list(&p.loop_vertices)?,
                radius: p.radius,
            }),
            CageOp::SetPosition(p) => {
                let vertices = t.vertices(&p.vertices)?;
                CageOp::SetPosition(SetPositionParameters {
                    vertices,
                    coordinates: t.coordinates(&p.coordinates)?,
                })
            }
            CageOp::Face(p) => CageOp::Face(FaceParameters {
                points: p
                    .points
                    .iter()
                    .map(|point| {
                        Ok(match point {
                            FacePoint::Vertex(vertex) => FacePoint::Vertex(t.vertex(*vertex)?),
                            FacePoint::Position(position) => FacePoint::Position(t.point(*position)),
                        })
                    })
                    .collect::<Result<_, CageError>>()?,
            }),
            CageOp::ExtrudeFaces(p) => CageOp::ExtrudeFaces(ExtrudeFacesParameters {
                faces: t.faces(&p.faces)?,
                grouping: p.grouping,
                direction: match p.direction {
                    ExtrudeDirection::Normal => ExtrudeDirection::Normal,
                    ExtrudeDirection::Fixed(direction) => ExtrudeDirection::Fixed(t.vector(direction)),
                },
                distance: p.distance,
            }),
            CageOp::ExtrudeEdges(p) => CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
                edges: t.edges(&p.edges)?,
                direction: match p.direction {
                    EdgeDirection::Outward => EdgeDirection::Outward,
                    EdgeDirection::Fixed(direction) => EdgeDirection::Fixed(t.vector(direction)),
                },
                distance: p.distance,
            }),
            CageOp::Inset(p) => CageOp::Inset(InsetParameters {
                faces: t.faces(&p.faces)?,
                grouping: p.grouping,
                amount: p.amount,
            }),
            CageOp::InsertLoop(p) => {
                let (edge, spacing) = match p.spacing {
                    LoopSpacing::Equal => (t.edge(p.edge)?, LoopSpacing::Equal),
                    LoopSpacing::Around(ratio) => {
                        let (edge, ratio) = t.edge_at(p.edge, ratio)?;
                        (edge, LoopSpacing::Around(ratio))
                    }
                };
                CageOp::InsertLoop(InsertLoopParameters {
                    edge,
                    count: p.count,
                    spacing,
                })
            }
            CageOp::InsertPoint(p) => CageOp::InsertPoint(InsertPointParameters {
                points: p
                    .points
                    .iter()
                    .map(|point| {
                        Ok(match *point {
                            CagePoint::Vertex(vertex) => CagePoint::Vertex(t.vertex(vertex)?),
                            CagePoint::OnEdge { edge, ratio } => {
                                let (edge, ratio) = t.edge_at(edge, ratio)?;
                                CagePoint::OnEdge { edge, ratio }
                            }
                        })
                    })
                    .collect::<Result<_, CageError>>()?,
            }),
            CageOp::Subdivide(p) => CageOp::Subdivide(SubdivideParameters {
                faces: t.faces(&p.faces)?,
                kind: p.kind,
            }),
            CageOp::FillHole(p) => {
                // The grid is counted from the corner along the loop, which an image under a reflection runs the other
                // way round.
                if t.reverses() && matches!(p.fill, HoleFill::Grid { .. }) {
                    return Err(CageError::NotMappable(Parameter::Corner));
                }
                CageOp::FillHole(FillHoleParameters {
                    edge: t.edge(p.edge)?,
                    fill: p.fill,
                })
            }
            CageOp::Bridge(p) => CageOp::Bridge(BridgeParameters {
                first: bridge_side(t, &p.first)?,
                second: bridge_side(t, &p.second)?,
                segments: p.segments,
                twist: p.twist,
            }),
            CageOp::OffsetEdges(p) => CageOp::OffsetEdges(OffsetEdgesParameters {
                edges: t.edges(&p.edges)?,
                ratio: p.ratio,
                side: match &p.side {
                    OffsetSide::Both => OffsetSide::Both,
                    OffsetSide::Faces(faces) => OffsetSide::Faces(t.faces(faces)?),
                },
            }),
            CageOp::Bevel(p) => CageOp::Bevel(BevelParameters {
                edges: t.edges(&p.edges)?,
                width: p.width,
                segments: p.segments,
            }),
            CageOp::Slice(p) => CageOp::Slice(SliceParameters {
                plane: t.plane(&p.plane),
                keep: p.keep,
            }),
            CageOp::MirrorSymmetry(p) => CageOp::MirrorSymmetry(MirrorSymmetryParameters {
                faces: t.face_list(&p.faces)?,
                planes: p.planes.clone(),
            }),
            CageOp::RadialSymmetry(p) => CageOp::RadialSymmetry(RadialSymmetryParameters {
                faces: t.face_list(&p.faces)?,
                ..p.clone()
            }),
            CageOp::ClearSymmetry(p) => CageOp::ClearSymmetry(ClearSymmetryParameters {
                faces: t.face_list(&p.faces)?,
            }),
            CageOp::ImportMesh(mesh) => CageOp::ImportMesh(mesh.clone()),
            // The tools that need the surface of the cage run on the expanded cage, whose surface is the whole surface;
            // what they place they place for every image of the vertices they name. A length and a count are not carried;
            // the frame of a primitive is.
            CageOp::Interpolate(p) => CageOp::Interpolate(InterpolateParameters {
                vertices: t.vertices(&p.vertices)?,
            }),
            CageOp::Pull(p) => CageOp::Pull(PullParameters {
                vertices: t.vertices(&p.vertices)?,
                mode: p.mode,
                offset: p.offset,
            }),
            CageOp::Thicken(p) => CageOp::Thicken(ThickenParameters {
                faces: t.faces(&p.faces)?,
                distance: p.distance,
                both_sides: p.both_sides,
                with_sides: p.with_sides,
            }),
            CageOp::Disc(p) => CageOp::Disc(DiscParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            CageOp::Cylinder(p) => CageOp::Cylinder(CylinderParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            CageOp::Cone(p) => CageOp::Cone(ConeParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            CageOp::Sphere(p) => CageOp::Sphere(SphereParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            CageOp::Quadball(p) => CageOp::Quadball(QuadballParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            CageOp::Torus(p) => CageOp::Torus(TorusParameters {
                frame: t.frame(&p.frame),
                ..*p
            }),
            // The tools that take Curves and Surfaces name no element: what they add is geometry, carried.
            CageOp::ExtrudeCurves(p) => CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
                curves: t.chains(&p.curves),
                direction: t.vector(p.direction),
                ..p.clone()
            }),
            CageOp::Revolve(p) => CageOp::Revolve(RevolveParameters {
                curves: t.chains(&p.curves),
                axis: t.line(&p.axis),
                angle: t.sense(p.angle),
                ..p.clone()
            }),
            CageOp::Sweep(p) => CageOp::Sweep(SweepParameters {
                profiles: t.chains(&p.profiles),
                path: t.chain(&p.path),
                rail: p.rail.as_ref().map(|rail| SweepRail {
                    chain: t.chain(&rail.chain),
                    mark: t.point(rail.mark),
                }),
                faces: p.faces,
            }),
            CageOp::Pipe(p) => CageOp::Pipe(PipeParameters {
                path: t.chain(&p.path),
                ..p.clone()
            }),
            CageOp::Loft(p) => CageOp::Loft(LoftParameters {
                sections: t.chains(&p.sections),
                ..p.clone()
            }),
            // It names no element, so what it is carried by is the identity: the Faces stay as they are.
            CageOp::FromFaces(p) => CageOp::FromFaces(p.clone()),
            // The vertices of the chain are a structure: they stay the vertices they are, and the target is carried.
            CageOp::Match(p) => CageOp::Match(MatchParameters {
                chain: t.vertex_list(&p.chain)?,
                target: t.chain(&p.target),
                continuity: p.continuity,
            }),
        })
    }
}

fn bridge_side(t: &mut Transport<'_>, side: &BridgeSide) -> Result<BridgeSide, CageError> {
    Ok(match side {
        BridgeSide::Chain(chain) => BridgeSide::Chain(t.vertex_list(chain)?),
        BridgeSide::Faces(faces) => BridgeSide::Faces(t.face_list(faces)?),
    })
}

impl CageError {
    /// The error with every element it names replaced by `map` of it: an error found on the expanded cage names the
    /// sources of the elements it concerns, the elements of the cage the caller holds.
    ///
    /// # Parameters
    /// - `map`: the element of the cage the caller holds for an element of the expanded cage.
    pub(crate) fn with_sources(self, map: &dyn Fn(Element) -> Element) -> CageError {
        let vertex = |v: CageVertexId| match map(Element::Vertex(v)) {
            Element::Vertex(source) => source,
            other => unreachable!("a vertex has a vertex as its source, got {other:?}"),
        };
        let edge = |e: CageEdgeId| match map(Element::Edge(e)) {
            Element::Edge(source) => source,
            other => unreachable!("an edge has an edge as its source, got {other:?}"),
        };
        let face = |f: CageFaceId| match map(Element::Face(f)) {
            Element::Face(source) => source,
            other => unreachable!("a face has a face as its source, got {other:?}"),
        };
        match self {
            CageError::FaceTooFewCorners(f) => CageError::FaceTooFewCorners(face(f)),
            CageError::FaceTooManyCorners(f) => CageError::FaceTooManyCorners(face(f)),
            CageError::FaceRepeatsVertex { face: f, vertex: v } => CageError::FaceRepeatsVertex {
                face: face(f),
                vertex: vertex(v),
            },
            CageError::FaceVertexMissing { face: f, vertex: v } => CageError::FaceVertexMissing {
                face: face(f),
                vertex: vertex(v),
            },
            CageError::FaceSideWithoutEdge { face: f, side } => CageError::FaceSideWithoutEdge { face: face(f), side },
            CageError::EdgeEndsEqual(e) => CageError::EdgeEndsEqual(edge(e)),
            CageError::EdgeVertexMissing { edge: e, vertex: v } => CageError::EdgeVertexMissing {
                edge: edge(e),
                vertex: vertex(v),
            },
            CageError::DuplicateEdge { edge: e, other } => CageError::DuplicateEdge {
                edge: edge(e),
                other: edge(other),
            },
            CageError::EdgeWithoutFaces(e) => CageError::EdgeWithoutFaces(edge(e)),
            CageError::EdgeTooManyFaces(e) => CageError::EdgeTooManyFaces(edge(e)),
            CageError::VertexIsolated(v) => CageError::VertexIsolated(vertex(v)),
            CageError::VertexNotAFan(v) => CageError::VertexNotAFan(vertex(v)),
            CageError::EdgeNotOriented(e) => CageError::EdgeNotOriented(edge(e)),
            CageError::ValenceTooHigh(v) => CageError::ValenceTooHigh(vertex(v)),
            CageError::PositionNotFinite(v) => CageError::PositionNotFinite(vertex(v)),
            CageError::PositionOutsideModel(v) => CageError::PositionOutsideModel(vertex(v)),
            CageError::SharpnessOutOfRange(e) => CageError::SharpnessOutOfRange(edge(e)),
            CageError::Frozen(v) => CageError::Frozen(vertex(v)),
            CageError::NotManifold(e) => CageError::NotManifold(map(e)),
            CageError::RepeatedVertex(v) => CageError::RepeatedVertex(vertex(v)),
            CageError::NotAChain { from, to } => CageError::NotAChain {
                from: vertex(from),
                to: vertex(to),
            },
            CageError::NotBoundary(e) => CageError::NotBoundary(edge(e)),
            CageError::NotInner(e) => CageError::NotInner(edge(e)),
            CageError::NotSeparated(e) => CageError::NotSeparated(edge(e)),
            CageError::WouldPinch(v) => CageError::WouldPinch(vertex(v)),
            CageError::NoCrossingEdge(v) => CageError::NoCrossingEdge(vertex(v)),
            CageError::VertexNotOnEdge { vertex: v, edge: e } => CageError::VertexNotOnEdge {
                vertex: vertex(v),
                edge: edge(e),
            },
            CageError::UnknownElement(e) => CageError::UnknownElement(map(e)),
            CageError::NoNormal(v) => CageError::NoNormal(vertex(v)),
            CageError::FaceWithoutNormal(f) => CageError::FaceWithoutNormal(face(f)),
            CageError::Orientation(e) => CageError::Orientation(edge(e)),
            CageError::InsetTooLarge(f) => CageError::InsetTooLarge(face(f)),
            CageError::NoRing(e) => CageError::NoRing(edge(e)),
            CageError::RingCrossesItself(f) => CageError::RingCrossesItself(face(f)),
            CageError::NoFaceBeside(e) => CageError::NoFaceBeside(edge(e)),
            CageError::OffsetFace(f) => CageError::OffsetFace(face(f)),
            CageError::OffsetTooLarge(e) => CageError::OffsetTooLarge(edge(e)),
            CageError::NoCommonFace([a, b]) => CageError::NoCommonFace([map(a), map(b)]),
            CageError::SameEdge(e) => CageError::SameEdge(edge(e)),
            CageError::RepeatedPoint(e) => CageError::RepeatedPoint(map(e)),
            CageError::ExactNeedsComponent(f) => CageError::ExactNeedsComponent(face(f)),
            CageError::BevelTooLarge(e) => CageError::BevelTooLarge(edge(e)),
            CageError::BevelBoundary(e) => CageError::BevelBoundary(edge(e)),
            CageError::BridgeKinds([a, b]) => CageError::BridgeKinds([map(a), map(b)]),
            CageError::NotALoop(e) => CageError::NotALoop(edge(e)),
            CageError::GridCount(e) => CageError::GridCount(edge(e)),
            CageError::SymmetryOverlap(f) => CageError::SymmetryOverlap(face(f)),
            CageError::SymmetryVertexOutside(v) => CageError::SymmetryVertexOutside(vertex(v)),
            CageError::SymmetryVertexOffPlane(v) => CageError::SymmetryVertexOffPlane(vertex(v)),
            CageError::SymmetryFaceInPlane(f) => CageError::SymmetryFaceInPlane(face(f)),
            CageError::SymmetryBroken(v) => CageError::SymmetryBroken(vertex(v)),
            CageError::SymmetryNotExpandable(e) => CageError::SymmetryNotExpandable(map(e)),
            CageError::SymmetryConflict(f) => CageError::SymmetryConflict(face(f)),
            CageError::NothingKept(f) => CageError::NothingKept(face(f)),
            CageError::NoSymmetry(f) => CageError::NoSymmetry(face(f)),
            CageError::NoSuchImage(e) => CageError::NoSuchImage(map(e)),
            CageError::SymmetricComponent(f) => CageError::SymmetricComponent(face(f)),
            CageError::NoSurface(e) => CageError::NoSurface(map(e)),
            CageError::Unreachable(v) => CageError::Unreachable(vertex(v)),
            CageError::PullDiverged(v) => CageError::PullDiverged(vertex(v)),
            CageError::NoTarget(v) => CageError::NoTarget(vertex(v)),
            CageError::NotARow(v) => CageError::NotARow(vertex(v)),
            CageError::NoTangentPlane(v) => CageError::NoTangentPlane(vertex(v)),
            error @ (CageError::SymmetryAnchorMissing(_)
            | CageError::SizeNotPositive(_)
            | CageError::CountOutOfRange(_)
            | CageError::ValueOutOfRange(_)
            | CageError::TooFewElements { .. }
            | CageError::StitchCounts { .. }
            | CageError::DegenerateFit
            | CageError::EmptySelection
            | CageError::NotFinite(_)
            | CageError::RatioOutOfRange(_)
            | CageError::ZeroDirection
            | CageError::NoBoundary
            | CageError::BridgeCounts { .. }
            | CageError::PlanesNotPerpendicular
            | CageError::NotMappable(_)
            | CageError::CurveNotMeasurable(_)
            | CageError::CurveTooShort(_)
            | CageError::SectionMismatch(_)
            | CageError::SectionsTouch(_)
            | CageError::CrossesAxis
            | CageError::PathUnsupported(_)
            | CageError::SweepFolds
            | CageError::RailDegenerate
            | CageError::ZeroVolume
            | CageError::FaceNotClosed(_)
            | CageError::SideCollapses(_)
            | CageError::CornersInLine(_)
            | CageError::RimsFold(_)
            | CageError::TargetEmpty
            | CageError::ShapeOutsideModel
            | CageError::TargetMismatch) => error,
        }
    }
}
