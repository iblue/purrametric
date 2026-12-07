//! The mapping between the operations and queries of the open cage on the wire and the kernel's: [`SubdOp`] to
//! [`CageOp`] with the elements resolved against the cage, [`SubdSelectQuery`] to [`SelectQuery`], and the targets of
//! a Pull as a [`GeometrySource`] over the certified distance.
//!
//! **Elements.** The wire names an element by kind, number and image. The kernel's operation names the source handle in
//! the cage of the fundamental domains, and [`Cage::apply_images`] takes the image of every element it names in a list
//! parallel to [`CageOp::elements`]. The list follows the traversal of the operation, which this module does not know
//! and does not repeat: the operation is converted twice by the same code, the first time with a placeholder handle per
//! element met (in the order the conversion meets them), and the order in which [`CageOp::elements`] lists those
//! placeholders is the permutation from the order of the conversion to the order of the traversal. A new variant of
//! [`CageOp`] is one arm in each of the exhaustive matches of this module.
//!
//! **Numbers.** Every number of the wire is finite, a frame has axes, a direction a length: otherwise the request is
//! refused with [`RequestMismatch`] before the kernel sees it.

use std::collections::BTreeSet;

use pm_analysis::AnalysisWorld;
use pm_arena::Id;
use pm_features::{Located, State};
use pm_geometry::{Frame, Line, Plane};
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdAnchor, SubdBridgeSide, SubdCagePoint, SubdCoordinate, SubdEdgeDirection, SubdElement, SubdExtrudeDirection,
    SubdFacePoint, SubdFalloff, SubdGrouping, SubdHoleFill, SubdInsetAmount, SubdKind, SubdKinds, SubdLoopSpacing,
    SubdMotion, SubdOffsetSide, SubdOp, SubdPlacement, SubdReach, SubdSelectQuery, SubdSimilar, SubdSliceKeep,
    SubdSlideTarget, SubdSoftSelection, SubdStitchPosition, SubdSubdivideKind, SubdWeldTarget,
};
use pm_subd::{
    Anchor, BevelParameters, BoxParameters, BridgeParameters, BridgeSide, Cage, CageEdgeId, CageFaceId, CageOp,
    CagePoint, CageVertexId, CircularizeParameters, ClearSymmetryParameters, CollapseParameters, Coordinate,
    CreaseParameters, DeleteParameters, DetachParameters, DissolveParameters, DuplicateParameters, EdgeDirection,
    Element, ElementKinds, Elements, ExtrudeDirection, ExtrudeEdgesParameters, ExtrudeFacesParameters, FaceParameters,
    FacePoint, Falloff, FillHoleParameters, FlattenParameters, FlipParameters, FreezeParameters, GeometrySource,
    Grouping, HoleFill, InsertLoopParameters, InsertPointParameters, InsetAmount, InsetParameters, LoopSpacing,
    MirrorParameters, MirrorSymmetryParameters, Motion, ObjMesh, ObjOptions, OffsetEdgesParameters, OffsetSide,
    Placement, PlaneParameters, RadialSymmetryParameters, Reach, SelectQuery, SetPositionParameters,
    SharpnessParameters, SimilarKind, SliceKeep, SliceParameters, SlideParameters, SlideTarget, SmoothParameters,
    SoftSelection, SpinEdgeParameters, StitchParameters, StitchPosition, StraightenParameters, SubdivideKind,
    SubdivideParameters, TransformParameters, UnweldParameters, WeldByDistanceParameters, WeldParameters, WeldTarget,
};
use pm_topology::FaceId;

use crate::errors::Refusal;
use crate::subd_errors::{Numbering, RequestMismatch};

/// A wire operation as the kernel runs it: the operation with the source handles of its elements, and the image of each
/// element in the order [`CageOp::elements`] lists them.
///
/// Invariant: `images` has an entry for every element `op.elements()` lists (for an operation that names none, none).
/// Established by [`cage_operation`].
#[derive(Clone, Debug, PartialEq)]
pub struct CageRequest {
    /// The operation, naming the elements of the cage of the fundamental domains.
    pub op: CageOp,
    /// For each element `op.elements()` lists, in that order, the image of it that is meant.
    pub images: Vec<u32>,
}

/// The conversion of one operation: what is met, and whether the handles are placeholders.
///
/// Invariant: `met` lists the elements the conversion has resolved, in the order it met them; with `placeholders` the
/// handle returned for the k-th of them has the index k and the cage is not consulted.
struct Converter<'a> {
    cage: &'a Cage,
    placeholders: bool,
    met: Vec<SubdElement>,
}

/// The result of a conversion.
type Converted<T> = Result<T, RequestMismatch>;

impl<'a> Converter<'a> {
    /// The handle for the next element met: its index in `met` as a placeholder, or the handle of the cage.
    fn resolve(&mut self, element: &SubdElement, kind: SubdKind) -> Converted<u32> {
        if element.kind != kind {
            return Err(RequestMismatch::WrongKind {
                element: *element,
                expected: kind,
            });
        }
        let at = u32::try_from(self.met.len()).expect("an operation names fewer than 2³² elements");
        self.met.push(*element);
        if self.placeholders {
            return Ok(at);
        }
        let found = match kind {
            SubdKind::Vertex => self.cage.vertex_by_number(element.number).map(|id| id.index()),
            SubdKind::Edge => self.cage.edge_by_number(element.number).map(|id| id.index()),
            SubdKind::Face => self.cage.face_by_number(element.number).map(|id| id.index()),
        };
        found.ok_or(RequestMismatch::UnknownElement(*element))
    }

    fn vertex(&mut self, element: &SubdElement) -> Converted<CageVertexId> {
        self.resolve(element, SubdKind::Vertex).map(CageVertexId::from_index)
    }

    fn edge(&mut self, element: &SubdElement) -> Converted<CageEdgeId> {
        self.resolve(element, SubdKind::Edge).map(CageEdgeId::from_index)
    }

    fn face(&mut self, element: &SubdElement) -> Converted<CageFaceId> {
        self.resolve(element, SubdKind::Face).map(CageFaceId::from_index)
    }

    fn vertices(&mut self, list: &[SubdElement]) -> Converted<Vec<CageVertexId>> {
        list.iter().map(|e| self.vertex(e)).collect()
    }

    fn edges(&mut self, list: &[SubdElement]) -> Converted<Vec<CageEdgeId>> {
        list.iter().map(|e| self.edge(e)).collect()
    }

    fn faces(&mut self, list: &[SubdElement]) -> Converted<Vec<CageFaceId>> {
        list.iter().map(|e| self.face(e)).collect()
    }

    /// A set of elements of any kind, by kind, each kind in the order of the list.
    fn elements(&mut self, list: &[SubdElement]) -> Converted<Elements> {
        let mut elements = Elements::default();
        for element in list {
            match element.kind {
                SubdKind::Vertex => elements.vertices.push(self.vertex(element)?),
                SubdKind::Edge => elements.edges.push(self.edge(element)?),
                SubdKind::Face => elements.faces.push(self.face(element)?),
            }
        }
        Ok(elements)
    }
}

/// A number of the request that must be finite.
fn finite(value: f64, field: &'static str) -> Converted<f64> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(RequestMismatch::NotFinite(field))
    }
}

/// A point or a vector of the request: finite.
fn vector(value: [f64; 3], field: &'static str) -> Converted<Vec3> {
    if value.iter().all(|c| c.is_finite()) {
        Ok(Vec3::from(value))
    } else {
        Err(RequestMismatch::NotFinite(field))
    }
}

/// A direction of the request: finite and not zero. The kernel normalizes where it needs a unit vector.
fn direction(value: [f64; 3], field: &'static str) -> Converted<Vec3> {
    let vector = vector(value, field)?;
    match vector.normalized() {
        Some(_) => Ok(vector),
        None => Err(RequestMismatch::ZeroDirection(field)),
    }
}

/// The frame of the request: finite, with a z axis of length above zero and an x axis that is not along it.
fn frame(view: &FrameView, field: &'static str) -> Converted<Frame> {
    let origin = vector(view.origin, field)?;
    let x = vector(view.x, field)?;
    let z = direction(view.z, field).map_err(|error| match error {
        RequestMismatch::ZeroDirection(_) => RequestMismatch::BadFrame(field),
        other => other,
    })?;
    Frame::new(origin, z, x).ok_or(RequestMismatch::BadFrame(field))
}

/// The plane of the request: the plane z = 0 of its frame.
fn plane(view: &FrameView, field: &'static str) -> Converted<Plane> {
    frame(view, field).map(Plane::new)
}

fn placement(placement: &SubdPlacement) -> Converted<Placement> {
    Ok(Placement {
        frame: frame(&placement.frame, "placement")?,
        anchor: match placement.anchor {
            SubdAnchor::Centre => Anchor::Centre,
            SubdAnchor::Corner => Anchor::Corner,
        },
    })
}

fn motion(motion: &SubdMotion) -> Converted<Motion> {
    Ok(match motion {
        SubdMotion::Translation { offset } => Motion::Translation {
            offset: vector(*offset, "offset")?,
        },
        SubdMotion::Rotation { pivot, axis, angle } => Motion::Rotation {
            pivot: vector(*pivot, "pivot")?,
            axis: direction(*axis, "axis")?,
            angle: finite(*angle, "angle")?,
        },
        SubdMotion::Scaling { frame: view, factors } => Motion::Scaling {
            frame: frame(view, "frame")?,
            factors: [
                finite(factors[0], "factors")?,
                finite(factors[1], "factors")?,
                finite(factors[2], "factors")?,
            ],
        },
    })
}

fn soft(soft: &SubdSoftSelection) -> Converted<SoftSelection> {
    Ok(SoftSelection {
        reach: match soft.reach {
            SubdReach::Length { value } => Reach::Length(finite(value, "reach")?),
            SubdReach::Rings { count } => Reach::Rings(count),
        },
        falloff: match soft.falloff {
            SubdFalloff::Linear => Falloff::Linear,
            SubdFalloff::Smooth => Falloff::Smooth,
            SubdFalloff::Bulge => Falloff::Bulge,
        },
    })
}

fn grouping(grouping: SubdGrouping) -> Grouping {
    match grouping {
        SubdGrouping::Region => Grouping::Region,
        SubdGrouping::PerFace => Grouping::PerFace,
    }
}

fn bridge_side(converter: &mut Converter<'_>, side: &SubdBridgeSide) -> Converted<BridgeSide> {
    Ok(match side {
        SubdBridgeSide::Chain { vertices } => BridgeSide::Chain(converter.vertices(vertices)?),
        SubdBridgeSide::Faces { faces } => BridgeSide::Faces(converter.faces(faces)?),
    })
}

/// The operation of the kernel for a wire operation, met in the order of its fields; handles are placeholders if the
/// converter says so.
fn convert(converter: &mut Converter<'_>, op: &SubdOp) -> Converted<CageOp> {
    Ok(match op {
        SubdOp::Box {
            placement: at,
            length,
            width,
            height,
            faces,
        } => CageOp::Box(BoxParameters {
            placement: placement(at)?,
            length: finite(*length, "length")?,
            width: finite(*width, "width")?,
            height: finite(*height, "height")?,
            faces: *faces,
        }),
        SubdOp::Plane {
            placement: at,
            length,
            width,
            faces,
        } => CageOp::Plane(PlaneParameters {
            placement: placement(at)?,
            length: finite(*length, "length")?,
            width: finite(*width, "width")?,
            faces: *faces,
        }),
        SubdOp::Weld { vertices, target } => CageOp::Weld(WeldParameters {
            vertices: converter.vertices(vertices)?,
            target: match target {
                SubdWeldTarget::First => WeldTarget::First,
                SubdWeldTarget::Last => WeldTarget::Last,
                SubdWeldTarget::Centre => WeldTarget::Centre,
            },
        }),
        SubdOp::WeldByDistance { vertices, distance } => CageOp::WeldByDistance(WeldByDistanceParameters {
            vertices: converter.vertices(vertices)?,
            distance: finite(*distance, "distance")?,
        }),
        SubdOp::Stitch {
            first,
            second,
            position,
        } => CageOp::Stitch(StitchParameters {
            first: converter.vertices(first)?,
            second: converter.vertices(second)?,
            position: match position {
                SubdStitchPosition::First => StitchPosition::First,
                SubdStitchPosition::Second => StitchPosition::Second,
                SubdStitchPosition::Middle => StitchPosition::Middle,
            },
        }),
        SubdOp::Unweld { edges } => CageOp::Unweld(UnweldParameters {
            edges: converter.edges(edges)?,
        }),
        SubdOp::Delete { elements } => CageOp::Delete(DeleteParameters {
            elements: converter.elements(elements)?,
        }),
        SubdOp::Dissolve { edges, vertices } => CageOp::Dissolve(DissolveParameters {
            edges: converter.edges(edges)?,
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Collapse { edges } => CageOp::Collapse(CollapseParameters {
            edges: converter.edges(edges)?,
        }),
        SubdOp::SpinEdge { edge } => CageOp::SpinEdge(SpinEdgeParameters {
            edge: converter.edge(edge)?,
        }),
        SubdOp::Duplicate { faces, motion: m } => CageOp::Duplicate(DuplicateParameters {
            faces: converter.faces(faces)?,
            motion: motion(m)?,
        }),
        SubdOp::Detach { faces } => CageOp::Detach(DetachParameters {
            faces: converter.faces(faces)?,
        }),
        SubdOp::Flip { faces } => CageOp::Flip(FlipParameters {
            faces: converter.faces(faces)?,
        }),
        SubdOp::Mirror { faces, plane: p } => CageOp::Mirror(MirrorParameters {
            faces: converter.faces(faces)?,
            plane: plane(p, "plane")?,
        }),
        SubdOp::Crease { edges, vertices } => CageOp::Crease(CreaseParameters {
            edges: converter.edges(edges)?,
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Uncrease { edges, vertices } => CageOp::Uncrease(CreaseParameters {
            edges: converter.edges(edges)?,
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Sharpness { edges, steps } => CageOp::Sharpness(SharpnessParameters {
            edges: converter.edges(edges)?,
            steps: finite(f64::from(*steps), "steps")? as f32,
        }),
        SubdOp::Freeze { vertices } => CageOp::Freeze(FreezeParameters {
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Unfreeze { vertices } => CageOp::Unfreeze(FreezeParameters {
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Transform {
            elements,
            motion: m,
            soft: s,
        } => CageOp::Transform(TransformParameters {
            elements: converter.elements(elements)?,
            motion: motion(m)?,
            soft: s.as_ref().map(soft).transpose()?,
        }),
        SubdOp::Slide { target, ratio } => CageOp::Slide(SlideParameters {
            target: match target {
                SubdSlideTarget::Chain { vertices } => SlideTarget::Chain(converter.vertices(vertices)?),
                SubdSlideTarget::Vertex { vertex, edge } => SlideTarget::Vertex {
                    vertex: converter.vertex(vertex)?,
                    edge: converter.edge(edge)?,
                },
            },
            ratio: finite(*ratio, "ratio")?,
        }),
        SubdOp::Smooth {
            vertices,
            strength,
            steps,
        } => CageOp::Smooth(SmoothParameters {
            vertices: converter.vertices(vertices)?,
            strength: finite(*strength, "strength")?,
            steps: *steps,
        }),
        SubdOp::Flatten { vertices, plane: p } => CageOp::Flatten(FlattenParameters {
            vertices: converter.vertices(vertices)?,
            plane: p.as_ref().map(|p| plane(p, "plane")).transpose()?,
        }),
        SubdOp::Straighten { vertices, line } => CageOp::Straighten(StraightenParameters {
            vertices: converter.vertices(vertices)?,
            line: line
                .as_ref()
                .map(|line| {
                    let origin = vector(line.origin, "origin")?;
                    let direction = direction(line.direction, "direction")?
                        .normalized()
                        .expect("a direction of the request has a length");
                    Ok(Line::new(origin, direction))
                })
                .transpose()?,
        }),
        SubdOp::Circularize { loop_vertices, radius } => CageOp::Circularize(CircularizeParameters {
            loop_vertices: converter.vertices(loop_vertices)?,
            radius: radius.map(|r| finite(r, "radius")).transpose()?,
        }),
        SubdOp::SetPosition { vertices, coordinates } => {
            let mut set = [None; 3];
            for (slot, coordinate) in set.iter_mut().zip(coordinates) {
                *slot = match coordinate {
                    None => None,
                    Some(SubdCoordinate::Value { value }) => Some(Coordinate::Value(finite(*value, "coordinates")?)),
                    Some(SubdCoordinate::Mean) => Some(Coordinate::Mean),
                };
            }
            CageOp::SetPosition(SetPositionParameters {
                vertices: converter.vertices(vertices)?,
                coordinates: set,
            })
        }
        SubdOp::Face { points } => CageOp::Face(FaceParameters {
            points: points
                .iter()
                .map(|point| {
                    Ok(match point {
                        SubdFacePoint::Vertex { vertex } => FacePoint::Vertex(converter.vertex(vertex)?),
                        SubdFacePoint::Position { position } => FacePoint::Position(vector(*position, "position")?),
                    })
                })
                .collect::<Converted<Vec<_>>>()?,
        }),
        SubdOp::ExtrudeFaces {
            faces,
            grouping: g,
            direction: d,
            distance,
        } => CageOp::ExtrudeFaces(ExtrudeFacesParameters {
            faces: converter.faces(faces)?,
            grouping: grouping(*g),
            direction: match d {
                SubdExtrudeDirection::Normal => ExtrudeDirection::Normal,
                SubdExtrudeDirection::Fixed { direction: along } => {
                    ExtrudeDirection::Fixed(direction(*along, "direction")?)
                }
            },
            distance: finite(*distance, "distance")?,
        }),
        SubdOp::ExtrudeEdges {
            edges,
            direction: d,
            distance,
        } => CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: converter.edges(edges)?,
            direction: match d {
                SubdEdgeDirection::Outward => EdgeDirection::Outward,
                SubdEdgeDirection::Fixed { direction: along } => EdgeDirection::Fixed(direction(*along, "direction")?),
            },
            distance: finite(*distance, "distance")?,
        }),
        SubdOp::Inset {
            faces,
            grouping: g,
            amount,
        } => CageOp::Inset(InsetParameters {
            faces: converter.faces(faces)?,
            grouping: grouping(*g),
            amount: match amount {
                SubdInsetAmount::Distance { value } => InsetAmount::Distance(finite(*value, "amount")?),
                SubdInsetAmount::Ratio { value } => InsetAmount::Ratio(finite(*value, "amount")?),
            },
        }),
        SubdOp::InsertLoop { edge, count, spacing } => CageOp::InsertLoop(InsertLoopParameters {
            edge: converter.edge(edge)?,
            count: *count,
            spacing: match spacing {
                SubdLoopSpacing::Equal => LoopSpacing::Equal,
                SubdLoopSpacing::Around { ratio } => LoopSpacing::Around(finite(*ratio, "ratio")?),
            },
        }),
        SubdOp::InsertPoint { points } => CageOp::InsertPoint(InsertPointParameters {
            points: points
                .iter()
                .map(|point| {
                    Ok(match point {
                        SubdCagePoint::Vertex { vertex } => CagePoint::Vertex(converter.vertex(vertex)?),
                        SubdCagePoint::OnEdge { edge, ratio } => CagePoint::OnEdge {
                            edge: converter.edge(edge)?,
                            ratio: finite(*ratio, "ratio")?,
                        },
                    })
                })
                .collect::<Converted<Vec<_>>>()?,
        }),
        SubdOp::Subdivide { faces, kind } => CageOp::Subdivide(SubdivideParameters {
            faces: converter.faces(faces)?,
            kind: match kind {
                SubdSubdivideKind::Simple => SubdivideKind::Simple,
                SubdSubdivideKind::Exact => SubdivideKind::Exact,
            },
        }),
        SubdOp::FillHole { edge, fill } => CageOp::FillHole(FillHoleParameters {
            edge: converter.edge(edge)?,
            fill: match fill {
                SubdHoleFill::Face => HoleFill::Face,
                SubdHoleFill::Fan => HoleFill::Fan,
                SubdHoleFill::Grid { a, corner } => HoleFill::Grid { a: *a, corner: *corner },
            },
        }),
        SubdOp::Bridge {
            first,
            second,
            segments,
            twist,
        } => CageOp::Bridge(BridgeParameters {
            first: bridge_side(converter, first)?,
            second: bridge_side(converter, second)?,
            segments: *segments,
            twist: *twist,
        }),
        SubdOp::OffsetEdges { edges, ratio, side } => CageOp::OffsetEdges(OffsetEdgesParameters {
            edges: converter.edges(edges)?,
            ratio: finite(*ratio, "ratio")?,
            side: match side {
                SubdOffsetSide::Both => OffsetSide::Both,
                SubdOffsetSide::Faces { faces } => OffsetSide::Faces(converter.faces(faces)?),
            },
        }),
        SubdOp::Bevel { edges, width, segments } => CageOp::Bevel(BevelParameters {
            edges: converter.edges(edges)?,
            width: finite(*width, "width")?,
            segments: *segments,
        }),
        SubdOp::Slice { plane: p, keep } => CageOp::Slice(SliceParameters {
            plane: plane(p, "plane")?,
            keep: match keep {
                SubdSliceKeep::Both => SliceKeep::Both,
                SubdSliceKeep::Front => SliceKeep::Front,
                SubdSliceKeep::Back => SliceKeep::Back,
            },
        }),
        SubdOp::MirrorSymmetry { faces, planes } => CageOp::MirrorSymmetry(MirrorSymmetryParameters {
            faces: converter.faces(faces)?,
            planes: planes
                .iter()
                .map(|p| plane(p, "planes"))
                .collect::<Converted<Vec<_>>>()?,
        }),
        SubdOp::RadialSymmetry { faces, axis, count } => CageOp::RadialSymmetry(RadialSymmetryParameters {
            faces: converter.faces(faces)?,
            axis: frame(axis, "axis")?,
            count: *count,
        }),
        SubdOp::ClearSymmetry { faces } => CageOp::ClearSymmetry(ClearSymmetryParameters {
            faces: converter.faces(faces)?,
        }),
        SubdOp::ImportMesh {
            text,
            creases_at_unwelded_edges,
        } => {
            let options = ObjOptions {
                creases_at_unwelded_edges: *creases_at_unwelded_edges,
            };
            match ObjMesh::parse(text, &options) {
                Ok(mesh) => CageOp::ImportMesh(mesh),
                Err(error) => return Err(RequestMismatch::Obj(error)),
            }
        }
    })
}

/// The operation of the kernel for a wire operation on `cage`, and the image of each element it names.
///
/// # Parameters
/// - `cage`: the cage of the fundamental domains the operation is applied to: the numbers of the elements are resolved
///   in it.
/// - `op`: the wire operation.
///
/// # Returns
/// The operation naming source handles, and the images in the order the operation lists its elements.
///
/// # Errors
/// [`RequestMismatch`] for an element the cage does not have or of the wrong kind, a number that is not finite, a frame
/// without axes, a direction of length zero, or the text of an OBJ file that makes no mesh.
///
/// # Cost
/// Two conversions of the operation: O(elements named · log elements) and, for Import Mesh, the parse of the text.
pub fn cage_operation(cage: &Cage, op: &SubdOp) -> Result<CageRequest, RequestMismatch> {
    // The order of the traversal: the placeholders in the order the operation lists them.
    let mut shadow = Converter {
        cage,
        placeholders: true,
        met: Vec::new(),
    };
    let placeholder_op = convert(&mut shadow, op)?;
    let order: Vec<usize> = placeholder_op
        .elements()
        .into_iter()
        .map(|element| match element {
            Element::Vertex(id) => id.index() as usize,
            Element::Edge(id) => id.index() as usize,
            Element::Face(id) => id.index() as usize,
        })
        .collect();
    let mut converter = Converter {
        cage,
        placeholders: false,
        met: Vec::new(),
    };
    let op = convert(&mut converter, op)?;
    let images = order.iter().map(|&k| u32::from(converter.met[k].image)).collect();
    Ok(CageRequest { op, images })
}

/// The kinds of a query of the wire.
fn kinds(kinds: &SubdKinds) -> ElementKinds {
    ElementKinds {
        vertices: kinds.vertices,
        edges: kinds.edges,
        faces: kinds.faces,
    }
}

/// The query of the kernel for a query of the wire on the expanded cage `cage`, whose elements are numbered by source and
/// image in `lookup`.
///
/// # Parameters
/// - `lookup`: finds the handle in the expanded cage of an element of the wire (its source and its image).
/// - `query`: the query.
///
/// # Errors
/// [`RequestMismatch::UnknownElement`] for an element the shown cage does not have, [`RequestMismatch::WrongKind`] for an
/// element of another kind than the query takes.
pub fn select_query(
    lookup: &dyn Fn(&SubdElement) -> Option<Element>,
    query: &SubdSelectQuery,
) -> Result<SelectQuery, RequestMismatch> {
    let find = |element: &SubdElement| lookup(element).ok_or(RequestMismatch::UnknownElement(*element));
    let edge = |element: &SubdElement| match find(element)? {
        Element::Edge(id) => Ok(id),
        Element::Vertex(_) | Element::Face(_) => Err(RequestMismatch::WrongKind {
            element: *element,
            expected: SubdKind::Edge,
        }),
    };
    let face = |element: &SubdElement| match find(element)? {
        Element::Face(id) => Ok(id),
        Element::Vertex(_) | Element::Edge(_) => Err(RequestMismatch::WrongKind {
            element: *element,
            expected: SubdKind::Face,
        }),
    };
    let set = |list: &[SubdElement]| -> Result<Elements, RequestMismatch> {
        let mut elements = Elements::default();
        for element in list {
            match find(element)? {
                Element::Vertex(id) => elements.vertices.push(id),
                Element::Edge(id) => elements.edges.push(id),
                Element::Face(id) => elements.faces.push(id),
            }
        }
        Ok(elements)
    };
    Ok(match query {
        SubdSelectQuery::Loop { edge: e } => SelectQuery::Loop(edge(e)?),
        SubdSelectQuery::Ring { edge: e } => SelectQuery::Ring(edge(e)?),
        SubdSelectQuery::FaceLoop { first, second } => SelectQuery::FaceLoop([face(first)?, face(second)?]),
        SubdSelectQuery::Grow { elements } => SelectQuery::Grow(set(elements)?),
        SubdSelectQuery::Shrink { elements } => SelectQuery::Shrink(set(elements)?),
        SubdSelectQuery::Between { first, second } => SelectQuery::Between([find(first)?, find(second)?]),
        SubdSelectQuery::Linked { elements } => SelectQuery::Linked(set(elements)?),
        SubdSelectQuery::Similar { kind } => SelectQuery::Similar(match kind {
            SubdSimilar::CreasedEdges => SimilarKind::CreasedEdges,
            SubdSimilar::SemiSharpEdges => SimilarKind::SemiSharpEdges,
            SubdSimilar::BoundaryEdges => SimilarKind::BoundaryEdges,
            SubdSimilar::IrregularVertices => SimilarKind::IrregularVertices,
            SubdSimilar::NonQuadFaces => SimilarKind::NonQuadFaces,
        }),
        SubdSelectQuery::All { kinds: k } => SelectQuery::All(kinds(k)),
        SubdSelectQuery::Invert { elements, kinds: k } => SelectQuery::Invert {
            selection: set(elements)?,
            kinds: kinds(k),
        },
    })
}

/// The targets of a Pull as the kernel's operation asks for them: the nearest point of Faces and Bodies of a state and
/// the normal of the Face there, from the certified distance.
///
/// Invariant: every face of `faces` is a Face of the world of `state`. Established by [`SurfaceTargets::new`].
///
/// # Cost
/// A clone of the state (O(1)), the Faces of the targets.
pub struct SurfaceTargets {
    state: State,
    faces: Vec<FaceId>,
}

impl SurfaceTargets {
    /// The targets named by `targets`: the Faces among them, and the Faces of the Bodies among them.
    ///
    /// # Parameters
    /// - `state`: the state before the feature, which the targets lie in.
    /// - `targets`: the names of Faces and Bodies.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a name that is no Face or Body of the state.
    pub fn new(state: &State, targets: &[Name]) -> Result<SurfaceTargets, Refusal> {
        let mut faces: BTreeSet<FaceId> = BTreeSet::new();
        for name in targets {
            match state.locate(name) {
                Some(Located::Face(face)) => {
                    faces.insert(face);
                }
                Some(Located::Body(body)) => {
                    faces.extend(state.world().body(body).faces().map(|face| face.id()));
                }
                _ => {
                    return Err(Refusal::BadRequest(format!(
                        "{} is no face or body of the state before the feature",
                        name.to_text()
                    )));
                }
            }
        }
        Ok(SurfaceTargets {
            state: state.clone(),
            faces: faces.into_iter().collect(),
        })
    }
}

impl GeometrySource for SurfaceTargets {
    /// The nearest point of the targets to `point` and the unit normal of the Face there, out of its material
    /// ([`AnalysisWorld::nearest_on_faces`]); nothing where the nearest point is not single.
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        self.state
            .world()
            .nearest_on_faces(point, &self.faces)
            .map(|nearest| (nearest.point, nearest.normal))
    }
}

/// The names of the targets of an operation: none of the operations there are takes targets yet. The match is
/// exhaustive, so an operation that takes targets is one arm here.
///
/// # Parameters
/// - `op`: the operation of the wire.
pub fn target_names(op: &SubdOp) -> Vec<pm_protocol::NameId> {
    match op {
        SubdOp::Box { .. }
        | SubdOp::Plane { .. }
        | SubdOp::Weld { .. }
        | SubdOp::WeldByDistance { .. }
        | SubdOp::Stitch { .. }
        | SubdOp::Unweld { .. }
        | SubdOp::Delete { .. }
        | SubdOp::Dissolve { .. }
        | SubdOp::Collapse { .. }
        | SubdOp::SpinEdge { .. }
        | SubdOp::Duplicate { .. }
        | SubdOp::Detach { .. }
        | SubdOp::Flip { .. }
        | SubdOp::Mirror { .. }
        | SubdOp::Crease { .. }
        | SubdOp::Uncrease { .. }
        | SubdOp::Sharpness { .. }
        | SubdOp::Freeze { .. }
        | SubdOp::Unfreeze { .. }
        | SubdOp::Transform { .. }
        | SubdOp::Slide { .. }
        | SubdOp::Smooth { .. }
        | SubdOp::Flatten { .. }
        | SubdOp::Straighten { .. }
        | SubdOp::Circularize { .. }
        | SubdOp::SetPosition { .. }
        | SubdOp::Face { .. }
        | SubdOp::ExtrudeFaces { .. }
        | SubdOp::ExtrudeEdges { .. }
        | SubdOp::Inset { .. }
        | SubdOp::InsertLoop { .. }
        | SubdOp::InsertPoint { .. }
        | SubdOp::Subdivide { .. }
        | SubdOp::FillHole { .. }
        | SubdOp::Bridge { .. }
        | SubdOp::OffsetEdges { .. }
        | SubdOp::Bevel { .. }
        | SubdOp::Slice { .. }
        | SubdOp::MirrorSymmetry { .. }
        | SubdOp::RadialSymmetry { .. }
        | SubdOp::ClearSymmetry { .. }
        | SubdOp::ImportMesh { .. } => Vec::new(),
    }
}

/// The elements of a set as wire elements by the numbering, vertices first, then edges, then faces.
///
/// # Parameters
/// - `numbering`: how the handles are numbered.
/// - `elements`: the set.
pub fn wire_elements(numbering: Numbering<'_>, elements: &Elements) -> Vec<SubdElement> {
    numbering.elements(
        elements
            .vertices
            .iter()
            .map(|&id| Element::Vertex(id))
            .chain(elements.edges.iter().map(|&id| Element::Edge(id)))
            .chain(elements.faces.iter().map(|&id| Element::Face(id))),
    )
}

/// The Faces and Bodies a Pull would measure to: the names the UI chose, as the kernel's names.
///
/// # Parameters
/// - `ids`: the targets as the UI numbered them.
/// - `names`: the session's names.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session did not give.
pub fn target_name_list(ids: &[pm_protocol::NameId], names: &crate::names::NameTable) -> Result<Vec<Name>, Refusal> {
    ids.iter().map(|&id| crate::sketch::known(id, names)).collect()
}
