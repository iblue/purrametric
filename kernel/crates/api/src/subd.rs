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
//! **Geometry of other features.** A tool that takes curves, Faces or targets is given them as names ([`NameId`]). The
//! feature layer resolves them in the state before the feature ([`ModelRefs`]): the names become references, the
//! references the objects they hit, the curves chains ([`State::curve_chains`]), the Faces their Surfaces with the four
//! chains of their sides, the targets of a Pull and of a Match with G1 a [`GeometrySource`] ([`geometry_of`]). A
//! refusal is the error of the feature layer with the names at fault.
//!
//! **Numbers.** Every number of the wire is finite, a frame has axes, a direction a length: otherwise the request is
//! refused with [`RequestMismatch`] before the kernel sees it.

use pm_arena::Id;
use pm_features::{FeatureError, Located, Need, SUBD_CURVE_KINDS, State, SubdFailure, SubdMatch, SurfaceTargets};
use pm_geometry::{Curve, CurveChain, Frame, Line, Plane};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::Vec3;
use pm_protocol::NameId;
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{
    SubdAnchor, SubdBridgeSide, SubdCagePoint, SubdCaps, SubdCoordinate, SubdEdgeDirection, SubdElement,
    SubdExtrudeDirection, SubdFacePoint, SubdFalloff, SubdGrouping, SubdHoleFill, SubdInsetAmount, SubdKind, SubdKinds,
    SubdLine, SubdLoopSpacing, SubdMatchContinuity, SubdMotion, SubdMoved, SubdOffsetSide, SubdOp, SubdPipeEnd,
    SubdPlacement, SubdPullMode, SubdReach, SubdSelectQuery, SubdSimilar, SubdSliceKeep, SubdSlideTarget,
    SubdSoftSelection, SubdSpace, SubdStitchPosition, SubdSubdivideKind, SubdSweepRail, SubdWeldTarget,
};
use pm_subd::{
    Anchor, BevelParameters, BoxParameters, BridgeParameters, BridgeSide, Cage, CageEdgeId, CageFaceId, CageOp,
    CagePoint, CageVertexId, Caps, CircularizeParameters, ClearSymmetryParameters, CollapseParameters, ConeParameters,
    Coordinate, CreaseParameters, CylinderParameters, DeleteParameters, DetachParameters, DiscParameters,
    DissolveParameters, DuplicateParameters, EdgeDirection, Element, ElementKinds, Elements, ExtrudeCurvesParameters,
    ExtrudeDirection, ExtrudeEdgesParameters, ExtrudeFacesParameters, FaceParameters, FacePoint, Falloff,
    FillHoleParameters, FlattenParameters, FlipParameters, FreezeParameters, FromFacesParameters, GeometrySource,
    Grouping, HoleFill, InsertLoopParameters, InsertPointParameters, InsetAmount, InsetParameters,
    InterpolateParameters, LoftParameters, LoopSpacing, MatchContinuity, MatchParameters, MirrorParameters,
    MirrorSymmetryParameters, Motion, NoGeometry, ObjMesh, ObjOptions, OffsetEdgesParameters, OffsetSide, PipeEnd,
    PipeParameters, Placement, PlaneParameters, PullMode, PullParameters, QuadballParameters, RadialSymmetryParameters,
    Reach, RevolveParameters, SelectQuery, SetPositionParameters, SharpnessParameters, SimilarKind, SliceKeep,
    SliceParameters, SlideParameters, SlideTarget, SmoothParameters, SoftSelection, SphereParameters,
    SpinEdgeParameters, StitchParameters, StitchPosition, StraightenParameters, SubdivideKind, SubdivideParameters,
    SweepParameters, SweepRail, ThickenParameters, TorusParameters, TransformParameters, TransformSpace,
    UnweldParameters, WeldByDistanceParameters, WeldParameters, WeldTarget,
};

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::sketch::known;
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
    /// The match the operation asks the feature to keep (an associative Match); none for every other operation.
    pub kept: Option<SubdMatch>,
}

/// The model the geometry of a request is taken from: the state before the feature and the names the session gave.
///
/// Every name a request carries is resolved here, in the state before the feature, by the feature layer
/// ([`State::resolve_all`]): the same functions that resolve the references of a stored Match when the feature
/// regenerates.
///
/// # Cost
/// Two references; resolving costs what [`State::resolve_all`] costs per name.
#[derive(Clone, Copy)]
pub struct ModelRefs<'a> {
    state: &'a State,
    names: &'a NameTable,
}

impl<'a> ModelRefs<'a> {
    /// The model of `state`, whose objects the requests name by the numbers of `names`.
    pub fn new(state: &'a State, names: &'a NameTable) -> ModelRefs<'a> {
        ModelRefs { state, names }
    }

    /// The names of the numbers.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a number the session never gave.
    fn name_list(&self, ids: &[NameId]) -> Result<Vec<Name>, Refusal> {
        ids.iter().map(|&id| known(id, self.names)).collect()
    }

    /// The references to the objects the numbers name.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a number the session never gave; [`Refusal::Model`] with
    /// [`pm_features::ReferenceError::Lost`] for a name no object of the state carries.
    pub fn references(&self, ids: &[NameId]) -> Result<Vec<Reference>, Refusal> {
        Ok(self.state.references_to(&self.name_list(ids)?)?)
    }

    /// The curves of the objects the numbers name, joined into chains.
    ///
    /// # Errors
    /// As [`ModelRefs::references`]; [`Refusal::Model`] with the errors of [`State::resolve_all`] and
    /// [`State::curve_chains`].
    pub fn chains(&self, ids: &[NameId]) -> Result<Vec<CurveChain>, Refusal> {
        let hits = self
            .state
            .resolve_all(&self.references(ids)?, &SUBD_CURVE_KINDS, Need::Many)?;
        Ok(self
            .state
            .curve_chains(&hits, SubdFailure::of_chain)?
            .into_iter()
            .map(|c| c.chain)
            .collect())
    }

    /// The one chain the curves of the objects the numbers name join into.
    ///
    /// # Errors
    /// As [`ModelRefs::chains`]; [`Refusal::Model`] with `Subd.NotOneChain` for curves that make none or several.
    pub fn chain(&self, ids: &[NameId]) -> Result<CurveChain, Refusal> {
        let hits = self
            .state
            .resolve_all(&self.references(ids)?, &SUBD_CURVE_KINDS, Need::Many)?;
        Ok(self.state.curve_chain(&hits, SubdFailure::of_chain)?.chain)
    }

    /// The Faces the numbers name, as the sources of From Faces.
    ///
    /// # Errors
    /// As [`ModelRefs::references`]; [`Refusal::Model`] with the errors of [`State::resolve_all`], also for a name that is
    /// no Face, and with those of [`State::face_sources`] for a Face without sides.
    pub fn face_sources(&self, ids: &[NameId]) -> Result<Vec<pm_subd::FaceSource>, Refusal> {
        let hits = self
            .state
            .resolve_all(&self.references(ids)?, &[EntityKind::Face], Need::Many)?;
        Ok(self.state.face_sources(&hits)?)
    }

    /// The objects at a position of the list of geometry an operation takes ([`pm_subd::CageError::position`]): the
    /// curves of a section of a Loft, the Face of From Faces. None for an operation without such a list.
    ///
    /// # Preconditions
    /// The operation was made from `op` in this state, so its numbers resolve.
    ///
    /// # Cost
    /// A resolution per Face before the position.
    pub fn chosen_at(&self, op: &SubdOp, position: usize) -> Vec<NameId> {
        match op {
            SubdOp::Loft { sections, .. } => sections.get(position).cloned().unwrap_or_default(),
            SubdOp::FromFaces { faces, .. } => {
                // The sources are the distinct Faces the numbers resolve to, in their order.
                let mut found: Vec<Located> = Vec::new();
                faces
                    .iter()
                    .copied()
                    .find(|&id| {
                        let hits = self
                            .references(&[id])
                            .and_then(|r| Ok(self.state.resolve_all(&r, &[EntityKind::Face], Need::Many)?))
                            .unwrap_or_default();
                        for hit in hits {
                            if !found.contains(&hit) {
                                found.push(hit);
                            }
                        }
                        found.len() > position
                    })
                    .into_iter()
                    .collect()
            }
            _ => Vec::new(),
        }
    }

    /// The surface beside the target of a Match with G1: the Faces beside the Edges the numbers name.
    ///
    /// # Errors
    /// As [`ModelRefs::chains`]; `Subd.NoFaceBeside` for a target that is no Edge with one Face.
    fn surface_beside(&self, ids: &[NameId]) -> Result<SurfaceTargets, Refusal> {
        let hits = self
            .state
            .resolve_all(&self.references(ids)?, &SUBD_CURVE_KINDS, Need::Many)?;
        Ok(SurfaceTargets::of_faces(self.state, self.state.faces_beside(&hits)?))
    }

    /// The Faces and Bodies the numbers name, as the targets of a Pull.
    ///
    /// # Errors
    /// [`Refusal::BadRequest`] for a number the session never gave; [`Refusal::Model`] with `Reference.Lost` for a name
    /// no object carries and `Reference.WrongKind` for an object that is no Face or Body.
    fn surface_targets(&self, ids: &[NameId]) -> Result<SurfaceTargets, Refusal> {
        Ok(SurfaceTargets::new(self.state, &self.name_list(ids)?)?)
    }
}

impl From<FeatureError> for Refusal {
    fn from(error: FeatureError) -> Refusal {
        Refusal::Model(error)
    }
}

impl From<RequestMismatch> for Refusal {
    fn from(mismatch: RequestMismatch) -> Refusal {
        Refusal::Subd(mismatch.view())
    }
}

/// The conversion of one operation: what is met, and whether the handles are placeholders.
///
/// Invariant: `met` lists the elements the conversion has resolved, in the order it met them; with `placeholders` the
/// handle returned for the k-th of them has the index k and the cage is not consulted.
struct Converter<'a> {
    cage: &'a Cage,
    model: ModelRefs<'a>,
    placeholders: bool,
    met: Vec<SubdElement>,
    kept: Option<SubdMatch>,
    /// The elements the previous operation of the batch left selected, if there is one.
    left: Option<&'a Elements>,
    /// Whether the operation named the elements the previous one left: they are handles of the cage, not met.
    used_left: bool,
}

/// The result of a conversion of a number, an element or a frame of the request.
type Leaf<T> = Result<T, RequestMismatch>;

/// The result of the conversion of an operation: also a refusal of the model.
type Converted<T> = Result<T, Refusal>;

impl<'a> Converter<'a> {
    /// The handle for the next element met: its index in `met` as a placeholder, or the handle of the cage.
    fn resolve(&mut self, element: &SubdElement, kind: SubdKind) -> Leaf<u32> {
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

    /// The chains of the curves the numbers name; none in the pass that only finds the order of the elements.
    fn chains(&self, ids: &[NameId]) -> Converted<Vec<CurveChain>> {
        if self.placeholders {
            return Ok(Vec::new());
        }
        self.model.chains(ids)
    }

    /// The one chain of the curves the numbers name; a unit segment in the pass that only finds the order.
    fn chain(&self, ids: &[NameId]) -> Converted<CurveChain> {
        if self.placeholders {
            return Ok(CurveChain::single(
                Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
                0.0,
                1.0,
            ));
        }
        self.model.chain(ids)
    }

    /// The Faces the numbers name; none in the pass that only finds the order.
    fn face_sources(&self, ids: &[NameId]) -> Converted<Vec<pm_subd::FaceSource>> {
        if self.placeholders {
            return Ok(Vec::new());
        }
        self.model.face_sources(ids)
    }

    /// The elements the previous operation of the batch left selected; none in the pass that only finds the order, which
    /// meets no element of them.
    fn left(&mut self) -> Leaf<Elements> {
        let left = self
            .left
            .filter(|elements| !elements.is_empty())
            .ok_or(RequestMismatch::NothingLeft)?;
        self.used_left = true;
        Ok(if self.placeholders {
            Elements::default()
        } else {
            left.clone()
        })
    }

    fn vertex(&mut self, element: &SubdElement) -> Leaf<CageVertexId> {
        self.resolve(element, SubdKind::Vertex).map(CageVertexId::from_index)
    }

    fn edge(&mut self, element: &SubdElement) -> Leaf<CageEdgeId> {
        self.resolve(element, SubdKind::Edge).map(CageEdgeId::from_index)
    }

    fn face(&mut self, element: &SubdElement) -> Leaf<CageFaceId> {
        self.resolve(element, SubdKind::Face).map(CageFaceId::from_index)
    }

    fn vertices(&mut self, list: &[SubdElement]) -> Leaf<Vec<CageVertexId>> {
        list.iter().map(|e| self.vertex(e)).collect()
    }

    fn edges(&mut self, list: &[SubdElement]) -> Leaf<Vec<CageEdgeId>> {
        list.iter().map(|e| self.edge(e)).collect()
    }

    fn faces(&mut self, list: &[SubdElement]) -> Leaf<Vec<CageFaceId>> {
        list.iter().map(|e| self.face(e)).collect()
    }

    /// A set of elements of any kind, by kind, each kind in the order of the list.
    fn elements(&mut self, list: &[SubdElement]) -> Leaf<Elements> {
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
fn finite(value: f64, field: &'static str) -> Leaf<f64> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(RequestMismatch::NotFinite(field))
    }
}

/// A point or a vector of the request: finite.
fn vector(value: [f64; 3], field: &'static str) -> Leaf<Vec3> {
    if value.iter().all(|c| c.is_finite()) {
        Ok(Vec3::from(value))
    } else {
        Err(RequestMismatch::NotFinite(field))
    }
}

/// A direction of the request: finite and not zero. The kernel normalizes where it needs a unit vector.
fn direction(value: [f64; 3], field: &'static str) -> Leaf<Vec3> {
    let vector = vector(value, field)?;
    match vector.normalized() {
        Some(_) => Ok(vector),
        None => Err(RequestMismatch::ZeroDirection(field)),
    }
}

/// The frame of the request: finite, with a z axis of length above zero and an x axis that is not along it.
fn frame(view: &FrameView, field: &'static str) -> Leaf<Frame> {
    let origin = vector(view.origin, field)?;
    let x = vector(view.x, field)?;
    let z = direction(view.z, field).map_err(|error| match error {
        RequestMismatch::ZeroDirection(_) => RequestMismatch::BadFrame(field),
        other => other,
    })?;
    Frame::new(origin, z, x).ok_or(RequestMismatch::BadFrame(field))
}

/// The plane of the request: the plane z = 0 of its frame.
fn plane(view: &FrameView, field: &'static str) -> Leaf<Plane> {
    frame(view, field).map(Plane::new)
}

fn placement(placement: &SubdPlacement) -> Leaf<Placement> {
    Ok(Placement {
        frame: frame(&placement.frame, "placement")?,
        anchor: match placement.anchor {
            SubdAnchor::Centre => Anchor::Centre,
            SubdAnchor::Corner => Anchor::Corner,
        },
    })
}

fn motion(motion: &SubdMotion) -> Leaf<Motion> {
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

/// The soft selection of the kernel for one of the wire.
///
/// # Errors
/// [`RequestMismatch::NotFinite`] for a reach that is no finite number.
pub fn soft_selection(soft: &SubdSoftSelection) -> Result<SoftSelection, RequestMismatch> {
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

/// The axis of a revolution: a point and a unit direction.
fn axis_line(line: &SubdLine) -> Leaf<Line> {
    let origin = vector(line.origin, "origin")?;
    let direction = direction(line.direction, "direction")?
        .normalized()
        .expect("a direction of the request has a length");
    Ok(Line::new(origin, direction))
}

fn caps(caps: &SubdCaps) -> Caps {
    Caps {
        bottom: caps.bottom,
        top: caps.top,
    }
}

fn pipe_end(end: SubdPipeEnd) -> PipeEnd {
    match end {
        SubdPipeEnd::Open => PipeEnd::Open,
        SubdPipeEnd::Flat => PipeEnd::Flat,
        SubdPipeEnd::Round => PipeEnd::Round,
    }
}

fn match_continuity(continuity: SubdMatchContinuity) -> MatchContinuity {
    match continuity {
        SubdMatchContinuity::G0 => MatchContinuity::G0,
        SubdMatchContinuity::G1 => MatchContinuity::G1,
    }
}

fn grouping(grouping: SubdGrouping) -> Grouping {
    match grouping {
        SubdGrouping::Region => Grouping::Region,
        SubdGrouping::PerFace => Grouping::PerFace,
    }
}

fn bridge_side(converter: &mut Converter<'_>, side: &SubdBridgeSide) -> Leaf<BridgeSide> {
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
            space,
        } => CageOp::Transform(TransformParameters {
            elements: match elements {
                SubdMoved::Elements { elements } => converter.elements(elements)?,
                SubdMoved::Left => converter.left()?,
            },
            motion: motion(m)?,
            soft: s.as_ref().map(soft_selection).transpose()?,
            space: match space {
                SubdSpace::World => TransformSpace::World,
                SubdSpace::Normal => TransformSpace::Normal,
            },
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
            line: line.as_ref().map(axis_line).transpose()?,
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
                .collect::<Leaf<Vec<_>>>()?,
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
                .collect::<Leaf<Vec<_>>>()?,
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
            planes: planes.iter().map(|p| plane(p, "planes")).collect::<Leaf<Vec<_>>>()?,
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
                Err(error) => return Err(RequestMismatch::Obj(error).into()),
            }
        }
        SubdOp::Disc {
            frame: view,
            radius,
            inner_radius,
            faces_around,
            rings,
        } => CageOp::Disc(DiscParameters {
            frame: frame(view, "frame")?,
            radius: finite(*radius, "radius")?,
            inner_radius: finite(*inner_radius, "innerRadius")?,
            faces_around: *faces_around,
            rings: *rings,
        }),
        SubdOp::Cylinder {
            frame: view,
            radius,
            height,
            faces,
            caps: c,
            cap_rings,
        } => CageOp::Cylinder(CylinderParameters {
            frame: frame(view, "frame")?,
            radius: finite(*radius, "radius")?,
            height: finite(*height, "height")?,
            faces: *faces,
            caps: caps(c),
            cap_rings: *cap_rings,
        }),
        SubdOp::Cone {
            frame: view,
            radii,
            height,
            faces,
            caps: c,
            cap_rings,
        } => CageOp::Cone(ConeParameters {
            frame: frame(view, "frame")?,
            radii: [finite(radii[0], "radii")?, finite(radii[1], "radii")?],
            height: finite(*height, "height")?,
            faces: *faces,
            caps: caps(c),
            cap_rings: *cap_rings,
        }),
        SubdOp::Sphere {
            frame: view,
            radius,
            faces,
        } => CageOp::Sphere(SphereParameters {
            frame: frame(view, "frame")?,
            radius: finite(*radius, "radius")?,
            faces: *faces,
        }),
        SubdOp::Quadball {
            frame: view,
            radius,
            faces,
        } => CageOp::Quadball(QuadballParameters {
            frame: frame(view, "frame")?,
            radius: finite(*radius, "radius")?,
            faces: *faces,
        }),
        SubdOp::Torus {
            frame: view,
            major_radius,
            minor_radius,
            faces,
        } => CageOp::Torus(TorusParameters {
            frame: frame(view, "frame")?,
            major_radius: finite(*major_radius, "majorRadius")?,
            minor_radius: finite(*minor_radius, "minorRadius")?,
            faces: *faces,
        }),
        SubdOp::Interpolate { vertices } => CageOp::Interpolate(InterpolateParameters {
            vertices: converter.vertices(vertices)?,
        }),
        SubdOp::Pull {
            vertices,
            mode,
            offset,
            targets: _,
        } => CageOp::Pull(PullParameters {
            vertices: converter.vertices(vertices)?,
            mode: match mode {
                SubdPullMode::Cage => PullMode::Cage,
                SubdPullMode::Limit => PullMode::Limit,
            },
            offset: finite(*offset, "offset")?,
        }),
        SubdOp::Thicken {
            faces,
            distance,
            both_sides,
            with_sides,
        } => CageOp::Thicken(ThickenParameters {
            faces: converter.faces(faces)?,
            distance: finite(*distance, "distance")?,
            both_sides: *both_sides,
            with_sides: *with_sides,
        }),
        SubdOp::ExtrudeCurves {
            curves,
            direction: along,
            distance,
            faces,
        } => CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
            curves: converter.chains(curves)?,
            direction: direction(*along, "direction")?,
            distance: finite(*distance, "distance")?,
            faces: *faces,
        }),
        SubdOp::Revolve {
            curves,
            axis,
            angle,
            faces,
        } => CageOp::Revolve(RevolveParameters {
            curves: converter.chains(curves)?,
            axis: axis_line(axis)?,
            angle: finite(*angle, "angle")?,
            faces: *faces,
        }),
        SubdOp::Sweep {
            profiles,
            path,
            rail,
            faces,
        } => CageOp::Sweep(SweepParameters {
            profiles: converter.chains(profiles)?,
            path: converter.chain(path)?,
            rail: rail
                .as_ref()
                .map(|SubdSweepRail { curves, mark }| -> Converted<SweepRail> {
                    Ok(SweepRail {
                        chain: converter.chain(curves)?,
                        mark: vector(*mark, "mark")?,
                    })
                })
                .transpose()?,
            faces: *faces,
        }),
        SubdOp::Pipe {
            path,
            radius,
            faces,
            ends,
            cap_rings,
        } => CageOp::Pipe(PipeParameters {
            path: converter.chain(path)?,
            radius: finite(*radius, "radius")?,
            faces: *faces,
            ends: [pipe_end(ends[0]), pipe_end(ends[1])],
            cap_rings: *cap_rings,
        }),
        SubdOp::Loft {
            sections,
            faces,
            closed,
        } => CageOp::Loft(LoftParameters {
            sections: sections
                .iter()
                .map(|section| converter.chain(section))
                .collect::<Converted<Vec<_>>>()?,
            faces: *faces,
            closed: *closed,
        }),
        SubdOp::Match {
            chain,
            target,
            continuity,
            associative,
        } => {
            let vertices = converter.vertices(chain)?;
            let continuity = match_continuity(*continuity);
            if *associative && !converter.placeholders {
                if let Some(on_image) = chain.iter().find(|element| element.image != 0) {
                    return Err(RequestMismatch::AssociativeOnImage(*on_image).into());
                }
                converter.kept = Some(SubdMatch {
                    chain: chain.iter().map(|element| element.number).collect(),
                    target: converter.model.references(target)?,
                    continuity,
                });
            }
            CageOp::Match(MatchParameters {
                chain: vertices,
                target: converter.chain(target)?,
                continuity,
            })
        }
        SubdOp::FromFaces { faces, counts } => CageOp::FromFaces(FromFacesParameters {
            faces: converter.face_sources(faces)?,
            counts: *counts,
        }),
    })
}

/// The operation of the kernel for a wire operation on `cage`, and the image of each element it names.
///
/// # Parameters
/// - `cage`: the cage of the fundamental domains the operation is applied to: the numbers of the elements are resolved
///   in it.
/// - `model`: the state before the feature and the names of the session, where the curves, Faces and targets the
///   operation names are resolved.
/// - `op`: the wire operation.
/// - `left`: the elements the operation before this one in its batch left selected, as handles of `cage`; none for the
///   first operation.
///
/// # Returns
/// The operation naming source handles, the images in the order the operation lists its elements, and the match the
/// operation asks the feature to keep.
///
/// # Errors
/// [`Refusal::Subd`] with a [`RequestMismatch`] for an element the cage does not have or of the wrong kind, a number that
/// is not finite, a frame without axes, a direction of length zero, the text of an OBJ file that makes no mesh, an
/// associative Match whose chain names an image, a Transform of the elements the previous operation left where it left
/// none; [`Refusal::BadRequest`] for a name the session never gave;
/// [`Refusal::Model`] for geometry of the model that cannot be had: a reference that does not resolve, curves that
/// make no chain, a target without a Face beside it.
///
/// # Cost
/// Two conversions of the operation: O(elements named · log elements) and, for Import Mesh, the parse of the text;
/// the resolution of the names once.
pub fn cage_operation(
    cage: &Cage,
    model: ModelRefs<'_>,
    op: &SubdOp,
    left: Option<&Elements>,
) -> Result<CageRequest, Refusal> {
    // The order of the traversal: the placeholders in the order the operation lists them.
    let mut shadow = Converter {
        cage,
        model,
        placeholders: true,
        met: Vec::new(),
        kept: None,
        left,
        used_left: false,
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
        model,
        placeholders: false,
        met: Vec::new(),
        kept: None,
        left,
        used_left: false,
    };
    let op = convert(&mut converter, op)?;
    // The elements the previous operation left are of the domain: the image of each is 0.
    let images = if converter.used_left {
        vec![0; op.elements().len()]
    } else {
        order.iter().map(|&k| u32::from(converter.met[k].image)).collect()
    };
    Ok(CageRequest {
        op,
        images,
        kept: converter.kept,
    })
}

/// The kinds of a query of the wire.
fn kinds(kinds: &SubdKinds) -> ElementKinds {
    ElementKinds {
        vertices: kinds.vertices,
        edges: kinds.edges,
        faces: kinds.faces,
    }
}

/// The elements of a list of the wire, found by `lookup`, as a set by kind in the order of the list.
///
/// # Parameters
/// - `lookup`: finds the handle of an element of the wire (its source and its image) in the cage the set is of.
/// - `list`: the elements.
///
/// # Errors
/// [`RequestMismatch::UnknownElement`] for an element `lookup` does not find.
pub fn element_set(
    lookup: &dyn Fn(&SubdElement) -> Option<Element>,
    list: &[SubdElement],
) -> Result<Elements, RequestMismatch> {
    let mut elements = Elements::default();
    for element in list {
        match lookup(element).ok_or(RequestMismatch::UnknownElement(*element))? {
            Element::Vertex(id) => elements.vertices.push(id),
            Element::Edge(id) => elements.edges.push(id),
            Element::Face(id) => elements.faces.push(id),
        }
    }
    Ok(elements)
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
    let set = |list: &[SubdElement]| element_set(lookup, list);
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

/// The geometry of the model an operation measures against: the Faces and Bodies a Pull moves its vertices onto, and for a
/// Match with G1 the Faces beside its target. Every other operation takes none. The match is exhaustive, so an operation
/// that takes geometry of the model is one arm here.
///
/// # Parameters
/// - `model`: the state before the feature and the names of the session.
/// - `op`: the operation of the wire.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave; [`Refusal::Model`] for a name that is no Face or Body, a
/// reference that does not resolve, a target of a Match with G1 that has no single Face beside it.
pub fn geometry_of(model: ModelRefs<'_>, op: &SubdOp) -> Result<Box<dyn GeometrySource>, Refusal> {
    match op {
        SubdOp::Pull { targets, .. } => Ok(Box::new(model.surface_targets(targets)?)),
        SubdOp::Match {
            target,
            continuity: SubdMatchContinuity::G1,
            ..
        } => Ok(Box::new(model.surface_beside(target)?)),
        SubdOp::Match {
            continuity: SubdMatchContinuity::G0,
            ..
        }
        | SubdOp::Box { .. }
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
        | SubdOp::ImportMesh { .. }
        | SubdOp::Disc { .. }
        | SubdOp::Cylinder { .. }
        | SubdOp::Cone { .. }
        | SubdOp::Sphere { .. }
        | SubdOp::Quadball { .. }
        | SubdOp::Torus { .. }
        | SubdOp::Interpolate { .. }
        | SubdOp::Thicken { .. }
        | SubdOp::ExtrudeCurves { .. }
        | SubdOp::Revolve { .. }
        | SubdOp::Sweep { .. }
        | SubdOp::Pipe { .. }
        | SubdOp::Loft { .. }
        | SubdOp::FromFaces { .. } => Ok(Box::new(NoGeometry)),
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
