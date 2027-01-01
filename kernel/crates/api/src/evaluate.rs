//! The inspections of the Evaluate tab on the wire: measure, the direction of a pick, continuity, curvature combs, and
//! the maps of curvature and normals. The one place where the answers of the analysis become views; every value is computed by the
//! analysis, here only names are resolved and numbers converted.

use std::collections::BTreeSet;

use pm_analysis::prelude::*;
use pm_analysis::{
    CURVATURE_FLAT, ContinuitySample, ContinuityStatus as KernelStatus, CurvatureMap, CurvatureQuantity,
    CurvatureScale, EdgeContinuity, EdgeKind, Element, Meshed, NormalMap, OpenJoint, Tessellation, ValueLattice,
};
use pm_face_algorithms::prelude::*;
use pm_features::{Located, SketchPlace, State, SurfacePlacement};
use pm_geometry::{
    CombTooth, Continuity as KernelLevel, ContinuityTolerances, CurveEval, ParameterAxis, Surface, SurfaceEval,
};
use pm_naming::Name;
use pm_numerics::{Vec3, compare_exact};
use pm_protocol::measure::{
    CombPeakView, CombRunView, CombView, ContinuityLevel, ContinuitySampleView, ContinuityScope, ContinuityStatus,
    ContinuityTolerancesView, ContinuityView, ContinuityWorstView, CurvatureAtView, CurvatureMapView,
    CurvatureQuantityView, CurvatureRangesView, CurvatureScaleView, DirectionTarget, DirectionView, EdgeContinuityKind,
    EdgeContinuityView, FaceValuesView, IsolineDirections, MeasureItemView, MeasurePairView, MeasureView,
    NormalMapView, SurfaceKind,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_sketch::{EntityId, Sketch, SketchObject};
use pm_topology::{EdgeId, FaceId};

use crate::errors::{InspectError, Refusal};
use crate::form::kernel_plane;
use crate::names::NameTable;
use crate::sketch::{curve_kind, flat, known, single};

/// The most segments an edge is sampled in by a continuity check: far more than a plot along an edge shows, few
/// enough that a request for every smooth edge of a large part stays in the time of an interaction.
pub const CONTINUITY_MAX_SEGMENTS: u32 = 1000;

/// The most teeth per curve of a comb: denser than a screen shows them along any curve.
pub const COMB_MAX_DENSITY: u32 = 1000;

/// The most parameter lines per direction of a face a comb follows.
pub const COMB_MAX_LINES: u32 = 100;

/// The face, edge or vertex named `name` in `state`, as the analysis measures it; none for another kind.
fn element(state: &State, name: &Name) -> Option<Element> {
    match state.locate(name)? {
        Located::Face(f) => Some(Element::Face(f)),
        Located::Edge(e) => Some(Element::Edge(e)),
        Located::Vertex(v) => Some(Element::Vertex(v)),
        _ => None,
    }
}

/// The element named by `id` in `state`.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no face, edge or vertex of `state`.
pub(crate) fn known_element(state: &State, id: NameId, names: &NameTable) -> Result<(Name, Element), Refusal> {
    let name = known(id, names)?;
    let element = element(state, &name).ok_or_else(|| {
        Refusal::BadRequest(format!(
            "{} is no face, edge or vertex of the state shown",
            name.to_text()
        ))
    })?;
    Ok((name, element))
}

/// The wire kind of a surface.
pub(crate) fn surface_kind(surface: &Surface) -> SurfaceKind {
    match surface {
        Surface::Plane(_) => SurfaceKind::Plane,
        Surface::Cylinder(_) => SurfaceKind::Cylinder,
        Surface::Cone(_) => SurfaceKind::Cone,
        Surface::Sphere(_) => SurfaceKind::Sphere,
        Surface::Torus(_) => SurfaceKind::Torus,
        Surface::Nurbs(_) => SurfaceKind::Nurbs,
        Surface::Subd(_) => SurfaceKind::Subd,
        Surface::Extrusion(_) => SurfaceKind::Extrusion,
        Surface::Blend(_) => SurfaceKind::Blend,
        Surface::Sweep(_) => SurfaceKind::Sweep,
        Surface::Loft(_) => SurfaceKind::Loft,
        Surface::GuidedLoft(_) => SurfaceKind::GuidedLoft,
        Surface::Offset(_) => SurfaceKind::Offset,
    }
}

/// What one or two faces, edges or vertices of `state` measure ([`pm_analysis::AnalysisWorld::shape`],
/// [`pm_analysis::AnalysisFaceRef::area`], [`pm_analysis::AnalysisWorld::measure_pair`]).
///
/// # Parameters
/// - `state`: the state the objects are measured in.
/// - `objects`: one or two names, as the session numbered them.
/// - `names`: the names of the session.
///
/// # Returns
/// The view: each object in the order asked for, and the pair for two.
///
/// # Errors
/// [`Refusal::BadRequest`] for no or more than two objects, or one that is no face, edge or vertex of `state`;
/// [`Refusal::Inspect`] with a face whose area does not converge.
///
/// # Cost
/// The area of each face; for two objects their certified distance ([`pm_analysis::AnalysisWorld::distance`]).
pub fn measure_view(state: &State, objects: &[NameId], names: &mut NameTable) -> Result<MeasureView, Refusal> {
    if objects.is_empty() || objects.len() > 2 {
        return Err(Refusal::BadRequest(format!(
            "a measurement takes one or two objects, got {}",
            objects.len()
        )));
    }
    let world = state.world();
    let elements = objects
        .iter()
        .map(|&id| known_element(state, id, names))
        .collect::<Result<Vec<_>, Refusal>>()?;
    let mut items = Vec::with_capacity(elements.len());
    for (name, element) in &elements {
        let shape = world.shape(*element);
        let vector = |v: Option<Vec3>| v.map(<[f64; 3]>::from);
        items.push(match *element {
            Element::Face(f) => {
                let face = world.face(f);
                let area = face.model_face().area().map_err(|_| Refusal::Inspect {
                    object: name.clone(),
                    error: InspectError::Area,
                })?;
                MeasureItemView::Face {
                    face: names.id(name),
                    surface: surface_kind(face.surface()),
                    area,
                    normal: vector(shape.direction()),
                    radius: shape.radius(),
                    center: vector(shape.centre()),
                    axis: vector(shape.axis()),
                }
            }
            Element::Edge(e) => {
                let edge = world.edge(e);
                let length = edge
                    .curve()
                    .length(edge.t0(), edge.t1())
                    .map_err(|_| Refusal::Inspect {
                        object: name.clone(),
                        error: InspectError::Length,
                    })?;
                MeasureItemView::Edge {
                    edge: names.id(name),
                    curve: curve_kind(edge.curve()),
                    length,
                    radius: shape.radius(),
                    center: vector(shape.centre()),
                    axis: vector(shape.axis()),
                    direction: vector(shape.direction()),
                }
            }
            Element::Vertex(v) => MeasureItemView::Vertex {
                vertex: names.id(name),
                point: world.vertex(v).point().into(),
            },
        });
    }
    let pair = match elements.as_slice() {
        [(_, a), (_, b)] => {
            let measured = world.measure_pair(*a, *b);
            let d = measured.distance;
            let [from, to] = d.feet;
            let delta = to - from;
            Some(MeasurePairView {
                distance: d.distance,
                from: from.into(),
                to: to.into(),
                delta: [delta.x.abs(), delta.y.abs(), delta.z.abs()],
                lower: d.lower,
                certified: d.is_certified(),
                angle: measured.angle,
                normal_distance: measured.normal_distance,
                center_distance: measured.centre_distance,
            })
        }
        _ => None,
    };
    Ok(MeasureView { items, pair })
}

/// The tangent chain of the curve `entity` of `sketch` ([`Sketch::tangent_chain`]), as names.
///
/// # Errors
/// [`Refusal::Sketch`] for an entity without a curve.
fn entity_chain(sketch: &Sketch, entity: EntityId, names: &mut NameTable) -> Result<Vec<NameId>, Refusal> {
    let chain = sketch.tangent_chain(entity).map_err(Refusal::Sketch)?;
    Ok(chain.into_iter().map(|e| names.id(&sketch.entity(e).name)).collect())
}

/// The tangent chain of the edge or the curve of a closed sketch `object` in `state`
/// ([`RequestBody::TangentChain`]): an edge among the edges of its body ([`FaceAlgorithmsEdgeRef::tangent_chain`]), a
/// curve among the curves of its sketch ([`Sketch::tangent_chain`]).
///
/// # Returns
/// The names of the chain in its order, `object` among them.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave, a name `state` does not have, or an object that is no
/// edge and no curve of a sketch; [`Refusal::Sketch`] for an entity without a curve.
///
/// # Cost
/// That of the tangent chain.
///
/// [`RequestBody::TangentChain`]: pm_protocol::RequestBody::TangentChain
pub fn tangent_chain_view(state: &State, object: NameId, names: &mut NameTable) -> Result<Vec<NameId>, Refusal> {
    let name = known(object, names)?;
    let not_a_curve = || {
        Refusal::BadRequest(format!(
            "a tangent chain of {}, which is no edge and no curve",
            name.to_text()
        ))
    };
    match state.locate(&name).ok_or_else(not_a_curve)? {
        Located::Edge(edge) => {
            let world = state.world();
            let chain = world.edge(edge).tangent_chain();
            Ok(chain
                .into_iter()
                .filter_map(|e| world.edge(e).name().map(|n| names.id(n)))
                .collect())
        }
        Located::SketchEntity(sketch, entity) => entity_chain(&state.sketch_at(sketch).sketch, entity, names),
        _ => Err(not_a_curve()),
    }
}

/// The Faces a Surface Sketch on the Faces `faces` of `state` can take next ([`RequestBody::SmoothNeighbours`],
/// [`SurfacePlacement::smooth_neighbours`]), as names.
///
/// # Returns
/// The Faces adjacent along a smooth Edge, and every Face reachable through smooth Edges, nearest first.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave, or a name that is no Face of `state`.
///
/// # Cost
/// That of [`SurfacePlacement::smooth_neighbours`].
///
/// [`RequestBody::SmoothNeighbours`]: pm_protocol::RequestBody::SmoothNeighbours
pub fn smooth_neighbours_view(
    state: &State,
    faces: &[NameId],
    names: &mut NameTable,
) -> Result<(Vec<NameId>, Vec<NameId>), Refusal> {
    let faces = faces
        .iter()
        .map(|&id| {
            let name = known(id, names)?;
            match state.locate(&name) {
                Some(Located::Face(face)) => Ok(face),
                _ => Err(Refusal::BadRequest(format!(
                    "the Faces of a Surface Sketch hold {}, which is no Face",
                    name.to_text()
                ))),
            }
        })
        .collect::<Result<Vec<FaceId>, Refusal>>()?;
    let faces: Vec<_> = state
        .world()
        .model_faces_of(faces)
        .flat_map(|face| face.charts().map(|chart| chart.id()).collect::<Vec<_>>())
        .collect();
    let neighbours = SurfacePlacement::smooth_neighbours(state, &faces);
    let world = state.world();
    let mut named = |faces: &[FaceId]| -> Vec<NameId> {
        world
            .model_faces_of(faces.iter().copied())
            .map(|face| names.id(&face.name()))
            .collect()
    };
    let adjacent = named(&neighbours.adjacent);
    Ok((adjacent, named(&neighbours.reachable)))
}

/// The tangent chain of the curve `object` of the open sketch `sketch` among its curves ([`Sketch::tangent_chain`],
/// [`RequestBody::TangentChain`] while a sketch is open).
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no entity of the sketch;
/// [`Refusal::Sketch`] for an entity without a curve.
///
/// # Cost
/// That of the tangent chain.
///
/// [`RequestBody::TangentChain`]: pm_protocol::RequestBody::TangentChain
pub fn open_tangent_chain_view(sketch: &Sketch, object: NameId, names: &mut NameTable) -> Result<Vec<NameId>, Refusal> {
    let name = known(object, names)?;
    match sketch.object(&name) {
        Ok(SketchObject::Entity(entity)) => entity_chain(sketch, entity, names),
        _ => Err(Refusal::BadRequest(format!(
            "a tangent chain of {}, which is no curve of the open sketch",
            name.to_text()
        ))),
    }
}

/// The direction of a planar face, a straight edge, a construction plane, a straight line of a sketch or a base plane
/// in `state`, with a point of it.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name `state` does not have;
/// [`Refusal::Unsupported`] with `Direction.Object` for an object that gives no direction (a curved face, an edge that
/// is not straight, a vertex, a curve of a sketch that is not a line).
///
/// # Cost
/// O(1); for a face a point inside it ([`FaceAlgorithmsFaceRef::inner_point`]).
pub fn direction_view(state: &State, target: &DirectionTarget, names: &NameTable) -> Result<DirectionView, Refusal> {
    let none = || Refusal::Unsupported("Direction.Object");
    let (direction, origin) = match target {
        DirectionTarget::BasePlane { plane } => {
            let frame = kernel_plane(*plane).frame(false);
            (frame.z(), frame.origin())
        }
        DirectionTarget::Object { object } => {
            let name = known(*object, names)?;
            let world = state.world();
            match state.locate(&name) {
                Some(Located::Face(f)) => {
                    let face = world.face(f);
                    let shape = world.shape(Element::Face(f));
                    let direction = shape.direction().ok_or_else(none)?;
                    let inside = face.inner_point();
                    (direction, face.surface().eval(inside.x, inside.y))
                }
                Some(Located::Edge(e)) => {
                    let direction = world.shape(Element::Edge(e)).direction().ok_or_else(none)?;
                    (direction, world.edge(e).middle())
                }
                Some(Located::Plane(i)) => {
                    let frame = &state.plane_at(i).frame;
                    (frame.z(), frame.origin())
                }
                Some(hit @ Located::SketchEntity(..)) => {
                    let Ok(Some((pm_geometry::Curve::Line(line), t0, t1))) = state.curve_of(hit) else {
                        return Err(none());
                    };
                    (line.direction(), line.origin() + line.direction() * ((t0 + t1) / 2.0))
                }
                Some(_) => return Err(none()),
                None => {
                    return Err(Refusal::BadRequest(format!(
                        "{} is not in the state shown",
                        name.to_text()
                    )));
                }
            }
        }
    };
    Ok(DirectionView {
        direction: direction.into(),
        origin: origin.into(),
    })
}

/// True if `value` is above 0 and finite.
fn positive(value: f64) -> bool {
    value.is_finite()
        && compare_exact(
            value,
            0.0,
            "a value as the request gives it, checked as its precondition",
        ) == std::cmp::Ordering::Greater
}

/// The kernel's level of the wire, for every request that carries one.
pub(crate) fn kernel_level(level: ContinuityLevel) -> KernelLevel {
    match level {
        ContinuityLevel::G0 => KernelLevel::G0,
        ContinuityLevel::G1 => KernelLevel::G1,
        ContinuityLevel::G2 => KernelLevel::G2,
        ContinuityLevel::G3 => KernelLevel::G3,
    }
}

/// The wire level of the kernel's, for every view that carries one.
pub(crate) fn level_view(level: KernelLevel) -> ContinuityLevel {
    match level {
        KernelLevel::G0 => ContinuityLevel::G0,
        KernelLevel::G1 => ContinuityLevel::G1,
        KernelLevel::G2 => ContinuityLevel::G2,
        KernelLevel::G3 => ContinuityLevel::G3,
    }
}

/// The wire status of the kernel's.
fn status_view(status: KernelStatus) -> ContinuityStatus {
    match status {
        KernelStatus::Ok => ContinuityStatus::Ok,
        KernelStatus::Warn => ContinuityStatus::Warn,
        KernelStatus::Fail => ContinuityStatus::Fail,
    }
}

/// The continuity across the edges `scope` names in `state` ([`pm_analysis::AnalysisWorld::continuity`]): every edge
/// of the bodies that joins near smoothly ([`pm_analysis::AnalysisEdgeRef::joins_near_smoothly`]), or the edges
/// named and those of the faces named, each once, in the order of the bodies of the state.
///
/// # Errors
/// [`Refusal::BadRequest`] for a tolerance that is not above 0 and finite, a number of segments outside 1 to
/// [`CONTINUITY_MAX_SEGMENTS`], a number the session never gave, or an object that is no edge or face of `state`;
/// [`Refusal::Inspect`] with an edge whose length does not converge.
///
/// # Cost
/// That of [`pm_analysis::AnalysisWorld::continuity`] over the edges; for the whole part a few normals per edge to
/// choose them.
pub fn continuity_view(
    state: &State,
    scope: &ContinuityScope,
    required: ContinuityLevel,
    tolerances: &ContinuityTolerancesView,
    segments: u32,
    names: &mut NameTable,
) -> Result<ContinuityView, Refusal> {
    let tolerances = ContinuityTolerances {
        gap: tolerances.gap,
        angle: tolerances.angle,
        curvature: tolerances.curvature,
        rate: tolerances.rate,
    };
    if !KernelLevel::ALL.into_iter().all(|l| positive(tolerances.of(l))) {
        return Err(Refusal::BadRequest(format!(
            "the tolerances of continuity are above 0 and finite, got {tolerances:?}"
        )));
    }
    if !(1..=CONTINUITY_MAX_SEGMENTS).contains(&segments) {
        return Err(Refusal::BadRequest(format!(
            "an edge is sampled in 1 to {CONTINUITY_MAX_SEGMENTS} segments, got {segments}"
        )));
    }
    let world = state.world();
    let chosen: Option<BTreeSet<EdgeId>> = match scope {
        ContinuityScope::Whole => None,
        ContinuityScope::Objects { objects } => {
            let mut chosen = BTreeSet::new();
            for &id in objects {
                let name = known(id, names)?;
                match state.locate(&name) {
                    Some(Located::Edge(e)) => {
                        chosen.insert(e);
                    }
                    Some(Located::Face(f)) => {
                        chosen.extend(world.face(f).model_face().boundary().map(|l| l.edge().id()))
                    }
                    _ => {
                        return Err(Refusal::BadRequest(format!(
                            "{} is no edge or face of the state shown",
                            name.to_text()
                        )));
                    }
                }
            }
            Some(chosen)
        }
    };
    let mut edges: Vec<EdgeId> = Vec::new();
    for &b in state.bodies() {
        for edge in world.body(b).edges() {
            let take = match &chosen {
                Some(chosen) => chosen.contains(&edge.id()),
                None => edge.joins_near_smoothly(),
            };
            if take && !edges.contains(&edge.id()) {
                edges.push(edge.id());
            }
        }
    }
    // An open edge along one of another sheet is checked against it. For the whole part a joint whose edges lie along
    // each other is taken once, from the edge that comes first.
    let mut joints: Vec<OpenJoint> = Vec::new();
    for joint in world.open_joints(state.bodies()) {
        let take = match &chosen {
            Some(chosen) => chosen.contains(&joint.edge),
            None => joint.near_smooth && !joints.iter().any(|j| (j.edge, j.beside) == (joint.beside, joint.edge)),
        };
        if take {
            joints.push(joint);
        }
    }
    let paired: BTreeSet<EdgeId> = joints.iter().map(|joint| joint.edge).collect();
    edges.retain(|e| !paired.contains(e));
    let (level, segments) = (kernel_level(required), segments as usize);
    let mut results = world.continuity(&edges, level, &tolerances, segments);
    results.extend(world.continuity_beside(&joints, level, &tolerances, segments));
    edges.extend(joints.iter().map(|joint| joint.edge));
    let mut views = Vec::with_capacity(results.len());
    for (&e, result) in edges.iter().zip(results) {
        let edge = world.edge(e);
        let name = edge
            .name()
            .expect("the edges of a state after a feature are named")
            .clone();
        let measured = result.map_err(|_| Refusal::Inspect {
            object: name.clone(),
            error: InspectError::Length,
        })?;
        views.push(edge_continuity_view(&measured, &name, state, names));
    }
    Ok(ContinuityView { edges: views })
}

/// The wire form of the continuity of the edge named `name` of `state`.
fn edge_continuity_view(
    measured: &EdgeContinuity,
    name: &Name,
    state: &State,
    names: &mut NameTable,
) -> EdgeContinuityView {
    let world = state.world();
    let sample = |s: &ContinuitySample| ContinuitySampleView {
        t: s.t,
        along: s.along,
        at: s.point.into(),
        normal: s.normal.into(),
        gap: s.gap,
        angle: s.angle,
        curvatures: s.curvatures,
        g2: s.g2,
        rates: s.rates,
        g3: s.g3,
        status: s.status.map(status_view),
    };
    EdgeContinuityView {
        edge: names.id(name),
        faces: world
            .model_faces_of(measured.faces.iter().copied())
            .map(|face| names.id(&face.name()))
            .collect(),
        beside: measured.beside.map(|e| {
            let name = world.edge(e).name();
            names.id(name.expect("the edges of a state after a feature are named"))
        }),
        kind: match measured.kind {
            EdgeKind::Judged => EdgeContinuityKind::Judged,
            EdgeKind::Corner => EdgeContinuityKind::Corner,
            EdgeKind::Open => EdgeContinuityKind::Open,
        },
        status: measured.status.map(status_view),
        length: measured.length,
        max: measured.max,
        worst: measured.worst.map(|w| ContinuityWorstView {
            t: w.t,
            at: w.point.into(),
            level: level_view(w.level),
            value: w.value,
        }),
        samples: measured.samples.iter().map(sample).collect(),
    }
}

/// The wire form of the runs of a comb of the object `object`, its buffers pushed to `writer`, with its sharpest
/// tooth.
fn comb_view(object: NameId, runs: &[Vec<CombTooth>], writer: &mut EnvelopeWriter) -> CombView {
    let mut peak: Option<(Vec3, f64)> = None;
    for tooth in runs.iter().flatten() {
        let curvature = tooth.curvature.length();
        let sharper = compare_exact(
            curvature,
            peak.map_or(0.0, |(_, k)| k),
            "curvatures of teeth, the largest of which is the peak; a tie keeps the first",
        ) == std::cmp::Ordering::Greater;
        if sharper {
            peak = Some((tooth.point, curvature));
        }
    }
    CombView {
        object,
        runs: runs
            .iter()
            .map(|run| {
                let points: Vec<Vec3> = run.iter().map(|t| t.point).collect();
                let curvatures: Vec<Vec3> = run.iter().map(|t| t.curvature).collect();
                CombRunView {
                    points: writer.push_f32(&flat(&points, None)),
                    curvatures: writer.push_f32(&flat(&curvatures, None)),
                }
            })
            .collect(),
        peak: peak.map(|(at, curvature)| CombPeakView {
            at: at.into(),
            curvature,
        }),
    }
}

/// The curvature combs of edges, faces, entities of sketches and construction curves of `state`: an edge along its curve
/// ([`pm_analysis::AnalysisEdgeRef::comb`]), a face along its parameter lines
/// ([`pm_analysis::AnalysisFaceRef::isoline_combs`]), an entity of a sketch along its curve carried into the world,
/// a construction curve along each of its pieces; a point of a sketch or of a construction curve, or an entity that is
/// degenerate where it was solved, has no teeth. An entity or a point of the
/// sketch `open` that is being edited is taken from it as it is now, before `state` holds it.
///
/// # Errors
/// [`Refusal::BadRequest`] for a density outside 1 to [`COMB_MAX_DENSITY`], a number of lines outside 1 to
/// [`COMB_MAX_LINES`], a number the session never gave, or an object that is no edge, face, entity of a sketch or
/// construction curve of `state`; [`Refusal::Inspect`] with a face whose lines do not meet its boundary in a way that can be found.
///
/// # Cost
/// One evaluation with second derivatives per tooth; per line of a face its crossings with the boundary.
#[allow(
    clippy::too_many_arguments,
    reason = "the state and the open sketch, the objects, the three settings of the comb, the names and the envelope"
)]
pub fn comb_views(
    state: &State,
    open: Option<(&Sketch, SketchPlace<'_>)>,
    objects: &[NameId],
    density: u32,
    lines: u32,
    directions: IsolineDirections,
    names: &NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<Vec<CombView>, Refusal> {
    if !(1..=COMB_MAX_DENSITY).contains(&density) || !(1..=COMB_MAX_LINES).contains(&lines) {
        return Err(Refusal::BadRequest(format!(
            "a comb takes 1 to {COMB_MAX_DENSITY} teeth and 1 to {COMB_MAX_LINES} lines, got {density} and {lines}"
        )));
    }
    let axes: &[ParameterAxis] = match directions {
        IsolineDirections::U => &[ParameterAxis::U],
        IsolineDirections::V => &[ParameterAxis::V],
        IsolineDirections::Both => &[ParameterAxis::U, ParameterAxis::V],
    };
    let (density, lines) = (density as usize, lines as usize);
    let world = state.world();
    let mut combs = Vec::with_capacity(objects.len());
    for &id in objects {
        let name = known(id, names)?;
        let in_open = open.and_then(|(sketch, place)| sketch.object(&name).ok().map(|object| (sketch, place, object)));
        let runs = match (in_open, state.locate(&name)) {
            (Some((sketch, place, SketchObject::Entity(entity))), _) => entity_comb(sketch, place, entity, density),
            (Some(_), _) => Vec::new(),
            (None, Some(Located::Edge(e))) => world.edge(e).comb(density),
            (None, Some(Located::Face(f))) => {
                let mut runs = Vec::new();
                for chart in world.face(f).model_face().charts() {
                    runs.extend(
                        chart
                            .isoline_combs(axes, lines, density)
                            .map_err(|_| Refusal::Inspect {
                                object: name.clone(),
                                error: InspectError::Crossings,
                            })?,
                    );
                }
                runs
            }
            (None, Some(Located::SketchEntity(i, entity))) => {
                let entry = state.sketch_at(i);
                entity_comb(&entry.sketch, entry.place(), entity, density)
            }
            (None, Some(Located::Curve(c))) => state
                .curve_at(c)
                .chain()
                .pieces()
                .iter()
                .flat_map(|piece| piece.curve.comb(piece.t0, piece.t1, density))
                .collect(),
            (None, Some(Located::SketchPoint(..) | Located::CurvePoint(..))) => Vec::new(),
            _ => {
                return Err(Refusal::BadRequest(format!(
                    "{} is no edge, face, entity of a sketch or construction curve of the state shown",
                    name.to_text()
                )));
            }
        };
        combs.push(comb_view(id, &runs, writer));
    }
    Ok(combs)
}

/// The comb of the entity `entity` of `sketch` along its curve carried into the world by its place `place`
/// ([`SketchPlace::curve_in_space`]), `density` teeth per piece in space; none for a point, which has no curvature,
/// for an entity that is degenerate where it was solved, which has no curve, and where its image on the Faces of a
/// Surface Sketch cannot be formed.
fn entity_comb(sketch: &Sketch, place: SketchPlace<'_>, entity: EntityId, density: usize) -> Vec<Vec<CombTooth>> {
    let Ok(Some(curve)) = sketch.entity_curve(entity) else {
        return Vec::new();
    };
    let on_faces = sketch.entity(entity).geometry.curve_on_faces();
    place
        .curve_in_space(&curve.curve, on_faces, curve.t0, curve.t1)
        .unwrap_or_default()
        .into_iter()
        .flat_map(|(piece, t0, t1)| piece.comb(t0, t1, density))
        .collect()
}

/// The charts in the triangle order of the model meshes. Each range belongs to
/// exactly one model Face and the ranges partition the chart list.
struct MeshedFaces<'a> {
    charts: Vec<Meshed<'a>>,
    regions: Vec<(Name, std::ops::Range<usize>)>,
}

/// The shown meshes of the requested Faces, or all Faces for an empty selection.
/// Rejects missing meshes or names outside the state.
fn meshed_faces<'a>(
    state: &'a State,
    held: Option<&'a Tessellation>,
    faces: &[NameId],
    names: &NameTable,
    body: Option<pm_topology::BodyId>,
) -> Result<MeshedFaces<'a>, Refusal> {
    let tessellation = held.ok_or(Refusal::WrongState("ViewHeld"))?;
    let world = state.world();
    let mut chosen = BTreeSet::new();
    for &id in faces {
        let name = known(id, names)?;
        let Some(Located::Face(f)) = state.locate(&name) else {
            return Err(Refusal::BadRequest(format!(
                "{} is no face of the state shown",
                name.to_text()
            )));
        };
        chosen.insert(f);
    }
    let mut result = MeshedFaces {
        charts: Vec::new(),
        regions: Vec::new(),
    };
    for &b in state.bodies().iter().filter(|&&b| body.is_none_or(|id| id == b)) {
        for region in world.body(b).model_faces() {
            if !chosen.is_empty() && !region.charts().any(|chart| chosen.contains(&chart.id())) {
                continue;
            }
            let start = result.charts.len();
            result.charts.extend(region.charts().map(|chart| {
                let mesh = tessellation
                    .face(chart.id())
                    .expect("the tessellation covers every chart");
                (chart, mesh.as_ref())
            }));
            result.regions.push((region.name(), start..result.charts.len()));
        }
    }
    Ok(result)
}

/// Concatenates lattice samples in the triangle order of each model Face.
fn face_values<const N: usize>(
    faces: &MeshedFaces<'_>,
    lattices: &[ValueLattice<N>],
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Vec<FaceValuesView> {
    faces
        .regions
        .iter()
        .map(|(name, range)| {
            let parts = &lattices[range.clone()];
            let levels: Vec<_> = parts.iter().flat_map(|p| p.levels.iter().copied()).collect();
            let values: Vec<_> = parts
                .iter()
                .flat_map(|p| p.values.as_flattened().iter().copied())
                .collect();
            FaceValuesView {
                face: names.id(name),
                levels: writer.push_u8(&levels),
                values: writer.push_f32(&single(&values)),
            }
        })
        .collect()
}

/// The scale of colours `scale` of a request.
///
/// # Errors
/// [`Refusal::BadRequest`] unless its range is finite and rises.
fn curvature_scale(scale: CurvatureScaleView) -> Result<CurvatureScale, Refusal> {
    let quantity = match scale.quantity {
        CurvatureQuantityView::Gaussian => CurvatureQuantity::Gaussian,
        CurvatureQuantityView::Mean => CurvatureQuantity::Mean,
        CurvatureQuantityView::Max => CurvatureQuantity::Max,
        CurvatureQuantityView::Min => CurvatureQuantity::Min,
        CurvatureQuantityView::Radius => CurvatureQuantity::Radius,
    };
    CurvatureScale::new(quantity, scale.range).ok_or_else(|| {
        Refusal::BadRequest(format!(
            "the range of a curvature map is finite and rises, got {:?}",
            scale.range
        ))
    })
}

/// The principal curvatures over the meshes the UI holds of the faces of `state` (all of them where `faces` is empty),
/// with their automatic ranges, dense enough for these and for `scale` ([`CurvatureMap::of`]).
///
/// # Errors
/// [`Refusal::WrongState`] with `ViewHeld` if the UI holds no meshes of this state (`held` is none);
/// [`Refusal::BadRequest`] for a number the session never gave, a name that is no face of `state`, or a range of
/// `scale` that is not finite or does not rise.
///
/// # Cost
/// That of [`CurvatureMap::of`] and the copy of the values into the envelope, 8 bytes each and one per triangle.
pub fn curvature_map_view(
    state: &State,
    held: Option<&Tessellation>,
    faces: &[NameId],
    scale: Option<CurvatureScaleView>,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<CurvatureMapView, Refusal> {
    let faces = meshed_faces(state, held, faces, names, None)?;
    let map = CurvatureMap::of(&faces.charts, scale.map(curvature_scale).transpose()?);
    Ok(CurvatureMapView {
        faces: face_values(&faces, &map.faces, names, writer),
        ranges: CurvatureRangesView {
            gaussian: map.ranges.gaussian,
            mean: map.ranges.mean,
            max: map.ranges.max,
            min: map.ranges.min,
            radius: map.ranges.radius,
        },
        flat: CURVATURE_FLAT,
    })
}

/// Samples both structural quantities on the same display lattice, without changing the model.
///
/// # Preconditions
/// The Body of the report is live and unchanged in the shown state.
///
/// # Errors
/// A view that has no tessellation yet.
pub(crate) fn optimization_map_view(
    state: &State,
    held: Option<&Tessellation>,
    report: &pm_features::optimization::OptimizationReport,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<Vec<FaceValuesView>, Refusal> {
    let faces = meshed_faces(state, held, &[], names, Some(report.body))?;
    let fields = &report.solution.fields;
    let lattices = ValueLattice::of_field(&faces.charts, fields.pitch / 2.0, |p| {
        let sample = fields.at(p);
        [sample.stress, sample.displacement]
    });
    Ok(face_values(&faces, &lattices, names, writer))
}

/// The normals over the meshes the UI holds of the faces of `state` (all of them where `faces` is empty)
/// ([`NormalMap::of`]).
///
/// # Errors
/// As for [`curvature_map_view`], without those of a scale.
///
/// # Cost
/// That of [`NormalMap::of`] and the copy of the values into the envelope, 12 bytes each and one per triangle.
pub fn normal_map_view(
    state: &State,
    held: Option<&Tessellation>,
    faces: &[NameId],
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<NormalMapView, Refusal> {
    let faces = meshed_faces(state, held, faces, names, None)?;
    let map = NormalMap::of(&faces.charts);
    Ok(NormalMapView {
        faces: face_values(&faces, &map.faces, names, writer),
    })
}

/// The principal curvatures of the face `face` of `state` at the point of it nearest to `point`.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave, a name that is no face of `state`, or a point that is
/// not finite; [`Refusal::Inspect`] with `Curvature` where the surface is singular all around the point.
///
/// # Cost
/// A projection onto the surface of the face and one evaluation of its second derivatives.
pub fn curvature_at_view(
    state: &State,
    face: NameId,
    point: [f64; 3],
    names: &NameTable,
) -> Result<CurvatureAtView, Refusal> {
    let name = known(face, names)?;
    let Some(Located::Face(f)) = state.locate(&name) else {
        return Err(Refusal::BadRequest(format!(
            "{} is no face of the state shown",
            name.to_text()
        )));
    };
    if !point.iter().all(|c| c.is_finite()) {
        return Err(Refusal::BadRequest(format!("a point is finite, got {point:?}")));
    }
    let face = state.world().face(f);
    let point = Vec3::from(point);
    let at = if name.subd_seed().is_some() {
        face.model_face().curvature_near(point)
    } else {
        face.curvature_near(point)
    };
    let (foot, curvature) = at.ok_or(Refusal::Inspect {
        object: name.clone(),
        error: InspectError::Curvature,
    })?;
    Ok(CurvatureAtView {
        point: foot.into(),
        k1: curvature.k1,
        k2: curvature.k2,
        d1: curvature.d1.into(),
        d2: curvature.d2.into(),
        gaussian: curvature.gaussian(),
        mean: curvature.mean(),
    })
}
