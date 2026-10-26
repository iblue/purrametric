//! The sketch on the wire: the one place where operations of the protocol become edits of the kernel's sketch, and
//! where a sketch becomes a [`SketchView`] (the open sketch) or a [`SketchDisplay`] (a solved sketch in a model view).
//!
//! Curves are drawn as polylines from the sampling of the geometric algorithms ([`GeometricAlgorithmsCurve::sample`]),
//! areas as the constrained Delaunay triangulation of those polylines ([`Triangulation`]); both at the display
//! quality of the session ([`DISPLAY_CHORD`], [`DISPLAY_ANGLE`]).

use pm_features::SketchEntry;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Polygon, Triangulation};
use pm_geometry::{CurveEval, Frame};
use pm_naming::Name;
use pm_numerics::{Vec2, Vec3};
use pm_protocol::EnvelopeWriter;
use pm_protocol::NameId;
use pm_protocol::model::{SketchCurveView, SketchDisplay};
use pm_protocol::sketch::{
    ConstraintSpec, DimensionCandidate, DimensionGeometryView, DimensionView, EntitySpec, FrameView, RegionView,
    SketchConstraintView, SketchEntityView, SketchOp, SketchPointView, SketchRef as WireRef, SketchView,
};
use pm_sketch::{
    ArcEntity, CircleEntity, Constraint, DimensionGeometry, EntityGeometry, EntityId, GeometricConstraint as G,
    LineEntity, MeasuredDimension, PointEntity, Region, Sketch, SketchEdit, SketchLoop, SketchRef,
    ValueConstraint as V,
};

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// The edits of a batch of operations, with the names of the request resolved.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session did not give, a reference to an object of a later operation or of
/// an operation that creates nothing, and a reference to a second object of an operation that creates one. Whether a
/// reference to a piece of a split or trim exists only the sketch knows; it requires it.
///
/// # Cost
/// O(operations) lookups.
pub fn sketch_edits(ops: &[SketchOp], names: &NameTable) -> Result<Vec<SketchEdit>, Refusal> {
    let mut edits = Vec::with_capacity(ops.len());
    for (at, op) in ops.iter().enumerate() {
        let r = |reference: &WireRef| sketch_ref(reference, at, ops, names);
        edits.push(match op {
            SketchOp::AddPoint { position } => SketchEdit::AddPoint {
                position: vector(*position),
            },
            SketchOp::AddEntity { geometry, construction } => SketchEdit::AddEntity {
                geometry: entity_of(geometry, r)?,
                construction: *construction,
            },
            SketchOp::AddConstraint { constraint } => SketchEdit::AddConstraint {
                constraint: constraint_of(constraint, r)?,
            },
            SketchOp::RemoveConstraint { constraint } => SketchEdit::RemoveConstraint {
                constraint: r(constraint)?,
            },
            SketchOp::RemoveEntity { entity } => SketchEdit::RemoveEntity { entity: r(entity)? },
            SketchOp::MergePoints { keep, remove } => SketchEdit::MergePoints {
                keep: r(keep)?,
                remove: r(remove)?,
            },
            SketchOp::Split { entity, at } => SketchEdit::Split {
                entity: r(entity)?,
                at: r(at)?,
            },
            SketchOp::Trim { entity, pick } => SketchEdit::Trim {
                entity: r(entity)?,
                pick: vector(*pick),
            },
            SketchOp::Extend { entity, end, target } => SketchEdit::Extend {
                entity: r(entity)?,
                end: r(end)?,
                target: r(target)?,
            },
            SketchOp::SetValue { constraint, value } => SketchEdit::SetValue {
                constraint: r(constraint)?,
                value: *value,
            },
            SketchOp::SetLabel { constraint, label } => {
                if !label.iter().all(|c| c.is_finite()) {
                    return Err(Refusal::BadRequest(format!("a label at {label:?}")));
                }
                SketchEdit::SetLabel {
                    constraint: r(constraint)?,
                    label: Vec2::new(label[0], label[1]),
                }
            }
        });
    }
    Ok(edits)
}

/// The wire form of a dimension as the sketch measures it, with the offset of its label, if placed.
pub fn dimension_view(measured: &MeasuredDimension, label: Option<Vec2>) -> DimensionView {
    let xy = |v: Vec2| [v.x, v.y];
    let geometry = match measured.geometry {
        DimensionGeometry::Linear { a, b, axis } => DimensionGeometryView::Linear {
            a: xy(a),
            b: xy(b),
            axis: axis.map(xy),
        },
        DimensionGeometry::Radial {
            center,
            radius,
            diameter,
        } => DimensionGeometryView::Radial {
            center: xy(center),
            radius,
            diameter,
        },
        DimensionGeometry::Angular { vertex, from, sweep } => DimensionGeometryView::Angular {
            vertex: xy(vertex),
            from: xy(from),
            sweep,
        },
    };
    DimensionView {
        value: measured.value,
        geometry,
        anchor: xy(measured.geometry.anchor()),
        label: label.map(xy),
    }
}

/// The dimensions a selection of the open sketch allows, measured, on the session's names.
///
/// # Errors
/// [`Refusal::BadRequest`] for a name the session never gave or of no object of the sketch.
///
/// # Cost
/// O(1) per candidate.
pub fn dimension_candidates(
    sketch: &Sketch,
    picks: &[NameId],
    names: &mut NameTable,
) -> Result<Vec<DimensionCandidate>, Refusal> {
    let picked = picks.iter().map(|&p| known(p, names)).collect::<Result<Vec<_>, _>>()?;
    let candidates = sketch
        .dimension_candidates(&picked)
        .map_err(|e| Refusal::BadRequest(format!("a pick of no object of the sketch: {e:?}")))?;
    Ok(candidates
        .iter()
        .map(|c| DimensionCandidate {
            constraint: constraint_spec(&c.constraint, |n| names.id(n))
                .expect("the protocol expresses every dimension"),
            dimension: dimension_view(&c.measured, None),
        })
        .collect())
}

/// How many objects an operation creates, if that is known before the sketch applies it: one for the additions and
/// for `Extend` (the constraint on the target), none for the operations that only change or remove; `Split` and
/// `Trim` create as many pieces, points and constraints as the geometry gives.
fn creates(op: &SketchOp) -> Option<u32> {
    match op {
        SketchOp::AddPoint { .. }
        | SketchOp::AddEntity { .. }
        | SketchOp::AddConstraint { .. }
        | SketchOp::Extend { .. } => Some(1),
        SketchOp::RemoveConstraint { .. }
        | SketchOp::RemoveEntity { .. }
        | SketchOp::MergePoints { .. }
        | SketchOp::SetValue { .. }
        | SketchOp::SetLabel { .. } => Some(0),
        SketchOp::Split { .. } | SketchOp::Trim { .. } => None,
    }
}

/// The kernel's reference of a reference in operation `at` of `ops`.
fn sketch_ref(reference: &WireRef, at: usize, ops: &[SketchOp], names: &NameTable) -> Result<SketchRef, Refusal> {
    match *reference {
        WireRef::Name { name } => Ok(SketchRef::Name(known(name, names)?)),
        WireRef::Created { op, index } => {
            let earlier = usize::try_from(op).ok().filter(|&op| op < at);
            let Some(edit) = earlier else {
                return Err(Refusal::BadRequest(format!(
                    "operation {at} refers to operation {op}, which is not earlier"
                )));
            };
            if creates(&ops[edit]).is_some_and(|count| index >= count) {
                return Err(Refusal::BadRequest(format!(
                    "operation {at} refers to object {index} of operation {op}, which creates fewer"
                )));
            }
            Ok(SketchRef::Created {
                edit,
                index: index as usize,
            })
        }
    }
}

/// The name with this number.
///
/// # Errors
/// [`Refusal::BadRequest`] if the session did not give it.
pub fn known(id: NameId, names: &NameTable) -> Result<Name, Refusal> {
    names
        .name(id)
        .cloned()
        .ok_or_else(|| Refusal::BadRequest(format!("the session has no name {}", id.0)))
}

/// A position of the wire as a vector.
fn vector(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// A vector as a position of the wire.
fn position(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The kernel's geometry of an entity of the wire, with `r` translating each reference to a point.
fn entity_of<R, Q, X>(spec: &EntitySpec<R>, mut r: impl FnMut(&R) -> Result<Q, X>) -> Result<EntityGeometry<Q>, X> {
    Ok(match spec {
        EntitySpec::Point { point } => EntityGeometry::Point(PointEntity { point: r(point)? }),
        EntitySpec::Line { start, end } => EntityGeometry::Line(LineEntity {
            start: r(start)?,
            end: r(end)?,
        }),
        EntitySpec::Circle { center, radius } => EntityGeometry::Circle(CircleEntity {
            center: r(center)?,
            radius: *radius,
        }),
        EntitySpec::Arc {
            center,
            start,
            mid,
            end,
        } => EntityGeometry::Arc(ArcEntity {
            center: r(center)?,
            start: r(start)?,
            mid: r(mid)?,
            end: r(end)?,
        }),
    })
}

/// The wire form of the geometry of an entity, with `r` translating each point.
fn entity_spec<Q, R>(geometry: &EntityGeometry<Q>, mut r: impl FnMut(&Q) -> R) -> EntitySpec<R> {
    match geometry {
        EntityGeometry::Point(p) => EntitySpec::Point { point: r(&p.point) },
        EntityGeometry::Line(l) => EntitySpec::Line {
            start: r(&l.start),
            end: r(&l.end),
        },
        EntityGeometry::Circle(c) => EntitySpec::Circle {
            center: r(&c.center),
            radius: c.radius,
        },
        EntityGeometry::Arc(a) => EntitySpec::Arc {
            center: r(&a.center),
            start: r(&a.start),
            mid: r(&a.mid),
            end: r(&a.end),
        },
    }
}

/// The kernel's constraint of a constraint of the wire, with `r` translating each reference to a point or entity.
fn constraint_of<R, Q: Clone, X>(
    spec: &ConstraintSpec<R>,
    mut r: impl FnMut(&R) -> Result<Q, X>,
) -> Result<Constraint<Q, Q>, X> {
    use ConstraintSpec as S;
    Ok(match spec {
        S::HorizontalLine { line } => Constraint::Geometric(G::HorizontalLine { line: r(line)? }),
        S::HorizontalPoints { a, b } => Constraint::Geometric(G::HorizontalPoints { a: r(a)?, b: r(b)? }),
        S::VerticalLine { line } => Constraint::Geometric(G::VerticalLine { line: r(line)? }),
        S::VerticalPoints { a, b } => Constraint::Geometric(G::VerticalPoints { a: r(a)?, b: r(b)? }),
        S::Parallel { line_a, line_b } => Constraint::Geometric(G::Parallel {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::Perpendicular { line_a, line_b } => Constraint::Geometric(G::Perpendicular {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::Collinear { line_a, line_b } => Constraint::Geometric(G::Collinear {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::Tangent { curve_a, curve_b } => Constraint::Geometric(G::Tangent {
            curve_a: r(curve_a)?,
            curve_b: r(curve_b)?,
        }),
        S::Concentric { a, b } => Constraint::Geometric(G::Concentric { a: r(a)?, b: r(b)? }),
        S::EqualLength { line_a, line_b } => Constraint::Geometric(G::EqualLength {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
        }),
        S::EqualRadius { a, b } => Constraint::Geometric(G::EqualRadius { a: r(a)?, b: r(b)? }),
        S::Midpoint { point, line } => Constraint::Geometric(G::Midpoint {
            point: r(point)?,
            line: r(line)?,
        }),
        S::Symmetric { a, b, line } => Constraint::Geometric(G::Symmetric {
            a: r(a)?,
            b: r(b)?,
            line: r(line)?,
        }),
        S::PointOnCurve { point, curve } => Constraint::Geometric(G::PointOnCurve {
            point: r(point)?,
            curve: r(curve)?,
        }),
        S::Fix { point } => Constraint::Geometric(G::Fix { point: r(point)? }),
        S::PointPointDistance { a, b, value } => Constraint::Value(V::PointPointDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::PointLineDistance { point, line, value } => Constraint::Value(V::PointLineDistance {
            point: r(point)?,
            line: r(line)?,
            value: *value,
        }),
        S::LineLineDistance { line_a, line_b, value } => Constraint::Value(V::LineLineDistance {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
            value: *value,
        }),
        S::HorizontalDistance { a, b, value } => Constraint::Value(V::HorizontalDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::VerticalDistance { a, b, value } => Constraint::Value(V::VerticalDistance {
            a: r(a)?,
            b: r(b)?,
            value: *value,
        }),
        S::Angle {
            line_a,
            line_b,
            value,
            supplementary,
        } => Constraint::Value(V::Angle {
            line_a: r(line_a)?,
            line_b: r(line_b)?,
            value: *value,
            supplementary: *supplementary,
        }),
        S::Radius { circle, value } => Constraint::Value(V::Radius {
            circle: r(circle)?,
            value: *value,
        }),
        S::Diameter { circle, value } => Constraint::Value(V::Diameter {
            circle: r(circle)?,
            value: *value,
        }),
        S::ArcAngle { arc, value } => Constraint::Value(V::ArcAngle {
            arc: r(arc)?,
            value: *value,
        }),
    })
}

/// The wire form of a constraint, with `r` translating each point and entity; empty for the constraints the protocol
/// has no variant for (curvature continuity and G3, which the UI cannot create).
pub fn constraint_spec<Q, R>(constraint: &Constraint<Q, Q>, mut r: impl FnMut(&Q) -> R) -> Option<ConstraintSpec<R>> {
    use ConstraintSpec as S;
    Some(match constraint {
        Constraint::Geometric(g) => match g {
            G::HorizontalLine { line } => S::HorizontalLine { line: r(line) },
            G::HorizontalPoints { a, b } => S::HorizontalPoints { a: r(a), b: r(b) },
            G::VerticalLine { line } => S::VerticalLine { line: r(line) },
            G::VerticalPoints { a, b } => S::VerticalPoints { a: r(a), b: r(b) },
            G::Parallel { line_a, line_b } => S::Parallel {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Perpendicular { line_a, line_b } => S::Perpendicular {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Collinear { line_a, line_b } => S::Collinear {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::Tangent { curve_a, curve_b } => S::Tangent {
                curve_a: r(curve_a),
                curve_b: r(curve_b),
            },
            G::CurvatureContinuous { .. } | G::G3 { .. } => return None,
            G::Concentric { a, b } => S::Concentric { a: r(a), b: r(b) },
            G::EqualLength { line_a, line_b } => S::EqualLength {
                line_a: r(line_a),
                line_b: r(line_b),
            },
            G::EqualRadius { a, b } => S::EqualRadius { a: r(a), b: r(b) },
            G::Midpoint { point, line } => S::Midpoint {
                point: r(point),
                line: r(line),
            },
            G::Symmetric { a, b, line } => S::Symmetric {
                a: r(a),
                b: r(b),
                line: r(line),
            },
            G::PointOnCurve { point, curve } => S::PointOnCurve {
                point: r(point),
                curve: r(curve),
            },
            G::Fix { point } => S::Fix { point: r(point) },
        },
        Constraint::Value(v) => match v {
            V::PointPointDistance { a, b, value } => S::PointPointDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::PointLineDistance { point, line, value } => S::PointLineDistance {
                point: r(point),
                line: r(line),
                value: *value,
            },
            V::LineLineDistance { line_a, line_b, value } => S::LineLineDistance {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
            },
            V::HorizontalDistance { a, b, value } => S::HorizontalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::VerticalDistance { a, b, value } => S::VerticalDistance {
                a: r(a),
                b: r(b),
                value: *value,
            },
            V::Angle {
                line_a,
                line_b,
                value,
                supplementary,
            } => S::Angle {
                line_a: r(line_a),
                line_b: r(line_b),
                value: *value,
                supplementary: *supplementary,
            },
            V::Radius { circle, value } => S::Radius {
                circle: r(circle),
                value: *value,
            },
            V::Diameter { circle, value } => S::Diameter {
                circle: r(circle),
                value: *value,
            },
            V::ArcAngle { arc, value } => S::ArcAngle {
                arc: r(arc),
                value: *value,
            },
        },
    })
}

/// The name of the first constraint of the sketch the protocol cannot express (see [`constraint_spec`]), if any.
///
/// # Cost
/// O(constraints).
pub fn inexpressible(sketch: &Sketch) -> Option<Name> {
    sketch
        .constraints()
        .find(|&(id, _)| constraint_spec(&sketch.named_constraint(id), |_| ()).is_none())
        .map(|(_, c)| c.name.clone())
}

/// The wire form of a frame.
pub fn frame_view(frame: &Frame) -> FrameView {
    FrameView {
        origin: position(frame.origin()),
        x: position(frame.x()),
        y: position(frame.y()),
        z: position(frame.z()),
    }
}

/// What a request on the open sketch reports with its view.
#[derive(Clone, Copy, Debug)]
pub struct SketchViewParts<'a> {
    /// The sketch feature.
    pub feature: NameId,
    /// The names the request created, per operation.
    pub created: &'a [Vec<Name>],
    /// Whether to send the regions: not while dragging, where the shape changes with every step.
    pub regions: bool,
    /// Whether the sketch's history has a step back.
    pub can_undo: bool,
    /// Whether the sketch's history has a step forward.
    pub can_redo: bool,
}

/// The open sketch as the UI draws it, in the sketch's coordinates. `conflicting` is always empty: the kernel refuses
/// an operation whose constraints contradict each other, so a sketch of the session never has such constraints.
///
/// # Preconditions
/// The protocol can express every constraint of the sketch ([`inexpressible`] is empty); the session refuses to open
/// a part with a sketch that has others.
///
/// # Cost
/// O(objects) plus the sampling of every entity and, with regions, the regions and their triangulation.
pub fn sketch_view(
    sketch: &Sketch,
    parts: SketchViewParts<'_>,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> SketchView {
    let analysis = sketch.analysis();
    let points = sketch
        .points()
        .map(|(_, p)| SketchPointView {
            name: names.id(&p.name),
            position: position(p.position),
            defined: analysis.is_determined(&p.name),
        })
        .collect();
    let entities = sketch
        .entities()
        .map(|(id, e)| SketchEntityView {
            name: names.id(&e.name),
            geometry: entity_spec(&sketch.named_geometry(id), |p| names.id(p)),
            construction: e.construction,
            defined: analysis.is_determined(&e.name),
            polyline: writer.push_f32(&flat(&entity_polyline(sketch, id), None)),
        })
        .collect();
    let constraints = sketch
        .constraints()
        .map(|(id, c)| SketchConstraintView {
            name: names.id(&c.name),
            constraint: constraint_spec(&sketch.named_constraint(id), |n| names.id(n))
                .expect("the protocol expresses every constraint of a sketch of the session"),
            dimension: sketch.measure(id).map(|m| dimension_view(&m, c.label)),
        })
        .collect();
    // Regions that cannot be formed (e.g. curves touching to second order) leave no area a feature could use.
    let regions = match (parts.regions, sketch.regions()) {
        (true, Ok(regions)) => regions.iter().map(|r| region_view(r, None, names, writer)).collect(),
        _ => Vec::new(),
    };
    SketchView {
        feature: parts.feature,
        frame: frame_view(sketch.frame()),
        points,
        origin: names.id(&sketch.point(sketch.origin()).name),
        entities,
        constraints,
        regions,
        created: parts.created.iter().map(|c| names.ids(c)).collect(),
        conflicting: Vec::new(),
        can_undo: parts.can_undo,
        can_redo: parts.can_redo,
    }
}

/// A solved sketch of a state as a model view shows it, in world coordinates: the entities that are not
/// construction geometry as polylines, and the regions.
///
/// # Cost
/// The sampling of every entity and the triangulation of every region.
pub fn sketch_display(entry: &SketchEntry, names: &mut NameTable, writer: &mut EnvelopeWriter) -> SketchDisplay {
    let sketch = &entry.sketch;
    let frame = sketch.frame();
    let curves = sketch
        .entities()
        .filter(|(_, e)| !e.construction)
        .map(|(id, e)| SketchCurveView {
            entity: names.id(&e.name),
            polyline: writer.push_f32(&flat(&entity_polyline(sketch, id), Some(frame))),
        })
        .collect();
    SketchDisplay {
        feature: names.id(&entry.name),
        frame: frame_view(frame),
        curves,
        regions: entry
            .regions
            .iter()
            .map(|r| region_view(r, Some(frame), names, writer))
            .collect(),
    }
}

/// Points along an entity in the sketch's coordinates: its curve sampled at the display quality; the point of a
/// point entity; for an entity without a valid curve at its solved position (degenerate) its points, which is what
/// is left of it to see.
fn entity_polyline(sketch: &Sketch, id: EntityId) -> Vec<Vec3> {
    let points = || {
        sketch
            .entity(id)
            .geometry
            .points()
            .into_iter()
            .map(|p| sketch.point(p).position)
            .collect()
    };
    match sketch.entity_curve(id) {
        Ok(Some(c)) => c
            .curve
            .sample(c.t0, c.t1, DISPLAY_CHORD, Some(DISPLAY_ANGLE))
            .into_iter()
            .map(|t| c.curve.eval(t))
            .collect(),
        Ok(None) | Err(_) => points(),
    }
}

/// A region as triangles: in world coordinates with `frame`, in the sketch's otherwise.
fn region_view(
    region: &Region,
    frame: Option<&Frame>,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> RegionView {
    let (points, triangles) = region_mesh(region);
    RegionView {
        name: names.id(&region.name),
        positions: writer.push_f32(&flat(&points, frame)),
        triangles: writer.push_u32(&triangles),
    }
}

/// The triangulation of a region in the sketch's coordinates: its loops sampled at the display quality, each corner
/// taken bit for bit from the loop so that consecutive segments meet exactly, then triangulated with the loops as
/// boundary. Returns the points and three indices per triangle, counterclockwise seen from +z.
///
/// # Preconditions
/// The sampled loops do not cross: the loops of a region touch only at nodes, and a chord of the display quality
/// stays within the region except on curves closer than it, which the regions' minimum distance rules out.
///
/// # Cost
/// The sampling of every segment and the triangulation, O(n^1.5) for n points.
pub fn region_mesh(region: &Region) -> (Vec<Vec3>, Vec<u32>) {
    let polygons: Vec<Polygon> = region.loops.iter().map(loop_polygon).collect();
    let triangulation = Triangulation::new(&polygons).expect("the sampled loops of a region do not cross");
    let points = triangulation
        .points()
        .iter()
        .map(|p| Vec3::new(p.x, p.y, 0.0))
        .collect();
    let triangles = triangulation
        .triangles()
        .flat_map(|t| triangulation.corners(t))
        .collect();
    (points, triangles)
}

/// The polygon of a loop: per segment its sampled points in the direction of travel without the last one, which is
/// the start of the next segment; the first point of each segment is its corner.
fn loop_polygon(lp: &SketchLoop) -> Polygon {
    let mut points = Vec::new();
    for (i, segment) in lp.segments.iter().enumerate() {
        let mut parameters = segment
            .curve
            .sample(segment.t0, segment.t1, DISPLAY_CHORD, Some(DISPLAY_ANGLE));
        if segment.reversed {
            parameters.reverse();
        }
        parameters.pop();
        for (k, &t) in parameters.iter().enumerate() {
            let p = match lp.corners.get(i) {
                Some(&corner) if k == 0 => corner,
                _ => segment.curve.eval(t),
            };
            points.push(Vec2::new(p.x, p.y));
        }
    }
    let splittable = vec![false; points.len()];
    Polygon { points, splittable }
}

/// Points as `x, y, z` per point in `f32`, carried into the world by `frame` if given.
pub fn flat(points: &[Vec3], frame: Option<&Frame>) -> Vec<f32> {
    let mut out = Vec::with_capacity(points.len() * 3);
    for &p in points {
        let p = frame.map_or(p, |f| f.global(p));
        out.extend([p.x as f32, p.y as f32, p.z as f32]);
    }
    out
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_sketch::GeometricConstraint;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn square(size: f64) -> Sketch {
        let created = |edit| pm_sketch::SketchRef::Created { edit, index: 0 };
        let corners = [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)];
        let mut edits: Vec<SketchEdit> = corners
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        for i in 0..4 {
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(i),
                    end: created((i + 1) % 4),
                }),
                construction: false,
            });
        }
        Sketch::new(Name::numbered(None, Token::Sketch, 1), frame())
            .edit(&edits)
            .expect("solves")
            .0
    }

    #[test]
    fn a_square_region_is_two_triangles_on_its_corners() {
        let sketch = square(10.0);
        let regions = sketch.regions().expect("regions");
        assert_eq!(regions.len(), 1);
        let (points, triangles) = region_mesh(&regions[0]);
        assert_eq!(points.len(), 4);
        assert_eq!(triangles.len(), 6);
        let area: f64 = triangles
            .chunks(3)
            .map(|t| {
                let (a, b, c) = (points[t[0] as usize], points[t[1] as usize], points[t[2] as usize]);
                (b - a).cross(c - a).z / 2.0
            })
            .sum();
        assert!((area - 100.0).abs() < 1e-9, "area {area}");
    }

    #[test]
    fn a_circle_region_is_sampled_within_the_chord() {
        let (sketch, _) = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame())
            .edit(&[
                SketchEdit::AddPoint { position: Vec3::ZERO },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Circle(CircleEntity {
                        center: pm_sketch::SketchRef::Created { edit: 0, index: 0 },
                        radius: 5.0,
                    }),
                    construction: false,
                },
            ])
            .expect("solves");
        let regions = sketch.regions().expect("regions");
        let (points, triangles) = region_mesh(&regions[0]);
        assert!(points.len() > 8);
        assert_eq!(triangles.len(), (points.len() - 2) * 3);
        for p in &points {
            let r = p.length();
            assert!((5.0 - DISPLAY_CHORD..=5.0 + 1e-12).contains(&r), "r {r}");
        }
    }

    #[test]
    fn a_line_is_drawn_by_its_ends_and_a_point_by_itself() {
        let sketch = square(10.0);
        let (line, _) = sketch.entities().next().expect("a line");
        assert_eq!(
            entity_polyline(&sketch, line),
            vec![Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)]
        );
    }

    #[test]
    fn references_to_earlier_operations_are_checked() {
        let names = NameTable::new();
        let line = |start, end| SketchOp::AddEntity {
            geometry: EntitySpec::Line { start, end },
            construction: false,
        };
        let point = SketchOp::AddPoint { position: [0.0; 3] };
        let created = |op, index| WireRef::Created { op, index };
        assert!(
            sketch_edits(
                &[point.clone(), point.clone(), line(created(0, 0), created(1, 0))],
                &names
            )
            .is_ok()
        );
        for bad in [created(2, 0), created(0, 1)] {
            let ops = [point.clone(), point.clone(), line(bad, created(1, 0))];
            assert!(matches!(sketch_edits(&ops, &names), Err(Refusal::BadRequest(_))));
        }
        let unknown = [SketchOp::RemoveEntity {
            entity: WireRef::Name { name: NameId(9) },
        }];
        assert!(matches!(sketch_edits(&unknown, &names), Err(Refusal::BadRequest(_))));
    }

    #[test]
    fn constraints_map_both_ways_except_the_inexpressible() {
        let c: Constraint<u32, u32> = Constraint::Value(V::Angle {
            line_a: 1,
            line_b: 2,
            value: 0.5,
            supplementary: true,
        });
        let spec = constraint_spec(&c, |&n| n).expect("expressible");
        assert_eq!(constraint_of(&spec, |&n| Ok::<u32, ()>(n)), Ok(c));
        let g3: Constraint<u32, u32> = Constraint::Geometric(GeometricConstraint::G3 { curve_a: 1, curve_b: 2 });
        assert_eq!(constraint_spec(&g3, |&n| n), None);
        assert_eq!(inexpressible(&square(1.0)), None);
    }
}
