//! The X-Ray of the Evaluate tab on the wire: what the kernel holds about one face, edge or vertex, as data. The one place
//! where a surface or a curve becomes the numbers that define it ([`xray_surface`], [`xray_curve`]); nothing is
//! converted into another form, and only a NURBS has control points.

use pm_analysis::{Element, Tessellation};
use pm_arena::Id;
use pm_features::State;
use pm_geometry::{
    BallCurve, BallSize, BlendSection, Curve, CurveEval, EdgeChord, KnotVector, Law, NurbsCurve, NurbsSurface,
    ParameterAxis, Surface, Twist,
};
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_protocol::xray::{
    BandSize, ControlPointsView, EdgeJoint, KnotView, PatchCoverView, SizeRange, SplineClosure, SplineDirection,
    XrayCurve, XrayDetail, XrayLoop, XrayLoopEdge, XrayMeshSize, XrayMeshView, XraySection, XraySurface, XrayTolerance,
    XrayTwist, XrayView,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_topology::{BodyKind, EdgeRef, FaceRef, Facing, PatchCover, VertexRef};
use pm_trace::{TopologyKind, TraceObject};

use crate::debug::{MeshShape, ObjectMesh, boundary_points};
use crate::errors::Refusal;
use crate::evaluate::{known_element, surface_kind};
use crate::names::NameTable;

/// Why a name of an edge or a vertex is there: only while a feature builds are there objects without one.
const NAMED: &str = "a finished state names all its objects";

/// What the kernel holds about the face, edge or vertex `object` of `state`.
///
/// # Parameters
/// - `state`: the state the object is taken from.
/// - `shown`: the tessellation of the state whose meshes the display holds, if it holds one; an object it has no mesh
///   of is tessellated at the default quality.
/// - `object`: the object, as the session numbered its name.
/// - `mesh`: whether the mesh comes along drawn; its size always does.
/// - `names`: the names of the session, extended by those of the neighbours.
/// - `writer`: takes the control points and the drawn mesh.
///
/// # Returns
/// The view; the control points only for a face on a NURBS surface or an edge on a NURBS curve.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no face, edge or vertex of `state`.
///
/// # Preconditions
/// `shown` was made for the world of `state`.
///
/// # Cost
/// O(lanes) of a face, O(edges and their faces) at a vertex, the length of an edge; O(knots + control points) of a
/// NURBS; the copy of the mesh where it is asked for.
pub fn xray_view(
    state: &State,
    shown: Option<&Tessellation>,
    object: NameId,
    mesh: bool,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<XrayView, Refusal> {
    let (_, element) = known_element(state, object, names)?;
    let world = state.world();
    let (kind, index, detail, net) = match element {
        Element::Face(id) => {
            let face = world.face(id);
            let net = match face.surface() {
                Surface::Nurbs(surface) => Some(surface_net(surface, writer)),
                _ => None,
            };
            (TopologyKind::Face, id.index(), face_detail(face, names), net)
        }
        Element::Edge(id) => {
            let edge = world.edge(id);
            let net = match edge.curve() {
                Curve::Nurbs(curve) => Some(curve_net(curve, writer)),
                _ => None,
            };
            (TopologyKind::Edge, id.index(), edge_detail(edge, names), net)
        }
        Element::Vertex(id) => (
            TopologyKind::Vertex,
            id.index(),
            vertex_detail(world.vertex(id), names),
            None,
        ),
    };
    let indices: Vec<_> = match element {
        Element::Face(id) => world
            .face(id)
            .model_face()
            .charts()
            .map(|chart| chart.id().index())
            .collect(),
        _ => vec![index],
    };
    let mut shapes = Vec::new();
    let mut mesh_view = None;
    let (mut points, mut boundary, mut triangles, mut complete) = (0, 0, 0, true);
    for index in indices {
        let object_mesh =
            ObjectMesh::of(world, shown, TraceObject { kind, index }).expect("a Face, Edge or Vertex has a mesh");
        let size = match &object_mesh.shape {
            MeshShape::Face(chart) => {
                points += chart.points.len();
                boundary += boundary_points(chart, |edge| !world.edge(edge).is_chart_joint());
                triangles += chart.triangles.len() / 3;
                complete &= chart.complete;
                Some(XrayMeshSize::Face {
                    points: count(points),
                    boundary: count(boundary),
                    triangles: count(triangles),
                    complete,
                })
            }
            MeshShape::Edge { samples, .. } => Some(XrayMeshSize::Edge {
                samples: count(samples.len()),
            }),
            MeshShape::Vertex(_) => None,
        };
        mesh_view = size.map(|size| XrayMeshView {
            chord: object_mesh.quality.chord(),
            angle: object_mesh.quality.angle(),
            held: object_mesh.held,
            size,
        });
        if mesh {
            shapes.extend(object_mesh.drawn(writer).shapes);
        }
    }
    Ok(XrayView {
        object,
        detail,
        net,
        mesh: mesh_view,
        shapes,
    })
}

/// A count as the wire carries it.
///
/// # Preconditions
/// `n` fits into `u32`: the kernel counts its objects with 32 bits.
fn count(n: usize) -> u32 {
    u32::try_from(n).expect("the kernel counts with 32 bits")
}

/// What is known about a face.
fn face_detail(face: FaceRef<'_>, names: &mut NameTable) -> XrayDetail {
    let region = face.model_face();
    let loops = region
        .loops()
        .into_iter()
        .map(|lp| XrayLoop {
            edges: lp
                .into_iter()
                .map(|lane| XrayLoopEdge {
                    edge: names.id(lane.edge().name().expect(NAMED)),
                    neighbour: lane.partner().map(|p| names.id(&p.face().model_face().name())),
                    joint: joint(lane.edge()),
                })
                .collect(),
        })
        .collect();
    XrayDetail::Face {
        surface: xray_surface(face.surface()),
        cover: if matches!(face.surface(), Surface::Subd(_)) {
            None
        } else {
            face.patch_cover()
        }
        .map(|cover| match cover {
            PatchCover::Whole => PatchCoverView::Whole,
            PatchCover::Trimmed => PatchCoverView::Trimmed,
            PatchCover::Beyond => PatchCoverView::Beyond,
        }),
        along_normal: face.facing() == Facing::Outward,
        body: names.id(face.body().name()),
        solid: face.body().kind() == BodyKind::Solid,
        loops,
        tolerance: pm_numerics::largest_tolerance(region.charts().map(FaceRef::largest_edge_tolerance)),
    }
}

/// What is known about an edge.
fn edge_detail(edge: EdgeRef<'_>, names: &mut NameTable) -> XrayDetail {
    let vertex_names: Vec<&Name> = edge.vertices().map(|v| v.name().expect(NAMED)).collect();
    XrayDetail::Edge {
        curve: xray_curve(edge.curve()),
        range: [edge.t0(), edge.t1()],
        length: edge.curve().length(edge.t0(), edge.t1()).ok(),
        tolerance: tolerance(edge.tol(), edge.tolerance()),
        joint: joint(edge),
        faces: edge.faces().map(|f| names.id(&f.model_face().name())).collect(),
        vertices: vertex_names.into_iter().map(|name| names.id(name)).collect(),
    }
}

/// What is known about a vertex.
fn vertex_detail(vertex: VertexRef<'_>, names: &mut NameTable) -> XrayDetail {
    XrayDetail::Vertex {
        point: vertex.point().into(),
        tolerance: tolerance(vertex.tol(), vertex.tolerance()),
        edges: vertex
            .edges()
            .filter(|e| !e.is_chart_joint())
            .map(|e| names.id(e.name().expect(NAMED)))
            .collect(),
        faces: vertex
            .world()
            .model_faces_of(vertex.faces().map(|f| f.id()))
            .map(|region| names.id(&region.name()))
            .collect(),
    }
}

/// A tolerance with where it comes from: `own` that of the object itself, if it has one.
fn tolerance(own: Option<f64>, value: f64) -> XrayTolerance {
    XrayTolerance {
        value,
        own: own.is_some(),
    }
}

/// How the faces beside `edge` join.
fn joint(edge: EdgeRef<'_>) -> EdgeJoint {
    if edge.lanes().count() < 2 {
        EdgeJoint::Open
    } else if edge.is_smooth() {
        EdgeJoint::Smooth
    } else {
        EdgeJoint::Sharp
    }
}

/// `surface` with the numbers that define it.
///
/// # Cost
/// O(knots) of a NURBS and of the profiles; O(control points of the first and the last rows) to see whether it closes.
fn xray_surface(surface: &Surface) -> XraySurface {
    match surface {
        Surface::Plane(plane) => XraySurface::Plane {
            origin: plane.frame().origin().into(),
            normal: plane.frame().z().into(),
        },
        Surface::Cylinder(cylinder) => XraySurface::Cylinder {
            origin: cylinder.frame().origin().into(),
            axis: cylinder.frame().z().into(),
            radius: cylinder.radius(),
        },
        Surface::Cone(cone) => XraySurface::Cone {
            apex: cone.apex().into(),
            origin: cone.frame().origin().into(),
            axis: cone.frame().z().into(),
            half_angle: cone.half_angle(),
            radius: cone.radius(),
        },
        Surface::Sphere(sphere) => XraySurface::Sphere {
            center: sphere.frame().origin().into(),
            radius: sphere.radius(),
        },
        Surface::Torus(torus) => XraySurface::Torus {
            center: torus.frame().origin().into(),
            axis: torus.frame().z().into(),
            major: torus.major(),
            minor: torus.minor(),
        },
        Surface::Subd(chart) => XraySurface::Subd {
            vertices: count(chart.surface().positions.len()),
            polygons: count(chart.surface().cage.face_numbers.len()),
            charts: count(chart.surface().patches.len()),
        },
        Surface::Nurbs(nurbs) => XraySurface::Nurbs {
            u: direction(nurbs.u_knots(), nurbs.closes(ParameterAxis::U)),
            v: direction(nurbs.v_knots(), nurbs.closes(ParameterAxis::V)),
            rational: nurbs.is_rational(),
        },
        Surface::Extrusion(extrusion) => XraySurface::Extrusion {
            direction: extrusion.direction().into(),
            profile: Box::new(xray_curve(extrusion.profile())),
        },
        Surface::Blend(blend) => XraySurface::Blend {
            section: section(blend.section()),
        },
        Surface::Sweep(sweep) => XraySurface::Sweep {
            profile: Box::new(xray_curve(sweep.profile())),
            path: Box::new(xray_curve(sweep.spine())),
            twist: match sweep.twist() {
                Twist::Rate(rate) => XrayTwist::Rate { rate },
                Twist::Turns { turns, runs } => XrayTwist::Turns { turns, runs },
            },
        },
        Surface::Loft(loft) => XraySurface::Loft {
            sections: count(loft.sections().len()),
        },
        Surface::GuidedLoft(guided) => XraySurface::GuidedLoft {
            sections: count(guided.loft().sections().len()),
            guides: count(guided.guidance().guides().len()),
        },
        Surface::Offset(offset) => XraySurface::Offset {
            distance: offset.distance(),
            base: Box::new(xray_surface(offset.base())),
        },
    }
}

/// `curve` with the numbers that define it.
///
/// # Cost
/// O(knots) of a NURBS, otherwise O(1).
fn xray_curve(curve: &Curve) -> XrayCurve {
    match curve {
        Curve::Line(line) => XrayCurve::Line {
            origin: line.origin().into(),
            direction: line.direction().into(),
        },
        Curve::Circle(circle) => XrayCurve::Circle {
            center: circle.frame().origin().into(),
            axis: circle.frame().z().into(),
            radius: circle.radius(),
        },
        Curve::Ellipse(ellipse) => XrayCurve::Ellipse {
            center: ellipse.frame().origin().into(),
            axis: ellipse.frame().z().into(),
            direction: ellipse.frame().x().into(),
            major: ellipse.major(),
            minor: ellipse.minor(),
        },
        Curve::Nurbs(nurbs) => XrayCurve::Nurbs {
            t: direction(nurbs.knots(), nurbs.closes()),
            rational: nurbs.is_rational(),
        },
        Curve::Surface(curve) => XrayCurve::OnSurface {
            surface: surface_kind(curve.surface()),
        },
    }
}

/// The direction of a spline with the knots `knots`, whose ends are the same points if it `closes`.
fn direction(knots: &KnotVector, closes: bool) -> SplineDirection {
    let degree = knots.degree();
    let (start, end) = knots.range();
    let distinct = knots.distinct();
    let last = distinct.len() - 1;
    let knot = |(i, &(value, multiplicity)): (usize, &(f64, usize))| {
        let inner = knots.is_periodic() || (i > 0 && i < last);
        KnotView {
            value,
            multiplicity: count(multiplicity),
            continuity: if inner {
                degree.checked_sub(multiplicity).map(count)
            } else {
                None
            },
        }
    };
    SplineDirection {
        degree: count(degree),
        spans: count(knots.intervals().count()),
        count: count(knots.count()),
        closure: match (knots.is_periodic(), closes) {
            (true, _) => SplineClosure::Periodic,
            (false, true) => SplineClosure::Closed,
            (false, false) => SplineClosure::Open,
        },
        range: [start, end],
        knots: distinct.iter().enumerate().map(knot).collect(),
    }
}

/// The smallest and the largest value of a course along an edge.
fn size_range(law: &Law) -> SizeRange {
    SizeRange {
        min: law.min(),
        max: law.max(),
    }
}

/// The cross section of the band of a fillet or a chamfer.
fn section(section: &BlendSection) -> XraySection {
    match section {
        BlendSection::Ball { size, curve } => {
            let size = match size {
                BallSize::Radius(law) => BandSize::Radius {
                    radius: size_range(law),
                },
                BallSize::Width(law) => BandSize::Width { width: size_range(law) },
            };
            match curve {
                BallCurve::Arc => XraySection::Arc { size },
                BallCurve::Conic { rho } => XraySection::Conic {
                    size,
                    rho: size_range(rho),
                },
                BallCurve::Curvature { shape, g3 } => XraySection::Curvature {
                    size,
                    shape: *shape,
                    g3: *g3,
                },
            }
        }
        BlendSection::Chamfer(left, right) => XraySection::Chamfer {
            left: size_range(left),
            right: size_range(right),
        },
        BlendSection::EdgeChord(EdgeChord::Lengths([left, right])) => XraySection::ChamferLengths {
            left: *left,
            right: *right,
        },
        BlendSection::EdgeChord(EdgeChord::LengthAngle { length, angle, .. }) => XraySection::ChamferAngle {
            length: *length,
            angle: *angle,
        },
    }
}

/// The control points of a surface, written to `writer`.
fn surface_net(surface: &NurbsSurface, writer: &mut EnvelopeWriter) -> ControlPointsView {
    let (u, v) = (surface.u_knots(), surface.v_knots());
    control_points(
        [u.count(), v.count()],
        [u.is_periodic(), v.is_periodic()],
        surface.points(),
        surface.weights(),
        writer,
    )
}

/// The control points of a curve, written to `writer`. A curve that winds goes on beyond its last point by the winding,
/// not back to its first one, so that its polygon is not closed.
fn curve_net(curve: &NurbsCurve, writer: &mut EnvelopeWriter) -> ControlPointsView {
    control_points(
        [curve.points().len(), 1],
        [curve.period().is_some(), false],
        curve.points(),
        curve.weights(),
        writer,
    )
}

/// Control points as the wire carries them.
fn control_points(
    counts: [usize; 2],
    periodic: [bool; 2],
    points: &[Vec3],
    weights: &[f64],
    writer: &mut EnvelopeWriter,
) -> ControlPointsView {
    ControlPointsView {
        counts: counts.map(count),
        periodic,
        points: writer.push_f64(&Vec3::flatten(points.iter().copied())),
        weights: (!weights.is_empty()).then(|| writer.push_f64(weights)),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_4, FRAC_PI_6, PI};
    use std::sync::Arc;

    use pm_geometry::test_support::quarter_turn;
    use pm_geometry::{
        Circle, Cone, Cylinder, Ellipse, ExtrusionSurface, Frame, Line, OffsetSurface, PCurve, Plane, Sample, Sphere,
        SurfaceCurve, SweepSurface, Torus,
    };
    use pm_numerics::Vec2;
    use pm_protocol::measure::SurfaceKind;

    use super::*;

    /// A frame at (1, 2, 3) with z along y and x along x.
    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::X).expect("not parallel")
    }

    const AT: [f64; 3] = [1.0, 2.0, 3.0];
    const ALONG_X: [f64; 3] = [1.0, 0.0, 0.0];
    const ALONG_Y: [f64; 3] = [0.0, 1.0, 0.0];

    fn line() -> Curve {
        Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::X))
    }

    fn view_of_line() -> XrayCurve {
        XrayCurve::Line {
            origin: AT,
            direction: ALONG_X,
        }
    }

    #[test]
    fn an_analytic_surface_is_described_by_the_numbers_that_define_it() {
        assert_eq!(
            xray_surface(&Surface::Plane(Plane::new(frame()))),
            XraySurface::Plane {
                origin: AT,
                normal: ALONG_Y
            }
        );
        assert_eq!(
            xray_surface(&Surface::Cylinder(Cylinder::new(frame(), 4.0))),
            XraySurface::Cylinder {
                origin: AT,
                axis: ALONG_Y,
                radius: 4.0
            }
        );
        assert_eq!(
            xray_surface(&Surface::Sphere(Sphere::new(frame(), 4.0))),
            XraySurface::Sphere {
                center: AT,
                radius: 4.0
            }
        );
        assert_eq!(
            xray_surface(&Surface::Torus(Torus::new(frame(), 4.0, 0.5))),
            XraySurface::Torus {
                center: AT,
                axis: ALONG_Y,
                major: 4.0,
                minor: 0.5
            }
        );
        let XraySurface::Cone {
            apex,
            origin,
            axis,
            half_angle,
            radius,
        } = xray_surface(&Surface::Cone(Cone::new(frame(), 4.0, FRAC_PI_4)))
        else {
            panic!("a cone")
        };
        assert_eq!((origin, axis, half_angle, radius), (AT, ALONG_Y, FRAC_PI_4, 4.0));
        // At 45° the apex lies the radius below the origin.
        assert!((apex[1] - (2.0 - 4.0)).abs() < 1e-12, "{apex:?}");
    }

    #[test]
    fn a_surface_made_of_curves_describes_them() {
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(line(), Vec3::Y)));
        assert_eq!(
            xray_surface(&extrusion),
            XraySurface::Extrusion {
                direction: ALONG_Y,
                profile: Box::new(view_of_line())
            }
        );
        let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
        let sweep = SweepSurface::new(line(), spine, Vec3::Y, 0.0, Twist::Rate(0.25));
        let XraySurface::Sweep { path, twist, .. } = xray_surface(&Surface::Sweep(Arc::new(sweep))) else {
            panic!("a sweep")
        };
        assert_eq!(twist, XrayTwist::Rate { rate: 0.25 });
        assert_eq!(
            *path,
            XrayCurve::Line {
                origin: [0.0; 3],
                direction: [0.0, 0.0, 1.0]
            }
        );
    }

    #[test]
    fn lofts_count_their_sections_and_guides() {
        let guided = quarter_turn();
        assert_eq!(
            xray_surface(&Surface::Loft(Arc::new(guided.loft().clone()))),
            XraySurface::Loft { sections: 2 }
        );
        assert_eq!(
            xray_surface(&Surface::GuidedLoft(Arc::new(guided))),
            XraySurface::GuidedLoft { sections: 2, guides: 2 }
        );
    }

    #[test]
    fn an_offset_says_what_it_is_offset_from_and_is_not_converted() {
        let base = Surface::Nurbs(Arc::new(patch()));
        let offset = Surface::Offset(Arc::new(OffsetSurface::on(base.clone(), -0.5).expect("an offset")));
        assert_eq!(
            xray_surface(&offset),
            XraySurface::Offset {
                distance: -0.5,
                base: Box::new(xray_surface(&base))
            }
        );
    }

    /// A patch of degree 3 × 1 with the inner knot 0.5 in u: five points by two, bent up in the middle row.
    fn patch() -> NurbsSurface {
        let u = KnotVector::clamped(3, &[0.0, 0.5, 1.0]).expect("valid knots");
        let v = KnotVector::clamped_uniform(1, 1).expect("valid knots");
        let heights = [0.0, 0.0, 1.0, 0.0, 0.0];
        let points = heights
            .iter()
            .enumerate()
            .flat_map(|(i, &z)| [0.0, 1.0].map(|y| Vec3::new(i as f64, y, z)))
            .collect();
        NurbsSurface::new(u.into(), v.into(), points, Vec::new()).expect("a regular patch")
    }

    #[test]
    fn a_nurbs_surface_tells_degree_spans_points_and_knots_per_direction() {
        let XraySurface::Nurbs { u, v, rational } = xray_surface(&Surface::Nurbs(Arc::new(patch()))) else {
            panic!("a NURBS surface")
        };
        assert!(!rational);
        assert_eq!((u.degree, u.spans, u.count, u.closure), (3, 2, 5, SplineClosure::Open));
        assert_eq!((v.degree, v.spans, v.count, v.closure), (1, 1, 2, SplineClosure::Open));
        assert_eq!(u.range, [0.0, 1.0]);
        let knot = |value, multiplicity, continuity| KnotView {
            value,
            multiplicity,
            continuity,
        };
        assert_eq!(
            u.knots,
            [knot(0.0, 4, None), knot(0.5, 1, Some(2)), knot(1.0, 4, None)],
            "a cubic is C2 at a simple knot"
        );
    }

    #[test]
    fn the_net_of_a_surface_runs_along_v_first_with_every_bit_of_its_points() {
        let mut writer = EnvelopeWriter::new();
        let net = surface_net(&patch(), &mut writer);
        assert_eq!((net.counts, net.periodic), ([5, 2], [false, false]));
        assert_eq!(net.weights, None);
        let envelope = writer.finish(&net);
        let buffers = pm_protocol::split_envelope(&envelope).expect("an envelope").buffers;
        let numbers: Vec<f64> = buffers
            .as_chunks()
            .0
            .iter()
            .map(|&bytes| f64::from_le_bytes(bytes))
            .collect();
        assert_eq!(numbers, Vec3::flatten(patch().points().iter().copied()));
        assert_eq!(numbers[3..6], [0.0, 1.0, 0.0], "the second point is the next along v");
    }

    #[test]
    fn a_curve_is_described_by_the_numbers_that_define_it() {
        assert_eq!(xray_curve(&line()), view_of_line());
        assert_eq!(
            xray_curve(&Curve::Circle(Circle::new(frame(), 4.0))),
            XrayCurve::Circle {
                center: AT,
                axis: ALONG_Y,
                radius: 4.0
            }
        );
        assert_eq!(
            xray_curve(&Curve::Ellipse(Ellipse::new(frame(), 4.0, 2.0))),
            XrayCurve::Ellipse {
                center: AT,
                axis: ALONG_Y,
                direction: ALONG_X,
                major: 4.0,
                minor: 2.0
            }
        );
        let pcurve = PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0)));
        let on_surface = SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame(), 4.0)), pcurve);
        assert_eq!(
            xray_curve(&Curve::Surface(Arc::new(on_surface))),
            XrayCurve::OnSurface {
                surface: SurfaceKind::Cylinder
            }
        );
    }

    #[test]
    fn a_spline_curve_is_open_closed_or_periodic_and_may_have_weights() {
        let closure = |curve: &NurbsCurve| match xray_curve(&Curve::Nurbs(Arc::new(curve.clone()))) {
            XrayCurve::Nurbs { t, rational } => (t.closure, rational),
            other => panic!("a NURBS curve: {other:?}"),
        };
        let open = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X, Vec3::Y]).expect("a curve");
        assert_eq!(closure(&open), (SplineClosure::Open, false));
        let drop = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::ZERO]).expect("a curve");
        assert_eq!(closure(&drop), (SplineClosure::Closed, false));
        let knots = KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots");
        let square = vec![Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y];
        let ring = NurbsCurve::new(knots.into(), square, vec![1.0, 2.0, 1.0, 2.0]).expect("a curve");
        assert_eq!(closure(&ring), (SplineClosure::Periodic, true));

        let mut writer = EnvelopeWriter::new();
        let net = curve_net(&ring, &mut writer);
        assert_eq!((net.counts, net.periodic), ([4, 1], [true, false]));
        assert!(net.weights.is_some());
        // Every knot of a period is an inner one: a cubic is C2 at each.
        let XrayCurve::Nurbs { t, .. } = xray_curve(&Curve::Nurbs(Arc::new(ring))) else {
            panic!("a NURBS curve")
        };
        assert!(t.knots.iter().all(|k| k.continuity == Some(2)), "{t:?}");
        assert_eq!(t.knots.len(), 4);
    }

    #[test]
    fn a_blend_tells_its_section_and_the_range_of_its_size() {
        let constant = |value| SizeRange { min: value, max: value };
        let ball = |size, curve| section(&BlendSection::Ball { size, curve });
        let radius = |value| BandSize::Radius {
            radius: constant(value),
        };
        assert_eq!(
            ball(BallSize::Radius(Law::Constant(2.0)), BallCurve::Arc),
            XraySection::Arc { size: radius(2.0) }
        );
        let grows = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
        assert_eq!(
            ball(BallSize::Width(grows), BallCurve::Arc),
            XraySection::Arc {
                size: BandSize::Width {
                    width: SizeRange { min: 1.0, max: 3.0 }
                }
            }
        );
        let rho = Law::Constant(0.4);
        assert_eq!(
            ball(BallSize::Radius(Law::Constant(2.0)), BallCurve::Conic { rho }),
            XraySection::Conic {
                size: radius(2.0),
                rho: constant(0.4)
            }
        );
        assert_eq!(
            ball(
                BallSize::Radius(Law::Constant(2.0)),
                BallCurve::Curvature { shape: 0.5, g3: true }
            ),
            XraySection::Curvature {
                size: radius(2.0),
                shape: 0.5,
                g3: true
            }
        );
        assert_eq!(
            section(&BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))),
            XraySection::Chamfer {
                left: constant(1.0),
                right: constant(2.0)
            }
        );
        assert_eq!(
            section(&BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0]))),
            XraySection::ChamferLengths { left: 1.0, right: 2.0 }
        );
        let by_angle = EdgeChord::LengthAngle {
            side: pm_geometry::SupportSide::Left,
            length: 1.0,
            angle: FRAC_PI_6,
        };
        assert_eq!(
            section(&BlendSection::EdgeChord(by_angle)),
            XraySection::ChamferAngle {
                length: 1.0,
                angle: FRAC_PI_6
            }
        );
        // Whole turns over a closed path are told as turns, not as a rate.
        let ring = Curve::Circle(Circle::new(frame(), 10.0));
        let start = ring.eval(0.0);
        let profile = Curve::Line(Line::new(start, Vec3::Y));
        let twist = Twist::Turns { turns: 1, runs: 1 };
        let band = SweepSurface::new(profile, ring, Vec3::Y, 0.0, twist);
        assert!((band.spine().length(0.0, 2.0 * PI).expect("a circle") - 20.0 * PI).abs() < 1e-9);
        let XraySurface::Sweep { twist, .. } = xray_surface(&Surface::Sweep(Arc::new(band))) else {
            panic!("a sweep")
        };
        assert_eq!(twist, XrayTwist::Turns { turns: 1, runs: 1 });
    }
}
