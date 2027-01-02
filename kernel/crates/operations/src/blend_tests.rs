//! Tests of the blend on extruded boxes and cylinders: single edges, convex and concave, chains along tangential
//! edges, caps that shrink and grow, mitres, corners of three blends, and the failures; each result checked for valid
//! topology and geometry and for its volume against the hand calculation.

use crate::local::tests::blended_with;
use crate::{Control, ControlPlace, SectionCourses, Transition};
use pm_geometry::SectionStop;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::MassProperties;
use pm_analysis::prelude::*;
use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    BallCurve, BallSize, BlendSection, Circle, Curve, CurveEval, DomainLimit, EdgeChord, Ellipse, Frame, KnotVector,
    Law, Line, NurbsCurve, NurbsSurface, PCurveEval, Plane, SupportSide, Surface, SurfaceEval, SurfaceSide,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    Box2, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Quadrature, Transform, Vec2,
    Vec3, acos, asin, atan2, cbrt, classify, compare_with_tolerance, cos, larger_exact, sin, sin_cos, sqrt, tan,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BlendKind, BlendSide, BodyId, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, TangentEnds, VertexId, World,
};

use std::collections::BTreeMap;

use crate::Propagation;
use crate::blend::{blend, end_in_input};
use crate::boolean_tests::{self, block, column, column_on, extruded, extruded_from, name_all, prism_at};
use crate::drafted_tests::length_of;
use crate::prelude::*;
use crate::sweep_tests::polygon;
use crate::tests::{segment, sheet};
use crate::{
    BlendCell, BlendChainSpec, BlendError, BlendFailure, BlendOptions, BlendResult, BlendUnsupported, BoolOp,
    BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ImportCell, MixedOrder, OlderRounds, OverflowPolicy,
    ProfileLoop, ProfileSegment, SweepCell, SweepEnd,
};

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

/// The edge of `body` from `a` to `b` (in either direction), by the points of its vertices.
pub(crate) fn edge_between(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
    let at = |p: Option<pm_topology::VertexRef<'_>>, q: Vec3| p.is_some_and(|v| v.point().dist(q) < 1e-9);
    world
        .body(body)
        .edges()
        .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
        .map(|e| e.id())
        .expect("an edge between the two points")
}

/// A block of 20 × 10 × 5 with its top edges along x at y = 0 (`a`) and along y at x = 20 (`b`), which meet at the
/// vertex (20, 0, 5); with the vertices at x = 0, at the corner and at (20, 10, 5).
pub(crate) fn block_with_two_top_edges() -> (World, [EdgeId; 2], [VertexId; 3]) {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 5.0));
    let (p0, corner, p2) = (
        Vec3::new(0.0, 0.0, 5.0),
        Vec3::new(20.0, 0.0, 5.0),
        Vec3::new(20.0, 10.0, 5.0),
    );
    let a = edge_between(&world, body, p0, corner);
    let b = edge_between(&world, body, corner, p2);
    let vertex = |p: Vec3| {
        world
            .vertices()
            .iter()
            .find(|(_, v)| v.point().dist(p) < 1e-9)
            .map(|(id, _)| id)
            .expect("a vertex there")
    };
    let vertices = [vertex(p0), vertex(corner), vertex(p2)];
    (world, [a, b], vertices)
}

/// The controls of a course at the places `places` with the values `values`.
pub(crate) fn controls(places: &[ControlPlace], values: &[f64]) -> Vec<Control> {
    places
        .iter()
        .zip(values)
        .map(|(place, &value)| Control {
            place: place.clone(),
            value,
        })
        .collect()
}

/// The course straight from 1 to 2 and back over the top edge at y = 0 of [`block_with_two_top_edges`], with a circular
/// section: the two bands open by 0.083 rad in the middle of the edge between them and are tangent at its ends, so that
/// the crease between them closes there. With the world, the body and that edge.
pub(crate) fn creased_bands() -> (World, BodyId, EdgeId) {
    let (mut world, [edge, _], [first, corner, _]) = block_with_two_top_edges();
    let body = world.edge(edge).faces().next().expect("a face").body().id();
    let places = [
        ControlPlace::Vertex(first),
        ControlPlace::Along {
            path: vec![edge],
            from: Some(first),
            fraction: 0.5,
        },
        ControlPlace::Vertex(corner),
    ];
    let courses = SectionCourses {
        size: controls(&places, &[1.0, 2.0, 1.0]),
        rho: Vec::new(),
        transition: Transition::Straight,
    };
    blended_with(
        &mut world,
        body,
        &[edge],
        BlendSection::circular(Law::Constant(1.0)),
        &courses,
    );
    let between = world
        .body(body)
        .edges()
        .find(|e| e.lanes().count() == 2 && e.faces().all(|f| f.blend().is_some()))
        .expect("the edge of the cross section at the place")
        .id();
    (world, body, between)
}

/// The section of constant radius `r`.
fn radius(r: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::circular(Law::Constant(r)))
}

/// Blends the chains of `r` on `body` with the default options, naming every face after its edge or vertex as the
/// feature does.
pub(crate) fn fillet(
    world: &mut World,
    body: BodyId,
    chains: &[(Vec<EdgeId>, f64)],
) -> Result<BlendResult, BlendError> {
    fillet_with(world, body, chains, BlendOptions::default())
}

/// [`fillet`] with `options`.
pub(crate) fn fillet_with(
    world: &mut World,
    body: BodyId,
    chains: &[(Vec<EdgeId>, f64)],
    options: BlendOptions,
) -> Result<BlendResult, BlendError> {
    let sections: Vec<(Vec<EdgeId>, Arc<BlendSection>)> = chains.iter().map(|(e, r)| (e.clone(), radius(*r))).collect();
    blend_sections(world, body, &sections, options)
}

/// Blends the chains of their cross sections on `body`, naming every face after its edge or vertex as the feature does.
/// The same blend of the mirror image of the body, in a copy of the world, must end the same way
/// ([`assert_mirrored_alike`]): a reflection reverses the handedness of every frame and the facing of every face,
/// which no result may depend on.
pub(crate) fn blend_sections(
    world: &mut World,
    body: BodyId,
    chains: &[(Vec<EdgeId>, Arc<BlendSection>)],
    options: BlendOptions,
) -> Result<BlendResult, BlendError> {
    let feature = Name::numbered(None, Token::Fillet, 1);
    let specs: Vec<BlendChainSpec> = chains
        .iter()
        .map(|(edges, section)| BlendChainSpec {
            edges: edges.clone(),
            section: section.clone(),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        })
        .collect();
    let name = |w: &World, cell: BlendCell| {
        let source: Vec<Name> = match cell {
            BlendCell::Blend(e) => w.edge(e).name().cloned().into_iter().collect(),
            BlendCell::Corner(v) => w.vertex(v).name().cloned().into_iter().collect(),
            BlendCell::End(e, v) => [w.edge(e).name(), w.vertex(v).name()]
                .into_iter()
                .flatten()
                .cloned()
                .collect(),
        };
        let token = match cell {
            BlendCell::Blend(_) => Token::Blend,
            BlendCell::Corner(_) => Token::Corner,
            BlendCell::End(..) => Token::End,
        };
        Some(Name::created(feature.clone(), token, source))
    };
    // The sides of a chamfer are those of the direction of its chain seen from outside the material, which a
    // reflection exchanges: the image of the body takes the offsets the other way round.
    let swapped: Vec<BlendChainSpec> = specs
        .iter()
        .map(|spec| BlendChainSpec {
            section: BlendSection::swapped(&spec.section),
            ..spec.clone()
        })
        .collect();
    let mut mirrored = world.clone();
    mirrored
        .transform_body(body, &boolean_tests::mirror())
        .expect("a rigid motion has an image of every body");
    let before = world.clone();
    let reflected = mirrored.clone();
    let image = blend(&mut mirrored, body, &swapped, options.clone(), name).map_err(|failure| failure.error);
    let result = blend(world, body, &specs, options, name).map_err(|failure| failure.error);
    if result.is_err() {
        assert!(world.same_version(&before), "a failed blend must restore every arena");
    }
    if image.is_err() {
        assert!(
            mirrored.same_version(&reflected),
            "a failed reflected blend must restore every arena"
        );
    }
    assert_mirrored_alike(world, &result, &mut mirrored, &image, body);
    result
}

/// Asserts that the blend of the mirror image of `body` (`image`, in `mirrored`) ended as the blend of the body
/// (`result`, in `world`): with an error of the same kind, or with a body of as many faces, edges and vertices, that
/// passes the full check if the body does, and has its volume (a sheet its area).
fn assert_mirrored_alike(
    world: &World,
    result: &Result<BlendResult, BlendError>,
    mirrored: &mut World,
    image: &Result<BlendResult, BlendError>,
    body: BodyId,
) {
    let (Ok(_), Ok(_)) = (result, image) else {
        let kind = |r: &Result<BlendResult, BlendError>| r.as_ref().err().map(std::mem::discriminant);
        assert_eq!(
            kind(image),
            kind(result),
            "the blend of the mirror image ends with {image:?}, that of the body with {result:?}"
        );
        return;
    };
    let counts = |w: &World| {
        let b = w.body(body);
        (b.faces().count(), b.edges().count(), b.vertices().count())
    };
    assert_eq!(
        counts(mirrored),
        counts(world),
        "the faces, edges and vertices of the mirror image"
    );
    // A world whose names another test of the blend reads stays as it is: the names go to a copy.
    let mut named = world.clone();
    name_all(&mut named);
    name_all(mirrored);
    let valid = named.deep_check(Some(body));
    if valid.is_empty() {
        assert_eq!(
            mirrored.deep_check(Some(body)),
            vec![],
            "the full check of the mirror image"
        );
    }
    // The measure of a solid is its volume, that of a sheet its area.
    let measure = |w: &World| {
        let b = w.body(body);
        match b.kind() {
            pm_topology::BodyKind::Solid => b.mass_properties(VOLUME_TARGET * 1000.0).map(|m| m.volume),
            pm_topology::BodyKind::Sheet => b.area(VOLUME_TARGET * 1000.0),
        }
    };
    if let (Ok(v), Ok(m)) = (measure(&named), measure(mirrored)) {
        assert!(
            (m - v).abs() <= 1e-6 * v.abs(),
            "the measure {m} of the mirror image against {v}"
        );
    }
}

/// Checks the body after a blend: valid topology and geometry, and its volume against `volume`.
pub(crate) fn assert_valid_with_volume(world: &mut World, body: BodyId, volume: f64) {
    assert_valid_with_volume_to(world, body, volume, VOLUME_TARGET * 1000.0);
}

/// [`assert_valid_with_volume`] with the mass properties to the absolute `target`.
fn assert_valid_with_volume_to(world: &mut World, body: BodyId, volume: f64, target: f64) {
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let got = world.body(body).mass_properties(target).expect("converges").volume;
    assert!((got - volume).abs() <= 1e-6 * volume, "volume {got} against {volume}");
}

/// The cube of edge 10 at the origin, its edges and vertices named.
fn cube(world: &mut World) -> BodyId {
    let body = boolean_tests::cube(world);
    name_all(world);
    body
}

#[test]
fn a_convex_edge_of_a_cube_loses_the_corner_of_its_quarter_cylinder() {
    // The top edge along x at y = 0 with r = 2: the cube loses the area (1 − π/4)·r² of its cross section over the
    // whole length 10, 1000 − (1 − π/4)·4·10 = 991.4159.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 7);
    assert_valid_with_volume(&mut world, body, 1000.0 - (1.0 - PI / 4.0) * 4.0 * 10.0);
}

/// A round of continuous curvature whose ball between the springs grows along the Edge from the radius 1 to 2. Its band
/// is fitted also between two planes.
pub(crate) fn growing_curvature_round() -> Arc<BlendSection> {
    use pm_geometry::Sample;
    Arc::new(BlendSection::Ball {
        size: BallSize::Radius(Law::linear(
            Sample { at: 0.0, value: 1.0 },
            Sample { at: 1.0, value: 2.0 },
        )),
        curve: BallCurve::Curvature { shape: 0.5, g3: false },
    })
}

/// A block 10 deep and 10 high whose end wall x = 10 + (10 − z)/2 leans outwards, with its top Edge at y = 0, which
/// runs along x from 0 to 10 with x as its parameter: a band along the Edge goes on beyond x = 10, up to that wall.
pub(crate) fn block_with_a_leaning_end(world: &mut World) -> (BodyId, EdgeId) {
    let p = |x: f64, z: f64| Vec3::new(x, 0.0, z);
    let outline = polygon(&[p(0.0, 0.0), p(0.0, 10.0), p(10.0, 10.0), p(15.0, 0.0)]);
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel");
    let body = boolean_tests::extruded_along(world, 1, frame, &[outline], Vec3::Y * 10.0);
    name_all(world);
    let edge = edge_between(world, body, p(0.0, 10.0), p(10.0, 10.0));
    let x = [0.0, 10.0].map(|t| world.edge(edge).curve().eval(t).x);
    assert_eq!([world.edge(edge).t0(), world.edge(edge).t1()], x, "the parameter is x");
    (body, edge)
}

#[test]
fn the_surface_of_a_band_beyond_its_edge_is_the_band_as_far_as_its_data_go() {
    // The contacts lie as far from the Edge as the ball is large, r = 1 + x/10. The contact on the side y = 0, at
    // z = 10 − r, meets the leaning wall at x = 10 + r/2, which is x = 10.5/0.95 = 11.0526.
    let mut world = World::new();
    let (body, edge) = block_with_a_leaning_end(&mut world);
    let sets = [(vec![edge], growing_curvature_round())];
    let result = blend_sections(&mut world, body, &sets, BlendOptions::default()).expect("the blend succeeds");
    let [band] = result.faces[..] else {
        panic!("one Face along the Edge")
    };
    let band = world.face(band);
    let end = band.uv_box().max.x;
    assert!((end - 10.5 / 0.95).abs() < 1e-5, "the Face ends at {end}");
    let data = band.surface().domain(Box2::unbounded());
    assert_eq!(data.limit(SurfaceSide::UMax), Some(DomainLimit::EndOfData));
    assert!(data.range.min.x <= 0.0 && data.range.max.x >= end, "{data:?}");
    for part in 0..=64 {
        let x = data.range.min.x + (data.range.max.x - data.range.min.x) * f64::from(part) / 64.0;
        let r = 1.0 + x / 10.0;
        let contacts = [Vec3::new(x, r, 10.0), Vec3::new(x, 0.0, 10.0 - r)];
        for v in [-1.0, 1.0] {
            let at = band.surface().eval(x, v);
            let off = contacts.map(|contact| contact.dist(at));
            assert!(
                off[0].min(off[1]) <= FIT_ACCURACY,
                "at {x}, {v}: {at:?} is off by {off:?}"
            );
        }
    }
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
}

/// The two spring curves of a variable fillet are independently
/// sampled on the two original planes and the sewn Surface.
#[test]
fn the_two_springs_of_a_varying_curvature_band_reach_both_caps() {
    use pm_geometry::Continuity;
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let sets = [(vec![edge], growing_curvature_round())];
    let result = blend_sections(&mut world, body, &sets, BlendOptions::default()).unwrap();
    assert_eq!(result.faces.len(), 1);
    let band = world.face(result.faces[0]);
    assert!(matches!(band.surface(), Surface::Nurbs(_)));
    let springs = band.edges().filter(|e| e.is_smooth()).collect::<Vec<_>>();
    assert_eq!(springs.len(), 2);
    for spring in springs {
        assert_eq!(spring.missed_continuity(Continuity::G2, 16), Vec::new());
    }
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
}

/// Split an Edge at an interior parameter and return the second fragment.
fn divide_edge(world: &mut World, id: EdgeId, t: f64) -> EdgeId {
    let v = world.add_vertex(world.edge(id).curve().eval(t), None, None);
    world.split_edge(id, t, v).expect("two fragments")
}

/// Split an Edge at its parameter midpoint and return the second half.
fn bisect(world: &mut World, id: EdgeId) -> EdgeId {
    let edge = world.edge(id);
    divide_edge(world, id, (edge.t0() + edge.t1()) / 2.0)
}

/// A square prism with the two cover planes z = s(x − y) and z = s(x − y) + h.
fn oblique_prism(world: &mut World, w: f64, h: f64, s: f64) -> BodyId {
    let x = Vec3::new(w, 0.0, s * w);
    let y = Vec3::new(0.0, w, -s * w);
    let frame = Frame::new(Vec3::ZERO, x.cross(y), x).expect("independent sides");
    let profile = crate::sweep_tests::polygon(&[Vec3::ZERO, x, x + y, y]);
    boolean_tests::extruded_along(world, 1, frame, &[profile], Vec3::Z * h)
}

#[test]
fn the_exposed_rim_joins_the_two_contact_exits_in_travel_order() {
    // At a fraction f of the turn from the contact on y = 0 towards the one on x = 0 the rim
    // rises by −2srf from its first exit. The two rims are translates, so the band has
    // area hπr/2 regardless of slope. The removed strips each have area hr.
    let (w, h, r) = (10.0, 8.0, 2.0);
    for slope in [0.0, 0.5, -0.5] {
        // Divide the original rim before, at and after its exit. Split the selected Edge
        // inside the retained interval, at either exit and within both exposed curves.
        for (split, cut) in [
            (&[][..], 0.0),
            (&[4.0], 5.0),
            (&[0.5], 0.0),
            (&[7.0], 1.0),
            (&[1.0, 7.0], 2.0),
            (&[0.25, 0.5, 7.5], 1.0),
        ] {
            let mut world = World::new();
            let body = oblique_prism(&mut world, w, h, slope);
            let by = Vec3::Z * h;
            let edge = edge_between(&world, body, Vec3::ZERO, by);
            let covers: Vec<_> = world
                .body(body)
                .faces()
                .filter(|f| f.normal(f.inner_point()).z.abs() > pm_numerics::ANGULAR_RESOLUTION)
                .map(|f| f.id())
                .collect();
            assert_eq!(covers.len(), 2);
            assert_eq!(world.delete_faces(&covers), vec![body]);
            let mut selected = vec![edge];
            let mut last = Vec3::ZERO;
            for &height in split {
                let part = edge_between(&world, body, last, by);
                last = Vec3::Z * height;
                let t = world.edge(part).project(last).0;
                selected.insert(0, divide_edge(&mut world, part, t));
            }
            if cut > 0.0 {
                let rim = edge_between(&world, body, Vec3::ZERO, Vec3::new(w, 0.0, w * slope));
                let t = world.edge(rim).project(Vec3::new(cut, 0.0, cut * slope)).0;
                divide_edge(&mut world, rim, t);
            }
            name_all(&mut world);
            fillet(&mut world, body, &[(selected, r)])
                .unwrap_or_else(|e| panic!("slope {slope}, split {split:?}: {e:?}"));
            for z in [0.0, h] {
                let point = |f: f64| {
                    let angle = f * PI / 2.0;
                    Vec3::new(
                        r * (1.0 - sin(angle)),
                        r * (1.0 - cos(angle)),
                        z + slope * r * (1.0 - 2.0 * f),
                    )
                };
                let mut stations = vec![0.0, 1.0];
                if slope != 0.0 {
                    for &height in split {
                        let f = (1.0 - (height - z) / (slope * r)) / 2.0;
                        if f > 0.0 && f < 1.0 {
                            stations.push(f);
                        }
                    }
                }
                stations.sort_by(f64::total_cmp);
                for span in stations.windows(2) {
                    let (a, b) = (point(span[0]), point(span[1]));
                    let rim = world.edge(edge_between(&world, body, a, b));
                    let lane = rim.lanes().next().expect("a rim");
                    assert_eq!(rim.data().lane_count(), 1);
                    let from = lane.start_vertex().expect("start of the new rim").point();
                    assert!(from.dist(if z == 0.0 { b } else { a }) < LINEAR_RESOLUTION);
                    for t in pm_numerics::part_bounds(span[0], span[1], 8) {
                        let p = point(t);
                        assert!(rim.project(p).1 < LINEAR_RESOLUTION, "{p:?}");
                    }
                }
            }
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![]);
            let got = world.body(body).area(VOLUME_TARGET).expect("sheet area");
            let expected = h * (4.0 * w - 2.0 * r + PI * r / 2.0);
            assert!(
                (got - expected).abs() < h * LINEAR_RESOLUTION,
                "{got} against {expected}"
            );
        }
    }
}

#[test]
fn the_caps_of_an_oblique_slice_bound_each_contact_even_beyond_the_opposite_end_of_the_edge() {
    // At every (x, y) the prism runs from z = s(x − y) to z = s(x − y) + h. Rounding the vertical
    // Edge at the origin translates the two contacts by ±sr along it. Each still has length h even
    // when it overlaps the old Edge at just one point or lies entirely beyond it.
    let (w, h, r) = (10.0, 1.0, 2.0);
    for s in [0.0, 0.25, 0.5, 1.0, -1.0] {
        let mut world = World::new();
        let body = oblique_prism(&mut world, w, h, s);
        let by = Vec3::Z * h;
        name_all(&mut world);
        let edge = edge_between(&world, body, Vec3::ZERO, by);
        fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("slope {s}: {e:?}"));
        for contact in [Vec3::new(r, 0.0, s * r), Vec3::new(0.0, r, -s * r)] {
            edge_between(&world, body, contact, contact + by);
        }
        assert_eq!(world.body(body).faces().count(), 7);
        assert_valid_with_volume(&mut world, body, h * (w * w - spandrel(r)));
    }
}

#[test]
fn the_open_rim_of_a_round_can_end_at_one_tangent_station() {
    // At the exposed end, x = 10 + d(1 − |y−5|/5) on the two straight rims. By symmetry
    // the centre is in y = 5. The y displacement from it is the y component of the unit
    // normal times the radius. As d vanishes both exits and the whole section coincide.
    for d in [0.1, 0.01, 0.001, 0.0] {
        let mut world = World::new();
        let top = 10.0 + d;
        let (body, edge) = pentagon_loft(&mut world, top);
        let caps: Vec<_> = world
            .body(body)
            .faces()
            .filter(|f| {
                f.lanes()
                    .flat_map(|l| l.edge().vertices())
                    .all(|v| (v.point().z - 10.0).abs() < LINEAR_RESOLUTION)
            })
            .map(|f| f.id())
            .collect();
        assert_eq!(caps.len(), 1);
        assert_eq!(world.delete_faces(&caps), vec![body]);
        let tip = world
            .edge(edge)
            .vertices()
            .find(|v| v.point().z > 0.0)
            .expect("upper Vertex")
            .id();
        name_all(&mut world);
        let radius = 1.0;
        let band = fillet(&mut world, body, &[(vec![edge], radius)]).expect("round to the exposed end");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![]);
        assert_eq!(band.faces.len(), 1);
        let face = world.face(band.faces[0]);
        let exits: Vec<_> = face
            .lanes()
            .filter_map(|l| l.start_vertex())
            .filter(|v| v.point().z > 5.0)
            .collect();
        let open = face.lanes().filter(|l| l.partner().is_none()).count();
        if d == 0.0 {
            assert_eq!(open, 0);
            assert_eq!(exits.len(), 1);
            assert_eq!(exits[0].id(), tip);
        } else {
            assert_eq!(open, 1);
            assert_eq!(exits.len(), 2);
            assert!((exits[0].point().y - 5.0) * (exits[1].point().y - 5.0) < 0.0);
        }
        for v in exits {
            let p = v.point();
            let along = 1.0 - (p.y - 5.0).abs() / 5.0;
            let normal = Vec3::new(1.0, d / 5.0, (2.0 - d) * along / 10.0);
            let tol = pm_numerics::floored_tolerance(v.tolerance());
            assert!((p.z - 10.0).abs() <= tol, "height at {p:?}, tolerance {tol}");
            assert!((p.x - 10.0 - d * along).abs() <= tol, "rim at {p:?}");
            assert!(
                ((p.y - 5.0).abs() - radius * normal.y / normal.length()).abs() <= tol,
                "centre at {p:?}"
            );
        }
    }
}

#[test]
fn the_two_runs_ending_at_a_hole_replace_opposite_intervals_of_its_rim() {
    // Cutting the corner out of the side walls leaves a single opening across the crease.
    // Each run replaces two lengths r of that boundary and of the opposite outer rim.
    let (width, height, depth, a, b, r) = (10.0, 12.0, 4.0, 3.0, 8.0, 2.0);
    for reverse in [false, true] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(width, width, height));
        let tool = block(&mut world, 2, Vec3::new(-1.0, -1.0, a), Vec3::new(depth, depth, b));
        world
            .boolean(body, &[tool], BoolOp::Subtract)
            .expect("a recess across the corner");
        let removed: Vec<_> = world
            .body(body)
            .faces()
            .filter(|f| {
                f.normal(f.inner_point()).z.abs() > pm_numerics::ANGULAR_RESOLUTION
                    || f.edges()
                        .flat_map(|e| e.vertices())
                        .all(|v| v.point().x <= depth && v.point().y <= depth)
            })
            .map(|f| f.id())
            .collect();
        assert_eq!(removed.len(), 6);
        assert_eq!(world.delete_faces(&removed), vec![body]);
        let mut selected = vec![
            edge_between(&world, body, Vec3::ZERO, Vec3::Z * a),
            edge_between(&world, body, Vec3::Z * b, Vec3::Z * height),
        ];
        if reverse {
            selected.reverse();
        }
        name_all(&mut world);
        fillet(&mut world, body, &[(selected, r)]).expect("both ends at the hole");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![]);
        for (z, from_y) in [(0.0, true), (a, false), (b, true), (height, false)] {
            let x = Vec3::new(r, 0.0, z);
            let y = Vec3::new(0.0, r, z);
            let edge = world.edge(edge_between(&world, body, x, y));
            assert_eq!(edge.data().lane_count(), 1);
            let start = edge.lanes().next().expect("a rim").start_vertex().expect("the exit");
            assert!(start.point().dist(if from_y { y } else { x }) < LINEAR_RESOLUTION);
        }
        let sheet = world.body(body);
        assert_eq!(sheet.edges().filter(|e| e.data().lane_count() == 1).count(), 18);
        let before = 4.0 * width * height - 2.0 * depth * (b - a);
        let expected = before - (height - (b - a)) * r * (2.0 - PI / 2.0);
        let area = sheet.area(VOLUME_TARGET).expect("an open sheet");
        assert!(
            (area - expected).abs() < height * LINEAR_RESOLUTION,
            "{area} against {expected}"
        );
    }
}

#[test]
fn a_round_inside_an_open_box_keeps_the_rim_of_the_sheet() {
    // The cube without its bottom is a sheet whose rim, the four edges at z = 0, has one lane each. The round of its
    // top edge along x at y = 0 with r = 2 reaches none of them: the sheet keeps its rim, and its faces are those of
    // the round of the closed cube, the general case, without the bottom of area 100.
    let bottom_of = |world: &World, body: BodyId| {
        world
            .body(body)
            .faces()
            .find(|f| {
                f.lanes()
                    .flat_map(|l| l.edge().vertices())
                    .all(|v| v.point().z.abs() < 1e-9)
            })
            .map(|f| f.id())
            .expect("the bottom of the cube")
    };
    let area = |world: &World, body: BodyId| world.body(body).area(VOLUME_TARGET * 1000.0).expect("converges");
    let top_front = Vec3::new(0.0, 0.0, 10.0);
    let mut closed = World::new();
    let solid = cube(&mut closed);
    let edge = edge_between(&closed, solid, top_front, Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut closed, solid, &[(vec![edge], 2.0)]).expect("the blend of the closed cube succeeds");
    let mut world = World::new();
    let body = cube(&mut world);
    let bottom = bottom_of(&world, body);
    world.delete_faces(&[bottom]);
    let edge = edge_between(&world, body, top_front, Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend of the open box succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).kind(), pm_topology::BodyKind::Sheet);
    assert_eq!(world.body(body).faces().count(), 6);
    let rim = world.body(body).edges().filter(|e| e.data().lane_count() == 1).count();
    assert_eq!(rim, 4, "the rim of the sheet");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the sheet");
    let expected = area(&closed, solid) - 100.0;
    let got = area(&world, body);
    assert!(
        (got - expected).abs() <= 1e-6 * expected,
        "area {got} against {expected}"
    );
}

#[test]
fn a_round_whose_edge_goes_on_as_the_rim_of_a_sheet_ends_there() {
    // `one_rounded_corner_block` without the Face of its corner: beyond (17, 0, 10) the top goes on along the arc of
    // radius 3, the tangential extension of the top edge of the front, as the rim of the sheet. The round of that edge
    // with r = 2 over its length 17 takes r of both its Faces and adds the quarter cylinder, and at the closed end
    // x = 0 it takes the corner of the side wall outside the quarter circle. At the open end each contact curve runs
    // to where it leaves its Face, on the front to (17, 0, 8), on the top to the arc at (17 + √8, 2, 10), and the rim
    // of the round joins the two along the straight line of its unrolled band. Beyond x = 17 the round so adds a
    // triangle with the sides πr / 2 and √8, and the top loses what lies between the arc and x = 17 up to y = 2,
    // ∫₁³ √(9 − s²) ds.
    let (length, r) = (17.0, 2.0);
    let mut world = World::new();
    let body = one_rounded_corner_block(&mut world);
    let corner = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .map(|f| f.id())
        .expect("the Face of the corner");
    assert_eq!(world.delete_faces(&[corner]), vec![body]);
    name_all(&mut world);
    let area = |world: &World| world.body(body).area(VOLUME_TARGET).expect("an open sheet");
    let before = area(&world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(length, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], r)]).expect("the round up to the opening");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    let beyond = pm_numerics::sqrt(8.0);
    let lost = 9.0 * PI / 4.0 - beyond / 2.0 - 4.5 * pm_numerics::asin(1.0 / 3.0);
    let expected = before - length * r * (2.0 - PI / 2.0) - r * r * (1.0 - PI / 4.0) + beyond * PI * r / 4.0 - lost;
    let got = area(&world);
    assert!(
        (got - expected).abs() < length * LINEAR_RESOLUTION,
        "{got} against {expected}"
    );
}

#[test]
fn a_round_whose_cap_runs_over_two_faces_removes_the_corner_up_to_both() {
    // A prism 60 high about z over the polygon (0, 0), (10, 0), (10, 1), (9, 10), (0, 10), area 95.5, its top front
    // edge along x rounded with r = 2. At x = 10 the top turns along the side x = 10 only 1 wide, then along the side
    // x = 10 − (y − 1) / 9: the cap runs over both. The round removes the corner outside the cylinder about
    // (y, z) = (2, 28) over the length of the prism at its height y: with a = 2 − y, 10 · (4 − π) less
    // (1 / 9) · ∫₀¹ (1 − a) · (2 − √(4 − a²)) da = (11 / 3 − 3√3 / 2 − π / 3) / 9 where the slanted side shortens it.
    let mut world = World::new();
    let body = boolean_tests::prism(
        &mut world,
        1,
        &[(0.0, 0.0), (10.0, 0.0), (10.0, 1.0), (9.0, 10.0), (0.0, 10.0)],
    );
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let shortened = (11.0 / 3.0 - 1.5 * pm_numerics::sqrt(3.0) - PI / 3.0) / 9.0;
    assert_valid_with_volume(&mut world, body, 95.5 * 60.0 - 10.0 * (4.0 - PI) + shortened);
}

#[test]
fn a_round_ending_at_the_inner_corner_of_an_l_lets_the_wall_grow_up_to_its_cap() {
    // An L prism 60 high about z, area 250, its top front edge along y = 0 from x = 0 to the wall x = 10 of the wider
    // part rounded with r = 2: the round removes (4 − π) · r² / 4 · 10 of the corner, and the wall grows up to the
    // quarter circle that closes it.
    let mut world = World::new();
    let body = boolean_tests::prism(
        &mut world,
        1,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, -5.0),
            (20.0, -5.0),
            (20.0, 10.0),
            (0.0, 10.0),
        ],
    );
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_valid_with_volume(&mut world, body, 250.0 * 60.0 - (4.0 - PI) * 10.0);
}

#[test]
fn a_round_that_loses_every_face_of_the_body_fails() {
    // A top edge of the cube of edge 10 rounded with a radius five and twenty times its size: the strips would cover
    // both supports, and every other face of the cube lie in the material the round removes. Its contact curves
    // touch their supports nowhere beside the edge, which the tracing of the contact curves finds first: TooBig,
    // before the sewing would find every face lost (ConsumesBody, its second defence).
    for r in [50.0, 200.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let error = fillet(&mut world, body, &[(vec![edge], r)]).expect_err("nothing of the cube is left");
        assert!(
            matches!(error, BlendError::NoSection(e, _) if e == edge),
            "r = {r}: {error:?}"
        );
    }
}

#[test]
fn a_round_of_a_cube_edge_as_wide_as_its_faces_keeps_the_quarter_cylinder() {
    // With r = 10, the width of both faces, the contact curves run along the opposite edges: the ball still touches
    // both faces there, the faces are gone as strips, and the quarter cylinder about the far edge remains, π·r²/4·10.
    // The general case of the round of a cube edge, at the largest radius the ball touches a face.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let r = 10.0;
    let result = fillet(&mut world, body, &[(vec![edge], r)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 5);
    assert_valid_with_volume(&mut world, body, PI * r * r / 4.0 * 10.0);
}

#[test]
fn a_round_of_a_cube_edge_wider_than_both_its_faces_does_not_fit() {
    // Above the width of both faces both contact curves lie beyond the opposite edges over the whole edge. Either ball
    // would roll along a far edge, the two shapes differ, and nothing in the geometry tells them apart: neither edge is
    // kept, both sides notch, and the ball touches the cube nowhere: TooBig at the middle of the edge.
    for r in [12.0, 20.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let middle = {
            let e = world.edge(edge);
            (e.t0() + e.t1()) / 2.0
        };
        match fillet(&mut world, body, &[(vec![edge], r)]) {
            Err(BlendError::NoSection(e, SectionStop { at: t, rejection: None })) => {
                assert_eq!(e, edge, "the rounded edge at r = {r}");
                assert!(
                    (t - middle).abs() < 1e-9,
                    "at the middle of the edge at r = {r}, got {t}"
                );
            }
            other => panic!("the ball touches nothing at r = {r}, got {other:?}"),
        }
    }
}

#[test]
fn a_face_lies_on_a_support_where_it_is_one_or_shares_the_surface_of_one() {
    // The cube with a slot 2 wide and 5 deep across its top: the top is cut into two faces on one plane, z = 10.
    // With the left half of the top and the front as the supports, the right half of the top lies on a support (it
    // shares the surface of the left half); the floor of the slot, on a parallel plane, the walls of the
    // slot and the back do not.
    let mut world = World::new();
    let body = cube(&mut world);
    let slot = block(&mut world, 2, Vec3::new(4.0, -1.0, 5.0), Vec3::new(6.0, 11.0, 11.0));
    world.boolean(body, &[slot], BoolOp::Subtract).expect("the slot");
    name_all(&mut world);
    let face_at = |p: Vec3| {
        world
            .body(body)
            .faces()
            .find(|f| {
                f.surface().uv_of(p, Vec2::ZERO).is_some_and(|uv| {
                    f.surface().eval(uv.x, uv.y).dist(p) <= LINEAR_RESOLUTION && f.classify(uv) == Containment::Inside
                })
            })
            .map(|f| f.id())
            .expect("a face through the point")
    };
    let left = face_at(Vec3::new(2.0, 5.0, 10.0));
    let right = face_at(Vec3::new(8.0, 5.0, 10.0));
    let front = face_at(Vec3::new(2.0, 0.0, 5.0));
    let floor = face_at(Vec3::new(5.0, 5.0, 5.0));
    let wall = face_at(Vec3::new(4.0, 5.0, 8.0));
    let back = face_at(Vec3::new(2.0, 10.0, 5.0));
    assert_ne!(left, right, "the slot cuts the top in two");
    let supports = [left, front];
    // The tolerances of the faces kept between the questions (as the sewing asks them) change no answer, and are those
    // of the faces.
    let mut kept = std::collections::BTreeMap::new();
    for (face, on) in [
        (left, true),
        (front, true),
        (right, true),
        (floor, false),
        (wall, false),
        (back, false),
    ] {
        assert_eq!(
            crate::blend::is_on_a_support(&world, &supports, face),
            on,
            "{face:?} on the surface of a support"
        );
        assert_eq!(
            crate::blend::is_on_a_support_by(&world, &supports, face, &mut kept),
            on,
            "{face:?} on the surface of a support, tolerances kept"
        );
    }
    assert!(!kept.is_empty());
    for (face, tolerance) in kept {
        assert_eq!(tolerance, world.face(face).largest_edge_tolerance());
    }
}

/// The area (1 − π/4)·r² a blend of radius `r` takes from or adds to the cross section of a right-angled edge.
pub(crate) fn spandrel(r: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r
}

/// The distance of the centroid of the spandrel of radius `r` from the lines through the centre of its arc:
/// (r³/2 − (πr²/4)·4r/(3π)) / ((1 − π/4)·r²) = r / (6·(1 − π/4)).
pub(crate) fn spandrel_centroid(r: f64) -> f64 {
    r / (6.0 * (1.0 - PI / 4.0))
}

/// The polygon of `corners` (counterclockwise in the xy-plane) extruded 10 up from z = 0, its objects named.
fn prism(world: &mut World, corners: &[(f64, f64)]) -> BodyId {
    let body = prism_at(world, 1, corners, 0.0, 10.0);
    name_all(world);
    body
}

/// An L-shaped prism, 10 high from z = 0: the square of 10 without the square from (4, 4) to (10, 10).
fn l_block(world: &mut World) -> BodyId {
    prism(
        world,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ],
    )
}

#[test]
fn a_concave_edge_gains_the_spandrel_of_its_quarter_cylinder() {
    // The inner vertical edge of the L at (4, 4), r = 2: the L of 64·10 = 640 gains (1 − π/4)·4 over the height 10.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 640.0 + spandrel(2.0) * 10.0);
}

#[test]
fn a_round_ends_on_the_same_wall_above_and_below_the_floor_of_a_recess() {
    // At depth 2 the quarter circle crosses y = 13 at z = 17 + √8. Below the crossing the old wall
    // faces the recess. Above it the new Face on the same plane faces the material removed by the round.
    let radius = 3.0;
    for depth in [2.0, radius, 4.0] {
        for split in [false, true] {
            let mut world = World::new();
            let body = block(&mut world, 1, Vec3::new(-20.0, -15.0, 0.0), Vec3::new(20.0, 15.0, 20.0));
            let notch = block(
                &mut world,
                2,
                Vec3::new(-4.0, 15.0 - depth, -1.0),
                Vec3::new(0.0, 16.0, 21.0),
            );
            world.boolean(body, &[notch], BoolOp::Subtract).expect("the recess");
            let edge = edge_between(&world, body, Vec3::new(0.0, 15.0, 20.0), Vec3::new(20.0, 15.0, 20.0));
            let mut edges = vec![edge];
            if split {
                let e = world.edge(edge);
                let t = (e.t0() + e.t1()) / 2.0;
                let v = world.add_vertex(e.middle(), None, None);
                edges.push(world.split_edge(edge, t, v).expect("two halves"));
                edges.reverse();
            }
            name_all(&mut world);
            fillet(&mut world, body, &[(edges, radius)]).expect("the round beside the recess");
            let expected = 40.0 * 30.0 * 20.0 - 4.0 * depth * 20.0 - 20.0 * spandrel(radius);
            assert_valid_with_volume(&mut world, body, expected);
            if depth < radius {
                let exit = Vec3::new(0.0, 13.0, 17.0 + sqrt(8.0));
                let base = Vec3::new(0.0, 13.0, 20.0);
                let foot = Vec3::new(0.0, 12.0, 20.0);
                let rim = edge_between(&world, body, base, exit);
                let imprint = edge_between(&world, body, foot, base);
                let end = world
                    .edge(rim)
                    .faces()
                    .find(|f| f.edges().any(|e| e.id() == imprint))
                    .expect("the exposed wall");
                assert_eq!(end.lanes().count(), 3);
                let uv = end.inner_point();
                assert!(end.normal(uv).dot(Vec3::X) > 0.0, "the exposed wall faces the round");
                for e in [rim, imprint] {
                    let directions: Vec<_> = world.edge(e).lanes().map(|l| l.direction()).collect();
                    assert_eq!(directions.len(), 2);
                    assert_ne!(directions[0], directions[1]);
                }
            }
        }
    }
}

#[test]
fn the_round_of_a_corner_follows_a_rectangular_opening_between_the_two_cuts_of_its_rim() {
    // At radius 5 the centre (5, 5) cuts the two walls of the opening at (1, 2) and (2, 1).
    // What the pocket and the round both take is a right triangle of legs 1 less the circular
    // segment between those points, over the whole depth of the pocket.
    let (width, height, radius) = (18.0, 12.0, 5.0);
    let angle = 2.0 * asin(sqrt(2.0) / (2.0 * radius));
    let common = 0.5 - radius * radius * (angle - sin(angle)) / 2.0;
    for depth in [4.0, height] {
        for split in [false, true] {
            let mut world = World::new();
            let top = Vec3::Z * height;
            let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(width, width, height));
            let bottom = if depth == height { -1.0 } else { height - depth };
            let hole = block(
                &mut world,
                2,
                Vec3::new(1.0, 1.0, bottom),
                Vec3::new(13.0, 13.0, height + 1.0),
            );
            world.boolean(body, &[hole], BoolOp::Subtract).expect("the opening");
            let edge = edge_between(&world, body, Vec3::ZERO, top);
            let mut selected = vec![edge];
            if split {
                let rim = edge_between(&world, body, Vec3::new(1.0, 1.0, height), Vec3::new(1.0, 13.0, height));
                selected.insert(0, bisect(&mut world, edge));
                bisect(&mut world, rim);
            }
            name_all(&mut world);
            fillet(&mut world, body, &[(selected, radius)])
                .unwrap_or_else(|e| panic!("depth {depth}, split {split}: {e:?}"));
            let expected = height * (width * width - spandrel(radius)) - depth * (12.0 * 12.0 - common);
            assert_valid_with_volume(&mut world, body, expected);
            for (x, y) in [(1.0, 2.0), (2.0, 1.0)] {
                let from = Vec3::new(x, y, height - depth);
                let to = Vec3::new(x, y, height);
                let mut contact = vec![from, to];
                let joint = height / 2.0;
                if split && from.z < joint {
                    contact.insert(1, Vec3::new(x, y, joint));
                }
                for pair in contact.windows(2) {
                    let wall = edge_between(&world, body, pair[0], pair[1]);
                    let lanes: Vec<_> = world.edge(wall).lanes().map(|l| l.direction()).collect();
                    assert_eq!(lanes.len(), 2);
                    assert_ne!(lanes[0], lanes[1]);
                }
            }
        }
    }
}

#[test]
fn a_cap_grows_where_the_contact_curve_meets_the_continuation_of_its_edge() {
    // The top edge of the L along y = 4 from x = 4 to 10, r = 2. At (4, 4, 10) the contact curve on the top face
    // (y = 2) meets the top edge of the face x = 4 behind the vertex: that face grows by the spandrel. The L loses the
    // spandrel over the length 6: 640 − (1 − π/4)·4·6.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 640.0 - spandrel(2.0) * 6.0);
}

#[test]
fn the_four_top_edges_of_a_cube_meet_in_mitres() {
    // Every edge loses the spandrel over its length 10, and at each of the four corners the regions of both
    // edges overlap where both cylinders cut: at the height w above their axes the square of side r − √(r² − w²), so
    // ∫₀^r (r − √(r² − w²))² dw = r³·(5/3 − π/2) is counted twice. 1000 − 4·(1 − π/4)·4·10 + 4·8·(5/3 − π/2).
    // With r = 4 the regions of the blends that stay reach into the balls of their neighbours far from the mitres,
    // where the choice of the pieces must not take them for wedges.
    for r in [2.0, 4.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        let edges = vec![
            edge_between(&world, body, p(0.0, 0.0), p(10.0, 0.0)),
            edge_between(&world, body, p(10.0, 0.0), p(10.0, 10.0)),
            edge_between(&world, body, p(10.0, 10.0), p(0.0, 10.0)),
            edge_between(&world, body, p(0.0, 10.0), p(0.0, 0.0)),
        ];
        let result = fillet(&mut world, body, &[(edges, r)]).expect("the blend succeeds");
        assert_eq!(result.faces.len(), 4, "r = {r}");
        let overlap = r * r * r * (5.0 / 3.0 - PI / 2.0);
        assert_valid_with_volume(&mut world, body, 1000.0 - 4.0 * spandrel(r) * 10.0 + 4.0 * overlap);
    }
}

#[test]
fn three_edges_at_a_corner_of_a_cube_meet_in_a_sphere() {
    // r = 2 on the three edges at (0, 0, 10): each loses the spandrel over 10 − r beyond the box of side r at the
    // corner, and that box keeps only the eighth of the ball, r³·(1 − π/6). 1000 − 3·(1 − π/4)·4·8 − 8·(1 − π/6).
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 4, "three blends and the corner");
    let r: f64 = 2.0;
    let removed = 3.0 * spandrel(r) * (10.0 - r) + r * r * r * (1.0 - PI / 6.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - removed);
}

#[test]
fn the_rim_of_a_cylinder_becomes_a_torus() {
    // The top circle of the cylinder R = 10, H = 10 with r = 2 (Pappus): the spandrel turns about the axis at the
    // distance R − r + r/(6·(1 − π/4)) of its centroid. π·100·10 − 2π·(8 + 1.5533)·(1 − π/4)·4.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
        .map(|e| e.id())
        .expect("the top rim");
    let result = fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 2.0;
    let removed = 2.0 * PI * (10.0 - r + spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, PI * 100.0 * 10.0 - removed);
}

#[test]
fn the_rim_of_a_rod_rounded_with_its_radius_becomes_a_hemisphere() {
    // The top circle of the cylinder R = 5, H = 10 with r = 5: the ball touches the lid only at its centre, the lid
    // vanishes, and the rod ends in a hemisphere on its wall at z = 5. π·25·5 + 2/3·π·125.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
        .map(|e| e.id())
        .expect("the top rim");
    let result = fillet(&mut world, body, &[(vec![rim], 5.0)]).expect("the hemisphere");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(
        world.body(body).faces().count(),
        3,
        "the bottom, the wall and the hemisphere"
    );
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Sphere(_)));
    assert_valid_with_volume(&mut world, body, PI * 25.0 * 5.0 + 2.0 / 3.0 * PI * 125.0);
}

/// A lens: the balls of radius 10 about (0, ±4, 0) in common (their outline on x ≥ 0 revolved about y). Returns the
/// body and its rim, the circle of radius √84 in the plane y = 0.
fn lens(world: &mut World) -> (BodyId, EdgeId) {
    let (ball, offset) = (10.0, 4.0);
    let half = sqrt(ball * ball - offset * offset);
    let arc = |o: Vec3, t0: f64, t1: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(o, Vec3::Z, Vec3::X).expect("not parallel"),
            ball,
        )),
        t0,
        t1,
        direction: Direction::Along,
        name: crate::tests::entity(n),
    };
    let (bottom, top) = (Vec3::new(0.0, offset - ball, 0.0), Vec3::new(0.0, ball - offset, 0.0));
    let (lower, upper) = (Vec3::new(0.0, offset, 0.0), Vec3::new(0.0, -offset, 0.0));
    let rim = Vec3::new(half, 0.0, 0.0);
    let outline = [ProfileLoop {
        segments: vec![
            arc(lower, -PI / 2.0, atan2(-offset, half), 1),
            arc(upper, atan2(offset, half), PI / 2.0, 2),
            segment(top, bottom, 3),
        ],
        corners: vec![bottom, rim, top],
    }];
    let profile = sheet(world, &outline);
    let body = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            2.0 * PI,
            Name::numbered(None, Token::Body, 2),
            |w, cell| match cell {
                SweepCell::Side(e, _) => Some(Name::created(
                    Name::numbered(None, Token::Revolve, 1),
                    Token::Side,
                    w.edge(e).name().into_iter().cloned().collect(),
                )),
                _ => None,
            },
        )
        .expect("the lens");
    world.remove_body(profile);
    name_all(world);
    let edge = world
        .body(body)
        .edges()
        .find(|e| e.is_ring())
        .map(|e| e.id())
        .expect("the rim");
    (body, edge)
}

#[test]
fn a_round_of_the_rim_of_a_lens_with_its_inscribed_ball_loses_both_faces_and_fails() {
    // The largest ball in the lens has r = 6 about its centre and touches each face in a point on the axis, a pole on
    // both sides: both faces lie whole in the strips, no face of the body is left, and the piece has no rim that could
    // bound anything.
    let mut world = World::new();
    let (body, rim) = lens(&mut world);
    let error = fillet(&mut world, body, &[(vec![rim], 6.0)]).expect_err("no face of the lens is left");
    assert_eq!(error, BlendError::ConsumesBody(rim));
}

#[test]
fn a_round_of_the_rim_of_a_lens_just_below_its_inscribed_ball_keeps_both_faces() {
    // The general case of the test above: both faces keep a small cap about the axis.
    let mut world = World::new();
    let (body, rim) = lens(&mut world);
    let result = fillet(&mut world, body, &[(vec![rim], 5.9)]).expect("the torus between the caps");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 3);
}

/// A plate 1 thick, 30 long and 10 high on a floor; its end face on x = 30, 1 wide, keeps its plane or, with `nurbs`,
/// is a NURBS patch on that plane with the parameters of the plane over the face. Returns the body and the foot of the
/// long side y = 1 of the plate.
fn plate_on_a_floor(world: &mut World, nurbs: bool) -> (BodyId, EdgeId) {
    use pm_geometry::{KnotVector, NurbsSurface};
    let floor = block(world, 1, Vec3::new(-20.0, -20.0, -10.0), Vec3::new(50.0, 20.0, 0.0));
    let plate = block(world, 2, Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 1.0, 10.0));
    let united = world.boolean(floor, &[plate], BoolOp::Unite).expect("the union").bodies[0];
    name_all(world);
    let end = world
        .body(united)
        .faces()
        .find(|f| {
            f.lanes().count() == 4
                && f.lanes()
                    .all(|l| (l.start_vertex().expect("a vertex").point().x - 30.0).abs() < 1e-9)
                && f.space_box().max.y - f.space_box().min.y < 2.0
        })
        .map(|f| f.id())
        .expect("the end face of the plate");
    if nurbs {
        let face = world.face(end);
        let Surface::Plane(plane) = face.surface() else {
            panic!("a plane")
        };
        let (frame, uv) = (*plane.frame(), face.uv_box());
        let knots = |lo: f64, hi: f64| Arc::new(KnotVector::new(1, vec![lo, lo, hi, hi], false).expect("valid knots"));
        let at = |u: f64, v: f64| frame.origin() + frame.x() * u + frame.y() * v;
        let points = vec![
            at(uv.min.x, uv.min.y),
            at(uv.min.x, uv.max.y),
            at(uv.max.x, uv.min.y),
            at(uv.max.x, uv.max.y),
        ];
        let patch = NurbsSurface::new(knots(uv.min.x, uv.max.x), knots(uv.min.y, uv.max.y), points, Vec::new())
            .expect("regular");
        world.face_mut(end).set_surface(Surface::Nurbs(Arc::new(patch)));
    }
    let foot = edge_between(world, united, Vec3::new(0.0, 1.0, 0.0), Vec3::new(30.0, 1.0, 0.0));
    (united, foot)
}

#[test]
fn a_nurbs_face_narrower_than_the_round_at_its_foot_grows_up_to_the_round_like_a_plane() {
    // The end face of the plate, 1 wide, grows sideways along the round of the foot by the radius. The patch on the
    // plane of the end face gives the same result as the plane; for r > 1 it has to grow by more than its own width.
    for r in [0.5, 2.0, 5.0] {
        let [on_plane, on_patch] = [false, true].map(|nurbs| {
            let mut world = World::new();
            let (body, foot) = plate_on_a_floor(&mut world, nurbs);
            let before = world
                .body(body)
                .mass_properties(VOLUME_TARGET)
                .expect("converges")
                .volume;
            fillet(&mut world, body, &[(vec![foot], r)]).expect("the round of the foot");
            world
                .body(body)
                .mass_properties(VOLUME_TARGET)
                .expect("converges")
                .volume
                - before
        });
        let spandrel = (1.0 - PI / 4.0) * r * r * 30.0;
        assert!(
            (on_plane - spandrel).abs() < 1e-6,
            "r = {r}: {on_plane} against {spandrel}"
        );
        assert!(
            (on_patch - on_plane).abs() < 1e-6,
            "r = {r}: {on_patch} against {on_plane}"
        );
    }
}

/// The cube of edge 20 with a cavity from `low` to `high` inside it, and the edge at y = 0, z = 20 along x.
fn cube_with_a_cavity(world: &mut World, low: Vec3, high: Vec3) -> (BodyId, EdgeId) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 20.0));
    let tool = block(world, 2, low, high);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the cavity");
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(20.0, 0.0, 20.0));
    (body, edge)
}

#[test]
fn a_cavity_whole_in_the_spandrel_of_a_round_goes_with_it() {
    // A round of r = 10 about (y, z) = (10, 10): the far corner of the cavity at (1.5, 18.5) lies 12.0 from that
    // centre, so all of the cavity lies in the material the round takes away, and the body is the rounded cube alone.
    let mut world = World::new();
    let (body, edge) = cube_with_a_cavity(&mut world, Vec3::new(5.0, 0.5, 18.5), Vec3::new(7.0, 1.5, 19.5));
    assert_eq!(world.body(body).shells().count(), 2);
    fillet(&mut world, body, &[(vec![edge], 10.0)]).expect("the round");
    assert_eq!(world.body(body).shells().count(), 1);
    assert_valid_with_volume(&mut world, body, 8000.0 - (1.0 - PI / 4.0) * 100.0 * 20.0);
}

#[test]
fn a_round_that_passes_through_a_cavity_fails_where_it_breaks_in() {
    // The same round through a cavity from (2, 16) to (4, 18): its corner (4, 16) lies 8.5 from the centre of the ball,
    // inside it, and its corner (2, 18) 11.3, in the spandrel: the sheet passes through the cavity, whose faces border
    // no strip.
    let mut world = World::new();
    let (body, edge) = cube_with_a_cavity(&mut world, Vec3::new(5.0, 2.0, 16.0), Vec3::new(7.0, 4.0, 18.0));
    let outer = world.edge(edge).lanes().next().expect("a lane").face().shell().id();
    let faces: Vec<_> = world
        .body(body)
        .faces()
        .filter(|f| f.shell().id() != outer)
        .map(|f| f.id())
        .collect();
    let error = fillet(&mut world, body, &[(vec![edge], 10.0)]).expect_err("the round breaks into the cavity");
    assert!(
        matches!(error, BlendError::Breakthrough(f) if faces.contains(&f)),
        "{error:?}"
    );
}

#[test]
fn the_bottom_of_a_blind_hole_rounded_with_its_radius_becomes_a_hemisphere() {
    // A blind hole of radius 2 from the top of the cube down to z = 4, its bottom rim rounded with r = 2 (concave):
    // the bottom vanishes and the hole ends in a hemisphere about (5, 5, 6). 1000 − π·4·4 − 2/3·π·8.
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, 4.0, 8.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).z - 4.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the bottom rim");
    let result = fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("the hemisphere");
    assert_eq!(result.faces.len(), 1);
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Sphere(_)));
    assert_valid_with_volume(&mut world, body, 1000.0 - PI * 4.0 * 4.0 - 2.0 / 3.0 * PI * 8.0);
}

/// A block 80 x 40 x 30 under z = 0 with a through hole of r = 5 whose axis stands 6 from the side y = -20, and the
/// top edge of that side.
fn block_with_a_hole_near_its_side(world: &mut World) -> (BodyId, EdgeId) {
    let body = block(world, 1, Vec3::new(-40.0, -20.0, -30.0), Vec3::new(40.0, 20.0, 0.0));
    let frame = Frame::new(Vec3::new(0.0, -14.0, -40.0), Vec3::Z, Vec3::X).expect("not parallel");
    let tool = column_on(world, 2, frame, 5.0, 50.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(-40.0, -20.0, 0.0), Vec3::new(40.0, -20.0, 0.0));
    (body, edge)
}

/// What notches over every overflowed edge and rolls along none: the notch alone.
pub(crate) fn notching_only() -> BlendOptions {
    BlendOptions {
        overflow: OverflowPolicy {
            cliff: false,
            notch: true,
            keep: false,
            keep_before_rounds: false,
        },
        ..BlendOptions::default()
    }
}

/// What keeps every overflowed edge or fails.
fn keeping_every_edge() -> BlendOptions {
    BlendOptions {
        overflow: OverflowPolicy {
            cliff: true,
            notch: false,
            keep: true,
            keep_before_rounds: false,
        },
        ..BlendOptions::default()
    }
}

#[test]
fn a_round_keeping_the_rim_of_a_hole_rolls_along_it_and_leaves_more_than_the_notch() {
    // r = 4 and 5: the contact curve y = -20 + r runs on the side of the axis towards the edge, over the hole. The ball
    // rolls along the near half of the rim between its crossings, three faces in all, and the round takes less than the
    // cylinder, which cuts the wall of the hole.
    for radius in [4.0, 5.0] {
        let mut kept = World::new();
        let (body, edge) = block_with_a_hole_near_its_side(&mut kept);
        let result = fillet_with(&mut kept, body, &[(vec![edge], radius)], keeping_every_edge()).expect("the kept rim");
        assert_eq!(result.faces.len(), 3, "r = {radius}");
        let target = 1e-6;
        let volume = kept.body(body).mass_properties(target).expect("measures").volume;
        assert_valid_with_volume(&mut kept, body, volume);
        let mut notched = World::new();
        let (other, edge) = block_with_a_hole_near_its_side(&mut notched);
        fillet(&mut notched, other, &[(vec![edge], radius)]).expect("the notch");
        let plain = notched.body(other).mass_properties(target).expect("measures").volume;
        assert!(volume > plain + 1.0, "r = {radius}: {volume} kept, {plain} notched");
    }
}

#[test]
fn the_place_of_a_failure_on_its_edge_is_given_where_the_curve_of_the_edge_is_defined() {
    // TooBig and CannotRunOut name a place on their edge: on a line of a block, its point. On the data of an
    // intersection, its point within the data and none beyond them, where a blend along the continuation failed but
    // the edge holds no point. Another failure, or an edge no longer in the world, names none.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
    let line = world.body(body).edges().next().expect("a block has edges");
    let (edge, t) = (line.id(), (line.t0() + line.t1()) / 2.0);
    let at = line.curve().eval(t);
    let vertex = line.start().expect("an open edge").id();
    assert_eq!(
        BlendError::NoSection(edge, SectionStop::limit(t)).place_on_edge(&world),
        Some(at)
    );
    assert_eq!(BlendError::CannotRunOut(edge, t).place_on_edge(&world), Some(at));
    assert_eq!(BlendError::NoCap(vertex).place_on_edge(&world), None);
    for error in [
        BlendError::NoSection(edge, SectionStop::limit(t)),
        BlendError::CannotRunOut(edge, t),
        BlendError::AngleMisses(edge, t),
    ] {
        assert_eq!(error.sectionless_place(), Some((edge, t)));
    }
    assert_eq!(BlendError::NoCap(vertex).sectionless_place(), None);
    assert_eq!(BlendError::Consumed(edge).sectionless_place(), None);
    let (min, max) = (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0));
    let (_, cut) = crate::sweep_tests::square_ring_cut_by(&mut world, min, max);
    let data = world.edge(cut[0]);
    let range = data
        .curve()
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("the data");
    let middle = (range.lo() + range.hi()) / 2.0;
    assert_eq!(
        BlendError::NoSection(cut[0], SectionStop::limit(middle)).place_on_edge(&world),
        Some(data.curve().eval(middle))
    );
    let beyond = range.hi() + (range.hi() - range.lo());
    assert_eq!(
        BlendError::NoSection(cut[0], SectionStop::limit(beyond)).place_on_edge(&world),
        None
    );
    world.remove_body(body);
    assert_eq!(
        BlendError::NoSection(edge, SectionStop::limit(t)).place_on_edge(&world),
        None
    );
}

/// [`block_with_a_hole_near_its_side`] with the hole about (x, −14) and the top edge of the side y = −20 in two
/// edges, split at x = 0 by a corner of the profile: the two edges as one chain.
fn block_with_a_hole_beside_a_joint_of_its_side(world: &mut World, x: f64) -> (BodyId, [EdgeId; 2]) {
    let c = [
        Vec3::new(-40.0, -20.0, -30.0),
        Vec3::new(0.0, -20.0, -30.0),
        Vec3::new(40.0, -20.0, -30.0),
        Vec3::new(40.0, 20.0, -30.0),
        Vec3::new(-40.0, 20.0, -30.0),
    ];
    let loops = [crate::ProfileLoop {
        segments: (0..c.len())
            .map(|i| segment(c[i], c[(i + 1) % c.len()], i as u32 + 1))
            .collect(),
        corners: c.to_vec(),
    }];
    let body = extruded(world, 1, -30.0, &loops, 30.0);
    let frame = Frame::new(Vec3::new(x, -14.0, -40.0), Vec3::Z, Vec3::X).expect("not parallel");
    let tool = column_on(world, 2, frame, 5.0, 50.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(world);
    let left = edge_between(world, body, Vec3::new(-40.0, -20.0, 0.0), Vec3::new(0.0, -20.0, 0.0));
    let right = edge_between(world, body, Vec3::new(0.0, -20.0, 0.0), Vec3::new(40.0, -20.0, 0.0));
    (body, [left, right])
}

#[test]
fn a_round_rolling_on_a_rim_across_a_joint_ends_the_curves_of_the_rim_on_its_blends_with_the_rim() {
    // The rim of the hole beside the joint: the balls of both edges roll along it, and the corner between their pieces
    // lies on the rim, placed by the first piece. The curve of the rim on the blend of the second was fitted from the
    // foot of the end of its contact curve, 7.4·10⁻¹⁰ (r = 4) and 3.9·10⁻⁹ (r = 5) inside the end of the edge the rim
    // became there, which then evaluated it beyond its range. Each curve of the rim now runs between the parameters of
    // its corners: every edge lies within the range of the curves of its lanes.
    for (radius, x) in [(4.0, 1.3), (5.0, 3.1)] {
        let mut world = World::new();
        let (body, chain) = block_with_a_hole_beside_a_joint_of_its_side(&mut world, x);
        let result = fillet_with(&mut world, body, &[(chain.to_vec(), radius)], keeping_every_edge());
        assert_eq!(result.expect("the kept rim").faces.len(), 4, "r = {radius}");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![]);
        for e in world.body(body).edges() {
            for lane in e.lanes() {
                let pm_geometry::PCurve::Nurbs2(fitted) = lane.pcurve() else {
                    continue;
                };
                let (k0, k1) = fitted.knots().range();
                let within = |t: f64, end: f64, beyond: Comparison| pm_numerics::compare_parameters(t, end) != beyond;
                assert!(
                    within(e.t0(), k0, Comparison::Less) && within(e.t1(), k1, Comparison::Greater),
                    "r = {radius}: {:?} over [{}, {}], its curve on {} over [{k0}, {k1}]",
                    e.id(),
                    e.t0(),
                    e.t1(),
                    lane.face().surface()
                );
            }
        }
    }
}

#[test]
fn a_round_keeping_the_rim_of_a_hole_goes_on_up_to_near_its_axis() {
    // The contact curve y = -20 + r reaches the axis of the hole at r = 6. Near it the ball pivots about one point of
    // the rim, and swings to the other within a short stretch of u, its foot turning hundreds of times as fast as it
    // moves. The volume goes on smoothly: by about the same over two equal steps of the radius.
    //
    // Without the check of the pieces of the round against their cut ([`crate::blend::unverified`]): a fold of the
    // blend runs just outside the face along the contact curve next to the axis, which is the known limit of the
    // proof that a joint is all two pieces share; the search then takes 15 s per radius and leaves the pair
    // undecided.
    let volume_at = |radius: f64| {
        let mut world = World::new();
        let (body, edge) = block_with_a_hole_near_its_side(&mut world);
        let result = crate::blend::unverified(|| {
            fillet_with(&mut world, body, &[(vec![edge], radius)], keeping_every_edge()).expect("the round")
        });
        assert_eq!(result.faces.len(), 3, "r = {radius}");
        world.body(body).mass_properties(1e-3).expect("measures").volume
    };
    // Each radius rounds a block of its own on a thread of its own, which leaves its checks out for itself alone.
    let volumes = std::thread::scope(|scope| {
        [5.9, 5.94, 5.98]
            .map(|radius| scope.spawn(move || volume_at(radius)))
            .map(|thread| thread.join().unwrap_or_else(|abort| std::panic::resume_unwind(abort)))
    });
    let (first, second) = (volumes[1] - volumes[0], volumes[2] - volumes[1]);
    assert!((first - second).abs() < 0.2 * first.abs(), "{volumes:?}");
}

#[test]
fn a_round_that_cannot_keep_the_rim_of_a_hole_fails_where_the_defaults_build() {
    // r = 8: the contact curve runs past the axis, and the near half of the rim lies under the strip. r = 13: it runs
    // past the hole altogether, and nothing crosses the rim the strip covers.
    for radius in [8.0, 13.0] {
        let mut world = World::new();
        let (body, edge) = block_with_a_hole_near_its_side(&mut world);
        let failure = fillet_with(&mut world, body, &[(vec![edge], radius)], keeping_every_edge())
            .expect_err("no ball keeps that rim");
        assert!(
            matches!(failure, BlendError::Overflow(e, _) if e == edge),
            "r = {radius}: {failure:?}"
        );
        let mut world = World::new();
        let (body, edge) = block_with_a_hole_near_its_side(&mut world);
        fillet(&mut world, body, &[(vec![edge], radius)]).expect("the defaults run over it");
    }
}

#[test]
fn a_concave_round_runs_straight_over_a_hole_its_contact_curve_crosses() {
    // The inner edge of `l_block` rounded with r = 2, a hole of radius 1 through the wall y = 4 about the contact curve
    // x = 6 of the round. The rim of the hole has the opposite convexity, but no ball rolls around it: the contact
    // curve comes back to the wall beyond it, the cylinder runs straight on as in the reference of library part
    // 00216418, and the hole grows through the spandrel up to the blend. At the distance s from the contact curve the
    // hole has the chord 2·√(1 − s²) and the spandrel the depth 2 − √(4 − s²):
    // 640 − π·1·4 + 10·(1 − π/4)·4 − ∫ chord·depth ds over s in [0, 1].
    let mut world = World::new();
    let body = l_block(&mut world);
    let frame = Frame::new(Vec3::new(6.0, -1.0, 5.0), Vec3::Y, Vec3::X).expect("not parallel");
    let tool = column_on(&mut world, 2, frame, 1.0, 6.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the round over the hole");
    assert_eq!(result.faces.len(), 1);
    let steps = 4000;
    let through: f64 = (0..steps)
        .map(|k| {
            let s = (f64::from(k) + 0.5) / f64::from(steps);
            2.0 * pm_numerics::sqrt(1.0 - s * s) * (2.0 - pm_numerics::sqrt(4.0 - s * s)) / f64::from(steps)
        })
        .sum();
    assert_valid_with_volume(&mut world, body, 640.0 - PI * 4.0 + 10.0 * spandrel(2.0) - through);
}

#[test]
fn the_rim_of_a_hole_becomes_a_torus() {
    // A hole of radius 3 through the cube, its top rim with r = 1: the spandrel turns at R + r − r/(6·(1 − π/4)).
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
        .map(|e| e.id())
        .expect("the top rim of the hole");
    let result = fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 1.0;
    let removed = 2.0 * PI * (3.0 + r - spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, 1000.0 - PI * 9.0 * 10.0 - removed);
}

#[test]
fn the_foot_of_a_boss_gains_a_concave_torus() {
    // A cylinder R = 3, 5 high, united onto the top of the cube; its foot with r = 1 gains the spandrel turning at
    // R + r − r/(6·(1 − π/4)).
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, 10.0, 5.0);
    world.boolean(body, &[tool], BoolOp::Unite).expect("the boss");
    name_all(&mut world);
    let foot = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).z - 10.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the foot of the boss");
    let result = fillet(&mut world, body, &[(vec![foot], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 1.0;
    let added = 2.0 * PI * (3.0 + r - spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, 1000.0 + PI * 9.0 * 5.0 + added);
}

/// A rectangle from (0, 0) to (20, 10) with corners rounded by 3, extruded 10 up from z = 0.
pub(crate) fn rounded_block(world: &mut World) -> BodyId {
    rounded_prism(world, 1, 0.0, 10.0)
}

/// The rectangle from (0, 0) to (20, 10) with corners rounded by 3, extruded `height` up from z = `z` into a solid
/// named after `n`, its objects named.
fn rounded_prism(world: &mut World, n: u32, z: f64, height: f64) -> BodyId {
    prism_with_corners(world, n, (z, height), (3.0, 3.0), |frame| {
        Curve::Circle(Circle::new(frame, 3.0))
    })
}

/// The block (0, 0, 0)–(20, 10, 10) whose upright edges are quarters of ellipses with the semi-axes `rx` along x and
/// `ry` along y, `rx` ≥ `ry`: most tightly curved where they meet the short walls, with the radius `ry`²/`rx`.
fn block_with_elliptical_corners(world: &mut World, (rx, ry): (f64, f64)) -> BodyId {
    prism_with_corners(world, 1, (0.0, 10.0), (rx, ry), |frame| {
        Curve::Ellipse(Ellipse::new(frame, rx, ry))
    })
}

/// The rectangle from (0, 0) to (20, 10) whose corners are quarters of `round`, a closed curve of the semi-axes `rx`
/// along x and `ry` along y about the origin of the frame it is given, extruded `height` up from z = `z` into a solid
/// named after `n`, its objects named.
fn prism_with_corners(
    world: &mut World,
    n: u32,
    (z, height): (f64, f64),
    (rx, ry): (f64, f64),
    round: impl Fn(Frame) -> Curve,
) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, z);
    let arc = |cx: f64, cy: f64, t0: f64, n: u32| ProfileSegment {
        curve: round(Frame::new(p(cx, cy), Vec3::Z, Vec3::X).expect("not parallel")),
        t0,
        t1: t0 + PI / 2.0,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let loops = [ProfileLoop {
        segments: vec![
            segment(p(rx, 0.0), p(20.0 - rx, 0.0), 1),
            arc(20.0 - rx, ry, -PI / 2.0, 2),
            segment(p(20.0, ry), p(20.0, 10.0 - ry), 3),
            arc(20.0 - rx, 10.0 - ry, 0.0, 4),
            segment(p(20.0 - rx, 10.0), p(rx, 10.0), 5),
            arc(rx, 10.0 - ry, PI / 2.0, 6),
            segment(p(0.0, 10.0 - ry), p(0.0, ry), 7),
            arc(rx, ry, PI, 8),
        ],
        corners: vec![
            p(rx, 0.0),
            p(20.0 - rx, 0.0),
            p(20.0, ry),
            p(20.0, 10.0 - ry),
            p(20.0 - rx, 10.0),
            p(rx, 10.0),
            p(0.0, 10.0 - ry),
            p(0.0, ry),
        ],
    }];
    let body = extruded(world, n, z, &loops, height);
    name_all(world);
    body
}

/// The volume of the rounded block: (20·10 − (4 − π)·9)·10.
fn rounded_block_volume() -> f64 {
    (200.0 - (4.0 - PI) * 9.0) * 10.0
}

#[test]
fn tangent_propagation_uses_the_geometry_when_smooth_flags_are_unset() {
    // The same rim with and without the construction flags of its smooth side joins. Booleans and imported
    // boundaries may conservatively leave those flags unset; their normals still define the same eight-piece rim.
    for r in [1.0, 2.5] {
        for clear_flags in [false, true] {
            let mut world = World::new();
            let body = rounded_block(&mut world);
            if clear_flags {
                let smooth: Vec<_> = world
                    .body(body)
                    .edges()
                    .filter(|edge| edge.is_smooth())
                    .map(|edge| edge.id())
                    .collect();
                assert!(!smooth.is_empty());
                for edge in smooth {
                    world.edge_mut(edge).set_smooth(false);
                }
            }
            let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
            let result = fillet(&mut world, body, &[(vec![edge], r)]).expect("the complete tangential rim");
            assert_eq!(result.faces.len(), 8, "radius {r}, cleared flags {clear_flags}");
            let removed = spandrel(r) * 36.0 + 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
            assert_valid_with_volume(&mut world, body, rounded_block_volume() - removed);
        }
    }
}

#[test]
fn one_edge_of_a_rounded_rim_propagates_around_it() {
    // One straight top edge with r = 1 propagates over the tangential arcs around the whole rim: the spandrel along
    // the straight pieces 2·14 + 2·4 = 36, and around the arcs (a whole turn together) at the distance
    // 3 − r + r/(6·(1 − π/4)) of its centroid from their centres (Pappus).
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 8, "one piece per edge of the rim");
    let shell = world.body(body).outer_shell().expect("a shell");
    assert_eq!(shell.genus(), Ok(0), "the pieces of tori at the arcs are discs");
    let r = 1.0;
    let removed = spandrel(r) * 36.0 + 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, rounded_block_volume() - removed);
}

/// The volume of the rounded rectangle of [`rounded_prism`] (20 by 10, corners of radius 3) `height` high whose rim
/// at one end is rounded all around with `r`, from its slices: at the height σ from the plane of the centres of the
/// balls towards that end the slice is the rounded rectangle inset by d = r − q, q = √(r² − σ²), the area
/// (20 − 2d)·(10 − 2d) − (4 − π)·(3 − d)², whose corners turn sharp where d passes 3. That is the round of the straight
/// edges with the tori of the arcs, and beyond the radius of the arcs the tori trimmed at their apices with the
/// straight blends meeting each other in mitres: the general case of both. Integrated in closed form with
/// ∫q dσ = (σ·q + r²·asin(σ/r))/2 and ∫q² dσ = r²·σ − σ³/3, up to S where d reaches 3 (or r).
///
/// The same holds for the floor of a pocket of that outline rounded all around, `height` its depth: the air in it.
fn inset_volume(height: f64, r: f64) -> f64 {
    let (a, b, corner) = (20.0 - 2.0 * r, 10.0 - 2.0 * r, 3.0);
    let base = 200.0 - (4.0 - PI) * corner * corner;
    // ∫ (a + 2q)·(b + 2q) dσ over [0, r].
    let rectangle = a * b * r + 2.0 * (a + b) * PI * r * r / 4.0 + 8.0 * r * r * r / 3.0;
    // ∫ (e + q)² dσ over [0, S] with e = 3 − r, where 3 − d = e + q.
    let e = corner - r;
    let s = if r <= corner { r } else { sqrt(r * r - e * e) };
    let q = sqrt(r * r - s * s);
    let once = (s * q + r * r * asin(s / r)) / 2.0;
    let twice = r * r * s - s * s * s / 3.0;
    let corners = e * e * s + 2.0 * e * once + twice;
    base * (height - r) + rectangle - (4.0 - PI) * corners
}

#[test]
fn the_volume_of_the_inset_slices_is_that_of_the_tori_below_the_radius_of_the_arcs() {
    // The check of the formula against Pappus, as in `one_edge_of_a_rounded_rim_propagates_around_it`.
    for r in [1.0, 2.5] {
        let removed = spandrel(r) * 36.0 + 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
        let got = inset_volume(10.0, r);
        assert!(
            (got - (rounded_block_volume() - removed)).abs() < 1e-9,
            "r = {r}: {got}"
        );
    }
}

#[test]
fn a_rim_rounded_wider_than_its_corner_arcs_trims_their_bands_at_the_apex() {
    // The arcs of radius 3 at the corners rounded with r > 3: the centre of the ball lies beyond their axes, and the
    // band of each lemon torus folds beyond the axis. It is trimmed there, at its apex, and the blends of the straight
    // edges beside it meet each other in a mitre from the apex down to the crossing (r, r) of their contact curves on
    // the top. Checked against the inset slices, the general case, below, at and above the radius of the arcs: the
    // volume runs on continuously through the sphere at r = 3.
    for r in [2.0, 3.0, 3.5, 4.0] {
        let mut world = World::new();
        let body = rounded_block(&mut world);
        let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let result = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        assert_eq!(result.faces.len(), 8, "r = {r}: one piece per edge of the rim");
        if r > 3.0 {
            let apex = Vec3::new(3.0, 3.0, 10.0 - r + sqrt(r * r - (r - 3.0) * (r - 3.0)));
            let crossing = Vec3::new(r, r, 10.0);
            let mitre = edge_between(&world, body, apex, crossing);
            assert!(!world.edge(mitre).is_smooth(), "r = {r}: the mitre is sharp");
        }
        assert_valid_with_volume(&mut world, body, inset_volume(10.0, r));
    }
}

/// A block from (−5, −5, 0) to (25, 15, 10) with the rounded rectangle of [`rounded_prism`] cut 6 deep from its top:
/// a pocket whose walls meet in arcs of radius 3, its floor at z = 4.
fn rounded_pocket(world: &mut World) -> BodyId {
    let body = block(world, 1, Vec3::new(-5.0, -5.0, 0.0), Vec3::new(25.0, 15.0, 10.0));
    let tool = rounded_prism(world, 2, 4.0, 10.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the pocket");
    name_all(world);
    body
}

#[test]
fn the_floor_of_a_pocket_rounded_wider_than_its_corner_arcs_trims_their_bands_at_the_apex() {
    // The concave counterpart: the ball in the air of the pocket does not fit into its corners of radius 3, the bands
    // of the lemon tori there fold beyond their axes, and the straight blends meet in mitres from the apices up to the
    // crossings of their contact curves on the floor. The air left in the pocket is the inset of its slices.
    for r in [2.0, 4.0] {
        let mut world = World::new();
        let body = rounded_pocket(&mut world);
        let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 4.0), Vec3::new(17.0, 0.0, 4.0));
        let result = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        assert_eq!(result.faces.len(), 8, "r = {r}: one piece per edge of the floor");
        assert_valid_with_volume(&mut world, body, 6000.0 - inset_volume(6.0, r));
    }
}

/// A stadium 6 wide, its straight sides from x = 3 to 13 at y = 0 and y = 6 joined by half circles of radius 3,
/// extruded 10 up from z = 0, its objects named.
fn stadium(world: &mut World) -> BodyId {
    stadium_of(world, 10.0)
}

/// [`stadium`] extruded `height` up from z = 0.
pub(crate) fn stadium_of(world: &mut World, height: f64) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let arc = |cx: f64, t0: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(p(cx, 3.0), Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
        )),
        t0,
        t1: t0 + PI,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let loops = [ProfileLoop {
        segments: vec![
            segment(p(3.0, 0.0), p(13.0, 0.0), 1),
            arc(13.0, -PI / 2.0, 2),
            segment(p(13.0, 6.0), p(3.0, 6.0), 3),
            arc(3.0, PI / 2.0, 4),
        ],
        corners: vec![p(3.0, 0.0), p(13.0, 0.0), p(13.0, 6.0), p(3.0, 6.0)],
    }];
    let body = extruded(world, 1, 0.0, &loops, height);
    name_all(world);
    body
}

#[test]
fn a_fold_whose_neighbours_do_not_meet_is_not_trimmed() {
    // The rim of a stadium 6 wide rounded with 4: at each half circle the band folds beyond its axis, but the
    // straight blends beside it, on the two long sides, run parallel; their contact curves on the top never cross,
    // and no cut of the two closes the swallowtail.
    let mut world = World::new();
    let body = stadium(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(13.0, 0.0, 10.0));
    match fillet(&mut world, body, &[(vec![edge], 4.0)]) {
        Err(BlendError::Unsupported(BlendUnsupported::Fold(_))) => {}
        other => panic!("Unsupported(Fold), got {other:?}"),
    }
}

#[test]
fn a_ball_wider_than_a_rod_does_not_fit_around_its_rim() {
    // The rim of a rod of radius 2 rounded with 3: the band of the lemon torus folds beyond the axis all around, and
    // no blend beside it takes over beyond the apex.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 2.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(e.t0()).z > 5.0)
        .map(|e| e.id())
        .expect("the rim at the top");
    match fillet(&mut world, body, &[(vec![rim], 3.0)]) {
        Err(BlendError::NoSection(e, _)) => assert_eq!(e, rim),
        other => panic!("TooBig, got {other:?}"),
    }
}

/// The rim round of [`rounded_block`] for [`segment_boss_on_a_rounded_rim`]: its top face keeps the rounded rectangle
/// moved inwards by it, whose corner arcs of radius 3 − r meet the straight contact edges at vertices where every edge
/// is smooth.
const RIM_ROUND: f64 = 1.0;

/// The centre of the arc of the boss of [`segment_boss_on_a_rounded_rim`] on the top face.
const SEGMENT_CENTRE: (f64, f64) = (4.5, 3.0);

/// The radius of that arc.
const SEGMENT_RADIUS: f64 = 1.5;

/// The radius of the round of its foot: the contact curve on the top face is the circle of radius
/// [`SEGMENT_RADIUS`] + it = 2.5 about [`SEGMENT_CENTRE`], which runs through (3, 1), where the corner arc of the top
/// face meets its straight front edge: (−1.5, −2) from the centre.
const SEGMENT_FOOT_ROUND: f64 = 1.0;

/// The rounded block with its rim rounded by [`RIM_ROUND`] and on its top a boss 3 high whose outline is the arc of
/// [`SEGMENT_RADIUS`] about [`SEGMENT_CENTRE`] from 200° to 340° through its lowest point and the chord between its
/// ends. With the edge of the foot of the arc.
fn segment_boss_on_a_rounded_rim(world: &mut World) -> (BodyId, EdgeId) {
    let body = rounded_block(world);
    let edge = edge_between(world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    fillet(world, body, &[(vec![edge], RIM_ROUND)]).expect("the rim round");
    let (cx, cy) = SEGMENT_CENTRE;
    let (from, to) = (200.0_f64.to_radians(), 340.0_f64.to_radians());
    let at = |angle: f64| {
        let (s, c) = sin_cos(angle);
        Vec3::new(cx + SEGMENT_RADIUS * c, cy + SEGMENT_RADIUS * s, 10.0)
    };
    let loops = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::new(cx, cy, 10.0), Vec3::Z, Vec3::X).expect("not parallel"),
                    SEGMENT_RADIUS,
                )),
                t0: from,
                t1: to,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(at(to), at(from), 2),
        ],
        corners: vec![at(from), at(to)],
    }];
    let boss = extruded(world, 2, 10.0, &loops, 3.0);
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(world);
    let foot = world
        .body(body)
        .edges()
        .find(|e| {
            let m = e.middle();
            matches!(e.curve(), Curve::Circle(_)) && (m.z - 10.0).abs() < 1e-9 && m.dist(at(1.5 * PI)) < 1e-9
        })
        .map(|e| e.id())
        .expect("the foot of the arc");
    (body, foot)
}

#[test]
fn a_contact_curve_through_a_vertex_of_smooth_edges_changes_its_support_there() {
    // The contact curve of the round of the arc foot leaves the top face through the vertex (3, 1, 10), where the
    // corner arc of the top face meets its straight front edge, both smooth: the ball rolls on onto the round of the
    // straight front edge, the face its continuation enters, and comes back onto the top face across the straight
    // contact edge at (6, 1, 10).
    let mut world = World::new();
    let (body, foot) = segment_boss_on_a_rounded_rim(&mut world);
    let faces_before = world.body(body).faces().count();
    let result = fillet(&mut world, body, &[(vec![foot], SEGMENT_FOOT_ROUND)]).expect("the change of support");
    assert_eq!(
        result.faces.len(),
        3,
        "on the top face, on the round of the front edge, on the top face again"
    );
    assert_eq!(world.body(body).faces().count(), faces_before + 3);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    // The cross curve between the first two pieces ends at the vertex: their contact curves meet there.
    let joint = Vec3::new(3.0, 1.0, 10.0);
    let at_joint = |f: pm_topology::FaceId| {
        world
            .face(f)
            .lanes()
            .filter_map(|l| l.start_vertex())
            .any(|v| v.point().dist(joint) < 1e-6)
    };
    assert!(
        at_joint(result.faces[0]) && at_joint(result.faces[1]),
        "both pieces end at the vertex"
    );
    let supports = |f: pm_topology::FaceId| -> Vec<Surface> {
        world
            .face(f)
            .lanes()
            .filter_map(|l| l.partner())
            .map(|o| o.face().surface().clone())
            .collect()
    };
    assert!(
        supports(result.faces[1])
            .iter()
            .any(|s| matches!(s, Surface::Cylinder(_))),
        "the middle piece rolls on the round of the front edge"
    );
}

#[test]
fn a_chain_ending_where_the_next_edge_continues_it_tangentially_is_capped_by_the_round_of_the_corner() {
    // The same edge without propagation: at its ends the edge of the arc on the top face continues it tangentially. The
    // straight cylinder of the round runs on until the contact curve on the top crosses that arc, √(3² − 2²) beyond the
    // end, and the face of the corner caps it there, as in the reference of library part 00513087. The spandrel over
    // the edge of 14 goes whole; beyond each end it narrows to nothing within that reach.
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let before = world.body(body).mass_properties(1e-3).expect("converges").volume;
    let options = BlendOptions {
        propagation: Propagation::None,
        ..BlendOptions::default()
    };
    fillet_with(&mut world, body, &[(vec![edge], 1.0)], options).expect("the corner caps the round");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let taken = before - world.body(body).mass_properties(1e-3).expect("converges").volume;
    let reach = pm_numerics::sqrt(3.0 * 3.0 - 2.0 * 2.0);
    assert!(
        taken > 14.0 * spandrel(1.0) && taken < (14.0 + 2.0 * reach) * spandrel(1.0),
        "taken {taken}"
    );
}

/// A rectangle from (0, 0) to (20, 10) with only its corner at (20, 0) rounded by 3, extruded 10 up from z = 0: the
/// straight top edge of its front y = 0 runs from (0, 0, 10) to (17, 0, 10), where the arc of the corner continues it
/// tangentially up to (20, 3, 10), and the top edge of the right side x = 20 continues that.
fn one_rounded_corner_block(world: &mut World) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let loops = [ProfileLoop {
        segments: vec![
            segment(p(0.0, 0.0), p(17.0, 0.0), 1),
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(p(17.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel"),
                    3.0,
                )),
                t0: -PI / 2.0,
                t1: 0.0,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 2),
            },
            segment(p(20.0, 3.0), p(20.0, 10.0), 3),
            segment(p(20.0, 10.0), p(0.0, 10.0), 4),
            segment(p(0.0, 10.0), p(0.0, 0.0), 5),
        ],
        corners: vec![p(0.0, 0.0), p(17.0, 0.0), p(20.0, 3.0), p(20.0, 10.0), p(0.0, 10.0)],
    }];
    let body = extruded(world, 1, 0.0, &loops, 10.0);
    name_all(world);
    body
}

/// The radius of the rounds of [`one_rounded_corner_block`] whose continuation fails its check: below
/// [`MIN_FEATURE_FACTOR`] times the largest local tolerance, which the far vertex of the arc of the corner is given.
const BELOW_TOLERANCE_ROUND: f64 = 0.005;

#[test]
fn a_chain_whose_continuation_fails_its_check_ends_there_capped_by_the_face_of_the_arc() {
    // The straight top edge of the front of `one_rounded_corner_block`, r = 0.005, with propagation. The arc of the
    // corner continues it tangentially at (17, 0, 10), but its far vertex holds the largest local tolerance, ten times
    // which exceeds the radius: phase A refuses the arc as too small, and the chain ends there. The contact curve on
    // the top crosses the arc √(2·3·r) beyond the end, within the reach the edge of the arc asks for, and the face of
    // the corner caps the blend there.
    let mut world = World::new();
    let body = one_rounded_corner_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let arc = edge_between(&world, body, Vec3::new(17.0, 0.0, 10.0), Vec3::new(20.0, 3.0, 10.0));
    let far = world
        .edge(arc)
        .vertices()
        .find(|v| v.point().dist(Vec3::new(20.0, 3.0, 10.0)) < LINEAR_RESOLUTION)
        .expect("the far vertex of the arc")
        .id();
    world.vertex_mut(far).set_tol(MAX_LOCAL_TOL);
    const { assert!(BELOW_TOLERANCE_ROUND < MIN_FEATURE_FACTOR * MAX_LOCAL_TOL) };
    let mut without = world.clone();
    fillet(&mut world, body, &[(vec![edge], BELOW_TOLERANCE_ROUND)]).expect("the corner caps the round");
    // Without propagation the arc is not asked, and the end is the same.
    let options = BlendOptions {
        propagation: Propagation::None,
        ..BlendOptions::default()
    };
    fillet_with(&mut without, body, &[(vec![edge], BELOW_TOLERANCE_ROUND)], options)
        .expect("the corner caps the round");
    assert_eq!(world.body(body).faces().count(), without.body(body).faces().count());
}

#[test]
fn a_chain_whose_continuation_passes_its_check_runs_on_over_it() {
    // The general case of the test before: the same block with the tolerances of its construction. The arc passes its
    // check, the chain runs on over it and the top edge of the right side, and the left side and the back cap it
    // across its ends. The spandrel along the straight pieces 17 + 7, and around the quarter arc at the distance
    // 3 − r + r/(6·(1 − π/4)) of its centroid from its centre (Pappus); the block without its corner, 200 − (9 − 9π/4),
    // over the height 10.
    for r in [BELOW_TOLERANCE_ROUND, 1.0] {
        let mut world = World::new();
        let body = one_rounded_corner_block(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
        let result = fillet(&mut world, body, &[(vec![edge], r)]).expect("the blend succeeds");
        assert_eq!(
            result.faces.len(),
            3,
            "one piece per edge: the line, the arc and the line"
        );
        let block = (200.0 - (9.0 - 9.0 * PI / 4.0)) * 10.0;
        let removed = spandrel(r) * 24.0 + PI / 2.0 * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
        assert_valid_with_volume(&mut world, body, block - removed);
    }
}

/// The absolute target of the mass properties of the slanted rounded block after its round, in mm³: 10⁻⁶ of its
/// volume, the tolerance of the comparison. The quadrature over the procedural pieces on the elliptic arcs of its rim
/// does not reach the 10⁻⁶ mm³ of the other tests.
const ROLLED_MASS_TARGET: f64 = 1e-3;

/// The slant of the cut of the slanted rounded block: its top is the plane z = h − a·x − b·y.
const SLANT: (f64, f64, f64) = (9.25, 0.1, 0.05);

/// The rounded block cut by the plane of [`SLANT`], which lies between z = 6.75 and 9.25 over it: its top is that
/// plane, its rim the lines and the elliptic arcs where the plane cuts the sides, joined tangentially at the vertical
/// smooth edges between the sides and the arcs of the corners.
fn slanted_rounded_block(world: &mut World) -> BodyId {
    let body = rounded_block(world);
    let (h, a, b) = SLANT;
    let normal = Vec3::new(a, b, 1.0).normalized().expect("not zero");
    let origin = Vec3::new(10.0, 5.0, h - a * 10.0 - b * 5.0);
    let frame = Frame::new(origin, normal, normal.any_perpendicular()).expect("not parallel");
    let corner = |x: f64, y: f64| frame.global(Vec3::new(x, y, 0.0));
    let square = [
        corner(-40.0, -40.0),
        corner(40.0, -40.0),
        corner(40.0, 40.0),
        corner(-40.0, 40.0),
    ];
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(square[i], square[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: square.to_vec(),
    }];
    let slab = crate::boolean_tests::extruded_from(world, 2, frame, &loops, 20.0);
    let result = world.boolean(body, &[slab], BoolOp::Subtract).expect("the cut");
    assert_eq!(result.bodies, vec![body], "the block keeps its body");
    name_all(world);
    body
}

#[test]
fn a_round_rolls_over_the_smooth_edges_of_a_slanted_rim() {
    // The whole rim of the slanted top of the rounded block rounded with r = 1, from one edge by propagation. On a
    // side the contact curve is the rim moved down perpendicular to it in the side; it crosses the vertical smooth
    // edge to the arc of the corner beside the joint of the rim there, so the support of the piece changes inside
    // it: from the side to the cylinder of the corner, or back.
    //
    // The block is convex and its whole top rim is rounded, so its top is the opening of the block by the ball of
    // radius r, the union of the balls inside it, which also rounds the bottom rim. The opening is the inner parallel
    // body K at distance r grown by r, whose volume is V + S·r + M·r² + 4π/3·r³ by the formula of Steiner, with V, S
    // and M the volume, the area and the integral of the mean curvature of K. K is the block shrunk by r: the plan
    // with the sides moved in by r and the corners of radius 3 − r, from z = r to the top moved down by r along its
    // normal. M sums π/4 per length of its bottom rim, half the exterior angle ε along its top rim (the angle between
    // the normals of the top and the side, which turns around the corners), and 1/(2ρ) per area of the corner
    // cylinders. The kernel rounds only the top rim, so the bottom rim adds back the spandrels of the opening there.
    let mut world = World::new();
    let body = slanted_rounded_block(&mut world);
    let edge = world
        .body(body)
        .edges()
        .find(|e| {
            let m = e.curve().eval((e.t0() + e.t1()) / 2.0);
            (m.x - 10.0).abs() < 1e-9 && m.y.abs() < 1e-9 && m.z > 1.0
        })
        .expect("the top edge of the long side at y = 0")
        .id();
    let result = fillet(&mut world, body, &[(vec![edge], 1.0)]).expect("the blend succeeds");
    assert!(
        result.faces.len() > 8,
        "pieces beyond the changes of support: {}",
        result.faces.len()
    );
    let r = 1.0;
    let (h, a, b) = SLANT;
    let k = sqrt(1.0 + a * a + b * b);
    let rho = 3.0 - r;
    let plan_area = (20.0 - 2.0 * r) * (10.0 - 2.0 * r) - (4.0 - PI) * rho * rho;
    let perimeter = 36.0 + 2.0 * PI * rho;
    // The height of K at (x, y) above its bottom, linear; its mean over the plan and over the perimeter is that at the
    // centre (10, 5), by the symmetry of the plan.
    let height = |x: f64, y: f64| h - a * x - b * y - r * k - r;
    let mean = height(10.0, 5.0);
    let volume = plan_area * mean;
    let area = plan_area + plan_area * k + perimeter * mean;
    // The top rim of K: the perimeter of the plan by its length s, starting at (3, r) along y = r, with the outward
    // normal of the side and the tangent there.
    let at = |s: f64| -> (Vec2, Vec2, Vec2) {
        let quarter = PI / 2.0 * rho;
        let pieces = [
            (14.0, Vec2::new(3.0, r), Vec2::new(1.0, 0.0)),
            (quarter, Vec2::new(17.0, 3.0), Vec2::new(0.0, -1.0)),
            (4.0, Vec2::new(20.0 - r, 3.0), Vec2::new(0.0, 1.0)),
            (quarter, Vec2::new(17.0, 7.0), Vec2::new(1.0, 0.0)),
            (14.0, Vec2::new(17.0, 10.0 - r), Vec2::new(-1.0, 0.0)),
            (quarter, Vec2::new(3.0, 7.0), Vec2::new(0.0, 1.0)),
            (4.0, Vec2::new(r, 7.0), Vec2::new(0.0, -1.0)),
            (quarter, Vec2::new(3.0, 3.0), Vec2::new(-1.0, 0.0)),
        ];
        let mut rest = s;
        for (i, &(length, start, dir)) in pieces.iter().enumerate() {
            if rest <= length || i + 1 == pieces.len() {
                if i % 2 == 0 {
                    // A line from `start` along `dir`; the outward normal is dir turned clockwise.
                    let normal = Vec2::new(dir.y, -dir.x);
                    return (start + dir * rest, normal, dir);
                }
                // An arc about `start` from the radial direction `dir`, counterclockwise.
                let angle = rest / rho;
                let (sn, cs) = sin_cos(angle);
                let radial = Vec2::new(dir.x * cs - dir.y * sn, dir.x * sn + dir.y * cs);
                return (start + radial * rho, radial, Vec2::new(-radial.y, radial.x));
            }
            rest -= length;
        }
        unreachable!("the pieces cover the perimeter")
    };
    let top = Vec3::new(a, b, 1.0) * (1.0 / k);
    let rim = integral(
        |s| {
            let (_, normal, tangent) = at(s);
            let side = Vec3::new(normal.x, normal.y, 0.0);
            let exterior = acos(side.dot(top));
            let slope = a * tangent.x + b * tangent.y;
            exterior / 2.0 * sqrt(1.0 + slope * slope)
        },
        0.0,
        perimeter,
    );
    let corners = 2.0 * PI * rho * mean;
    let mean_curvature = perimeter * PI / 4.0 + rim + corners / (2.0 * rho);
    let opening = volume + area * r + mean_curvature * r * r + 4.0 * PI / 3.0 * r * r * r;
    let bottom = spandrel(r) * 36.0 + 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume_to(&mut world, body, opening + bottom, ROLLED_MASS_TARGET);
}

/// The radius of the round along the top edge at y = 10 of the block of [`hole_in_a_round`].
const EDGE_ROUND: f64 = 3.0;

/// The radius of the hole of [`hole_in_a_round`].
const ROUND_HOLE: f64 = 2.5;

/// The block from (0, −10, 0) to (20, 10, 10), its top edge at y = 10 rounded with [`EDGE_ROUND`], and a hole of
/// radius [`ROUND_HOLE`] along (0, 0.6, 1) through (10, 7.9, 10): it cuts the top and deep into the round, up to 1 from
/// the smooth edge between the round and the side y = 10, and leaves through the bottom. With the point of the axis
/// at the top and its direction, and the top rim of the hole, the closed chain of its edges on the top and the round.
fn hole_in_a_round(world: &mut World) -> (BodyId, Vec3, Vec3, EdgeId) {
    let body = block(world, 1, Vec3::new(0.0, -10.0, 0.0), Vec3::new(20.0, 10.0, 10.0));
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(0.0, 10.0, 10.0), Vec3::new(20.0, 10.0, 10.0));
    fillet(world, body, &[(vec![edge], EDGE_ROUND)]).expect("the round of the edge");
    let through = Vec3::new(10.0, 7.9, 10.0);
    let axis = Vec3::new(0.0, 0.6, 1.0).normalized().expect("not zero");
    let frame = Frame::new(through - axis * 15.0, axis, Vec3::X).expect("not parallel");
    let tool = column_on(world, 2, frame, ROUND_HOLE, 30.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| {
            let m = e.curve().eval((e.t0() + e.t1()) / 2.0);
            let off = m - through;
            (off - axis * off.dot(axis)).length() < ROUND_HOLE + 1e-6 && m.z > 7.0 && m.y < 7.0
        })
        .map(|e| e.id())
        .expect("the rim of the hole on the top");
    (body, through, axis, rim)
}

/// The signed distance of (y, z) from the cross section of the block of [`hole_in_a_round`] near its rounded edge,
/// negative inside: from the top, the round about (7, 7) or the side.
fn from_rounded_edge(y: f64, z: f64) -> f64 {
    let centre = 10.0 - EDGE_ROUND;
    if y > centre && z > centre {
        (Vec2::new(y, z) - Vec2::new(centre, centre)).length() - EDGE_ROUND
    } else {
        (y - 10.0).max(z - 10.0)
    }
}

#[test]
fn a_round_rolls_onto_a_side_and_back_where_a_hole_cuts_deep_into_a_round() {
    // The rim of the hole of `hole_in_a_round` rounded with r = 0.5. Where the hole comes nearest to the side, the
    // contact curve on the round runs over the smooth edge onto the side and back: the ball rolls on the side there,
    // and the blend over the round cannot reach on along its edge, because the round and the wall of the hole part
    // beyond it. Every point of every face of the blend lies at r from the centre of a ball that touches both: at r
    // inside the rounded block and at the radius of the hole plus r from its axis; some of those centres lie on the
    // plane y = 10 − r below the round, the ball on the side.
    let mut world = World::new();
    let (body, through, axis, rim) = hole_in_a_round(&mut world);
    let r = 0.5;
    let result = fillet(&mut world, body, &[(vec![rim], r)]).expect("the blend succeeds");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let mut on_side = 0;
    let mut checked = 0;
    for &f in &result.faces {
        let face = world.face(f);
        let uv = face.uv_box();
        for i in 0..=FACE_SAMPLES {
            for j in 0..=FACE_SAMPLES {
                let (fu, fv) = (i as f64 / FACE_SAMPLES as f64, j as f64 / FACE_SAMPLES as f64);
                let at = Vec2::new(
                    uv.min.x + (uv.max.x - uv.min.x) * fu,
                    uv.min.y + (uv.max.y - uv.min.y) * fv,
                );
                if face.classify(at) != Containment::Inside {
                    continue;
                }
                let centre = face.surface().eval(at.x, at.y) - face.normal(at) * r;
                let off = centre - through;
                let from_axis = (off - axis * off.dot(axis)).length();
                assert!(
                    (from_rounded_edge(centre.y, centre.z) + r).abs() < FIT_MATCH,
                    "inside the block by r: {centre:?}"
                );
                assert!(
                    (from_axis - ROUND_HOLE - r).abs() < FIT_MATCH,
                    "off the axis: {centre:?} at {from_axis}"
                );
                if centre.z < 10.0 - EDGE_ROUND - FIT_MATCH {
                    on_side += 1;
                }
                checked += 1;
            }
        }
    }
    assert!(checked > FACE_SAMPLES, "points inside the faces: {checked}");
    assert!(on_side > 0, "the ball rolls on the side");
}

/// The height at which the wall of [`wall_on_a_round`] meets the end face of the prism, on its rounds: high enough
/// that the contact curves of the round along its foot cross the smooth edges below the rounds only beyond the ends of
/// the chain (at 7.6 they cross before), and low enough that they cross them before the end face (at 8.5 they do not
/// reach them).
const WALL_FOOT: f64 = 8.0;

/// The run of the wall of [`wall_on_a_round`] in x per unit of height: it leans over the top at 45°.
const WALL_LEAN: f64 = 1.0;

/// The cross section of the prism of [`wall_on_a_round`] in (y, z), counterclockwise seen from +x: a trapezoid 10
/// high, 14 wide at the bottom and 10 at the top, whose sides lean out going down, as below the rounds of the part of
/// the bug report.
const FOOT_PROFILE: [(f64, f64); 4] = [(-2.0, 0.0), (12.0, 0.0), (10.0, 10.0), (0.0, 10.0)];

/// The trapezoid of [`FOOT_PROFILE`] extruded along x from 0 to 20, its two top edges rounded with [`EDGE_ROUND`],
/// and a wall united with it whose face towards −x is the plane x = 20 + [`WALL_LEAN`]·([`WALL_FOOT`] − z), leaning
/// over the top and running down both rounds to the end face x = 20, which it meets on the rounds. With the edge at
/// the foot of the wall on the top.
fn wall_on_a_round(world: &mut World) -> (BodyId, EdgeId) {
    let at = |(y, z): (f64, f64)| Vec3::new(0.0, y, z);
    let corners: Vec<Vec3> = FOOT_PROFILE.iter().map(|&c| at(c)).collect();
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.clone(),
    }];
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let body = crate::boolean_tests::extruded_from(world, 1, frame, &loops, 20.0);
    name_all(world);
    let edges = [corners[2], corners[3]].map(|c| edge_between(world, body, c, c + Vec3::X * 20.0));
    fillet(world, body, &[(edges.to_vec(), EDGE_ROUND)]).expect("the rounds of the edges");
    let x = |z: f64| 20.0 + WALL_LEAN * (WALL_FOOT - z);
    let (low, high) = (4.0, 14.0);
    // Counterclockwise seen from +y, the direction of the extrusion.
    let corners = [
        Vec3::new(x(low), -5.0, low),
        Vec3::new(x(high), -5.0, high),
        Vec3::new(x(high) + 10.0, -5.0, high),
        Vec3::new(x(low) + 10.0, -5.0, low),
    ];
    let frame = Frame::new(corners[0], Vec3::Y, Vec3::X).expect("not parallel");
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let wall = crate::boolean_tests::extruded_from(world, 2, frame, &loops, 20.0);
    world.boolean(body, &[wall], BoolOp::Unite).expect("the wall");
    name_all(world);
    let foot = world
        .body(body)
        .edges()
        .find(|e| {
            let m = e.curve().eval((e.t0() + e.t1()) / 2.0);
            m.dist(Vec3::new(x(10.0), 5.0, 10.0)) < 1e-9
        })
        .map(|e| e.id())
        .expect("the foot of the wall on the top");
    (body, foot)
}

/// The signed distance of (y, z) from the rounded cross section of the prism of [`wall_on_a_round`], negative
/// inside: the trapezoid with its corners rounded by [`EDGE_ROUND`] is the trapezoid of the centres of the corners
/// grown by it, and near the top, where its bottom corners do not count, that is the rounded prism. With whether the
/// nearest point lies on a side, not on a round or the top.
fn from_rounded_top(y: f64, z: f64) -> (f64, bool) {
    let corner = |i: usize| Vec2::new(FOOT_PROFILE[i % 4].0, FOOT_PROFILE[i % 4].1);
    let inner: Vec<Vec2> = (0..4)
        .map(|i| {
            let (prev, c, next) = (corner(i + 3), corner(i), corner(i + 1));
            let (a, b) = ((prev - c).normalized(), (next - c).normalized());
            let (a, b) = (a.expect("a side"), b.expect("a side"));
            let half = acos(a.dot(b)) / 2.0;
            c + (a + b).normalized().expect("not straight") * (EDGE_ROUND / sin(half))
        })
        .collect();
    let p = Vec2::new(y, z);
    let mut inside = f64::NEG_INFINITY;
    let mut outside = f64::INFINITY;
    let mut on_side = false;
    for i in 0..4 {
        let (a, b) = (inner[i], inner[(i + 1) % 4]);
        let d = (b - a).normalized().expect("a side");
        let normal = Vec2::new(d.y, -d.x);
        inside = inside.max((p - a).dot(normal));
        let along = (p - a).dot(d);
        let t = along.clamp(0.0, (b - a).length());
        let distance = (p - (a + d * t)).length();
        if distance < outside {
            outside = distance;
            // The sides are the second and the fourth edge of the trapezoid.
            on_side = i % 2 == 1 && t == along;
        }
    }
    (if inside <= 0.0 { inside } else { outside } - EDGE_ROUND, on_side)
}

#[test]
fn a_round_changes_its_support_beyond_the_end_of_its_chain_before_the_cap() {
    // The foot of the wall of `wall_on_a_round` rounded with r = 0.5, by propagation along the top and down both
    // rounds to the end face of the prism. Near that end the contact curve on a round runs lower than the foot of the
    // wall, and it crosses the smooth edge to the side only beyond the end of the chain, before the end face caps the
    // blend: the ball rolls on the side there. Every point of every face of the blend lies at r from the centre of a
    // ball that touches both: at r outside the rounded prism and at r from the wall; some of those centres lie beside
    // the sides, below the rounds.
    let mut world = World::new();
    let (body, foot) = wall_on_a_round(&mut world);
    let r = 0.5;
    let result = fillet(&mut world, body, &[(vec![foot], r)]).expect("the blend succeeds");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let wall_normal = Vec3::new(1.0, 0.0, WALL_LEAN).normalized().expect("not zero");
    let wall_point = Vec3::new(20.0, 0.0, WALL_FOOT);
    let mut on_side = 0;
    let mut checked = 0;
    for &f in &result.faces {
        let face = world.face(f);
        let uv = face.uv_box();
        for i in 0..=FACE_SAMPLES {
            for j in 0..=FACE_SAMPLES {
                let (fu, fv) = (i as f64 / FACE_SAMPLES as f64, j as f64 / FACE_SAMPLES as f64);
                let at = Vec2::new(
                    uv.min.x + (uv.max.x - uv.min.x) * fu,
                    uv.min.y + (uv.max.y - uv.min.y) * fv,
                );
                if face.classify(at) != Containment::Inside {
                    continue;
                }
                let centre = face.surface().eval(at.x, at.y) + face.normal(at) * r;
                let (distance, beside) = from_rounded_top(centre.y, centre.z);
                assert!((distance - r).abs() < FIT_MATCH, "outside the prism by r: {centre:?}");
                assert!(
                    ((wall_point - centre).dot(wall_normal) - r).abs() < FIT_MATCH,
                    "off the wall by r: {centre:?}"
                );
                if beside {
                    on_side += 1;
                }
                checked += 1;
            }
        }
    }
    assert!(checked > FACE_SAMPLES, "points inside the faces: {checked}");
    assert!(on_side > 0, "the ball rolls on the side");
}

/// The radius of the round of the top edge of the mouth of [`rounded_mouth`].
pub(crate) const MOUTH_ROUND: f64 = 2.0;

/// The radius of the round of the cap edge of [`rounded_mouth`] on the flank y = −10.
pub(crate) const CAP_EDGE_ROUND: f64 = 1.0;

/// The block from (0, −20, 0) to (30, 20, 20) with a pocket from its front x = 0, 15 deep, between the flanks
/// y = ±10 and from z = 5 to 15, the top edge of its mouth rounded with [`MOUTH_ROUND`]: the flanks cap the round and
/// grow up to it, each along a quarter circle, its cap edge, from the contact curve on the top of the pocket at
/// (2, ±10, 15) to the one on the front at (0, ±10, 17), where it runs tangentially into the convex edge between the
/// front and the flank. With the cap edge on the flank y = −10, a concave edge between the flank and the round, from
/// the end where its chain ends at (0, −10, 17).
pub(crate) fn rounded_mouth(world: &mut World) -> (BodyId, EdgeId) {
    let body = block(world, 1, Vec3::new(0.0, -20.0, 0.0), Vec3::new(30.0, 20.0, 20.0));
    let pocket = block(world, 2, Vec3::new(-5.0, -10.0, 5.0), Vec3::new(15.0, 10.0, 15.0));
    world.boolean(body, &[pocket], BoolOp::Subtract).expect("the pocket");
    name_all(world);
    let mouth = edge_between(world, body, Vec3::new(0.0, -10.0, 15.0), Vec3::new(0.0, 10.0, 15.0));
    fillet(world, body, &[(vec![mouth], MOUTH_ROUND)]).expect("the round of the mouth");
    name_all(world);
    let cap = edge_between(world, body, Vec3::new(0.0, -10.0, 17.0), Vec3::new(2.0, -10.0, 15.0));
    (body, cap)
}

#[test]
fn the_round_of_the_cap_edge_of_a_round_ends_in_a_notch_the_front_caps() {
    // The cap edge of `rounded_mouth` rounded with r = 1, propagated along the concave edge between the flank and the
    // top of the pocket to the back of the pocket. At the front end of the chain the cap edge runs into the edge
    // between the front and the flank along the extension of the chain: that edge caps nothing. The contact curve on
    // the flank leaves it across that edge before the end of the chain, a notch, and the contact curve on the round
    // of the mouth crosses its smooth edge to the front beyond the end, into the front, which caps the blend there.
    //
    // By hand: the block of 30 · 40 · 20 without the pocket of 15 · 20 · 10 is 21000; the round of the mouth takes
    // the spandrel of r = 2 over the width 20 of the pocket. The round of the cap edge is a torus about the axis of
    // the round of the mouth, the foot round of a quarter cylinder standing on the flank: it adds the spandrel of
    // r = 1 by revolution, in the plane through the axis at the distance ρ from it the height h(ρ) over ρ from 2 to
    // 3, at the angle φ from the top of the pocket towards the front as far as the front, which lies at x = 2 − ρ·sin
    // φ = 0: ∫ ρ · asin(2/ρ) · h(ρ) dρ. Along the edge of the flank and the top of the pocket from x = 2 to the back at
    // x = 15 the spandrel of r = 1 over 13. The front cuts the torus away before x = 0: nothing of the body lies in
    // front of it.
    let mut world = World::new();
    let (body, cap) = rounded_mouth(&mut world);
    fillet(&mut world, body, &[(vec![cap], CAP_EDGE_ROUND)]).expect("the blend succeeds");
    let (r, a) = (CAP_EDGE_ROUND, MOUTH_ROUND);
    // ρ = a + r − r·sin α over α from 0 to π/2, where the height is h = r·(1 − cos α) and dρ = r·cos α·dα.
    let torus = Quadrature::integrate(
        |alpha: f64| {
            let (s, c) = sin_cos(alpha);
            let rho = a + r - r * s;
            rho * asin(a / rho) * r * (1.0 - c) * r * c
        },
        0.0,
        PI / 2.0,
        VOLUME_TARGET,
    )
    .expect("a smooth integrand converges");
    let volume = 21000.0 - spandrel(a) * 20.0 + spandrel(r) * 13.0 + torus;
    for (_, v) in world.vertices().iter() {
        assert!(
            v.point().x > -LINEAR_RESOLUTION,
            "nothing in front of the front: {:?}",
            v.point()
        );
    }
    assert_valid_with_volume(&mut world, body, volume);
}

/// The cross section of the prism of [`slope_under_a_rim`] in (x, z), counterclockwise seen from +y: a bottom that
/// rises by 0.1 per unit of length from (2, 4.5) to (19, 6.2) below the top from x = 0 to 20, and an end that leans
/// back from (20, 10) down to the bottom, so that it reaches less far the lower it is.
const SLOPE_PROFILE: [(f64, f64); 5] = [(0.0, 10.0), (20.0, 10.0), (19.0, 6.2), (2.0, 4.5), (0.0, 4.5)];

/// The radius of the round of the edge between the front and the rising bottom of [`slope_under_a_rim`]: larger than
/// the radius of the round along the top, so that the ball of that round fits inside the cylinder of this one.
const SLOPE_ROUND: f64 = 3.0;

/// The radius of the round along the top edge of the front of [`slope_under_a_rim`].
const TOP_ROUND: f64 = 1.0;

/// The prism of [`SLOPE_PROFILE`] extruded along y from 0 to 10, the edge between its front y = 0 and its rising
/// bottom rounded with [`SLOPE_ROUND`]: the front goes over into the cylinder of that round across a smooth edge that
/// rises with the bottom, 3 above it. With the top edge of the front, from (0, 0, 10) to (20, 0, 10).
fn slope_under_a_rim(world: &mut World) -> (BodyId, EdgeId) {
    let at = |(x, z): (f64, f64)| Vec3::new(x, 0.0, z);
    let corners: Vec<Vec3> = SLOPE_PROFILE.iter().map(|&p| at(p)).collect();
    let count = corners.len();
    let loops = [ProfileLoop {
        segments: (0..count)
            .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners: corners.clone(),
    }];
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
    let body = crate::boolean_tests::extruded_from(world, 1, frame, &loops, 10.0);
    name_all(world);
    let slope = edge_between(world, body, corners[2], corners[3]);
    fillet(world, body, &[(vec![slope], SLOPE_ROUND)]).expect("the round of the bottom");
    name_all(world);
    let top = edge_between(world, body, corners[0], corners[1]);
    (body, top)
}

#[test]
fn a_contact_curve_off_its_support_after_a_change_asks_nothing_of_that_support() {
    // The top edge of the front of `slope_under_a_rim` rounded with r = 1. Its contact curve on the front, at z = 9,
    // crosses the smooth edge to the round of the bottom at x = 17: the support changes to that cylinder, which the
    // blended edge does not bound. Near x = 19.7, before the end of the edge at 20, the contact curve leaves the
    // cylinder across its sharp edge with the leaning end and lies off its support up to the end of the range. Beside
    // the edge there the strip enters the cylinder across the smooth edge of the change, not from the blended edge:
    // the crossing where the curve left is the overflow, and no line from the blended edge in the parameter plane of
    // the cylinder is asked for, which has none.
    let mut world = World::new();
    let (body, top) = slope_under_a_rim(&mut world);
    let result = fillet(&mut world, body, &[(vec![top], TOP_ROUND)]).expect("the blend succeeds");
    assert!(
        result.faces.len() >= 2,
        "a piece beyond the change of support: {}",
        result.faces.len()
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
}

/// The radius of the round along the inner edge of [`corner_with_a_narrow_round`].
const NARROW_ROUND: f64 = 2.0;

/// An L-shaped prism, 10 high from z = 0, with a wall x = 0 up to y = 10 and a floor y = 0 up to x = 10, and a round of
/// [`NARROW_ROUND`] about (1.2, 2) between them that is tangent to the floor at x = 1.2 and meets the wall in the edge
/// at y = 0.4, at 53° from it. With that edge.
fn corner_with_a_narrow_round(world: &mut World) -> (BodyId, EdgeId) {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let centre = p(1.2, NARROW_ROUND);
    let corners = vec![
        p(1.2, 0.0),
        p(0.0, 0.4),
        p(0.0, 10.0),
        p(-5.0, 10.0),
        p(-5.0, -5.0),
        p(10.0, -5.0),
        p(10.0, 0.0),
    ];
    let mut segments = vec![ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
            NARROW_ROUND,
        )),
        t0: atan2(-1.6, -1.2),
        t1: -PI / 2.0,
        direction: Direction::Against,
        name: Name::numbered(None, Token::Circle, 1),
    }];
    segments.extend((1..corners.len()).map(|i| {
        let next = corners[(i + 1) % corners.len()];
        segment(corners[i], next, u32::try_from(i).expect("few corners") + 1)
    }));
    let body = extruded(world, 1, 0.0, &[ProfileLoop { segments, corners }], 10.0);
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(0.0, 0.4, 0.0), Vec3::new(0.0, 0.4, 10.0));
    (body, edge)
}

#[test]
fn a_ball_too_large_for_the_round_beside_the_edge_stands_on_the_floor_behind_it() {
    // A ball at least as large as the round touches it nowhere from inside. It touches the wall and the floor, and the
    // round lies in its strip: the L without the round, of area 125, gains the whole spandrel of the new one.
    for r in [NARROW_ROUND, 2.5, 4.0, 8.0] {
        let mut world = World::new();
        let (body, edge) = corner_with_a_narrow_round(&mut world);
        let faces = world.body(body).faces().count();
        let result = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        assert_eq!(result.faces.len(), 1, "r = {r}");
        assert_eq!(
            world.body(body).faces().count(),
            faces,
            "r = {r}: the new round for the old one"
        );
        assert_valid_with_volume(&mut world, body, 10.0 * (125.0 + spandrel(r)));
    }
}

#[test]
fn a_ball_that_fits_the_round_beside_the_edge_touches_it() {
    // The ball of radius 1 stands 1 from the wall and, inside the round of radius 2 about (1.2, 2), 1 from its centre:
    // at y = 2 − √(1 − 0.2²). It touches the round, which stays beside the new one.
    let mut world = World::new();
    let (body, edge) = corner_with_a_narrow_round(&mut world);
    let faces = world.body(body).faces().count();
    fillet(&mut world, body, &[(vec![edge], 1.0)]).expect("a ball that fits");
    assert_eq!(world.body(body).faces().count(), faces + 1);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    assert!(edge_ends_at(&world, body, Vec3::new(0.0, 2.0 - sqrt(0.96), 0.0)));
}

/// Whether an edge of `body` ends at `p`, by the points of its vertices.
fn edge_ends_at(world: &World, body: BodyId, p: Vec3) -> bool {
    world.body(body).vertices().any(|v| v.point().dist(p) < 1e-6)
}

/// The half angle of the arc of the D-shaped prism: the arc of radius 5 about the origin from −60° to 60°.
pub(crate) const D_HALF_ANGLE: f64 = PI / 3.0;

/// The radius of the arc of the D-shaped prism.
pub(crate) const D_RADIUS: f64 = 5.0;

/// The profile of the D in the plane z = 0: the arc of radius 5 about the origin from −60° to 60°, closed by the lines
/// from its ends to x = −5. The lines meet the arc at 30°, not tangentially.
fn d_profile() -> [ProfileLoop; 1] {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let (s, c) = (sin(D_HALF_ANGLE) * D_RADIUS, cos(D_HALF_ANGLE) * D_RADIUS);
    [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                    D_RADIUS,
                )),
                t0: -D_HALF_ANGLE,
                t1: D_HALF_ANGLE,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(p(c, s), p(-D_RADIUS, s), 2),
            segment(p(-D_RADIUS, s), p(-D_RADIUS, -s), 3),
            segment(p(-D_RADIUS, -s), p(c, -s), 4),
        ],
        corners: vec![p(c, -s), p(c, s), p(-D_RADIUS, s), p(-D_RADIUS, -s)],
    }]
}

/// A D-shaped prism ([`d_profile`]), 10 high from z = 0.
pub(crate) fn d_prism(world: &mut World) -> BodyId {
    let body = extruded(world, 1, 0.0, &d_profile(), 10.0);
    name_all(world);
    body
}

/// The radius of the arc of the drop-shaped prism ([`drop_prism`]).
const DROP_RADIUS: f64 = 3.0;

/// The feet of the upright edges of the drop-shaped prism ([`drop_prism`]): its sharp corner at twice the radius from
/// the centre of the arc, and the points at ±60° in which the lines from it touch the arc.
pub(crate) fn drop_corners() -> [Vec3; 3] {
    let touch = |angle: f64| Vec3::new(DROP_RADIUS * cos(angle), DROP_RADIUS * sin(angle), 0.0);
    [
        Vec3::new(2.0 * DROP_RADIUS, 0.0, 0.0),
        touch(PI / 3.0),
        touch(-PI / 3.0),
    ]
}

/// A prism in the shape of a drop, 10 high from z = 0, with its bottom edges: the arc of radius 3 about the origin
/// from 60° over 180° to −60°, and the lines that touch it at both ends and meet in the corner at (6, 0). The edges of
/// a rim continue each other tangentially but for that one corner.
pub(crate) fn drop_prism(world: &mut World) -> (BodyId, Vec<EdgeId>) {
    let [corner, upper, lower] = drop_corners();
    let profile = [ProfileLoop {
        segments: vec![
            segment(corner, upper, 1),
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                    DROP_RADIUS,
                )),
                t0: PI / 3.0,
                t1: 5.0 * PI / 3.0,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 2),
            },
            segment(lower, corner, 3),
        ],
        corners: vec![corner, upper, lower],
    }];
    let body = extruded(world, 1, 0.0, &profile, 10.0);
    name_all(world);
    let foot = world.body(body).edges().filter(|e| e.middle().z.abs() < 1e-9);
    (body, foot.map(|e| e.id()).collect())
}

/// The half width of the square block under the D-shaped boss.
const D_FLOOR_HALF: f64 = 15.0;

/// The D-shaped prism as a boss on a block from −15 to 15 in x and y, 5 thick under z = 0, with the four edges of its
/// foot on the floor z = 0.
fn d_boss(world: &mut World) -> (BodyId, Vec<EdgeId>) {
    let body = block(
        world,
        1,
        Vec3::new(-D_FLOOR_HALF, -D_FLOOR_HALF, -5.0),
        Vec3::new(D_FLOOR_HALF, D_FLOOR_HALF, 0.0),
    );
    let boss = extruded(world, 2, 0.0, &d_profile(), 10.0);
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(world);
    let foot = world
        .body(body)
        .edges()
        .filter(|e| {
            let m = e.middle();
            m.z.abs() < 1e-9 && m.x.abs() < D_FLOOR_HALF - 1.0 && m.y.abs() < D_FLOOR_HALF - 1.0
        })
        .map(|e| e.id())
        .collect();
    (body, foot)
}

/// The area of the outline of the D moved outward by `d`, with sharp corners: where two moved edges meet, both
/// continue up to their crossing. The lines y = ±(s + d) and x = −5 − d, and the arc of radius 5 + d, which the lines
/// meet at x = √((5 + d)² − (s + d)²): the rectangle up to that chord and the segment of the circle beyond it.
fn d_area_moved(d: f64) -> f64 {
    let half = sin(D_HALF_ANGLE) * D_RADIUS + d;
    let big = D_RADIUS + d;
    let chord = sqrt(big * big - half * half);
    let gamma = atan2(half, chord);
    (chord + D_RADIUS + d) * 2.0 * half + big * big * (2.0 * gamma - sin(2.0 * gamma)) / 2.0
}

/// The radius of the half disc of [`half_disc_boss`].
const HALF_DISC_RADIUS: f64 = 5.0;

/// The height of the boss of [`half_disc_boss`] over the floor.
const HALF_DISC_HEIGHT: f64 = 10.0;

/// A half disc of radius 5 about the origin, x ≥ 0, extruded 10 high from z = 0, as a boss on the block of
/// [`d_boss`], with the foot of its arc on the floor z = 0. Its flat side lies in the plane x = 0 through the axis of
/// the arc: the plane of the cross section of the foot at both its ends.
pub(crate) fn half_disc_boss(world: &mut World) -> (BodyId, EdgeId) {
    let body = block(
        world,
        1,
        Vec3::new(-D_FLOOR_HALF, -D_FLOOR_HALF, -5.0),
        Vec3::new(D_FLOOR_HALF, D_FLOOR_HALF, 0.0),
    );
    let (top, bottom) = (
        Vec3::new(0.0, HALF_DISC_RADIUS, 0.0),
        Vec3::new(0.0, -HALF_DISC_RADIUS, 0.0),
    );
    let half_disc = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                    HALF_DISC_RADIUS,
                )),
                t0: -PI / 2.0,
                t1: PI / 2.0,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(top, bottom, 2),
        ],
        corners: vec![bottom, top],
    }];
    let boss = extruded(world, 2, 0.0, &half_disc, HALF_DISC_HEIGHT);
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(world);
    let foot = world
        .body(body)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Circle(_)) && e.middle().z.abs() < 1e-9)
        .map(|e| e.id())
        .expect("the foot of the arc");
    (body, foot)
}

#[test]
fn the_round_of_the_arc_foot_of_a_half_disc_boss_ends_in_the_plane_of_its_flat_side_at_every_radius() {
    // The flat side x = 0 of the boss is the plane of the cross section of the foot at both its ends. Beside the
    // corners the floor goes on behind them, and the continuation of the foot of the flat side, x = 0 beyond |y| = 5,
    // runs inside the floor: the ball touches the floor there at |y| = 5 + r, in the cross section, and the flat side
    // grows down to the round, no end face. The round adds the spandrel of area r²·(1 − π/4), whose first moment about
    // the wall is r³·(5/6 − π/4), turned by π about the axis of the arc (Pappus). Radii from a tenth of the half disc
    // to nearly the height of the boss.
    for r in [0.5, 2.0, 5.0, 6.0, 9.0] {
        let mut world = World::new();
        let (body, foot) = half_disc_boss(&mut world);
        let faces = world.body(body).faces().count();
        let result = fillet(&mut world, body, &[(vec![foot], r)]).expect("the flat side caps the round");
        assert_eq!(result.faces.len(), 1, "r = {r}: the round alone");
        assert_eq!(world.body(body).faces().count(), faces + 1, "r = {r}");
        let spandrel = r * r * (1.0 - PI / 4.0);
        let moment = r * r * r * (5.0 / 6.0 - PI / 4.0);
        let added = PI * (HALF_DISC_RADIUS * spandrel + moment);
        let floor = 4.0 * D_FLOOR_HALF * D_FLOOR_HALF * 5.0;
        let boss = PI * HALF_DISC_RADIUS * HALF_DISC_RADIUS / 2.0 * HALF_DISC_HEIGHT;
        assert_valid_with_volume(&mut world, body, floor + boss + added);
    }
}

/// The radius of the ball of [`ball_and_column`], whose surface passes through the origin.
const BALL_RADIUS: f64 = 30.0;

/// The radius of the column of [`ball_and_column`].
const COLUMN_RADIUS: f64 = 18.0;

/// How far the axis of the column of [`ball_and_column`] lies from the origin along x.
const COLUMN_OFFSET: f64 = 3.0;

/// The length of the column of [`ball_and_column`] along −y.
const COLUMN_LENGTH: f64 = 60.0;

/// The ball and the column of [`ball_and_column`] apart: the ball of radius 30 about (−30, 0, 0), one face, and the
/// column of radius 18 whose axis runs from (3, 0, 0) along −y, 60 long, three faces.
pub(crate) fn ball_and_column_apart(world: &mut World) -> (BodyId, BodyId) {
    let ball = boolean_tests::ball(world, 1, Vec3::new(-BALL_RADIUS, 0.0, 0.0), BALL_RADIUS);
    let frame = Frame::new(Vec3::new(COLUMN_OFFSET, 0.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    let column = column_on(world, 2, frame, COLUMN_RADIUS, COLUMN_LENGTH);
    (ball, column)
}

/// A ball of radius 30 about (−30, 0, 0) united with a column of radius 18 whose axis runs from (3, 0, 0) along −y,
/// 60 long: its top in the plane of symmetry y = 0 of the ball, its bottom rim at y = −60 away from it. The edge where
/// the side of the column enters the ball, the curve x = −(315 + y²)/66 down to y = −26 at x = −15, from one point of
/// the top rim of the column to the other.
pub(crate) fn ball_and_column(world: &mut World) -> (BodyId, EdgeId) {
    ball_and_column_from(world, 0.0)
}

/// [`ball_and_column`] with the top of the column at y = `top` instead of y = 0, its bottom rim at y = −60 as there.
pub(crate) fn ball_and_column_from(world: &mut World, top: f64) -> (BodyId, EdgeId) {
    let body = boolean_tests::ball(world, 1, Vec3::new(-BALL_RADIUS, 0.0, 0.0), BALL_RADIUS);
    let frame = Frame::new(Vec3::new(COLUMN_OFFSET, top, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    let column = column_on(world, 2, frame, COLUMN_RADIUS, COLUMN_LENGTH + top);
    world.boolean(body, &[column], BoolOp::Unite).expect("the column");
    name_all(world);
    let edge = world
        .body(body)
        .edges()
        .find(|e| {
            e.faces().any(|f| matches!(f.surface(), Surface::Sphere(_)))
                && e.faces().any(|f| matches!(f.surface(), Surface::Cylinder(_)))
        })
        .map(|e| e.id())
        .expect("the edge between the ball and the side of the column");
    (body, edge)
}

#[test]
fn rounds_of_the_foot_of_a_d_shaped_boss_meet_in_mitres_on_the_floor() {
    // The four edges of the foot with r = 5, concave: at every corner of the D the contact curves on the floor cross,
    // and the mitre of both blends begins there. At the corners of the arc the blends meet at a kink of 30°, where
    // their surfaces touch at that crossing almost tangentially; the contact curve of the arc, a circle of radius 10,
    // turns on its extension and comes back to the line y = ±(s + 5) at 111°. At the height z = 5 − 5 · cos t the
    // blends add the outline of the D moved by d = 5 − 5 · sin t with sharp corners (the mitres) less the D, dz = 5 ·
    // sin t dt.
    let r = 5.0;
    let mut world = World::new();
    let (body, foot) = d_boss(&mut world);
    assert_eq!(foot.len(), 4);
    let faces = world.body(body).faces().count();
    let result = fillet(&mut world, body, &[(foot, r)]).expect("the mitres");
    assert_eq!(result.faces.len(), 4);
    assert_eq!(
        world.body(body).faces().count(),
        faces + 4,
        "every face stays, the four blends join them"
    );
    let d0 = d_area_moved(0.0);
    let added = integral(|t| (d_area_moved(r - r * sin(t)) - d0) * r * sin(t), 0.0, PI / 2.0);
    let floor = 4.0 * D_FLOOR_HALF * D_FLOOR_HALF * 5.0;
    assert_valid_with_volume(&mut world, body, floor + d0 * 10.0 + added);
}

#[test]
fn the_round_of_the_arc_foot_of_a_d_shaped_boss_is_capped_by_the_sides_behind_the_corners() {
    // The concave foot of the arc of the D alone with r = 1. At the corners the lines meet the arc at a kink of 30°;
    // the feet of the sides lean back from the contact curve on the floor (the circle of radius 6), and their
    // continuations beyond the corners meet it at x = √(36 − s²) ≈ 4.15, behind the corners: the sides grow along
    // them down to the round, which ends there, no end face. The round adds the spandrel of height
    // h(d) = r − √(r² − (r − d)²) at the distance d = ρ − 5 from the wall, over the angles |θ| < asin(s / ρ) where the
    // planes of the sides bound it.
    let r = 1.0;
    let mut world = World::new();
    let (body, foot) = d_boss(&mut world);
    let s = sin(D_HALF_ANGLE) * D_RADIUS;
    let arc = foot
        .into_iter()
        .find(|&e| matches!(world.edge(e).curve(), Curve::Circle(_)))
        .expect("the foot of the arc");
    let faces = world.body(body).faces().count();
    let result = fillet(&mut world, body, &[(vec![arc], r)]).expect("the sides cap the round");
    assert_eq!(result.faces.len(), 1, "the round alone");
    assert_eq!(world.body(body).faces().count(), faces + 1);
    let added = integral(
        |rho| {
            let d = rho - D_RADIUS;
            (r - sqrt(r * r - (r - d) * (r - d))) * 2.0 * asin(s / rho) * rho
        },
        D_RADIUS,
        D_RADIUS + r,
    );
    let floor = 4.0 * D_FLOOR_HALF * D_FLOOR_HALF * 5.0;
    assert_valid_with_volume(&mut world, body, floor + d_area_moved(0.0) * 10.0 + added);
}

#[test]
fn an_arc_whose_contact_curve_stays_on_the_top_face_ends_at_its_cross_section() {
    // The top edge of the arc of the D with r = 1: the contact curve on the top face, the circle of radius 4, turns
    // away from the lines (y = ±4.33) beyond the corners and never meets them, and no face caps the blend there. It
    // ends at its cross sections through the vertical edges at the corners, each closed by a planar end face. The D
    // of area 2·4.33·7.5 plus the segment (π/3 − sin(2π/3)/2)·25 loses the spandrel turned by 2π/3 about the axis at
    // the radius R − (r − d) of its centroid (Pappus).
    let mut world = World::new();
    let body = d_prism(&mut world);
    let (s, c) = (sin(D_HALF_ANGLE) * D_RADIUS, cos(D_HALF_ANGLE) * D_RADIUS);
    let arc = world
        .body(body)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Circle(_)) && (e.curve().eval(e.t0()).z - 10.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the top edge of the arc");
    let result = fillet(&mut world, body, &[(vec![arc], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 3, "the blend and its two end faces");
    let ends: Vec<_> = result.faces[1..].iter().map(|&f| world.face(f)).collect();
    for end in &ends {
        assert_eq!(end.blend(), Some(&pm_topology::BlendKind::End));
        assert!(matches!(end.surface(), Surface::Plane(_)));
    }
    assert_eq!(world.body(body).faces().count(), 9);
    let r = 1.0;
    let area = 2.0 * s * (c + D_RADIUS) + (D_HALF_ANGLE - sin(2.0 * D_HALF_ANGLE) / 2.0) * D_RADIUS * D_RADIUS;
    let removed = spandrel(r) * (D_RADIUS - r + spandrel_centroid(r)) * 2.0 * D_HALF_ANGLE;
    assert_valid_with_volume(&mut world, body, area * 10.0 - removed);
}

#[test]
fn an_edge_that_runs_onto_a_hole_narrower_than_its_radius_ends_at_its_cross_section() {
    // A half hole of radius 1 at (5, 0) in the front face of the cube; the top edge of the front face from x = 0 to
    // its rim at x = 4 with r = 2. At x = 4 the contact curve on the top face (y = 2) passes the hole, whose rim
    // reaches y = 1 only: the blend ends at its cross section x = 4, closed by an end face tangent to the hole there.
    // At x = 0 the face x = 0 caps it. The cube less the half hole loses the spandrel over the length 4.
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 0.0, 1.0, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the half hole");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(4.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2, "the blend and its end face");
    assert_eq!(world.face(result.faces[1]).blend(), Some(&pm_topology::BlendKind::End));
    assert_valid_with_volume(&mut world, body, 1000.0 - PI / 2.0 * 10.0 - spandrel(2.0) * 4.0);
}

#[test]
fn a_wall_flush_with_the_cross_section_at_the_end_grows_over_the_end_face() {
    // A block 10 × 20 × 10 and beside it, for y from 10 to 20, a wall from x = 10 to 20 that reaches from z = −5 to 15.
    // The top edge of the block at x = 10 is convex up to y = 10 and concave beyond, where the wall rises; rounded
    // with r = 2 up to y = 10. The contact curve on the top of the block stays on it beyond, and the blend ends at its
    // cross section y = 10, which lies in the face of the wall there: that face grows over the end face, keeps its
    // name, and the blend adds one face only. The bodies of 2000 each lose the spandrel over the length 10.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 20.0, 10.0));
    let wall = block(&mut world, 2, Vec3::new(10.0, 10.0, -5.0), Vec3::new(20.0, 20.0, 15.0));
    world.boolean(body, &[wall], BoolOp::Unite).expect("the wall");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(10.0, 0.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
    let flush = |world: &World| {
        world
            .body(body)
            .faces()
            .find(|f| {
                matches!(f.surface(), Surface::Plane(p) if (p.frame().origin().y - 10.0).abs() < 1e-9
                    && p.frame().z().cross(Vec3::Y).length() < 1e-9)
            })
            .map(|f| (f.id(), f.name().clone()))
            .expect("the face of the wall at y = 10")
    };
    let before = flush(&world);
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1, "the blend only: the wall takes the end face");
    assert_eq!(flush(&world), before, "the face of the wall keeps its ID and name");
    assert_valid_with_volume(&mut world, body, 4000.0 - spandrel(2.0) * 10.0);
}

#[test]
fn a_wall_flush_beside_one_rim_ends_the_blend_where_another_face_lies_beyond_the_other_rim() {
    // A block 10 × 10 × 5 and behind it, from y = 10, a taller one of height 8 whose side widens from (10, 10) to
    // (15, 20) and whose top edge over that side is chamfered by 3, down to the height of the block. Five edges meet in
    // (10, 10, 5), where the edge to blend ends: the chamfer lies between the wall y = 10, which rises flush with the
    // cross section from the top of the block, and the side of the taller block, which lies beyond the side of the
    // block. The wall grows over the end face and keeps its ID and name, so the blend adds one face only. The body
    // loses the cross section of the blend over the length 10 of the edge.
    const R: f64 = 1.0;
    for rounded in [true, false] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 5.0));
        let tall = prism_at(
            &mut world,
            2,
            &[(0.0, 10.0), (10.0, 10.0), (15.0, 20.0), (0.0, 20.0)],
            0.0,
            8.0,
        );
        let top = edge_between(&world, tall, Vec3::new(10.0, 10.0, 8.0), Vec3::new(15.0, 20.0, 8.0));
        chamfer(&mut world, tall, vec![top], 3.0, 3.0).expect("the chamfer down to the height of the block");
        world.boolean(body, &[tall], BoolOp::Unite).expect("the taller block");
        name_all(&mut world);
        let corner = Vec3::new(10.0, 10.0, 5.0);
        let edges_at_corner = world
            .body(body)
            .vertices()
            .find(|v| v.point().dist(corner) < 1e-9)
            .map(|v| v.edges().count())
            .expect("the vertex where the edge ends");
        assert_eq!(edges_at_corner, 5, "the chamfer ends in the vertex");
        let edge = edge_between(&world, body, Vec3::new(10.0, 0.0, 5.0), corner);
        let flush = |world: &World| {
            world
                .body(body)
                .faces()
                .find(|f| {
                    matches!(f.surface(), Surface::Plane(p) if (p.frame().origin().y - 10.0).abs() < 1e-9
                        && p.frame().z().cross(Vec3::Y).length() < 1e-9)
                })
                .map(|f| (f.id(), f.name().clone()))
                .expect("the wall at y = 10")
        };
        let before = flush(&world);
        let (result, taken) = if rounded {
            (fillet(&mut world, body, &[(vec![edge], R)]), spandrel(R))
        } else {
            (chamfer(&mut world, body, vec![edge], R, R), R * R / 2.0)
        };
        let result = result.expect("the blend ends in the wall");
        assert_eq!(result.faces.len(), 1, "the blend only: the wall takes the end face");
        assert_eq!(flush(&world), before, "the wall keeps its ID and name");
        let chamfered = 3.0 * 3.0 / 2.0 * sqrt(125.0);
        assert_valid_with_volume(&mut world, body, 1500.0 - chamfered - taken * 10.0);
    }
}

/// The vertex of [`saddle_of_two_blocks`] with four edges.
const SADDLE: Vec3 = Vec3::new(5.0, 0.0, 10.0);

/// The radius of the rounds at the vertex [`SADDLE`].
const SADDLE_ROUND: f64 = 2.0;

/// A block from (0, 0, 0) to (20, 20, 10) and in front of it a taller one from (5, −10, 2) to (15, 0, 15), united: the
/// vertex [`SADDLE`] has four edges, two convex (the top front edge of the block towards −x and the back left edge of
/// the taller one upwards) and two concave (along the top of the block towards +x and down the front of the block).
/// The front block stands off the floor, so that the concave edge down the front ends at its bottom, not on the floor
/// where the bottoms of both blocks would stay two faces side by side.
fn saddle_of_two_blocks(world: &mut World) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let front = block(world, 2, Vec3::new(5.0, -10.0, 2.0), Vec3::new(15.0, 0.0, 15.0));
    world.boolean(body, &[front], BoolOp::Unite).expect("the union");
    name_all(world);
    body
}

/// The volume of [`saddle_of_two_blocks`]: 20·20·10 + 10·10·13.
const SADDLE_VOLUME: f64 = 5300.0;

#[test]
fn the_convex_edges_at_a_vertex_of_four_end_there_without_touching() {
    // The two convex edges at the vertex of four edges with r = 2, each 5 long: the round of the top front edge ends
    // where the front block caps it in the plane x = 5, the round of its back left edge where the top of the block
    // caps it in the plane z = 10. Their spandrels lie on different sides of the vertex: each takes its own.
    let mut world = World::new();
    let body = saddle_of_two_blocks(&mut world);
    let count = world
        .body(body)
        .edges()
        .filter(|e| e.vertices().any(|x| x.point().dist(SADDLE) < 1e-9))
        .count();
    assert_eq!(count, 4, "four edges at the vertex");
    let a = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), SADDLE);
    let b = edge_between(&world, body, SADDLE, Vec3::new(5.0, 0.0, 15.0));
    fillet(&mut world, body, &[(vec![a], SADDLE_ROUND), (vec![b], SADDLE_ROUND)]).expect("both rounds");
    assert_valid_with_volume(&mut world, body, SADDLE_VOLUME - 2.0 * 5.0 * spandrel(SADDLE_ROUND));
}

#[test]
fn the_concave_edges_at_a_vertex_of_four_end_there_at_their_cross_sections() {
    // The two concave edges at the vertex of four edges with r = 2, 10 and 8 long: each round ends at its cross
    // section through the vertex, in the plane of a face there (the left side of the front block, the top of the
    // block), and its other end grows the face that caps it. Their spandrels lie on different sides of the vertex:
    // each adds its own.
    let mut world = World::new();
    let body = saddle_of_two_blocks(&mut world);
    let a = edge_between(&world, body, SADDLE, Vec3::new(15.0, 0.0, 10.0));
    let b = edge_between(&world, body, Vec3::new(5.0, 0.0, 2.0), SADDLE);
    fillet(&mut world, body, &[(vec![a], SADDLE_ROUND), (vec![b], SADDLE_ROUND)]).expect("both rounds");
    assert_valid_with_volume(&mut world, body, SADDLE_VOLUME + (10.0 + 8.0) * spandrel(SADDLE_ROUND));
}

#[test]
fn a_smooth_edge_is_refused_and_skipped_where_asked() {
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let smooth = edge_between(&world, body, Vec3::new(3.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 10.0));
    assert_eq!(
        fillet(&mut world, body, &[(vec![smooth], 1.0)]),
        Err(BlendError::SmoothEdge(smooth))
    );
    let spec = BlendChainSpec {
        edges: vec![smooth],
        section: radius(1.0),
        skip_unblendable: true,
        courses: SectionCourses::default(),
    };
    let result = world.blend(body, &[spec], BlendOptions::default(), |_, _| None);
    assert_eq!(
        result,
        Ok(BlendResult { faces: Vec::new() }),
        "nothing to do, the body unchanged"
    );
    assert_eq!(world.body(body).faces().count(), 10);
}

#[test]
fn a_radius_below_the_minimum_size_is_too_small() {
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    assert_eq!(
        fillet(&mut world, body, &[(vec![edge], 1e-7)]),
        Err(BlendError::TooSmall(edge))
    );
}

/// The block of 10 by 10 by 30 at the origin with the edge of its top over its front, whose top is narrower than a
/// round of r = 12: its contact curve on the top lies beyond the back edge of the top along the whole edge.
fn block_narrower_than_its_round(world: &mut World) -> (BodyId, EdgeId) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 30.0));
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
    (body, edge)
}

/// The integral of √(144 − (y − 12)²) from a to b, the area above the centre of the round.
fn area_under_the_arc_of_r12(a: f64, b: f64) -> f64 {
    let primitive = |u: f64| (u * sqrt(144.0 - u * u) + 144.0 * asin(u / 12.0)) / 2.0;
    primitive(b - 12.0) - primitive(a - 12.0)
}

/// The area of the cross section of [`block_narrower_than_its_round`] above the arc about
/// (y, z) = (12, `centre_z`) and below the top, for y from 0 to 10.
fn above_the_arc_of_r12(centre_z: f64) -> f64 {
    10.0 * (30.0 - centre_z) - area_under_the_arc_of_r12(0.0, 10.0)
}

#[test]
fn the_cut_through_a_boss_meets_the_edge_the_ball_rolls_along() {
    // At x = 10 the end Face has a rectangular inner Loop. The arc leaves the end at y = 1,
    // crosses the top of the boss and returns at y = 4 before reaching the far Edge at y = 10.
    // The part of the boss below the arc stays, with the same centre as on the plain block.
    let mut world = World::new();
    let (body, _) = block_narrower_than_its_round(&mut world);
    let boss = block(&mut world, 2, Vec3::new(10.0, 1.0, 20.0), Vec3::new(13.0, 4.0, 29.0));
    world.boolean(body, &[boss], BoolOp::Unite).expect("a boss on the end");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 30.0), Vec3::new(10.0, 0.0, 30.0));
    fillet(&mut world, body, &[(vec![edge], 12.0)]).expect("the cliff edge");
    let z = 30.0 - sqrt(140.0);
    let main = 10.0 * (300.0 - above_the_arc_of_r12(z));
    let remnant = 3.0 * (3.0 * (z - 20.0) + area_under_the_arc_of_r12(1.0, 4.0));
    assert_valid_with_volume(&mut world, body, main + remnant);
}

#[test]
fn a_round_wider_than_the_face_beside_it_rolls_along_the_far_edge_of_that_face() {
    // r = 12 on the top edge of the front of a block 10 deep and 30 high: the top is narrower than the radius, its
    // contact curve lies beyond its far edge (same convexity) from the start and never on the top, and the default
    // resolution is the cliff edge: the ball touches the front and the back edge of the top, its centre
    // √(144 − 2²) below the top. The top vanishes, the back face keeps its edge, now to the blend.
    let mut world = World::new();
    let (body, edge) = block_narrower_than_its_round(&mut world);
    let result = fillet(&mut world, body, &[(vec![edge], 12.0)]).expect("the cliff edge");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(
        world.body(body).faces().count(),
        6,
        "the blend, the front, the back, the bottom and the two ends"
    );
    let lost = above_the_arc_of_r12(30.0 - sqrt(140.0));
    assert_valid_with_volume(&mut world, body, (300.0 - lost) * 10.0);
}

#[test]
fn a_ball_that_rolls_along_the_foot_of_a_rod_ends_where_the_rod_touches_the_face_above() {
    // A disc with a rod as thick as the disc in its middle plane, which leaves it along x and touches the top and the
    // bottom in a line each. A round of the rim of either runs into the foot of the rod on the wall of the disc: from
    // there the ball rolls along the foot, up to the point of the line on the rim, where the round closes. The foot
    // goes on beyond that point, on the other side of the rod. Both rims take the same, alone and together.
    let (disc, rod) = (12.7, 3.96875);
    let made = |rims: &[f64]| {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, disc, 0.0, 2.0 * rod);
        let axis = Frame::new(Vec3::new(0.0, 0.0, rod), Vec3::X, Vec3::Y).expect("not parallel");
        let bar = column_on(&mut world, 2, axis, rod, 40.0);
        world.boolean(body, &[bar], BoolOp::Unite).expect("a disc with a rod");
        name_all(&mut world);
        let before = world
            .body(body)
            .mass_properties(VOLUME_TARGET * 1000.0)
            .expect("converges")
            .volume;
        let chains = rims.iter().map(|&z| {
            let on_rim = |p: Vec3| (p.z - z).abs() < 1e-6 && (p.x * p.x + p.y * p.y - disc * disc).abs() < 1e-6;
            let edges = world.body(body).edges();
            let edges = edges.filter(|e| on_rim(e.curve().eval((e.t0() + e.t1()) / 2.0)));
            (edges.map(|e| e.id()).collect::<Vec<_>>(), 2.54)
        });
        let chains: Vec<(Vec<EdgeId>, f64)> = chains.collect();
        fillet(&mut world, body, &chains).unwrap_or_else(|e| panic!("the rims at {rims:?}: {e:?}"));
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the rims at {rims:?}");
        before
            - world
                .body(body)
                .mass_properties(VOLUME_TARGET * 1000.0)
                .expect("converges")
                .volume
    };
    let (top, bottom, both) = (made(&[2.0 * rod]), made(&[0.0]), made(&[0.0, 2.0 * rod]));
    for (what, taken, times) in [("the bottom", bottom, 1.0), ("both", both, 2.0)] {
        assert!(
            (taken - times * top).abs() < 1e-6 * top,
            "{top} of the top, {taken} of {what}"
        );
    }
}

#[test]
fn a_round_wider_than_the_face_beside_it_notches_where_no_cliff_edge_is_allowed() {
    // The round of the block above with the notch alone: the sheet runs on over the top, which vanishes, and the
    // back face is cut back to it; the ball touches the front 12 below the top, and the sheet removes more than the
    // cliff edge.
    let mut world = World::new();
    let (body, edge) = block_narrower_than_its_round(&mut world);
    let result = fillet_with(&mut world, body, &[(vec![edge], 12.0)], notching_only()).expect("the notch");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 6);
    let lost = above_the_arc_of_r12(18.0);
    assert_valid_with_volume(&mut world, body, (300.0 - lost) * 10.0);
}

/// The frame of walls 5 thick and 30 high around a square bore 30 wide about the z axis, and the four rims of the bore
/// at its top. With `rounded` the outer rim of the wall at y = 20 carries a round of r = 2, so the top of that wall ends
/// in a smooth edge.
fn frame_around_a_bore(world: &mut World, rounded: bool) -> (BodyId, Vec<EdgeId>) {
    let body = block(world, 1, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 20.0, 30.0));
    let bore = block(world, 2, Vec3::new(-15.0, -15.0, -1.0), Vec3::new(15.0, 15.0, 31.0));
    world.boolean(body, &[bore], BoolOp::Subtract).expect("the bore");
    name_all(world);
    if rounded {
        let outer = edge_between(world, body, Vec3::new(-20.0, 20.0, 30.0), Vec3::new(20.0, 20.0, 30.0));
        fillet(world, body, &[(vec![outer], 2.0)]).expect("the round of the outer rim");
        name_all(world);
    }
    let corners = [(-15.0, -15.0), (15.0, -15.0), (15.0, 15.0), (-15.0, 15.0)].map(|(x, y)| Vec3::new(x, y, 30.0));
    let rims = (0..4).map(|k| edge_between(world, body, corners[k], corners[(k + 1) % 4]));
    (body, rims.collect())
}

/// How far the arc of radius `r` lies from the wall it touches, `depth` above the touch, for 0 ≤ `depth` ≤ r.
fn off_the_wall(r: f64, depth: f64) -> f64 {
    r - sqrt(r * r - depth * depth)
}

#[test]
fn the_rounds_of_a_bore_in_walls_thinner_than_them_keep_the_outer_rims_together() {
    // r = 8 against walls 5 thick: each ball touches the wall of the bore and rolls along the outer rim, its centre 8
    // from the wall and √(8² − 3²) below the top. The section at the height u above the touches is the square of the
    // outside less one that has grown by the distance of the arc from the wall.
    let mut world = World::new();
    let (body, rims) = frame_around_a_bore(&mut world, false);
    fillet(&mut world, body, &[(rims, 8.0)]).expect("the rounds along the outer rims");
    let lost = integral(
        |u| {
            let bore = 30.0 + 2.0 * off_the_wall(8.0, u);
            bore * bore - 900.0
        },
        0.0,
        sqrt(55.0),
    );
    assert_valid_with_volume(&mut world, body, 700.0 * 30.0 - lost);
}

#[test]
fn the_rounds_of_a_bore_notch_together_where_the_top_of_one_wall_has_no_sharp_far_edge() {
    // The frame above with its outer rim at y = 20 rounded with r = 2: no ball rolls along the smooth end of the top
    // there, and that round of the bore notches. The three beside it could keep their outer rims, with centres
    // 8 − √55 higher: all four notch, their centres 8 below the top. At the depth d the square bore has grown by the
    // distance of the arc from the wall, through the outer walls as long as that is more than 5.
    let mut world = World::new();
    let (body, rims) = frame_around_a_bore(&mut world, true);
    fillet(&mut world, body, &[(rims, 8.0)]).expect("the rounds through the walls");
    let through = 8.0 - sqrt(55.0);
    let section = |d: f64| {
        let grown = off_the_wall(8.0, 8.0 - d);
        let outer = 20.0 - if d < 2.0 { off_the_wall(2.0, 2.0 - d) } else { 0.0 };
        40.0 * (20.0 + outer) - (30.0 + 2.0 * grown) * (15.0 + grown + outer.min(15.0 + grown))
    };
    // The depth at which the arc leaves the wall at y = 20 through its round.
    let (mut lo, mut hi) = (through, 2.0);
    for _ in 0..60 {
        let d = (lo + hi) / 2.0;
        if off_the_wall(8.0, 8.0 - d) + off_the_wall(2.0, 2.0 - d) > 5.0 {
            lo = d;
        } else {
            hi = d;
        }
    }
    let kept = integral(section, through, lo) + integral(section, lo, 2.0) + integral(section, 2.0, 8.0);
    assert_valid_with_volume(&mut world, body, kept + 700.0 * 22.0);
}

#[test]
fn a_round_past_the_axis_of_a_boss_is_one_face_to_which_the_boss_grows_down() {
    // A boss of radius 2 on the top of a block near an edge that is rounded with r = 4. The contact line, 4 from the
    // edge, crosses the foot of the boss on its far side or through its axis: the strip reaches the foot only on the
    // near side, and no ball rolls along the far one. The boss stands on the round there. It gains the gap between the
    // top and the round over the part of its disc within 4 of the edge, at y = `axis` − 2·cos φ of the width 4·sin φ.
    const R: f64 = 4.0;
    for axis in [2.5, 3.0, 4.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let boss = column(&mut world, 2, 10.0, axis, 2.0, 10.0, 5.0);
        world
            .boolean(body, &[boss], BoolOp::Unite)
            .expect("a boss on the block");
        name_all(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(20.0, 0.0, 10.0));
        let result = fillet(&mut world, body, &[(vec![edge], R)]).unwrap_or_else(|error| panic!("{axis}: {error:?}"));
        assert_eq!(result.faces.len(), 1, "{axis}");
        assert_eq!(
            world.body(body).faces().count(),
            9,
            "{axis}: the block, the boss and the round"
        );
        let gained = |angle: f64| {
            let (s, c) = sin_cos(angle);
            let from_contact = R - (axis - 2.0 * c);
            (R - sqrt(R * R - from_contact * from_contact)) * 4.0 * s * 2.0 * s
        };
        let gained = Quadrature::integrate(gained, 0.0, acos((axis - R) / 2.0), VOLUME_TARGET)
            .expect("a smooth integrand converges");
        let lost = (1.0 - PI / 4.0) * R * R * 20.0;
        assert_valid_with_volume(&mut world, body, 4000.0 + 20.0 * PI - lost + gained);
    }
}

#[test]
fn a_round_whose_contact_curve_crosses_an_edge_of_its_own_convexity_notches_over_it() {
    // A prism 10 high whose top is the trapezoid of width w(x) = 2 + x / 5 from x = 0 to 40: r = 5 on the edge of the
    // top over the face y = 0. The contact curve on the top stands on it where w > 5 and crosses its slanted edge
    // (convex, as the round) at x = 15: the default resolution is the notch, the round of the general case run on
    // over the continuation of the top, the slanted face cut back to it. Per x the cross section loses the part of
    // the corner above the arc about (y, z) = (5, 5) of radius 5 with y below w: ∫₀^min(w, 5) 5 − √(25 − (y − 5)²) dy.
    let mut world = World::new();
    let body = prism(&mut world, &[(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (0.0, 2.0)]);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(40.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 5.0)]).expect("the notch");
    let primitive = |u: f64| (u * sqrt(25.0 - u * u) + 25.0 * asin(u / 5.0)) / 2.0;
    let corner = |w: f64| {
        let w = if w < 5.0 { w } else { 5.0 };
        5.0 * w - (primitive(w - 5.0) - primitive(-5.0))
    };
    // Over the crossing at x = 15 the corner is a smooth function of x: Simpson's rule on each side of it.
    let simpson = |a: f64, b: f64| {
        let n = 2000;
        let h = (b - a) / n as f64;
        let f = |i: usize| corner(2.0 + (a + i as f64 * h) / 5.0);
        let inner: f64 = (1..n).map(|i| if i % 2 == 1 { 4.0 * f(i) } else { 2.0 * f(i) }).sum();
        (f(0) + inner + f(n)) * h / 3.0
    };
    let lost = simpson(0.0, 15.0) + simpson(15.0, 40.0);
    let prism_volume = (2.0 + 10.0) / 2.0 * 40.0 * 10.0;
    assert_valid_with_volume(&mut world, body, prism_volume - lost);
}

#[test]
fn an_overflow_without_an_allowed_resolution_fails() {
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let faces = world.body(body).faces().count();
    let options = BlendOptions {
        overflow: OverflowPolicy {
            cliff: false,
            notch: false,
            keep: false,
            keep_before_rounds: false,
        },
        ..BlendOptions::default()
    };
    let error = fillet_with(&mut world, body, &[(vec![edge], 12.0)], options).expect_err("neither notch nor cliff");
    assert!(matches!(error, BlendError::Overflow(e, _) if e == edge), "{error:?}");
    assert_eq!(world.body(body).faces().count(), faces, "the body is unchanged");
}

/// The body of bug report 2026-10-30-010448 before its round, turned about x so that the centres of its balls lie on
/// the y axis: the balls of radius 71.80 about the origin and 78.13 about (0, −d, 0) united (their outline on x ≥ 0
/// revolved), intersected with the wedge between the planes through the corners A, B, C and A, B, D. Returns the body
/// and the edge between the planes, from A to B.
fn two_balls_in_a_wedge(world: &mut World) -> (BodyId, EdgeId) {
    let (r1, r2) = (71.80119538446195, 78.12709814413807);
    let centre = Vec3::new(0.0, -105.69671002761596, 36.5155576718177);
    // The turn about x that takes the centre of the second ball onto the negative y axis.
    let (s, c) = sin_cos(atan2(centre.z, -centre.y));
    let turn = |p: Vec3| Vec3::new(p.x, p.y * c - p.z * s, p.y * s + p.z * c);
    let d = -turn(centre).y;
    // Where the circles of the outline cross on x ≥ 0: a along −y from the first centre.
    let a = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
    let cross = Vec3::new(sqrt(r1 * r1 - a * a), -a, 0.0);
    let arc = |o: Vec3, r: f64, t0: f64, t1: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(Frame::new(o, Vec3::Z, Vec3::X).expect("not parallel"), r)),
        t0,
        t1,
        direction: Direction::Along,
        name: crate::tests::entity(n),
    };
    let (bottom, top) = (Vec3::new(0.0, -d - r2, 0.0), Vec3::new(0.0, r1, 0.0));
    let o2 = Vec3::new(0.0, -d, 0.0);
    let outline = [ProfileLoop {
        segments: vec![
            arc(o2, r2, -PI / 2.0, atan2(cross.y + d, cross.x), 1),
            arc(Vec3::ZERO, r1, atan2(cross.y, cross.x), PI / 2.0, 2),
            segment(top, bottom, 3),
        ],
        corners: vec![bottom, cross, top],
    }];
    let profile = sheet(world, &outline);
    let balls = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            2.0 * PI,
            Name::numbered(None, Token::Body, 2),
            |w, cell| match cell {
                SweepCell::Side(e, _) => Some(Name::created(
                    Name::numbered(None, Token::Revolve, 1),
                    Token::Side,
                    w.edge(e).name().into_iter().cloned().collect(),
                )),
                _ => None,
            },
        )
        .expect("the united balls");
    world.remove_body(profile);
    let [a, b, c, d] = [
        Vec3::new(-31.9763118928947, 62.417252712321144, 15.395249274118322),
        Vec3::new(-33.32174674177528, -169.9637521868976, 7.134408092574031),
        Vec3::new(-49.51246269691144, -50.74042489316765, 11.372641644993305),
        Vec3::new(-36.896643791741496, -59.78763773831939, -14.815117590302737),
    ]
    .map(turn);
    // The wedge: a triangle about the edge, apex on it and sides in both planes, extruded along it far beyond the
    // balls.
    let along = (b - a).normalized().expect("A and B apart");
    let side = |p: Vec3| {
        let q = p - a;
        (q - along * q.dot(along)).normalized().expect("off the edge")
    };
    let (to_c, to_d) = (side(c), side(d));
    let (reach, beyond) = (400.0, 200.0);
    let apex = a - along * beyond;
    let frame = Frame::new(apex, along, to_c).expect("not parallel");
    let mut corners = [apex, apex + to_c * reach, apex + to_d * reach];
    if to_c.cross(to_d).dot(along) < 0.0 {
        corners.swap(1, 2);
    }
    let wedge_profile = [ProfileLoop {
        segments: (0..3)
            .map(|i| segment(corners[i], corners[(i + 1) % 3], i as u32 + 4))
            .collect(),
        corners: corners.to_vec(),
    }];
    let wedge = crate::boolean_tests::extruded_from(world, 3, frame, &wedge_profile, (b - a).length() + 2.0 * beyond);
    world
        .boolean(balls, &[wedge], BoolOp::Intersect)
        .expect("the body between the planes");
    name_all(world);
    let edge = world
        .body(balls)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Line(_)))
        .map(|e| e.id())
        .expect("the edge between the planes");
    (balls, edge)
}

#[test]
fn a_round_that_takes_the_neck_between_two_parts_of_the_body_splits_it_and_fails() {
    // The edge between the planes rounded with r = 36 (bug report 2026-10-30-010448): the round notches one plane
    // whole, and the second ball borders both planes along strips and the first ball along an edge in the wedge whole,
    // no vertex of its loop on the sheet. The round cuts it in a ring inside it; the cap that the ring bounds, with the
    // oval of the round in it, shares no edge with the rest, since the lens common to both balls lies in the spandrel.
    // The body less the spandrel (138,879 ± 0.1 % by a grid of 1 mm over the balls and the planes) is two pieces: the
    // round splits the body, which it may not, and fails.
    let mut world = World::new();
    let (body, edge) = two_balls_in_a_wedge(&mut world);
    let error = fillet(&mut world, body, &[(vec![edge], 36.0)]).expect_err("the round splits the body");
    assert_eq!(error, BlendError::SplitsBody(edge));
}

#[test]
fn a_round_that_leaves_the_body_in_one_piece_keeps_its_shell_and_its_cavity() {
    // The general case of the shells: a cube with a cavity (a cube of edge 2 about (5, 5, 5)), a top edge rounded with
    // r = 2. The round keeps both shells, the outer one and the cavity, and loses the spandrel of the outer cube.
    let mut world = World::new();
    let body = cube(&mut world);
    let void = block(&mut world, 2, Vec3::new(4.0, 4.0, 4.0), Vec3::new(6.0, 6.0, 6.0));
    world.boolean(body, &[void], BoolOp::Subtract).expect("the cavity");
    name_all(&mut world);
    assert_eq!(world.body(body).shells().count(), 2, "the outer shell and the cavity");
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(world.body(body).shells().count(), 2, "the outer shell and the cavity");
    assert_valid_with_volume(&mut world, body, 1000.0 - 8.0 - spandrel(2.0) * 10.0);
}

#[test]
fn a_hole_in_the_strip_is_not_removed_with_it() {
    // A hole of radius 0.5 at (5, 1) through the cube lies in the strip of the top face that r = 2 removes: it ends
    // in the blend, whose height over y is 8 + √(4 − (y − 2)²). The cube loses the spandrel over the length 10 and
    // the hole up to the blend, the integral of that height over the disk, with y = 1 + 0.5·sin θ (chord cos θ).
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 1.0, 0.5, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the hole is cut into the blend");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(
        world.body(body).faces().count(),
        8,
        "the faces of the cube, the wall of the hole and the blend"
    );
    let hole = integral(
        |theta| {
            let y = 1.0 + 0.5 * sin(theta);
            let height = 8.0 + sqrt(4.0 - (y - 2.0) * (y - 2.0));
            cos(theta) * height * 0.5 * cos(theta)
        },
        -PI / 2.0,
        PI / 2.0,
    );
    assert_valid_with_volume(&mut world, body, 1000.0 - spandrel(2.0) * 10.0 - hole);
}

/// The integral of `f` over [a, b] to the relative target of the volumes.
fn integral(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    Quadrature::integrate(f, a, b, VOLUME_TARGET).expect("a smooth integrand converges")
}

#[test]
fn a_round_that_closes_in_a_point_of_a_face_its_supports_touch_there_takes_no_cut_with_that_face() {
    // A boss on a block, two edges of its foot rounded by 2, which meet in a mitre edge around its upright edge. That
    // edge rounded by 1.5 together with the mitre edge below it closes in the point (2, 2, 0) of the top of the block,
    // at which both older rounds touch the top and so each other. The new round bends there to both sides of the top,
    // whose plane goes through it in two curves that cross in the point. None of them is an edge of the body: the top
    // meets the new round in the point alone, also where it lies there within its tolerance only, a little above both
    // older rounds or below them. The volume is the one that balls rolled along the two older rounds leave, integrated
    // over the planes across the path of their centre.
    let rounded_with_the_top_at = |off: f64| {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::new(-10.0, -10.0, -5.0), Vec3::new(10.0, 10.0, 0.0));
        let boss = block(&mut world, 2, Vec3::new(-5.0, -5.0, 0.0), Vec3::new(0.0, 0.0, 5.0));
        world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
        name_all(&mut world);
        let feet = [Vec3::new(-5.0, 0.0, 0.0), Vec3::new(0.0, -5.0, 0.0)];
        let feet = feet.map(|p| edge_between(&world, body, p, Vec3::ZERO));
        fillet(&mut world, body, &feet.map(|edge| (vec![edge], 2.0))).expect("two rounds that meet in a mitre");
        name_all(&mut world);
        let top = world
            .body(body)
            .faces()
            .find(|f| {
                f.lanes()
                    .all(|lane| lane.edge().vertices().all(|v| v.point().z.abs() < 1e-9))
            })
            .expect("the top of the block")
            .id();
        let moved = world
            .face(top)
            .surface()
            .transformed(&Transform::from_translation(Vec3::Z * off));
        world.face_mut(top).set_surface(moved);
        let mitre = edge_between(&world, body, Vec3::new(2.0, 2.0, 0.0), Vec3::new(0.0, 0.0, 2.0));
        fillet(&mut world, body, &[(vec![mitre], 1.5)]).unwrap_or_else(|e| panic!("the top moved by {off}: {e:?}"));
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the top moved by {off}");
        let b = world.body(body);
        let volume = b.mass_properties(VOLUME_TARGET * 1000.0).expect("converges").volume;
        ([b.faces().count(), b.edges().count(), b.vertices().count()], volume)
    };
    for off in [0.0, 3e-6, -3e-6, 9e-6, -9e-6] {
        let (counts, volume) = rounded_with_the_top_at(off);
        assert_eq!(counts, [15, 33, 21], "the top moved by {off}");
        // The top is at most the square of 20.
        assert!(
            (volume - 2_132.320_598_1).abs() <= 1e-6 + 400.0 * off.abs(),
            "the top moved by {off}: {volume}"
        );
    }
}

#[test]
fn chains_of_different_radii_at_a_vertex_meet_in_a_mitre() {
    // Edge a along x (r = 2) and edge b along y (r = 1) meet at the corner (0, 0, 10); the vertical edge there stays
    // sharp. The blends cut each other: the cube loses the spandrels of both over their length 10 and gets back what
    // both take, the corner where both remove material: for z in [9, 10] the rectangle of y < 2 − √(4 − (z − 8)²)
    // and x < 1 − √(1 − (z − 9)²), integrated with z = 9 + sin θ.
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let a = edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0));
    let b = edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![a], 2.0), (vec![b], 1.0)]).expect("the mitre");
    assert_eq!(result.faces.len(), 2);
    assert_eq!(world.body(body).faces().count(), 8);
    let both = integral(
        |theta| {
            let s = sin(theta);
            let c = cos(theta);
            (2.0 - sqrt(4.0 - (1.0 + s) * (1.0 + s))) * (1.0 - c) * c
        },
        0.0,
        PI / 2.0,
    );
    assert_valid_with_volume(
        &mut world,
        body,
        1000.0 - spandrel(2.0) * 10.0 - spandrel(1.0) * 10.0 + both,
    );
}

/// A block from −10 to 10 in x and y, 5 thick under z = 0, and on it a boss from −5 to 0 in x and y, 5 high, the
/// edges of its foot along the wall y = 0 rounded with r = 2 and along the wall x = 0 with `rb` (at most 2). They meet
/// at the convex corner at the origin, whose vertical edge stays sharp. The contact curve on the wall x = 0 (z = rb)
/// reaches the vertical edge below the cut of the other blend with that wall, which grows beyond the edge between that
/// cut and the contact curve beyond it. At their other ends the blends end at their cross sections, in the planes of
/// the walls there. The rounds add the spandrels of both over their length 5, and beyond the corner what lies under
/// both: at the height z the rectangle of y < 2 − √(4 − (2 − z)²) and x < rb − √(rb² − (rb − z)²), with
/// z = rb·(1 − cos θ).
fn round_the_foot_of_a_convex_corner(rb: f64) {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::new(-10.0, -10.0, -5.0), Vec3::new(10.0, 10.0, 0.0));
    let boss = block(&mut world, 2, Vec3::new(-5.0, -5.0, 0.0), Vec3::new(0.0, 0.0, 5.0));
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(&mut world);
    let a = edge_between(&world, body, Vec3::new(-5.0, 0.0, 0.0), Vec3::ZERO);
    let b = edge_between(&world, body, Vec3::new(0.0, -5.0, 0.0), Vec3::ZERO);
    let result = fillet(&mut world, body, &[(vec![a], 2.0), (vec![b], rb)]).expect("the mitre");
    assert_eq!(result.faces.len(), 2);
    let under_both = integral(
        |theta| {
            let (s, c) = sin_cos(theta);
            let height = 2.0 - rb + rb * c;
            (2.0 - sqrt(4.0 - height * height)) * rb * (1.0 - s) * rb * s
        },
        0.0,
        PI / 2.0,
    );
    assert_valid_with_volume(
        &mut world,
        body,
        2000.0 + 125.0 + spandrel(2.0) * 5.0 + spandrel(rb) * 5.0 + under_both,
    );
}

#[test]
fn rounds_of_different_radii_at_the_foot_of_a_convex_corner_meet_in_a_mitre() {
    round_the_foot_of_a_convex_corner(1.5);
}

#[test]
fn a_round_half_as_wide_as_the_other_at_a_mitre_reaches_it_beyond_the_corner() {
    // The contact curves on the floor meet at (1, 2, 0), two widths of the narrower strip beyond the corner: the end
    // of its extension if that were measured by its own strip.
    round_the_foot_of_a_convex_corner(1.0);
}

/// A half cylinder of radius 5, 10 high from z = 0: the half disc x ≥ 0 extruded, its top face bounded by two edges
/// between the same two vertices, the semicircle and the diameter.
fn half_cylinder(world: &mut World) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let loops = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                    5.0,
                )),
                t0: -PI / 2.0,
                t1: PI / 2.0,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(p(0.0, 5.0), p(0.0, -5.0), 2),
        ],
        corners: vec![p(0.0, -5.0), p(0.0, 5.0)],
    }];
    let body = extruded(world, 1, 0.0, &loops, 10.0);
    name_all(world);
    body
}

#[test]
fn both_edges_that_close_the_top_of_a_half_cylinder_meet_in_mitres_at_both_ends() {
    // The semicircle at the top rounded with r = 1 and the diameter with r = 1.5 meet at (0, ±5, 10) in a mitre each:
    // the chains of both end at both vertices. The convex rounds take what lies in either wedge: at the height z the
    // half disc loses the strip x < d = 1.5 − √(2.25 − (z − 8.5)²) and the ring outside ρ₁ = 5 − a with
    // a = 1 − √(1 − (z − 9)²) above z = 9, together π/2·(25 − ρ₁²) + d·√(ρ₁² − d²) + ρ₁²·asin(d/ρ₁). With z = 10 − w²
    // the roots are d = 1.5 − w·√(3 − w²) and a = 1 − w·√(2 − w²), and dz = 2w dw.
    let mut world = World::new();
    let body = half_cylinder(&mut world);
    let at = |m: Vec3| {
        world
            .body(body)
            .edges()
            .find(|e| e.middle().dist(m) < 1e-9)
            .map(|e| e.id())
            .expect("the edge")
    };
    let (arc, diameter) = (at(Vec3::new(5.0, 0.0, 10.0)), at(Vec3::new(0.0, 0.0, 10.0)));
    let result = fillet(&mut world, body, &[(vec![arc], 1.0), (vec![diameter], 1.5)]).expect("the mitres");
    assert_eq!(result.faces.len(), 2);
    let lost = |w: f64| {
        let d = 1.5 - w * sqrt(3.0 - w * w);
        let a = if w < 1.0 { 1.0 - w * sqrt(2.0 - w * w) } else { 0.0 };
        let rho = 5.0 - a;
        (PI / 2.0 * (25.0 - rho * rho) + d * sqrt(rho * rho - d * d) + rho * rho * asin(d / rho)) * 2.0 * w
    };
    let removed = integral(lost, 0.0, 1.0) + integral(lost, 1.0, sqrt(1.5));
    assert_valid_with_volume(&mut world, body, 125.0 * PI - removed);
}

/// The union of two upright columns of `radii` about the z axis and the axis at x = `apart`, `height` high from z = 0,
/// with the two arcs of its top. They meet at the concave upright edges where both circles cross.
pub(crate) fn crossing_columns(world: &mut World, radii: [f64; 2], apart: f64, height: f64) -> (BodyId, [EdgeId; 2]) {
    let body = column(world, 1, 0.0, 0.0, radii[0], 0.0, height);
    let other = column(world, 2, apart, 0.0, radii[1], 0.0, height);
    let united = world
        .boolean(body, &[other], BoolOp::Unite)
        .expect("two columns that cross");
    world.merge_faces_along(&united.edges);
    name_all(world);
    let arc = |x: f64| {
        let at = Vec3::new(x, 0.0, height);
        let found = world.body(body).edges().find(|e| e.middle().dist(at) < 1e-6);
        found.map(|e| e.id()).expect("an arc of the top")
    };
    let arcs = [arc(-radii[0]), arc(apart + radii[1])];
    (body, arcs)
}

/// The area two discs of the radii `a` and `b` cover together, their centres `apart`.
fn area_of_two_discs([a, b]: [f64; 2], apart: f64) -> f64 {
    let both = PI * (a * a + b * b);
    if a + b <= apart {
        return both;
    }
    // Each circle cuts the segment of the other beyond the chord between the crossings off the overlap.
    let to_chord = (apart * apart + a * a - b * b) / (2.0 * apart);
    let segment = |r: f64, d: f64| r * r * acos(d / r) - d * sqrt(r * r - d * d);
    both - segment(a, to_chord) - segment(b, apart - to_chord)
}

/// What a round of the radius `size` along the rim of a top takes off the body, without `round` a chamfer of that
/// length on both sides: `lost` is the area the top loses where its rim has moved inwards by a length, smooth but at
/// the length `kink`. At the depth r · (1 − cos t) the round has moved it by r · (1 − sin t).
fn taken_along_a_rim(round: bool, size: f64, lost: impl Fn(f64) -> f64, kink: f64) -> f64 {
    let kink = f64::min(kink, size);
    if round {
        let at = |t: f64| lost(size * (1.0 - sin(t))) * size * sin(t);
        let split = asin(1.0 - kink / size);
        integral(at, 0.0, split) + integral(at, split, PI / 2.0)
    } else {
        integral(&lost, 0.0, kink) + integral(&lost, kink, size)
    }
}

/// Blends `edges`, each a chain of its own, with a round of the radius `size`, without `round` with a chamfer of that
/// length on both sides, and checks the body: what it lost is `taken`, and nothing in it is wrong.
fn assert_blended_apart(world: &mut World, body: BodyId, edges: &[EdgeId], (round, size): (bool, f64), taken: f64) {
    let volume = |world: &World| {
        world
            .body(body)
            .mass_properties(VOLUME_TARGET)
            .expect("converges")
            .volume
    };
    let before = volume(world);
    let section = if round {
        BlendSection::circular(Law::Constant(size))
    } else {
        BlendSection::Chamfer(Law::Constant(size), Law::Constant(size))
    };
    let chains: Vec<_> = edges
        .iter()
        .map(|&edge| (vec![edge], Arc::new(section.clone())))
        .collect();
    blend_sections(world, body, &chains, BlendOptions::default())
        .unwrap_or_else(|failure| panic!("round {round}, size {size}: {failure:?}"));
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "round {round}, size {size}");
    let got = before - volume(world);
    assert!(
        (got - taken).abs() < 1e-5,
        "round {round}, size {size}: {got} taken, {taken} by hand"
    );
}

#[test]
fn the_blends_of_two_crossing_columns_meet_where_their_contact_curves_cross_until_the_neck_between_them_closes() {
    // The contact curves on the top are the circles of the radii R − r. The larger r, the farther beyond the corner of
    // the columns they cross, up to 2.8 widths where the neck of the top between the two strips has all but closed.
    // Where it closes they part: the top is two discs, each with a ring about it, and the crease of both bands runs
    // from the one corner to the other.
    for (radii, apart) in [([10.0, 10.0], 16.0), ([10.0, 7.0], 14.0), ([10.0, 5.0], sqrt(125.0))] {
        let closes = (radii[0] + radii[1] - apart) / 2.0;
        for share in [0.5, 0.9, 0.99, 1.01, 1.5] {
            for round in [true, false] {
                let mut world = World::new();
                let (body, arcs) = crossing_columns(&mut world, radii, apart, 10.0);
                let area = |inwards: f64| area_of_two_discs(radii.map(|r| r - inwards), apart);
                let taken = taken_along_a_rim(round, share * closes, |d| area(0.0) - area(d), closes);
                assert_blended_apart(&mut world, body, &arcs, (round, share * closes), taken);
                let tops = if share < 1.0 { 1 } else { 2 };
                assert_eq!(
                    world.body(body).faces().count(),
                    5 + tops,
                    "{radii:?}, {share} of the neck: the walls, the ground, the bands and what is left of the top"
                );
            }
        }
    }
}

/// Gives the straight `edge` the same line as a curve that is defined only between its vertices, as the data of an
/// intersection are.
pub(crate) fn end_at_its_vertices(world: &mut World, edge: EdgeId) {
    let e = world.edge(edge);
    let (t0, t1) = (e.t0(), e.t1());
    let points: [Vec3; 6] = std::array::from_fn(|k| e.curve().eval(t0 + (t1 - t0) * k as f64 / 5.0));
    let data = NurbsCurve::from_c2_quintics(&[t0, t1], &[points], None).expect("a line");
    let curve = Curve::Nurbs(Arc::new(data.bounded([DomainLimit::EndOfData; 2])));
    world.edge_mut(edge).set_curve(curve);
}

#[test]
fn the_blends_of_a_pointed_notch_meet_beyond_its_tip_and_run_out_over_the_far_rim_of_a_bridge_thinner_than_that() {
    // A plate over [−20, 20] × [−10, back] with a notch from the side at y = −10, whose tip is the origin. The contact
    // curves of the blends along its two sides cross 1 / sin(opening / 2) widths beyond the tip. Over a bridge thinner
    // than that they leave the top across its far rim, and the bands cut each other down to that rim. All that lies
    // beyond the ends of both edges, where the curve of an edge need not be defined.
    for (degrees, defined_beyond) in [
        (20.0_f64, true),
        (20.0, false),
        (50.0, true),
        (50.0, false),
        (90.0, true),
    ] {
        let (sin, cos) = sin_cos(degrees.to_radians() / 2.0);
        let foot = 10.0 * sin / cos;
        for back in [0.5, 1.5, 6.0] {
            for round in [true, false] {
                let mut world = World::new();
                let corners = [
                    (-20.0, -10.0),
                    (-foot, -10.0),
                    (0.0, 0.0),
                    (foot, -10.0),
                    (20.0, -10.0),
                    (20.0, back),
                    (-20.0, back),
                ];
                let body = prism_at(&mut world, 1, &corners, -10.0, 10.0);
                name_all(&mut world);
                let sides =
                    [-1.0, 1.0].map(|s| edge_between(&world, body, Vec3::ZERO, Vec3::new(s * foot, -10.0, 0.0)));
                if !defined_beyond {
                    for edge in sides {
                        end_at_its_vertices(&mut world, edge);
                    }
                }
                // Both sides moved outwards by d take a strip each and what lies between them beyond the tip, which
                // the far rim cuts off.
                let lost = |d: f64| {
                    let beyond = f64::min(back, d / sin);
                    (20.0 * d + 2.0 * d * beyond - sin * beyond * beyond) / cos
                };
                let taken = taken_along_a_rim(round, 1.0, lost, back * sin);
                assert_blended_apart(&mut world, body, &sides, (round, 1.0), taken);
            }
        }
    }
}

#[test]
fn a_neck_that_closes_between_a_ring_and_two_straight_bands_is_refused_at_its_corner_and_ends_nothing_flat() {
    // A column of the radius 6 stands 2 before the side of a block, its axis outside of it, and is part of it. The
    // contact curve on its part of the top is a circle of the radius 6 − r, those along the side of the block lie r
    // behind it: at r = 2 the neck between them closes. Up to there the bands meet in the corners beside the column.
    // Beyond it the two bands along the side would run on into each other behind the column, which nothing here builds.
    let top_of = |world: &mut World| {
        let body = block(world, 1, Vec3::new(-20.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
        let other = column(world, 2, 0.0, -2.0, 6.0, 0.0, 10.0);
        let united = world
            .boolean(body, &[other], BoolOp::Unite)
            .expect("a column at a block");
        world.merge_faces_along(&united.edges);
        name_all(world);
        let rim = world.body(body).edges().filter(|e| (e.middle().z - 10.0).abs() < 1e-9);
        let rim: Vec<EdgeId> = rim.map(|e| e.id()).collect();
        (body, rim)
    };
    // The block, moved inwards by d on every side, and the part of the disc of the radius 6 − d before it.
    let area = |d: f64| {
        let (radius, inside) = (6.0 - d, 2.0 + d);
        let segment = if inside < radius {
            radius * radius * acos(inside / radius) - inside * sqrt(radius * radius - inside * inside)
        } else {
            0.0
        };
        (40.0 - 2.0 * d) * (20.0 - 2.0 * d) + PI * radius * radius - segment
    };
    for size in [0.5, 1.9] {
        for round in [true, false] {
            let mut world = World::new();
            let (body, rim) = top_of(&mut world);
            let taken = taken_along_a_rim(round, size, |d| area(0.0) - area(d), 2.0);
            assert_blended_apart(&mut world, body, &rim, (round, size), taken);
        }
    }
    let corners = [-1.0, 1.0].map(|s| Vec3::new(s * sqrt(32.0), 0.0, 10.0));
    for size in [2.1, 3.0] {
        let mut world = World::new();
        let (body, rim) = top_of(&mut world);
        let rounded = fillet(&mut world, body, &[(rim, size)]);
        let Err(BlendError::NoCap(v)) = rounded else {
            panic!("r = {size}: {rounded:?}")
        };
        let at = world.vertex(v).point();
        assert!(corners.iter().any(|c| c.dist(at) < 1e-6), "r = {size}: {at:?}");
    }
}

/// A straight Edge along y = 0 that ends at x > 0 on the wall of a cylinder about the vertical axis through (0, 3) of
/// the radius 10: `convex` the rim of a block, on which the cylinder stands, otherwise the foot of a wall, beside which
/// it is a bore through the floor and the wall. With the arc in which the cylinder meets the floor behind the Edge.
fn edge_up_to_a_cylinder(world: &mut World, convex: bool) -> (BodyId, [EdgeId; 2]) {
    let body = if convex {
        let body = block(world, 1, Vec3::new(-40.0, 0.0, -10.0), Vec3::new(40.0, 30.0, 0.0));
        let tool = column(world, 2, 0.0, 3.0, 10.0, -10.0, 30.0);
        let united = world
            .boolean(body, &[tool], BoolOp::Unite)
            .expect("a column at a block");
        world.merge_faces_along(&united.edges);
        body
    } else {
        let outline = [
            (-10.0, -10.0),
            (30.0, -10.0),
            (30.0, 0.0),
            (0.0, 0.0),
            (0.0, 20.0),
            (-10.0, 20.0),
        ];
        let frame = Frame::new(Vec3::new(-40.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let corners: Vec<Vec3> = outline.iter().map(|&(y, z)| Vec3::new(-40.0, y, z)).collect();
        let profile = ProfileLoop {
            segments: (0..6)
                .map(|i| segment(corners[i], corners[(i + 1) % 6], i as u32 + 1))
                .collect(),
            corners,
        };
        let body = extruded_from(world, 1, frame, &[profile], 80.0);
        let tool = column(world, 2, 0.0, 3.0, 10.0, -11.0, 32.0);
        world
            .boolean(body, &[tool], BoolOp::Subtract)
            .expect("a bore beside a wall");
        body
    };
    name_all(world);
    let edge = edge_through(world, body, Vec3::new(30.0, 0.0, 0.0));
    let arc = edge_through(world, body, Vec3::new(0.0, 13.0, 0.0));
    (body, [edge, arc])
}

#[test]
fn a_blend_ends_on_the_wall_at_its_end_whichever_edge_of_the_foot_its_contact_meets() {
    // The cylinder leans in over the strip: its foot meets the contact curve farther along the Edge than its corner.
    // Vertices that divide the foot before that place, in it and behind it change nothing.
    let foot = |y: f64| Vec3::new(sqrt(100.0 - (y - 3.0) * (y - 3.0)), y, 0.0);
    // The strip of the floor from the Edge to the distance d behind it, from the cylinder to x = 40.
    let strip = |d: f64| {
        let beside = |u: f64| (u * sqrt(100.0 - u * u) + 100.0 * asin(u / 10.0)) / 2.0;
        40.0 * d - (beside(d - 3.0) - beside(-3.0))
    };
    for convex in [true, false] {
        for size in [1.0, 2.0] {
            for shares in [&[][..], &[0.8], &[0.2, 0.8], &[1.0], &[1.2]] {
                for round in [true, false] {
                    let mut world = World::new();
                    let (body, [edge, arc]) = edge_up_to_a_cylinder(&mut world, convex);
                    let mut rest = arc;
                    for share in shares {
                        let e = world.edge(rest);
                        let (t, _) = e.curve().project(foot(share * size), e.t0(), e.t1());
                        let begins_at_the_corner = e.start().is_some_and(|v| v.point().dist(foot(0.0)) < 1e-9);
                        let second = divide_edge(&mut world, rest, t);
                        if begins_at_the_corner {
                            rest = second;
                        }
                    }
                    name_all(&mut world);
                    let taken = taken_along_a_rim(round, size, strip, size) * if convex { 1.0 } else { -1.0 };
                    assert_blended_apart(&mut world, body, &[edge], (round, size), taken);
                }
            }
        }
    }
}

#[test]
fn a_blend_beside_a_wall_lower_than_its_size_is_cut_off_all_along_where_one_face_closes_both_its_ends() {
    // A flat milled into a shaft of the radius 13 ends at a wall 2.5 high, the segment of the circle beyond the flat.
    // The arc over the wall runs from the one end of its foot to the other. Up to the size 2.5 the shaft cuts the blend
    // off at both ends; from there on the two cuts are one, and the volume goes on without a step. With a ball that
    // rolled along the arc from there on it would jump.
    const SHAFT: f64 = 13.0;
    const FLAT: f64 = 10.5;
    // The part of the wall below the height d.
    let wall = |d: f64| {
        let below = |u: f64| u * sqrt(SHAFT * SHAFT - u * u) + SHAFT * SHAFT * asin(u / SHAFT);
        below(f64::min(FLAT + d, SHAFT)) - below(FLAT)
    };
    for size in [2.4, 2.6, 7.0] {
        for round in [true, false] {
            let mut world = World::new();
            let body = column(&mut world, 1, 0.0, 0.0, SHAFT, -10.0, 24.0);
            let tool = block(&mut world, 2, Vec3::new(FLAT, -20.0, 0.0), Vec3::new(20.0, 20.0, 20.0));
            world
                .boolean(body, &[tool], BoolOp::Subtract)
                .expect("a flat on a shaft");
            name_all(&mut world);
            let foot = edge_through(&world, body, Vec3::new(FLAT, 0.0, 0.0));
            let added = taken_along_a_rim(round, size, wall, SHAFT - FLAT);
            assert_blended_apart(&mut world, body, &[foot], (round, size), -added);
        }
    }
}

/// A rib of the height 10 on a plate, whose end Face of `width` stands at x = 0 before the rest of it. Carried on
/// before that Face, the wall beside it at y = 0 comes in over it by `leans[0]` per length, that at y = `width` by
/// `leans[1]`, or goes away from it where that is negative. The plate goes on before x = 0.3 as far as the line `front`
/// ([`tongue`]). With the Edge at the foot of the end Face, and the square upright Edge at the back of the first wall.
fn rib_on_a_plate(world: &mut World, (width, front): (f64, &[(f64, f64)]), leans: [f64; 2]) -> (BodyId, [EdgeId; 2]) {
    let behind = [(0.3, 100.0), (-100.0, 100.0), (-100.0, -100.0), (0.3, -100.0)];
    let outline = [front, &behind].concat();
    let plate = prism_at(world, 1, &outline, -5.0, 5.0);
    let back = Vec2::new(-20.0, -20.0 * leans[0]);
    let corner = back + Vec2::new(-10.0 * leans[0], 10.0);
    let outline = [
        (0.0, 0.0),
        (0.0, width),
        (-1.0, width + leans[1]),
        (-1.0, 40.0),
        (corner.x, 40.0),
        (corner.x, corner.y),
        (back.x, back.y),
    ];
    let rib = prism_at(world, 2, &outline, -2.0, 12.0);
    world.boolean(plate, &[rib], BoolOp::Unite).expect("a rib on a plate");
    name_all(world);
    let foot = edge_through(world, plate, Vec3::new(0.0, width / 2.0, 0.0));
    let upright = edge_through(world, plate, Vec3::new(back.x, back.y, 5.0));
    (plate, [foot, upright])
}

/// The rim of the plate of [`rib_on_a_plate`] where it goes on for 20 before the end Face, for `beside` to either side
/// of it.
fn tongue(width: f64, beside: f64) -> [(f64, f64); 4] {
    let (low, high) = (-beside, width + beside);
    [(0.3, low), (20.0, low), (20.0, high), (0.3, high)]
}

/// What a blend of the size `size` takes off the rib of [`rib_on_a_plate`]: its section along the upright Edge. At the
/// foot of the end Face it adds its section between both walls carried on, over the width less what they come in at the
/// distance of each point before the Face.
fn taken_off_the_rib(width: f64, leans: [f64; 2], (round, size): (bool, f64)) -> f64 {
    let (area, moment) = if round {
        (
            (1.0 - PI / 4.0) * size * size,
            (5.0 / 6.0 - PI / 4.0) * size * size * size,
        )
    } else {
        (size * size / 2.0, size * size * size / 6.0)
    };
    area * 10.0 - (area * width - moment * (leans[0] + leans[1]))
}

/// How far a wall at the angle `degrees` to an Edge comes in along it per length away from it.
fn lean(degrees: f64) -> f64 {
    cos(degrees.to_radians()) / sin(degrees.to_radians())
}

#[test]
fn a_wall_that_leans_in_ends_a_band_beyond_the_middle_of_its_edge_and_beyond_its_other_end() {
    // The blend of the upright Edge takes a strip of the wall beside the end Face, so that no cap is built there and
    // each contact curve is ended by the wall carried on by itself. On the plate it comes to the contact curve at
    // `lean` · r of the width: before its middle, beyond that, and beyond its other end, where the other wall leans
    // away by as much. At 20° to the Edge it runs over 2.9 widths of the strip up to there, more than the sheet
    // reaches.
    for (width, leans, sizes) in [
        (2.5, [lean(40.0), -lean(40.0)], &[0.8, 1.2, 2.0, 2.6][..]),
        (2.5, [lean(40.0), lean(40.0)], &[0.8, 1.04]),
        (2.5, [lean(40.0), 0.0], &[1.2, 2.0]),
        (12.0, [lean(20.0), 0.0], &[1.0]),
        (12.0, [lean(20.0), -lean(20.0)], &[1.0]),
    ] {
        for &size in sizes {
            for round in [true, false] {
                let mut world = World::new();
                let (body, edges) = rib_on_a_plate(&mut world, (width, &tongue(width, 90.0)), leans);
                let taken = taken_off_the_rib(width, leans, (round, size));
                assert_blended_apart(&mut world, body, &edges, (round, size), taken);
            }
        }
    }
}

#[test]
fn a_band_that_two_walls_close_before_its_contact_ends_in_no_flat_face() {
    // Both walls carried on meet before the contact curve on the plate: the band runs out in the point where their feet
    // cross, which nothing here builds. A flat Face at an end of the foot would stand in front of a wall that leans in,
    // or behind the one that leans away and is met beyond the end of the Edge. The contact may leave the plate beside
    // the rib as well.
    for (leans, size) in [
        ([lean(40.0), lean(40.0)], 1.1),
        ([lean(40.0), lean(40.0)], 1.5),
        ([lean(40.0), lean(100.0)], 2.5),
    ] {
        for (alone, beside) in [(true, 90.0), (false, 90.0), (true, 1.5), (false, 1.5)] {
            let mut world = World::new();
            let (body, [foot, upright]) = rib_on_a_plate(&mut world, (2.5, &tongue(2.5, beside)), leans);
            let edges = if alone { vec![foot] } else { vec![foot, upright] };
            let chains: Vec<_> = edges.iter().map(|&edge| (vec![edge], size)).collect();
            let rounded = fillet(&mut world, body, &chains);
            let at_the_foot = |v: VertexId, y: f64| world.vertex(v).point().dist(Vec3::new(0.0, y, 0.0)) < 1e-9;
            // The wall at the end `n` of the foot, carried on before the end Face, runs through both places.
            let on_wall = |p: Vec3, n: usize| [p.y - leans[0] * p.x, 2.5 - leans[1] * p.x - p.y][n].abs() < 1e-6;
            match rounded {
                Err(BlendError::WallBeyondEnd(v, wall, contacts)) => {
                    let n = usize::from(at_the_foot(v, 2.5));
                    assert!(n == 1 || at_the_foot(v, 0.0));
                    assert!(contacts.into_iter().all(|p| on_wall(p, n)), "{contacts:?}");
                    assert!(
                        world.vertex(v).faces().any(|f| f.id() == wall),
                        "the wall stands at the end"
                    );
                }
                Err(BlendError::NoCap(v)) => assert!(leans[1] < 0.0 && at_the_foot(v, 2.5)),
                other => panic!("leans {leans:?}, r = {size}, alone {alone}, beside {beside}: {other:?}"),
            }
        }
    }
}

#[test]
fn a_wall_that_comes_to_the_rim_of_a_support_on_which_the_ball_rolls_ends_the_band() {
    // Before the end Face the plate narrows by 5 / 9 per length along it. The contact on the plate comes to its rim at
    // y = 1.6, and the ball rolls on along the rim. The wall at y = 0 leans in over the band and would meet the contact
    // line only at y = 1.79, where that runs beside the plate. It crosses the rim before, and ends the band between the
    // foot of the end Face and that place. Nothing here builds that end, and a flat Face at y = 0 would stand in front
    // of the wall.
    let (size, lean) = (1.5, lean(40.0));
    let rim = |x: f64| (x, 1.6 + (size - x) * 1.8);
    let front = [(0.3, -90.0), (20.0, -90.0), rim(20.0), rim(0.3)];
    for alone in [true, false] {
        let mut world = World::new();
        let (body, [foot, upright]) = rib_on_a_plate(&mut world, (2.5, &front), [lean, -lean]);
        let edges = if alone { vec![foot] } else { vec![foot, upright] };
        let chains: Vec<_> = edges.iter().map(|&edge| (vec![edge], size)).collect();
        let rounded = fillet(&mut world, body, &chains);
        let Err(BlendError::WallBeyondEnd(v, _, contacts)) = rounded else {
            panic!("alone {alone}: {rounded:?}")
        };
        assert!(world.vertex(v).point().dist(Vec3::ZERO) < 1e-9);
        let x = (1.6 + size * 1.8) / (lean + 1.8);
        let on_rim = Vec3::new(x, lean * x, 0.0);
        assert!(
            contacts.iter().any(|p| p.dist(on_rim) < 1e-6),
            "{contacts:?}, expected {on_rim:?}"
        );
    }
}

#[test]
fn a_wall_that_comes_to_a_contact_beyond_the_start_of_its_chain_ends_the_band() {
    // A narrow blade stands near the rim of a disc, its tip between a corner at y = 6.5 and one at y = 9. The contact
    // at the foot of the tip comes to the rim before y = 9, and the ball rolls on along the rim. The side that leans in
    // over the band crosses the rim beyond the tip, at y = 9.38: there the band goes on to the other side of the blade,
    // or to the mitre with the round at its foot. The leaning side ends the band, which nothing here builds, and a flat
    // Face at y = 6.5 would stand in front of it.
    const RADIUS: f64 = 67.0;
    let corners = [6.5, 9.0].map(|y| Vec2::new(65.0, y));
    let angle = 25.0_f64.to_radians();
    let along = Vec2::new(sin(angle), cos(angle));
    let half = corners[0].dot(along);
    let way = sqrt(half * half + RADIUS * RADIUS - corners[0].dot(corners[0])) - half;
    let on_rim = corners[0] + along * way;
    assert!(on_rim.y > 9.3, "beyond the tip: {on_rim:?}");
    for size in [1.4, 1.6] {
        for alone in [true, false] {
            let mut world = World::new();
            let disc = column(&mut world, 1, 0.0, 0.0, RADIUS, -5.0, 5.0);
            let [near, far] = corners.map(|corner| corner - along * 30.0);
            let outline = [corners[0], corners[1], far, near].map(|p| (p.x, p.y));
            let blade = prism_at(&mut world, 2, &outline, -2.0, 18.0);
            world.boolean(disc, &[blade], BoolOp::Unite).expect("a blade on a disc");
            name_all(&mut world);
            let foot = |a: Vec2, b: Vec2| {
                let middle = (a + b) * 0.5;
                edge_through(&world, disc, Vec3::new(middle.x, middle.y, 0.0))
            };
            let [tip, side] = [foot(corners[0], corners[1]), foot(corners[1], far)];
            let edges = if alone { vec![tip] } else { vec![tip, side] };
            let chains: Vec<_> = edges.iter().map(|&edge| (vec![edge], size)).collect();
            let rounded = fillet(&mut world, disc, &chains);
            let Err(BlendError::WallBeyondEnd(v, _, contacts)) = rounded else {
                panic!("r = {size}, alone {alone}: {rounded:?}")
            };
            let at = |p: Vec2| Vec3::new(p.x, p.y, 0.0);
            assert!(world.vertex(v).point().dist(at(corners[0])) < 1e-9);
            assert!(
                contacts.iter().any(|p| p.dist(at(on_rim)) < 1e-6),
                "{contacts:?}, expected {on_rim:?}"
            );
        }
    }
}

/// Samples per direction of the parameter box of a blend face whose points the tests check against the cross
/// section: 16 give points all around a closed blend and across it, enough to see a wrong cross section anywhere.
const FACE_SAMPLES: usize = 16;

/// The largest deviation of a fitted blend surface from its exact cross sections the tests accept: ten times the
/// linear resolution, which the fit of the procedural blend surface keeps.
const FIT_MATCH: f64 = 10.0 * LINEAR_RESOLUTION;

/// A hole of radius 2 drilled through the cube along `axis`, which meets the top face at (5, `y`, 10), with the top
/// rim of the hole: an ellipse.
pub(crate) fn tilted_hole(world: &mut World, axis: Vec3, y: f64) -> (BodyId, EdgeId) {
    let body = cube(world);
    let axis = axis.normalized().expect("not zero");
    let frame = Frame::new(Vec3::new(5.0, y, 10.0) - axis * 15.0, axis, Vec3::X).expect("not parallel");
    let tool = column_on(world, 2, frame, 2.0, 20.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 9.0)
        .map(|e| e.id())
        .expect("the top rim of the hole");
    (body, rim)
}

/// A convex conic can cross the cylinder of its spring even with a
/// regular rolling ball. Near the upper tilt the net volume decreases
/// despite a patch of the retained Face lying outside the input solid.
#[test]
fn the_actual_profile_must_stay_on_the_intended_side_of_a_boss_and_a_cavity() {
    const RADIUS: f64 = 20.0;
    const HEIGHT: f64 = 200.0;
    let axis = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).unwrap();
    let near_limit = |tilt: f64| (tilt, 0.99 * RADIUS * (1.0 - sin(tilt.to_radians())), 0.9);
    for (tilt, r, rho) in [
        (45.0_f64, 3.0, 0.8),
        near_limit(60.0),
        near_limit(82.0),
        (60.0, 3.0, 0.9),
        (82.0, 3.0, 0.9),
    ] {
        let angle = tilt.to_radians();
        let mut world = World::new();
        let body = column_on(&mut world, 1, axis, RADIUS, 2.0 * HEIGHT);
        let width = 1.5 * RADIUS;
        let rise = width * tan(angle);
        let corners = [
            (-width, HEIGHT + rise),
            (width, HEIGHT - rise),
            (width, 3.0 * HEIGHT),
            (-width, 3.0 * HEIGHT),
        ];
        let tool = boolean_tests::prism(&mut world, 2, &corners);
        world.boolean(body, &[tool], BoolOp::Subtract).unwrap();
        name_all(&mut world);
        let mut complement = world.clone();
        let outside = boolean_tests::block(
            &mut complement,
            3,
            Vec3::new(-width, -width, -width),
            Vec3::new(width, 2.0 * HEIGHT, width),
        );
        complement.boolean(outside, &[body], BoolOp::Subtract).unwrap();
        name_all(&mut complement);
        use pm_face_algorithms::Containment3;
        for (mut world, body, wrong) in [
            (world, body, Containment3::Outside),
            (complement, outside, Containment3::Inside),
        ] {
            let edge = world
                .body(body)
                .edges()
                .find(|e| matches!(e.curve(), Curve::Ellipse(_)))
                .unwrap()
                .id();
            let conic = Arc::new(BlendSection::conic(Law::Constant(r), Law::Constant(rho)));
            let failure =
                blend_sections(&mut world, body, &[(vec![edge], conic)], BlendOptions::default()).unwrap_err();
            let BlendError::WrongMaterial(at, support, p, gap) = failure else {
                panic!("tilt {tilt}: {failure:?}")
            };
            assert_eq!(edge, at);
            assert!(matches!(world.face(support).surface(), Surface::Cylinder(_)));
            assert!(gap.hi() < -LINEAR_RESOLUTION);
            let excess = sqrt(p.x * p.x + p.z * p.z) - RADIUS;
            assert!(excess > LINEAR_RESOLUTION && gap.lo() <= -excess && -excess <= gap.hi());
            assert_eq!(world.body(body).classify(p, None), wrong);
            let valid = fillet(&mut world, body, &[(vec![edge], r)]).unwrap();
            assert_eq!(valid.faces.len(), 1);
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![]);
        }
    }
}

#[test]
fn an_elliptic_edge_needs_the_procedural_blend_surface() {
    // A hole tilted by atan(1/4) meets the top face in an ellipse; r = 1 rounds it with a procedural blend whose
    // contact curves stay on the top face and the wall. Every point of the blend face lies at r from the centre of a
    // ball that touches both: at r below the top face and at 2 + r from the axis of the hole.
    let mut world = World::new();
    let axis = Vec3::new(0.0, 0.25, 1.0);
    let (body, rim) = tilted_hole(&mut world, axis, 5.0);
    let faces = world.body(body).faces().count();
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let result = fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the procedural blend");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), faces + 1);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let after = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    assert!(after < before, "the round removes material: {after} against {before}");
    let face = world.face(result.faces[0]);
    assert!(matches!(face.surface(), Surface::Blend(_)), "{}", face.surface());
    let axis = axis.normalized().expect("not zero");
    let through = Vec3::new(5.0, 5.0, 10.0);
    let uv = face.uv_box();
    let mut checked = 0;
    for i in 0..=FACE_SAMPLES {
        for j in 0..=FACE_SAMPLES {
            let (fu, fv) = (i as f64 / FACE_SAMPLES as f64, j as f64 / FACE_SAMPLES as f64);
            let at = Vec2::new(
                uv.min.x + (uv.max.x - uv.min.x) * fu,
                uv.min.y + (uv.max.y - uv.min.y) * fv,
            );
            if face.classify(at) != Containment::Inside {
                continue;
            }
            let centre = face.surface().eval(at.x, at.y) - face.normal(at) * 1.0;
            let off = centre - through;
            let from_axis = (off - axis * off.dot(axis)).length();
            assert!((10.0 - centre.z - 1.0).abs() < FIT_MATCH, "below the top: {centre:?}");
            assert!(
                (from_axis - 3.0).abs() < FIT_MATCH,
                "off the axis: {centre:?} at {from_axis}"
            );
            checked += 1;
        }
    }
    assert!(checked > FACE_SAMPLES, "points inside the face: {checked}");
}

#[test]
fn a_ring_whose_contact_curve_leaves_its_support_notches_the_edge_it_crosses() {
    // A hole tilted by atan(1/2) whose rim comes within 0.3 of the back edge of the top face: the contact curve of r =
    // 1 on the top face crosses that edge twice, a notch, and the back wall is cut by the band. The ring beside the
    // edge loses less than the same ring in the middle of the top face, since the stretch beyond the edge has nothing
    // to round on the top face, and most of what that one loses.
    let removed = |y: f64| {
        let mut world = World::new();
        let (body, rim) = tilted_hole(&mut world, Vec3::new(0.0, 0.5, 1.0), y);
        let before = world
            .body(body)
            .mass_properties(VOLUME_TARGET)
            .expect("converges")
            .volume;
        fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the round of the rim");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
        before
            - world
                .body(body)
                .mass_properties(VOLUME_TARGET)
                .expect("converges")
                .volume
    };
    let (middle, beside) = (removed(5.0), removed(7.5));
    assert!(beside < middle && beside > 0.5 * middle, "{beside} against {middle}");
}

#[test]
fn all_edges_of_a_cube_end_in_spheres_at_every_corner() {
    // r = 2 on all twelve edges: each loses the spandrel over 10 − 2r between the corner boxes, and each of the eight
    // corner boxes keeps the eighth of the ball. 1000 − 12·(1 − π/4)·4·6 − 8·8·(1 − π/6).
    let mut world = World::new();
    let body = cube(&mut world);
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    assert_eq!(edges.len(), 12);
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 20, "twelve blends and eight corners");
    let r: f64 = 2.0;
    let removed = 12.0 * spandrel(r) * (10.0 - 2.0 * r) + 8.0 * r * r * r * (1.0 - PI / 6.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - removed);
}

/// The cube whose twelve edges are rounded with r = 2 in batches, and what every way of rounding them is compared with:
/// the same twelve rounds made in one call.
struct CubeRounds {
    /// The cube before any round, its edges and vertices named.
    cube: World,
    /// The cube in `cube`.
    body: BodyId,
    /// The curve and the range of every original edge, in the order of the edges of the cube.
    originals: Vec<(Curve, f64, f64)>,
    /// The area and the mass properties of the cube with all twelve edges rounded in one call.
    together: (f64, MassProperties),
}

impl CubeRounds {
    /// The cube and the reference of its twelve rounds made in one call.
    fn new() -> CubeRounds {
        let mut cube_world = World::new();
        let body = cube(&mut cube_world);
        let edges: Vec<_> = cube_world.body(body).edges().map(|e| e.id()).collect();
        let originals: Vec<_> = edges
            .iter()
            .map(|&e| {
                let e = cube_world.edge(e);
                (e.curve().clone(), e.t0(), e.t1())
            })
            .collect();
        let mut rounded = cube_world.clone();
        fillet(&mut rounded, body, &[(edges, 2.0)]).expect("all twelve edges");
        let together = rounded
            .body(body)
            .area_and_mass_properties(VOLUME_TARGET, VOLUME_TARGET)
            .expect("measurable");
        CubeRounds {
            cube: cube_world,
            body,
            originals,
            together,
        }
    }

    /// Asserts that the cube rounded in several calls, the original edges `batches[k]` (indices into
    /// [`CubeRounds::originals`]) in call k, is the cube with the same twelve rounds made together, including its eight
    /// spherical corners. The surviving original edges are the sharp edges between the original planar supports.
    fn assert_in_batches(&self, batches: &[Vec<usize>]) {
        let (body, originals) = (self.body, &self.originals);
        let mut separate = self.cube.clone();
        for batch in batches {
            let selected: Vec<_> = separate
                .body(body)
                .edges()
                .filter(|e| {
                    e.faces().all(|f| matches!(f.surface(), Surface::Plane(_)))
                        && batch.iter().any(|&i| {
                            let (curve, t0, t1) = &originals[i];
                            curve.project(e.middle(), *t0, *t1).1 < 1e-8
                        })
                })
                .map(|e| e.id())
                .collect();
            if batch.len() == 6 {
                assert_eq!(selected.len(), batch.len(), "the requested original edges: {batches:?}");
            }
            // Propagation can already have rounded a later original edge while going around an earlier round's cap.
            if selected.is_empty() {
                continue;
            }
            name_all(&mut separate);
            fillet(&mut separate, body, &[(selected, 2.0)])
                .unwrap_or_else(|e| panic!("batch {batch:?} of {batches:?}: {e:?}"));
        }
        name_all(&mut separate);
        assert_eq!(separate.deep_check(Some(body)), vec![], "{batches:?}");
        let spheres = separate
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .count();
        assert_eq!(
            spheres, 8,
            "every corner has the same spherical transition: {batches:?}"
        );
        let expected = self.together;
        let actual = separate
            .body(body)
            .area_and_mass_properties(VOLUME_TARGET, VOLUME_TARGET)
            .expect("measurable");
        assert!(
            (expected.0 - actual.0).abs() < 1e-6,
            "equal area: {expected:?}, {actual:?}, {batches:?}"
        );
        assert!(
            (expected.1.volume - actual.1.volume).abs() < 1e-6,
            "equal volume: {expected:?}, {actual:?}, {batches:?}"
        );
    }
}

#[test]
fn equal_radius_cube_rounds_are_independent_of_every_six_plus_six_partition() {
    // All 924 subsets of six original edges, including the opposite order of each partition. Each rounds a cube of
    // its own, so they run beside each other on the threads of the machine; all compare with one reference.
    let rounds = CubeRounds::new();
    let subsets: Vec<u16> = (0u16..(1 << 12)).filter(|mask| mask.count_ones() == 6).collect();
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    std::thread::scope(|scope| {
        for thread in 0..threads {
            let (subsets, rounds) = (&subsets, &rounds);
            scope.spawn(move || {
                for mask in subsets.iter().skip(thread).step_by(threads) {
                    let first = (0..12).filter(|i| mask & (1 << i) != 0).collect();
                    let second = (0..12).filter(|i| mask & (1 << i) == 0).collect();
                    rounds.assert_in_batches(&[first, second]);
                }
            });
        }
    });
}

#[test]
fn equal_radius_cube_rounds_also_complete_corners_over_many_calls() {
    let rounds = CubeRounds::new();
    rounds.assert_in_batches(&(0..12).map(|i| vec![i]).collect::<Vec<_>>());
    rounds.assert_in_batches(&(0..12).rev().map(|i| vec![i]).collect::<Vec<_>>());
    rounds.assert_in_batches(&[vec![0, 2, 6], vec![1, 3, 7], vec![4, 8, 10], vec![5, 9, 11]]);
}

#[test]
fn two_separate_chains_in_one_call_get_their_faces_in_order() {
    // Two opposite top edges with r = 1 and r = 2, each capped at both ends.
    let mut world = World::new();
    let body = cube(&mut world);
    let a = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let b = edge_between(&world, body, Vec3::new(0.0, 10.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![a], 1.0), (vec![b], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    let radius_of = |face| match world.face(face).surface() {
        Surface::Cylinder(c) => c.radius(),
        other => panic!("a blend of a line is a cylinder, not {other:?}"),
    };
    assert_eq!([radius_of(result.faces[0]), radius_of(result.faces[1])], [1.0, 2.0]);
    assert_valid_with_volume(&mut world, body, 1000.0 - (spandrel(1.0) + spandrel(2.0)) * 10.0);
}

/// The spandrel of radius `r` at the corner `p` of a cross section between the sides along the unit directions `a`
/// and `b` (in the plane (x, y)), and its centroid: the kite of the corner, the two tangent points and the centre
/// of the circle less the sector of the circle between the tangent points.
fn spandrel_at(p: Vec3, a: Vec3, b: Vec3, r: f64) -> (f64, Vec3) {
    let opening = acos(a.dot(b));
    let half = opening / 2.0;
    let bisector = (a + b).normalized().expect("an opening below π");
    let centre = p + bisector * (r / sin(half));
    let (ta, tb) = (p + a * (r / tan(half)), p + b * (r / tan(half)));
    let triangle = r * r / tan(half) / 2.0;
    let kite_centroid = ((p + ta + centre) * (1.0 / 3.0) + (p + tb + centre) * (1.0 / 3.0)) * 0.5;
    let theta = PI - opening;
    let sector = r * r * theta / 2.0;
    let sector_centroid = centre - bisector * (4.0 * r * sin(theta / 2.0) / (3.0 * theta));
    let area = 2.0 * triangle - sector;
    let centroid = (kite_centroid * (2.0 * triangle) - sector_centroid * sector) * (1.0 / area);
    (area, centroid)
}

#[test]
fn the_spandrel_of_a_right_corner_is_that_of_the_quarter_cylinder() {
    // The general corner against the right-angled special case.
    let (area, centroid) = spandrel_at(Vec3::ZERO, Vec3::X, Vec3::Y, 2.0);
    assert!((area - spandrel(2.0)).abs() < 1e-12);
    let c = 2.0 - spandrel_centroid(2.0);
    assert!(centroid.dist(Vec3::new(c, c, 0.0)) < 1e-12, "{centroid:?}");
}

/// The polygon `corners` in the plane z = 0, counterclockwise seen from +z, revolved about the y axis by `angle`, a full
/// turn or less.
pub(crate) fn turned(world: &mut World, corners: &[Vec3], angle: f64) -> BodyId {
    let count = corners.len();
    let loops = [ProfileLoop {
        segments: (0..count)
            .map(|i| segment(corners[i], corners[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let profile = sheet(world, &loops);
    let body = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            angle,
            Name::numbered(None, Token::Body, 2),
            |w, cell| {
                let feature = Name::numbered(None, Token::Revolve, 1);
                match cell {
                    SweepCell::Side(e, _) => Some(Name::created(
                        feature,
                        Token::Side,
                        w.edge(e).name().into_iter().cloned().collect(),
                    )),
                    SweepCell::Cap(_, SweepEnd::Start) => Some(Name::created(feature, Token::Start, vec![])),
                    SweepCell::Cap(_, SweepEnd::End) => Some(Name::created(feature, Token::End, vec![])),
                    _ => None,
                }
            },
        )
        .expect("a solid of revolution");
    world.remove_body(profile);
    name_all(world);
    body
}

/// Half a cone about the y axis from the radius `from` at y = 0 to `to` at y = `height`, its cut in the plane z = 0 one
/// face; with the two edges of the cut along the mantle, that at x > 0 first.
pub(crate) fn half_cone(world: &mut World, (from, to): (f64, f64), height: f64) -> (BodyId, [EdgeId; 2]) {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let corners = [p(0.0, 0.0), p(from, 0.0), p(to, height), p(0.0, height)];
    let body = turned(world, &corners, PI);
    let axis = edge_between(world, body, corners[0], corners[3]);
    world.merge_faces_along(&[axis]);
    name_all(world);
    let edges = [1.0, -1.0].map(|side| edge_between(world, body, p(side * from, 0.0), p(side * to, height)));
    (body, edges)
}

/// The frustum from radius 10 at y = 0 to 6 at y = 10 about the y axis (its profile in the plane z = 0), revolved by
/// `angle` from that plane, a full turn or less; with the edges of its two rims, rings on a full turn and arcs from the
/// end face at the profile to the one at `angle` otherwise.
pub(crate) fn frustum(world: &mut World, angle: f64) -> (BodyId, [EdgeId; 2]) {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let body = turned(world, &[p(0.0, 0.0), p(10.0, 0.0), p(6.0, 10.0), p(0.0, 10.0)], angle);
    let rim = |world: &World, y: f64| {
        world
            .body(body)
            .edges()
            .find(|e| matches!(e.curve(), Curve::Circle(_)) && (e.curve().eval(e.t0()).y - y).abs() < 1e-9)
            .map(|e| e.id())
            .expect("a rim")
    };
    (body, [rim(world, 0.0), rim(world, 10.0)])
}

/// The volume of the frustum of [`frustum`] revolved by `angle`, its two rims rounded with r = 1: each removes its
/// spandrel turned about the axis at the distance of its centroid (Pappus). The volume of the full frustum is
/// π·10/3·(100 + 60 + 36).
fn rounded_frustum_volume(angle: f64) -> f64 {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let side = (p(6.0, 10.0) - p(10.0, 0.0)).normalized().expect("not zero");
    let (a0, c0) = spandrel_at(p(10.0, 0.0), -Vec3::X, side, 1.0);
    let (a1, c1) = spandrel_at(p(6.0, 10.0), -Vec3::X, -side, 1.0);
    let removed = 2.0 * PI * (a0 * c0.x + a1 * c1.x);
    let frustum = PI * 10.0 / 3.0 * (100.0 + 60.0 + 36.0);
    (frustum - removed) * angle / (2.0 * PI)
}

/// A quarter of a cone of radius and height `size` about the y axis, its apex at (0, `size`, 0): the triangle in the
/// plane z = 0 revolved by a quarter turn; with the edge along the axis from the base to the apex. The mantle has its
/// pole at the corners of its range, which does not span a period.
fn cone_sector(world: &mut World, size: f64) -> (BodyId, EdgeId) {
    let corners = [Vec3::ZERO, Vec3::new(size, 0.0, 0.0), Vec3::new(0.0, size, 0.0)];
    let body = turned(world, &corners, PI / 2.0);
    let edge = edge_between(world, body, Vec3::ZERO, corners[2]);
    (body, edge)
}

#[test]
fn a_round_of_the_axis_of_a_cone_sector_ends_on_the_mantle_at_its_apex() {
    // The ball rolls along the axis between the two planes of the sector and leaves them at the mantle around the
    // apex, a face whose range has the pole of the cone at its corners. At the height h below the apex the round takes
    // away the part of the sector of radius h nearer to the axis than the cylinder of radius r about (r, r), which at
    // the angle θ from one plane lies at ρ(θ) = r·(c − √(c² − 1)) with c = cos θ + sin θ. Over the heights h in
    // [0, size] that gives 1/2·∫ min(ρ, h)² dh = ρ²·size/2 − ρ³/3.
    let (size, r) = (10.0, 1.0);
    let mut world = World::new();
    let (body, edge) = cone_sector(&mut world, size);
    let result = fillet(&mut world, body, &[(vec![edge], r)]).expect("the round ends on the mantle");
    assert_eq!(result.faces.len(), 1);
    // θ = π/2·(3s² − 2s³) over s in [0, 1] takes away the square root at both ends.
    let at = |s: f64| {
        let theta = PI / 2.0 * s * s * (3.0 - 2.0 * s);
        let c = cos(theta) + sin(theta);
        let rho = r * (c - sqrt(larger_exact(c * c - 1.0, 0.0, "a test")));
        (rho * rho * size / 2.0 - rho * rho * rho / 3.0) * 3.0 * PI * s * (1.0 - s)
    };
    let removed = Quadrature::integrate(at, 0.0, 1.0, 1e-10).expect("smooth");
    assert_valid_with_volume(&mut world, body, PI * size * size * size / 12.0 - removed);
}

#[test]
fn the_rims_of_a_frustum_become_tori_between_cone_and_planes() {
    let mut world = World::new();
    let (body, rims) = frustum(&mut world, 2.0 * PI);
    let result = fillet(&mut world, body, &[(rims.to_vec(), 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    assert_valid_with_volume(&mut world, body, rounded_frustum_volume(2.0 * PI));
}

#[test]
fn the_rims_of_a_frustum_revolved_by_less_than_a_turn_end_at_its_end_faces() {
    // The special case of the full turn against a part of it: the end faces in the planes through the axis stand
    // across the rims and cap their blends at the ends of the edges, so the result is the share of the angle in the
    // full turn. Down to a gap of 1° between the end faces, where half the gap at the rims (about 0.08 mm) is far
    // shorter than the width of the strip (1 mm), the reach beyond each end that the rest of the turn leaves.
    for degrees in [90.0, 300.0, 359.0] {
        let angle = degrees * PI / 180.0;
        let mut world = World::new();
        let (body, rims) = frustum(&mut world, angle);
        let result = fillet(&mut world, body, &[(rims.to_vec(), 1.0)])
            .unwrap_or_else(|e| panic!("the blend at {degrees}° succeeds: {e:?}"));
        assert_eq!(result.faces.len(), 2, "at {degrees}°");
        assert_valid_with_volume(&mut world, body, rounded_frustum_volume(angle));
    }
}

#[test]
fn the_edges_between_two_cylinders_become_cylinders() {
    // The lens of the circles of radius 10 about (±6, 0), extruded 10 up; its two vertical edges at (0, ±8) with
    // r = 1. The circle of the blend touches both circles from inside, its centre on x = 0 at 10 − r from both
    // centres. Each corner loses the region between both arcs and the circle of the blend: the triangle of the
    // corner and the tangent points, plus the segments of both arcs, less the segment of the blend.
    let mut world = World::new();
    let arc = |cx: f64, t0: f64, t1: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(cx, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        )),
        t0,
        t1,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let phi = atan2(8.0, -6.0);
    let (top, bottom) = (Vec3::new(0.0, 8.0, 0.0), Vec3::new(0.0, -8.0, 0.0));
    let loops = [ProfileLoop {
        segments: vec![arc(6.0, phi, 2.0 * PI - phi, 1), arc(-6.0, phi - PI, PI - phi, 2)],
        corners: vec![top, bottom],
    }];
    let body = extruded(&mut world, 1, 0.0, &loops, 10.0);
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, top, top + Vec3::Z * 10.0),
        edge_between(&world, body, bottom, bottom + Vec3::Z * 10.0),
    ];
    let result = fillet(&mut world, body, &[(edges, 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    let segment_area = |radius: f64, angle: f64| radius * radius * (angle - sin(angle)) / 2.0;
    let lens = 2.0 * segment_area(10.0, 2.0 * acos(0.6));
    let r: f64 = 1.0;
    let centre = Vec3::new(0.0, sqrt((10.0 - r) * (10.0 - r) - 36.0), 0.0);
    let o1 = Vec3::new(6.0, 0.0, 0.0);
    let o2 = Vec3::new(-6.0, 0.0, 0.0);
    let t1 = o1 + (centre - o1) * (10.0 / (10.0 - r));
    let t2 = o2 + (centre - o2) * (10.0 / (10.0 - r));
    let triangle = ((t1 - top).cross(t2 - top)).length() / 2.0;
    let arc_angle =
        |o: Vec3, a: Vec3, b: Vec3| acos((a - o).normalized().expect("").dot((b - o).normalized().expect("")));
    let corner =
        triangle + 2.0 * segment_area(10.0, arc_angle(o1, t1, top)) - segment_area(r, arc_angle(centre, t1, t2));
    assert_valid_with_volume(&mut world, body, (lens - 2.0 * corner) * 10.0);
}

#[test]
fn two_rounds_on_a_face_too_narrow_for_both_cut_each_other() {
    // The face y = 0 of a block 6 wide between its two vertical edges: rounds of 2.9 fit beside each other. Rounds of
    // 4 overlap: each contact curve on y = 0 lies in the strip of the other, the face vanishes, and the blends cut
    // each other along x = 3. The cross section loses both spandrels and gets back their overlap, over x in [2, 4]
    // below both arcs: twice ∫ (4 − √(16 − s²)) ds over s = x − 2 in [0, 1].
    for r in [2.9, 4.0] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(6.0, 10.0, 10.0));
        name_all(&mut world);
        let edges = vec![
            edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)),
            edge_between(&world, body, Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 0.0, 10.0)),
        ];
        let result = fillet(&mut world, body, &[(edges, r)]).expect("the rounds");
        assert_eq!(result.faces.len(), 2, "r = {r}");
        let overlap = if 2.0 * r > 6.0 {
            2.0 * integral(|s| r - sqrt(r * r - s * s), 0.0, r - 3.0)
        } else {
            0.0
        };
        assert_valid_with_volume(&mut world, body, (60.0 - 2.0 * spandrel(r) + overlap) * 10.0);
    }
}

#[test]
fn keeping_a_smooth_rim_preserves_the_first_round_of_a_thin_pipe() {
    for normal in [Vec3::Z, -Vec3::Y] {
        for inner in [5.0, 35.0] {
            for seam in [0.0, 0.37, 1.33] {
                let outer = inner + 5.0;
                let mut world = World::new();
                let frame = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("orthogonal axes");
                let body = boolean_tests::pipe_on(&mut world, 1, frame, outer, inner, 20.0, seam);
                name_all(&mut world);
                let ring = |world: &World, radius: f64, height: f64| {
                    world
                        .body(body)
                        .edges()
                        .find_map(|edge| match edge.curve() {
                            Curve::Circle(circle)
                                if (circle.radius() - radius).abs() < 1e-9
                                    && circle.frame().origin().dist(normal * height) < 1e-9 =>
                            {
                                Some(edge.id())
                            }
                            _ => None,
                        })
                        .expect("the requested rim exists")
                };
                let edge = ring(&world, inner, 20.0);
                fillet(&mut world, body, &[(vec![edge], 4.0)]).expect("the inner round");
                let kept = world.edge(ring(&world, inner + 4.0, 20.0)).curve().clone();
                let edge = ring(&world, outer, 20.0);
                let options = BlendOptions {
                    overflow: OverflowPolicy {
                        keep: true,
                        ..OverflowPolicy::default()
                    },
                    ..BlendOptions::default()
                };
                fillet_with(&mut world, body, &[(vec![edge], 4.0)], options)
                    .expect("the outer round keeps the smooth rim");
                assert!(
                    world.body(body).edges().any(|edge| *edge.curve() == kept),
                    "the first round's complete rim stays: normal {normal:?}, inner {inner}"
                );
                let drop = sqrt(7.0);
                let expected = (outer * outer - inner * inner) * 20.0 * PI
                    - PI * integral(
                        |depth| {
                            let d = 4.0 - depth;
                            let radius = inner + 4.0 - sqrt(16.0 - d * d);
                            radius * radius - inner * inner
                        },
                        0.0,
                        4.0,
                    )
                    - PI * integral(
                        |depth| {
                            let d = drop - depth;
                            let radius = outer - 4.0 + sqrt(16.0 - d * d);
                            outer * outer - radius * radius
                        },
                        0.0,
                        drop,
                    );
                assert_valid_with_volume(&mut world, body, expected);
            }
        }
    }
}

#[test]
fn keeping_a_smooth_line_preserves_the_first_round_of_a_narrow_face() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(5.0, 10.0, 20.0));
    name_all(&mut world);
    let first = edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 20.0));
    fillet(&mut world, body, &[(vec![first], 4.0)]).expect("the first round");
    let second = edge_between(&world, body, Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 20.0));
    let options = BlendOptions {
        overflow: OverflowPolicy {
            keep: true,
            ..OverflowPolicy::default()
        },
        ..BlendOptions::default()
    };
    fillet_with(&mut world, body, &[(vec![second], 4.0)], options).expect("the second round keeps the smooth line");
    let retained = edge_between(&world, body, Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 20.0));
    assert!(
        !world.edge(retained).is_smooth(),
        "a kept transition may become a crease"
    );
    let drop = sqrt(7.0);
    let outer_cut = integral(
        |depth| {
            let d = drop - depth;
            4.0 - sqrt(16.0 - d * d)
        },
        0.0,
        drop,
    );
    assert_valid_with_volume(&mut world, body, 20.0 * (50.0 - spandrel(4.0) - outer_cut));
}

#[test]
fn two_rounds_that_meet_in_the_middle_of_a_face_make_a_full_round() {
    // The same face with r = 3, half its width: both contact curves lie on the line x = 3 and share it; the face
    // vanishes in the two strips, and the caps of both blends on the top and bottom faces meet at (3, 0). The block
    // loses two spandrels over its height, 600 − 2·(1 − π/4)·9·10. Faces: six without the face y = 0 plus the two
    // quarter cylinders; edges: the two vertical edges at y = 10, the three contact lines and five on each of the
    // top and bottom faces (two sides, the back and the two arcs); vertices: five on each of them.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(6.0, 10.0, 10.0));
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)),
        edge_between(&world, body, Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 0.0, 10.0)),
    ];
    let result = fillet(&mut world, body, &[(edges, 3.0)]).expect("the full round succeeds");
    assert_eq!(result.faces.len(), 2);
    let b = world.body(body);
    assert_eq!(
        (b.faces().count(), b.edges().count(), b.vertices().count()),
        (7, 15, 10)
    );
    let shared = b
        .edges()
        .find(|e| e.lanes().all(|l| l.face().blend().is_some()))
        .expect("an edge between the two blends");
    assert!(shared.is_smooth(), "the rounds meet tangentially");
    assert_valid_with_volume(&mut world, body, 600.0 - 2.0 * spandrel(3.0) * 10.0);
}

#[test]
fn a_round_as_wide_as_its_face_takes_the_face_and_ends_on_its_other_edge() {
    // A bar 10 long, 2 deep and 10 high; the top edge along x at y = 0 with r = 2, the depth of the top face: the
    // contact curve on the top face lies on its back edge (y = 2, z = 10), which becomes the edge between the blend
    // and the back face, and the cap edges of the top face at x = 0 and x = 10 end where the contact curve does, in
    // their far vertices. The top face vanishes without a sliver; the bar loses the spandrel over its length:
    // 200 − (1 − π/4)·4·10. Faces: six without the top face plus the blend.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 2.0, 10.0));
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let back = edge_between(&world, body, Vec3::new(0.0, 2.0, 10.0), Vec3::new(10.0, 2.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 6);
    let lanes: Vec<bool> = world.edge(back).lanes().map(|l| l.face().blend().is_some()).collect();
    assert_eq!(lanes.len(), 2, "the back edge stays");
    assert!(lanes.contains(&true), "the back edge borders the blend");
    assert!(
        !world.edge(back).is_smooth(),
        "the blend meets the back face at a right angle"
    );
    assert_valid_with_volume(&mut world, body, 200.0 - spandrel(2.0) * 10.0);
}

#[test]
fn a_contact_curve_that_reaches_the_far_vertex_of_a_cap_edge_ends_there() {
    // The prism of the rectangle (0, 0)–(10, 6) with the step (10, 2)–(14, 6) added; its top edge along x at y = 0
    // with r = 2. At x = 10 the cap face x = 10 is only 2 deep: the contact curve on the top face (y = 2) reaches its
    // top edge in its far vertex (10, 2, 10), where the step continues the contact line. The whole edge lies in the
    // strip; the cap face keeps its quarter circle. The prism of area 60 + 16 loses the spandrel over the length 10:
    // 760 − (1 − π/4)·4·10. Faces: eight and the blend.
    let mut world = World::new();
    let body = prism(
        &mut world,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 2.0),
            (14.0, 2.0),
            (14.0, 6.0),
            (0.0, 6.0),
        ],
    );
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 9);
    assert!(
        world
            .body(body)
            .vertices()
            .any(|v| v.point().dist(Vec3::new(10.0, 2.0, 10.0)) < 1e-12),
        "the vertex the contact curve reaches stays"
    );
    assert_valid_with_volume(&mut world, body, 760.0 - spandrel(2.0) * 10.0);
}

#[test]
fn an_edge_cut_back_at_one_end_grows_at_the_other() {
    // A step: the profile 30 wide, 7.5 high for x ≤ 22 and 3 high beyond, extruded 10. With r = 5 the top edge of
    // the end face x = 30 cuts the top edge of the low face y = 3 back to x = 25, and the top edge of the riser x = 22
    // lets the same edge grow beyond (22, 3, 10) to x = 17: one edge of the body, split at one end (the piece that
    // keeps its ID goes with the strip) and continued at the other. The profile of area 225 − 36 loses the spandrel
    // of 5 over the lengths 3 and 4.5: 1890 − (1 − π/4)·25·7.5.
    let mut world = World::new();
    let body = prism(
        &mut world,
        &[
            (0.0, 0.0),
            (30.0, 0.0),
            (30.0, 3.0),
            (22.0, 3.0),
            (22.0, 7.5),
            (0.0, 7.5),
        ],
    );
    let end = edge_between(&world, body, Vec3::new(30.0, 0.0, 10.0), Vec3::new(30.0, 3.0, 10.0));
    let riser = edge_between(&world, body, Vec3::new(22.0, 3.0, 10.0), Vec3::new(22.0, 7.5, 10.0));
    let result = fillet(&mut world, body, &[(vec![end], 5.0), (vec![riser], 5.0)]).expect("the blends succeed");
    assert_eq!(result.faces.len(), 2);
    // The rest of the edge and its continuation are one edge again.
    edge_between(&world, body, Vec3::new(25.0, 3.0, 10.0), Vec3::new(17.0, 3.0, 10.0));
    assert_valid_with_volume(&mut world, body, 1890.0 - spandrel(5.0) * 7.5);
}

/// The relative target of the volumes and centroids of [`assert_builds_as`]: the values of the bodies built from their
/// analytic pieces (folded blends, cuts in closed form, measured before the operation had one pipeline), which the
/// operation reaches through fitted curves and intersections within the linear resolution, far below this.
const EXACT_MATCH: f64 = 1e-6;

/// What a blend of one of the bodies of [`assert_builds_as`] gives.
struct Built {
    /// The new faces of the blend.
    new_faces: usize,
    /// The faces of the body after it.
    faces: usize,
    /// The volume of the body.
    volume: f64,
    /// Its centroid.
    centroid: Vec3,
}

/// Builds a body with its chains by `build`, blends it, and checks the result: valid, with the numbers of new faces and
/// of faces of the body of `expected`, and its volume and centroid within [`EXACT_MATCH`].
fn assert_builds_as(build: impl Fn(&mut World) -> (BodyId, Vec<(Vec<EdgeId>, f64)>), expected: Built) {
    let mut world = World::new();
    let (body, chains) = build(&mut world);
    let result = fillet(&mut world, body, &chains).unwrap_or_else(|e| panic!("the blend fails: {e:?}"));
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let mass = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges");
    assert_eq!(
        (result.faces.len(), world.body(body).faces().count()),
        (expected.new_faces, expected.faces),
        "new faces and faces of the body"
    );
    assert!(
        (mass.volume - expected.volume).abs() <= EXACT_MATCH * expected.volume,
        "volume {} against {}",
        mass.volume,
        expected.volume
    );
    let size = cbrt(expected.volume);
    assert!(
        mass.centroid.dist(expected.centroid) <= EXACT_MATCH * size,
        "centroid {:?} against {:?}",
        mass.centroid,
        expected.centroid
    );
}

#[test]
fn a_convex_and_a_concave_edge_give_the_bodies_of_their_closed_form() {
    // The volumes are those of the hand calculations above: 1000 − (1 − π/4)·4·10 and 640 + (1 − π/4)·4·10.
    assert_builds_as(
        |world| {
            let body = cube(world);
            let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
            (body, vec![(vec![edge], 2.0)])
        },
        Built {
            new_faces: 1,
            faces: 7,
            volume: 1000.0 - spandrel(2.0) * 10.0,
            centroid: Vec3::new(5.0, 5.039423971997513, 4.960576028002487),
        },
    );
    assert_builds_as(
        |world| {
            let body = l_block(world);
            let edge = edge_between(world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
            (body, vec![(vec![edge], 2.0)])
        },
        Built {
            new_faces: 1,
            faces: 9,
            volume: 640.0 + spandrel(2.0) * 10.0,
            centroid: Vec3::new(3.882566980101239, 3.882566980101239, 5.0),
        },
    );
}

#[test]
fn a_cap_growing_along_the_continuation_of_an_edge_gives_the_body_of_its_closed_form() {
    // The top edge of the L along y = 4 from x = 4: beyond the vertex the contact curve on the top face stays on it,
    // and the continuation of the edge x = 4 of the top face ends it; the face x = 4 grows along it.
    assert_builds_as(
        |world| {
            let body = l_block(world);
            let edge = edge_between(world, body, Vec3::new(4.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0));
            (body, vec![(vec![edge], 2.0)])
        },
        Built {
            new_faces: 1,
            faces: 9,
            volume: 640.0 - spandrel(2.0) * 6.0,
            centroid: Vec3::new(3.849647319833392, 3.877610197379297, 4.963060016319391),
        },
    );
}

#[test]
fn mitres_give_the_body_of_their_closed_form() {
    let r: f64 = 2.0;
    assert_builds_as(
        |world| {
            let body = cube(world);
            let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
            let edges = vec![
                edge_between(world, body, p(0.0, 0.0), p(10.0, 0.0)),
                edge_between(world, body, p(10.0, 0.0), p(10.0, 10.0)),
                edge_between(world, body, p(10.0, 10.0), p(0.0, 10.0)),
                edge_between(world, body, p(0.0, 10.0), p(0.0, 0.0)),
            ];
            (body, vec![(edges, r)])
        },
        Built {
            new_faces: 4,
            faces: 10,
            volume: 1000.0 - 4.0 * spandrel(r) * 10.0 + 4.0 * r * r * r * (5.0 / 3.0 - PI / 2.0),
            centroid: Vec3::new(5.0, 5.0, 4.85361751879145),
        },
    );
}

#[test]
fn rims_give_the_bodies_of_their_closed_form() {
    let ring = |world: &World, body: BodyId, z: f64| {
        world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && (e.curve().eval(0.0).z - z).abs() < 1e-9)
            .map(|e| e.id())
            .expect("the rim")
    };
    // The volumes by Pappus as in the tests of the rims above.
    let torus = |at: f64, r: f64| 2.0 * PI * at * spandrel(r);
    assert_builds_as(
        |world| {
            let body = column(world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
            name_all(world);
            (body, vec![(vec![ring(world, body, 10.0)], 2.0)])
        },
        Built {
            new_faces: 1,
            faces: 4,
            volume: PI * 1000.0 - torus(10.0 - 2.0 + spandrel_centroid(2.0), 2.0),
            centroid: Vec3::new(0.0, 0.0, 4.924220236173121),
        },
    );
    assert_builds_as(
        |world| {
            let body = cube(world);
            let tool = column(world, 2, 5.0, 5.0, 3.0, -1.0, 12.0);
            world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
            name_all(world);
            (body, vec![(vec![ring(world, body, 10.0)], 1.0)])
        },
        Built {
            new_faces: 1,
            faces: 8,
            volume: 1000.0 - PI * 90.0 - torus(3.0 + 1.0 - spandrel_centroid(1.0), 1.0),
            centroid: Vec3::new(5.0, 5.0, 4.970839626281458),
        },
    );
    assert_builds_as(
        |world| {
            let body = cube(world);
            let tool = column(world, 2, 5.0, 5.0, 3.0, 10.0, 5.0);
            world.boolean(body, &[tool], BoolOp::Unite).expect("the boss");
            name_all(world);
            (body, vec![(vec![ring(world, body, 10.0)], 1.0)])
        },
        Built {
            new_faces: 1,
            faces: 9,
            volume: 1000.0 + PI * 45.0 + torus(3.0 + 1.0 - spandrel_centroid(1.0), 1.0),
            centroid: Vec3::new(5.0, 5.0, 5.945225730716591),
        },
    );
}

#[test]
fn a_tangential_chain_gives_the_body_of_its_closed_form() {
    let r = 1.0;
    assert_builds_as(
        |world| {
            let body = rounded_block(world);
            let edge = edge_between(world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
            (body, vec![(vec![edge], r)])
        },
        Built {
            new_faces: 8,
            faces: 18,
            volume: rounded_block_volume()
                - spandrel(r) * 36.0
                - 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r),
            centroid: Vec3::new(10.0, 5.0, 4.971349832031768),
        },
    );
}

/// A block from −10 to 10 in x and y, 5 thick under z = 0, and on it a web from `x0` to 0 in x and −5 to 0 in y, 5
/// high; the vertical edge at its corner at the origin (convex) and the two edges of its foot there (concave), the
/// one along x and the one along y.
fn web_foot(world: &mut World, x0: f64) -> (BodyId, [EdgeId; 3]) {
    let body = block(world, 1, Vec3::new(-10.0, -10.0, -5.0), Vec3::new(10.0, 10.0, 0.0));
    let web = block(world, 2, Vec3::new(x0, -5.0, 0.0), Vec3::new(0.0, 0.0, 5.0));
    world.boolean(body, &[web], BoolOp::Unite).expect("the web");
    name_all(world);
    let corner = edge_between(world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 5.0));
    let along_x = edge_between(world, body, Vec3::new(x0, 0.0, 0.0), Vec3::ZERO);
    let along_y = edge_between(world, body, Vec3::new(0.0, -5.0, 0.0), Vec3::ZERO);
    (body, [corner, along_x, along_y])
}

#[test]
fn the_foot_of_a_web_is_rounded_in_two_rounds_its_convex_edge_first() {
    // Two concave edges and a convex one at the vertex, all r = 2: the minority first, the convex corner edge,
    // capped by the floor; it takes the spandrel over the height 5. Then the foot edges, cut back by r at the corner,
    // and the arc where the floor caps the corner round, which joins them tangentially: one concave chain of a line,
    // a quarter torus about the axis of the corner round and a line. The lines add the spandrel over 5 − r each, ended
    // by the walls x = −5 and y = −5 at their cross sections; the torus adds (π/2)·(r + r − r/(6·(1 − π/4)))·spandrel
    // by Pappus.
    let mut world = World::new();
    let (body, [corner, along_x, along_y]) = web_foot(&mut world, -5.0);
    let faces = world.body(body).faces().count();
    let blend_of = |e: EdgeId| {
        Name::created(
            Name::numbered(None, Token::Fillet, 1),
            Token::Blend,
            vec![world.edge(e).name().cloned().expect("named")],
        )
    };
    let expected = [corner, along_x, along_y].map(blend_of);
    let result = fillet(
        &mut world,
        body,
        &[(vec![corner], 2.0), (vec![along_x], 2.0), (vec![along_y], 2.0)],
    )
    .expect("two rounds");
    assert_eq!(
        result.faces.len(),
        4,
        "the corner round, then the line, the torus and the line of the foot"
    );
    assert_eq!(world.body(body).faces().count(), faces + 4);
    let names: Vec<Name> = result.faces.iter().map(|&f| world.face(f).name().clone()).collect();
    assert_eq!(names[0], expected[0]);
    assert!(
        names[1..].iter().all(|n| *n == expected[1] || *n == expected[2]),
        "the pieces of the foot are named after the edges of the call, the arc after one it joins: {names:?}"
    );
    let r = 2.0;
    let volume = 2125.0 - spandrel(r) * 5.0
        + spandrel(r) * 2.0 * (5.0 - r)
        + PI / 2.0 * (r + r - spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, volume);
}

#[test]
fn an_edge_that_is_smooth_without_the_flag_is_measured_and_flagged_by_the_blend() {
    // The round of an edge of a cube meets its two faces along smooth edges, which carry the flag. Without the flag
    // their faces still join smoothly by measurement, and no sharp edge of the cube does; the next blend of the body
    // stores the flag again, on those two edges alone.
    let mut world = World::new();
    let body = cube(&mut world);
    let front = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![front], 2.0)]).expect("a round");
    let smooth: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.is_smooth())
        .map(|e| e.id())
        .collect();
    assert_eq!(smooth.len(), 2, "the two contact curves of the round");
    for &e in &smooth {
        world.edge_mut(e).set_smooth(false);
    }
    for e in world.body(body).edges() {
        assert_eq!(
            e.joins_smoothly_along(crate::CONVEXITY_SAMPLES),
            smooth.contains(&e.id()),
            "the edge through {:?}",
            e.middle()
        );
    }
    let back = edge_between(&world, body, Vec3::new(0.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 0.0));
    fillet(&mut world, body, &[(vec![back], 1.0)]).expect("a second round");
    let flagged: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.is_smooth())
        .map(|e| e.id())
        .collect();
    assert_eq!(flagged.len(), 4, "the contact curves of both rounds");
    assert!(
        smooth.iter().all(|e| flagged.contains(e)),
        "the blend stored the flag again"
    );
}

#[test]
fn a_round_goes_on_along_an_edge_that_is_tangential_only_since_the_round_before_it_where_the_options_say_so() {
    // The corner edge of the web and one edge of its foot, r = 2: the corner round first, then the foot. The arc in
    // which the floor caps the corner round joins the edge of the foot along x to the one along y, which nobody
    // chose and which continues the chain tangentially only since the corner is rounded. Along the body as the rounds
    // leave it the foot is rounded around the corner and on along y, the body of all three edges; along the body as
    // given, and without propagation, the round ends where the arc ends, and the edge along y stays sharp.
    let r = 2.0;
    let build = |propagation: Propagation| {
        let mut world = World::new();
        let (body, [corner, along_x, _]) = web_foot(&mut world, -5.0);
        let options = BlendOptions {
            propagation,
            ..BlendOptions::default()
        };
        let result = fillet_with(&mut world, body, &[(vec![corner], r), (vec![along_x], r)], options)
            .expect("the corner and one edge of the foot");
        (world, body, result.faces.len())
    };
    let whole = 2125.0 - spandrel(r) * 5.0
        + spandrel(r) * 2.0 * (5.0 - r)
        + PI / 2.0 * (r + r - spandrel_centroid(r)) * spandrel(r);
    let (mut world, body, faces) = build(Propagation::BodyAsRounded);
    assert_eq!(
        faces, 4,
        "the corner round, then the line, the torus and the line of the foot"
    );
    assert_valid_with_volume(&mut world, body, whole);
    for propagation in [Propagation::BodyAsGiven, Propagation::None] {
        let (mut world, body, faces) = build(propagation);
        assert_eq!(
            faces, 3,
            "the corner round, the line and the torus with {propagation:?}"
        );
        name_all(&mut world);
        assert_eq!(
            world.deep_check(Some(body)),
            vec![],
            "the full check of the body with {propagation:?}"
        );
        let volume = world
            .body(body)
            .mass_properties(VOLUME_TARGET * 1000.0)
            .expect("converges")
            .volume;
        // Without the line along y, whose spandrel over 5 − r the whole foot has; the end of the torus on the side
        // of the web, a tongue that runs out along that edge, gives a part of it back.
        let line = spandrel(r) * (5.0 - r);
        assert!(
            volume < whole - line / 3.0 && volume > whole - line,
            "{propagation:?}: {volume} against {whole}"
        );
    }
    assert!(Propagation::BodyAsRounded.follows_tangents() && Propagation::BodyAsGiven.follows_tangents());
    assert!(!Propagation::None.follows_tangents());
    assert!(Propagation::BodyAsRounded.follows_tangents_of_the_result());
    assert!(!Propagation::BodyAsGiven.follows_tangents_of_the_result());
    assert!(!Propagation::None.follows_tangents_of_the_result());
}

#[test]
fn the_foot_of_a_web_rounded_convex_first_is_the_same_as_minority_first() {
    // At the foot of the web the minority is the convex edge, so the explicit order gives the same body.
    let build = |order: MixedOrder| {
        let mut world = World::new();
        let (body, edges) = web_foot(&mut world, -5.0);
        let options = BlendOptions {
            order,
            ..BlendOptions::default()
        };
        let chains: Vec<(Vec<EdgeId>, f64)> = edges.iter().map(|&e| (vec![e], 2.0)).collect();
        let result = fillet_with(&mut world, body, &chains, options).expect("two rounds");
        let volume = world.body(body).mass_properties(1e-9).expect("converges").volume;
        (result.faces.len(), world.body(body).faces().count(), volume)
    };
    let (minority, convex) = (build(MixedOrder::MinorityFirst), build(MixedOrder::ConvexFirst));
    assert_eq!((minority.0, minority.1), (convex.0, convex.1));
    assert!(
        (minority.2 - convex.2).abs() <= 1e-9 * minority.2,
        "{minority:?} against {convex:?}"
    );
}

#[test]
fn an_edge_gone_in_the_first_round_is_consumed() {
    // The web is 1 wide: the convex corner round of r = 2 runs over its back into a notch, and its foot along x lies
    // in the wedge of that round completely; the second round has nothing left of it to blend.
    let mut world = World::new();
    let (body, [corner, along_x, along_y]) = web_foot(&mut world, -1.0);
    let error = fillet(
        &mut world,
        body,
        &[(vec![corner], 2.0), (vec![along_x], 2.0), (vec![along_y], 2.0)],
    )
    .expect_err("the foot along x is gone");
    assert_eq!(error, BlendError::Consumed(along_x));
}

#[test]
fn a_chain_goes_on_where_the_first_round_takes_one_of_its_edges_whole() {
    // The convex round of the corner takes the first 2 of the foot along x. A Vertex that divides the foot there,
    // before that place, in it or behind it, changes nothing, whether its two Edges are one chain or are named apart.
    let rounded = |divided: Option<f64>, apart: bool| {
        let mut world = World::new();
        let (body, [corner, along_x, along_y]) = web_foot(&mut world, -5.0);
        let mut foot = vec![along_x];
        if let Some(x) = divided {
            let e = world.edge(along_x);
            let (t, _) = e.curve().project(Vec3::new(x, 0.0, 0.0), e.t0(), e.t1());
            foot.push(divide_edge(&mut world, along_x, t));
            name_all(&mut world);
        }
        let mut chains = vec![(vec![corner], 2.0), (vec![along_y], 2.0)];
        if apart {
            chains.extend(foot.into_iter().map(|edge| (vec![edge], 2.0)));
        } else {
            chains.push((foot, 2.0));
        }
        fillet(&mut world, body, &chains).unwrap_or_else(|failure| panic!("divided at {divided:?}: {failure:?}"));
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "divided at {divided:?}");
        world
            .body(body)
            .mass_properties(VOLUME_TARGET)
            .expect("converges")
            .volume
    };
    let whole = rounded(None, false);
    for x in [-1.0, -2.0, -3.0] {
        for apart in [false, true] {
            let divided = rounded(Some(x), apart);
            assert!((divided - whole).abs() < 1e-6, "at {x}: {divided} against {whole}");
        }
    }
}

#[test]
fn the_order_of_rounds_without_a_minority_is_convex_first() {
    assert!(MixedOrder::MinorityFirst.convex_first());
    assert!(MixedOrder::ConvexFirst.convex_first());
    assert!(!MixedOrder::ConcaveFirst.convex_first());
}

/// A wall from −10 to 10 in x and 0 to 10 in z behind y = 0, 5 thick, and on its face y = 0 a boss from z = 2 to 8:
/// the trapezoid (−5, 0), (0, 0), (0, 3), (−5, 8) in x and y extruded along z. On the end face z = 8 of the boss its
/// foot (concave) and its slanted top edge (convex), whose strips of r = 2 overlap there: the contact curves y = 2 and
/// y = 3 − x − 2·√2 cross at x = 1 − 2·√2.
fn slanted_boss(world: &mut World) -> (BodyId, EdgeId, EdgeId) {
    let body = block(world, 1, Vec3::new(-10.0, -5.0, 0.0), Vec3::new(10.0, 0.0, 10.0));
    let points: Vec<Vec3> = [(-5.0, 0.0), (0.0, 0.0), (0.0, 3.0), (-5.0, 8.0)]
        .iter()
        .map(|&(x, y)| Vec3::new(x, y, 2.0))
        .collect();
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(points[i], points[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: points.clone(),
    }];
    let boss = extruded(world, 2, 2.0, &loops, 6.0);
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(world);
    let foot = edge_between(world, body, Vec3::new(-5.0, 0.0, 8.0), Vec3::new(0.0, 0.0, 8.0));
    let top = edge_between(world, body, Vec3::new(0.0, 3.0, 8.0), Vec3::new(-5.0, 8.0, 8.0));
    (body, foot, top)
}

#[test]
fn overlapping_strips_of_different_convexity_take_two_rounds_as_two_blends_one_after_the_other() {
    // No vertex is mixed, but the strips overlap on the end face: phase B finds it and the blend starts again in two
    // rounds, the concave foot first as asked. The top edge lies outside the strip of the foot and stays whole, so
    // the second round blends it as a second blend on the result of the first would.
    let options = BlendOptions {
        order: MixedOrder::ConcaveFirst,
        ..BlendOptions::default()
    };
    let mut world = World::new();
    let (body, foot, top) = slanted_boss(&mut world);
    let mut by_hand = world.clone();
    let result = fillet_with(
        &mut world,
        body,
        &[(vec![foot], 2.0), (vec![top], 2.0)],
        options.clone(),
    )
    .expect("two rounds");
    let first = fillet_with(&mut by_hand, body, &[(vec![foot], 2.0)], options.clone()).expect("the foot");
    let second = fillet_with(&mut by_hand, body, &[(vec![top], 2.0)], options).expect("the top");
    assert_eq!(result.faces.len(), first.faces.len() + second.faces.len());
    assert_eq!(world.body(body).faces().count(), by_hand.body(body).faces().count());
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let volume = |w: &World| w.body(body).mass_properties(VOLUME_TARGET).expect("converges").volume;
    let (got, expected) = (volume(&world), volume(&by_hand));
    assert!(
        (got - expected).abs() <= 1e-9 * expected,
        "volume {got} against {expected}"
    );
}

/// The stump of the tetrahedron over (0, 0, 0), (1, −1, 0), (1, 1, 0) up to (0, 0, 1) with its tip at the origin cut
/// off at a quarter of its edges: the bottom is a bilinear NURBS patch whose side u = 0 is a pole at the origin, just
/// outside the face.
fn stump_on_a_patch_with_a_pole() -> BoundarySpec {
    use Direction::{Against, Along};
    let s = 0.25;
    let (a, b) = (Vec3::new(1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
    let (p, q, r) = (a * s, b * s, Vec3::Z * s);
    let vertices = vec![p, q, r, a, b, Vec3::Z];
    let edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 4), (2, 5), (3, 4), (3, 5), (4, 5)]
        .into_iter()
        .map(|(start, end): (usize, usize)| {
            let direction = vertices[end] - vertices[start];
            let curve = Curve::Line(Line::new(vertices[start], direction * (1.0 / direction.length())));
            BoundaryEdge { curve, start, end }
        })
        .collect();
    let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    let points = vec![Vec3::ZERO, Vec3::ZERO, a, b];
    let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular");
    let plane = |origin: Vec3, x: Vec3, y: Vec3| {
        let normal = x.cross(y).normalized().expect("not parallel");
        Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("not parallel")))
    };
    let face = |surface: Surface, facing: Facing, lanes: Vec<(usize, Direction)>| BoundaryFace {
        surface,
        facing,
        loops: vec![lanes],
        points: Vec::new(),
    };
    let faces = vec![
        face(
            Surface::Nurbs(Arc::new(patch)),
            Facing::Inward,
            vec![(0, Along), (4, Along), (6, Against), (3, Against)],
        ),
        face(
            plane(Vec3::ZERO, a, Vec3::Z),
            Facing::Outward,
            vec![(3, Along), (7, Along), (5, Against), (2, Along)],
        ),
        face(
            plane(Vec3::ZERO, Vec3::Z, b),
            Facing::Outward,
            vec![(5, Along), (8, Against), (4, Against), (1, Along)],
        ),
        face(
            plane(a, b - a, Vec3::Z - a),
            Facing::Outward,
            vec![(6, Along), (8, Along), (7, Against)],
        ),
        face(
            plane(p, q - p, r - p),
            Facing::Inward,
            vec![(0, Against), (2, Against), (1, Against)],
        ),
    ];
    BoundarySpec {
        sheets: Vec::new(),
        vertices,
        edges,
        solids: vec![BoundarySolid { shells: vec![faces] }],
    }
}

#[test]
fn every_edge_of_a_stump_on_a_patch_with_a_pole_rounds_to_a_valid_body() {
    // The blends of the edges at the patch reach towards the pole, where the surface has no continuation: a start of
    // their section predicted beyond it is measured by the span at the pole, and the check of the result is clean.
    let spec = stump_on_a_patch_with_a_pole();
    let named = |cell: ImportCell| {
        let (kind, n) = match cell {
            ImportCell::Body(i) => (Token::Body, i),
            ImportCell::Face(i) => (Token::Face, i),
            ImportCell::Edge(i) => (Token::Line, i),
            ImportCell::Vertex(i) => (Token::Point, i),
        };
        Some(Name::numbered(None, kind, n as u32 + 1))
    };
    let whole = 1.0 / 3.0 * (1.0 - 0.25 * 0.25 * 0.25);
    for edge in 0..spec.edges.len() {
        for r in [0.02, 0.05, 0.1] {
            let mut world = World::new();
            let body = world.import_bodies(&spec, named).expect("imports")[0];
            let mut edges: Vec<EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
            edges.sort();
            fillet(&mut world, body, &[(vec![edges[edge]], r)])
                .unwrap_or_else(|e| panic!("edge {edge} at r = {r}: {e:?}"));
            name_all(&mut world);
            assert_eq!(world.deep_check(None), vec![], "edge {edge} at r = {r}");
            let volume = world.body(body).mass_properties(1e-8).expect("converges").volume;
            assert!(volume < whole, "edge {edge} at r = {r}: {volume} against {whole}");
        }
    }
}

#[test]
fn a_ring_round_crosses_both_sides_of_a_slot_into_a_coaxial_bore() {
    // A cylindrical sleeve R = 10, r = 5, h = 10, with a slot through its upper half, x = ±7, y = ±1.
    // The outside top rim rounded with r = 6 reaches the bore and the three walls at either end of the slot.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    let bore = column(&mut world, 2, 0.0, 0.0, 5.0, -1.0, 12.0);
    world.boolean(body, &[bore], BoolOp::Subtract).expect("the bore");
    let slot = block(&mut world, 3, Vec3::new(-7.0, -1.0, 5.0), Vec3::new(7.0, 1.0, 11.0));
    world.boolean(body, &[slot], BoolOp::Subtract).expect("the slot");
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| {
            matches!(e.curve(), Curve::Circle(_))
                && (e.middle().z - 10.0).abs() < 1e-9
                && (e.middle().x * e.middle().x + e.middle().y * e.middle().y - 100.0).abs() < 1e-8
        })
        .map(|e| e.id())
        .expect("the outer top rim");
    fillet(&mut world, body, &[(vec![rim], 6.0)]).expect("the ring reaches the bore through the slot");
    let height = |rho: f64| 4.0 + sqrt(36.0 - (rho - 4.0) * (rho - 4.0));
    let sleeve = integral(|rho| 2.0 * PI * rho * height(rho), 5.0, 10.0);
    let slot = integral(|rho| 4.0 * asin(1.0 / rho) * rho * (height(rho) - 5.0), 5.0, 7.0)
        + integral(
            |rho| 4.0 * (asin(1.0 / rho) - acos(7.0 / rho)) * rho * (height(rho) - 5.0),
            7.0,
            sqrt(50.0),
        );
    assert_valid_with_volume(&mut world, body, sleeve - slot);
}

/// The block of a re-blend, a plate 10 thick, from the origin to (10, 40, 40).
pub(crate) fn re_blend_plate(world: &mut World) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 40.0, 40.0));
    name_all(world);
    body
}

#[test]
fn a_full_round_of_the_end_of_a_plate_rebuilds_its_smaller_rim_around_itself() {
    let top = |x: f64, y: f64| Vec3::new(x, y, 40.0);
    // The rim of the top first, r = 2.5, then both vertical edges of the end y = 0 with half the thickness, a full
    // round whose ball does not fit the rim.
    let mut world = World::new();
    let body = re_blend_plate(&mut world);
    let rim: Vec<(Vec<EdgeId>, f64)> = [
        (top(0.0, 0.0), top(10.0, 0.0)),
        (top(10.0, 0.0), top(10.0, 40.0)),
        (top(10.0, 40.0), top(0.0, 40.0)),
        (top(0.0, 40.0), top(0.0, 0.0)),
    ]
    .iter()
    .map(|&(a, b)| (vec![edge_between(&world, body, a, b)], 2.5))
    .collect();
    fillet(&mut world, body, &rim).expect("the rim");
    let left = edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 37.5));
    let right = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 37.5));
    fillet(&mut world, body, &[(vec![left], 5.0), (vec![right], 5.0)]).expect("the new round");
    // In the place of the old corners the rim goes around the new round: a torus of major 5 - 2.5 and tube 2.5.
    let tori: Vec<(f64, f64)> = world
        .body(body)
        .faces()
        .filter_map(|f| match f.surface() {
            Surface::Torus(t) => Some((t.major(), t.minor())),
            _ => None,
        })
        .collect();
    assert!(!tori.is_empty(), "the rim goes on as a torus");
    assert!(
        tori.iter()
            .all(|t| (t.0 - 2.5).abs() < 1e-9 && (t.1 - 2.5).abs() < 1e-9),
        "{tori:?}"
    );

    // The same rounds in the opposite order, which the blend builds without taking anything out: the same body.
    let mut other = World::new();
    let plain = re_blend_plate(&mut other);
    let up = |x: f64| edge_between(&other, plain, Vec3::new(x, 0.0, 0.0), top(x, 0.0));
    let (left, right) = (up(0.0), up(10.0));
    fillet(&mut other, plain, &[(vec![left], 5.0), (vec![right], 5.0)]).expect("the vertical rounds");
    let line = edge_between(&other, plain, top(0.0, 5.0), top(0.0, 40.0));
    let far = edge_between(&other, plain, top(0.0, 40.0), top(10.0, 40.0));
    fillet(&mut other, plain, &[(vec![line], 2.5), (vec![far], 2.5)]).expect("the rim around the vertical rounds");
    let target = 16000.0 * VOLUME_TARGET;
    let expected = other.body(plain).mass_properties(target).expect("converges").volume;
    assert_valid_with_volume(&mut world, body, expected);
    assert_eq!(world.body(body).faces().count(), other.body(plain).faces().count());
}

#[test]
fn older_rounds_say_whether_the_blend_may_rebuild_them() {
    let top = |x: f64, y: f64| Vec3::new(x, y, 40.0);
    let mut world = World::new();
    let body = re_blend_plate(&mut world);
    let rim: Vec<(Vec<EdgeId>, f64)> = [
        (top(0.0, 0.0), top(10.0, 0.0)),
        (top(10.0, 0.0), top(10.0, 40.0)),
        (top(10.0, 40.0), top(0.0, 40.0)),
        (top(0.0, 40.0), top(0.0, 0.0)),
    ]
    .iter()
    .map(|&(a, b)| (vec![edge_between(&world, body, a, b)], 2.5))
    .collect();
    fillet(&mut world, body, &rim).expect("the rim");
    let left = edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 37.5));
    let right = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 37.5));
    let chains = [(vec![left], 5.0), (vec![right], 5.0)];
    let with = |older_rounds: OlderRounds| BlendOptions {
        older_rounds,
        ..BlendOptions::default()
    };
    let mut kept = world.clone();
    assert!(
        fillet_with(&mut kept, body, &chains, with(OlderRounds::Keep)).is_err(),
        "without the rebuild the ball does not fit the rim"
    );
    let mut rebuilt = world.clone();
    fillet_with(&mut rebuilt, body, &chains, with(OlderRounds::Rebuild)).expect("the rebuild alone");
    fillet_with(&mut world, body, &chains, with(OlderRounds::RebuildOnFailure)).expect("the rebuild after the failure");
    let volume = |w: &World| {
        w.body(body)
            .mass_properties(16000.0 * VOLUME_TARGET)
            .expect("converges")
            .volume
    };
    assert_valid_with_volume(&mut rebuilt, body, volume(&world));

    // No older round to rebuild: the failure at once, on an unchanged body.
    let mut plain = World::new();
    let body = re_blend_plate(&mut plain);
    let faces = plain.body(body).faces().count();
    let edge = edge_between(&plain, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 40.0));
    let refused = fillet_with(&mut plain, body, &[(vec![edge], 1.0)], with(OlderRounds::Rebuild));
    assert!(
        matches!(refused, Err(BlendError::Unsupported(BlendUnsupported::Strip(_)))),
        "{refused:?}"
    );
    assert_eq!(plain.body(body).faces().count(), faces);
}

#[test]
fn an_edge_asked_for_that_goes_with_its_older_round_ends_the_rebuild() {
    // Three top edges of the plate with r = 2.5, open at the end y = 40, where the round ends in arcs on that face.
    // Then both vertical edges of the end y = 0 with half the thickness, whose ball does not fit the round, and one far
    // arc by name. Taking out the round takes the arc: the rebuilt body would lack the round asked for, so the failure
    // of the plain blend stands, on an unchanged body.
    let top = |x: f64, y: f64| Vec3::new(x, y, 40.0);
    let mut world = World::new();
    let body = re_blend_plate(&mut world);
    let rim: Vec<(Vec<EdgeId>, f64)> = [
        (top(0.0, 40.0), top(0.0, 0.0)),
        (top(0.0, 0.0), top(10.0, 0.0)),
        (top(10.0, 0.0), top(10.0, 40.0)),
    ]
    .iter()
    .map(|&(a, b)| (vec![edge_between(&world, body, a, b)], 2.5))
    .collect();
    fillet(&mut world, body, &rim).expect("the rim");
    name_all(&mut world);
    let left = edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 37.5));
    let right = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 37.5));
    let arc = edge_between(&world, body, Vec3::new(0.0, 40.0, 37.5), Vec3::new(2.5, 40.0, 40.0));
    let faces = world.body(body).faces().count();
    let chains = [(vec![left], 5.0), (vec![right], 5.0), (vec![arc], 1.0)];
    let refused = fillet(&mut world, body, &chains);
    assert!(refused.is_err(), "{refused:?}");
    assert_eq!(world.body(body).faces().count(), faces);
}

#[test]
fn the_end_of_a_rebuilt_round_is_asked_of_the_input_only_on_an_edge_it_has() {
    // A later world with a second body has an edge and a vertex the input does not have: the spine of a rebuilt round
    // and the sharp vertex at its end. Only an edge of the input with a vertex taken back to the input is asked of the
    // input.
    let mut input = World::new();
    let body = block(&mut input, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let mut later = input.clone();
    let other = block(&mut later, 2, Vec3::new(2.0, 0.0, 0.0), Vec3::new(3.0, 1.0, 1.0));
    let spine = later.body(other).edges().next().expect("an edge of the block").id();
    let sharp = later.body(other).vertices().next().expect("a vertex of the block").id();
    let edge = input.body(body).edges().next().expect("an edge of the input").id();
    let old = input.body(body).vertices().next().expect("a vertex of the input").id();
    let vertices = BTreeMap::from([(sharp, old)]);
    assert_eq!(end_in_input(&input, &vertices, spine, sharp), None);
    assert_eq!(end_in_input(&input, &vertices, edge, old), None);
    assert_eq!(
        end_in_input(&input, &vertices, edge, sharp),
        Some(BlendCell::End(edge, old))
    );
}

#[test]
fn a_failure_says_whether_an_older_round_may_explain_it() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let face = world.body(body).faces().next().expect("a face of the block").id();
    assert!(BlendError::Unclosed(face, None).may_reach_an_older_round());
    assert!(BlendError::Breakthrough(face).may_reach_an_older_round());
    // Beside an older round the faces of an edge turn ever less and end tangent to each other.
    let edge = world.body(body).edges().next().expect("an edge of the block").id();
    assert!(BlendError::CannotRunOut(edge, 0.0).may_reach_an_older_round());
    assert!(BlendError::AngleMisses(edge, 0.0).may_reach_an_older_round());
    assert!(!BlendError::ToleranceExceeded(Vec3::ZERO, 0.0).may_reach_an_older_round());
    assert!(!BlendError::ConsumesBody(edge).may_reach_an_older_round());
}

#[test]
fn a_face_of_more_than_two_edges_stays_when_empty_faces_close() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    let faces = world.body(body).faces().count();
    assert!(world.close_empty_faces(&edges).is_empty());
    assert_eq!(world.body(body).faces().count(), faces);
}

/// A section of a flange, with its concave edge: the underside at y = 19.684 ends in a convex round of r = 2 about
/// (12.15, 21.684), leaving a flat only 0.176 wide beside the concave edge, on which a round of r = 9 does not fit.
pub(crate) fn narrow_flange(world: &mut World) -> (BodyId, EdgeId) {
    let corners = [
        (0.0, 0.0),
        (8.1, 0.0),
        (8.1, 12.0),
        (11.974, 19.684),
        (14.15, 19.684),
        (14.15, 24.0),
        (0.0, 24.0),
    ];
    let body = prism(world, &corners);
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let rim = edge_between(world, body, at(14.15, 19.684, 0.0), at(14.15, 19.684, 10.0));
    fillet(world, body, &[(vec![rim], 2.0)]).expect("the convex round");
    (
        body,
        edge_between(world, body, at(11.974, 19.684, 0.0), at(11.974, 19.684, 10.0)),
    )
}

/// The options of a kept edge, with or without the older round beyond a smooth edge.
pub(crate) fn keeping(keep_before_rounds: bool) -> BlendOptions {
    BlendOptions {
        overflow: OverflowPolicy {
            keep: true,
            keep_before_rounds,
            ..OverflowPolicy::default()
        },
        ..BlendOptions::default()
    }
}

#[test]
fn a_concave_round_wider_than_its_narrow_support_rolls_on_a_round_beyond_it() {
    let mut world = World::new();
    let (body, foot) = narrow_flange(&mut world);
    fillet_with(&mut world, body, &[(vec![foot], 9.0)], keeping(false)).expect("the concave round");
    name_all(&mut world);
    name_all(&mut world);
    assert_eq!(world.deep_check(None), vec![]);
    // Its axis lies 2 + 9 from the axis of the convex round, which it touches from outside, and the flat is gone.
    let centre = Vec3::new(12.15, 21.684, 0.0);
    let rolled = world.body(body).faces().any(|f| {
        f.blend().is_some()
            && match f.surface() {
                Surface::Blend(_) | Surface::Cylinder(_) => {
                    let e = f.edges().find(|e| {
                        let m = e.middle();
                        e.is_smooth() && m.dist(Vec3::new(centre.x, centre.y, m.z)) < 2.0 + 1e-6
                    });
                    e.is_some()
                }
                _ => false,
            }
    });
    assert!(rolled, "the concave round stands on the convex round");
    let flat = world.body(body).faces().any(|f| match f.surface() {
        Surface::Plane(p) => (p.frame().origin().y - 19.684).abs() < 1e-9 && p.frame().z().y.abs() > 0.5,
        _ => false,
    });
    assert!(!flat, "the flat lies in the strip of the concave round");
}

#[test]
fn keeping_the_edge_before_a_round_leaves_the_ball_off_that_round() {
    let mut world = World::new();
    let (body, foot) = narrow_flange(&mut world);
    let mut rolled = world.clone();
    fillet_with(&mut rolled, body, &[(vec![foot], 9.0)], keeping(false)).expect("the ball on the round");
    fillet_with(&mut world, body, &[(vec![foot], 9.0)], keeping(true)).expect("the kept rim");
    name_all(&mut world);
    name_all(&mut world);
    assert_eq!(world.deep_check(None), vec![]);
    // The kept rim stops the concave round at the edge of the round beyond it, which holds less material.
    let target = 14.15 * 24.0 * 10.0 * VOLUME_TARGET;
    let volume = |w: &World| w.body(body).mass_properties(target).expect("converges").volume;
    let (kept, on_round) = (volume(&world), volume(&rolled));
    assert!(kept < on_round - 1.0, "{kept} against {on_round}");
}

/// A rectangle of 78 by 36 swept once around a circle of radius 150 with `turns` turns of twist.
fn twisted_ring(world: &mut World, turns: f64) -> BodyId {
    let corners = vec![
        Vec3::new(-39.0, -18.0, 0.0),
        Vec3::new(39.0, -18.0, 0.0),
        Vec3::new(39.0, 18.0, 0.0),
        Vec3::new(-39.0, 18.0, 0.0),
    ];
    let segments = (0..4)
        .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
        .collect();
    let profile = crate::ProfileLoop { segments, corners };
    let frame = pm_geometry::Frame::new(Vec3::new(150.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
    let path = crate::SweepPath::planar(
        pm_geometry::CurveChain::new(
            vec![pm_geometry::ChainPiece::new(
                pm_geometry::Curve::Circle(pm_geometry::Circle::new(frame, 150.0)),
                0.0,
                2.0 * PI,
                false,
            )],
            true,
        ),
        Vec3::Y,
        turns * 2.0 * PI / (2.0 * PI * 150.0),
    )
    .expect("a path of curves with their spines");
    let profile = sheet(world, std::slice::from_ref(&profile));
    let name = crate::tests::name(Token::Body, 2);
    world
        .sweep(profile, &path, name, |_: &World, _| {
            Some(crate::tests::name(Token::Body, 3))
        })
        .expect("a ring")
}

/// What a round of `radius` takes away from the convex `rail` in the limit of small radii: at each point of the rail
/// the corner between its faces, across the rail, whose area follows from the angle α between the two normals, times
/// the length of the piece of rail. r² (tan(α/2) − α/2) is r² (1 − π/4) for a square corner. The twist turns the
/// normals of the faces over the width of the round as well, so the difference is of first order in the radius.
fn corner_along(world: &World, rail: EdgeId, radius: f64) -> f64 {
    const PIECES: usize = 720;
    let edge = world.edge(rail);
    let (t0, t1) = (edge.t0(), edge.t1());
    let pieces = (0..PIECES).map(|i| {
        let t = t0 + (t1 - t0) * (i as f64 + 0.5) / PIECES as f64;
        let mut normals = edge.lanes().map(|lane| OrientedLaneRef::normal(lane, t));
        let (a, b) = (normals.next().expect("one lane"), normals.next().expect("two lanes"));
        let opening = a.angle(b);
        let across = radius * radius * (pm_numerics::tan(opening / 2.0) - opening / 2.0);
        across
            * edge
                .curve()
                .eval(t)
                .dist(edge.curve().eval(t + (t1 - t0) / PIECES as f64))
    });
    pieces.sum()
}

#[test]
fn a_side_edge_of_a_ring_twisted_by_whole_or_half_turns_is_rounded_as_a_ring_edge() {
    let tube = 78.0 * 36.0 * 2.0 * PI * 150.0;
    // The profile goes onto itself after one pass for whole turns and after two for odd half turns.
    for (turns, faces) in [(1.0, 4), (0.5, 2), (1.5, 2), (-0.5, 2)] {
        // The error against the corner along the rail, relative, for a radius: of first order in the radius.
        let error = |radius: f64| {
            let mut world = World::new();
            let solid = twisted_ring(&mut world, turns);
            assert_eq!(world.body(solid).faces().count(), faces, "turns {turns}");
            assert!(world.body(solid).edges().all(|e| e.is_ring()));
            let rail = world.body(solid).edges().next().expect("a side edge").id();
            let corner = corner_along(&world, rail, radius);
            fillet(&mut world, solid, &[(vec![rail], radius)]).expect("the round of a side edge");
            assert_eq!(world.body(solid).faces().count(), faces + 1, "turns {turns}");
            assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
            let taken = tube - world.body(solid).mass_properties(1e-6).expect("converges").volume;
            (taken - corner).abs() / corner
        };
        // A fifth of the radius, about a fifth of the error, up to the terms of second order.
        let (large, small) = (error(5.0), error(1.0));
        assert!(small < 0.02, "turns {turns}: an error of {small} at a radius of 1");
        assert!(
            large > 4.0 * small && large < 6.0 * small,
            "turns {turns}: {large} against {small}"
        );
    }
}

// ---- The chamfer ----

/// Chamfers the edges with the offsets `left` and `right` on `body`, as one chain spec, with the default options.
pub(crate) fn chamfer(
    world: &mut World,
    body: BodyId,
    edges: Vec<EdgeId>,
    left: f64,
    right: f64,
) -> Result<BlendResult, BlendError> {
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(left), Law::Constant(right)));
    blend_sections(world, body, &[(edges, section)], BlendOptions::default())
}

/// What two chamfers take away at the top of a prism where its outline has an inner corner of the opening `opens`, or
/// give at the foot of a boss at an outer one, each along a wall of the length `along` up to a face across it: `on_top`
/// and `on_wall` are the lengths of each. At the depth t a chamfer has moved its wall by d = on_top · (1 − t / on_wall)
/// inwards, and between the two moved lines and the corner lies the area (d₁ d₂ + (d₁² + d₂²) cos(opens) / 2) /
/// sin(opens) besides the strips along the walls. Below the shallower chamfer the deeper one ends at the plane of the
/// other wall.
fn between_two_chamfers(opens: f64, along: f64, chamfers: [(f64, f64); 2]) -> f64 {
    let [(a1, b1), (a2, b2)] = chamfers;
    let common = b1.min(b2);
    let mixed = common * (1.0 - common * ((1.0 / b1 + 1.0 / b2) / 2.0 - common / (3.0 * b1 * b2)));
    let squares = (a1 * a1 * b1 + a2 * a2 * b2) / 3.0;
    along * (a1 * b1 + a2 * b2) / 2.0 + (a1 * a2 * mixed + squares * cos(opens) / 2.0) / sin(opens)
}

/// Two upright walls of the length `along` that meet at an edge through the origin and open there by `degrees`: of a
/// prism below z = 0 whose outline has an inner corner there, with `outer` of a boss with that corner on a plate whose
/// top is the plane z = 0. With the edges of both walls in that plane, first the one along +y. The faces at the far
/// ends of the walls stand square to them.
pub(crate) fn corner_of_two_walls(world: &mut World, degrees: u32, along: f64, outer: bool) -> (BodyId, [EdgeId; 2]) {
    let (sin, cos) = sin_cos(f64::from(degrees).to_radians());
    // The second wall runs from the origin at the angle of the opening from the first; `out` points from it into the
    // opening.
    let (end, out) = ((along * sin, along * cos), (-cos, sin));
    let body = if outer {
        // The faces at the ends of the walls meet each other up to a right angle.
        let side = along * (sin / (1.0 + cos)).min(1.0);
        let mut within = vec![(0.0, 0.0), end, (end.0 + side * out.0, end.1 + side * out.1)];
        if degrees > 90 {
            within.push((side, along));
        }
        within.push((0.0, along));
        let plate = block(world, 1, Vec3::new(-40.0, -40.0, -5.0), Vec3::new(40.0, 40.0, 0.0));
        let boss = prism_at(world, 2, &within, 0.0, 10.0);
        world.boolean(plate, &[boss], BoolOp::Unite).expect("a boss on a plate");
        plate
    } else {
        let far = 3.0 * along;
        let mut around = vec![(0.0, 0.0), (0.0, along), (-far, along), (-far, -far)];
        if degrees < 90 {
            around.push((far, -far));
        }
        around.extend([(end.0 - along * out.0, end.1 - along * out.1), end]);
        prism_at(world, 1, &around, -10.0, 10.0)
    };
    name_all(world);
    let ends = [Vec3::new(0.0, along, 0.0), Vec3::new(end.0, end.1, 0.0)];
    let edges = ends.map(|end| edge_between(world, body, Vec3::ZERO, end));
    (body, edges)
}

/// What the blends of the two edges of [`corner_of_two_walls`] with `sections` take away there, with `outer` give.
fn blended_corner(degrees: u32, along: f64, outer: bool, sections: [BlendSection; 2]) -> f64 {
    let mut world = World::new();
    let (body, edges) = corner_of_two_walls(&mut world, degrees, along, outer);
    let volume = |world: &World| {
        let measured = world.body(body).mass_properties(VOLUME_TARGET).expect("converges");
        measured.volume
    };
    let before = volume(&world);
    let chains: Vec<_> = edges
        .into_iter()
        .zip(sections.clone())
        .map(|(edge, section)| (vec![edge], Arc::new(section)))
        .collect();
    blend_sections(&mut world, body, &chains, BlendOptions::default())
        .unwrap_or_else(|failure| panic!("{degrees}°, outer {outer}, {sections:?}: {failure:?}"));
    name_all(&mut world);
    assert_eq!(
        world.deep_check(Some(body)),
        vec![],
        "{degrees}°, outer {outer}: {sections:?}"
    );
    (volume(&world) - before) * if outer { 1.0 } else { -1.0 }
}

/// The openings at which the blends of two walls are asked for, in degrees. The smaller the opening, the farther beyond
/// the corner the contact curves on the top cross: 11.4 widths at 10°.
const OPENINGS: [u32; 17] = [
    10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 170,
];

#[test]
fn chamfers_of_any_two_lengths_meet_at_a_corner_of_every_opening_in_the_material_and_in_the_air() {
    // At an inner corner of the outline of a prism the third edge is concave, and two chamfers of its top that differ
    // in their lengths on the top and on the walls meet in a mitre that passes the third edge inside the material: from
    // an opening of about 120° on it runs past the end of both contact curves of one of them there. The foot of a boss
    // with an outer corner of that angle is the same with material and air exchanged.
    const ALONG: f64 = 8.0;
    let (long, short) = (1.0, 0.7);
    for degrees in OPENINGS {
        for outer in [false, true] {
            let expected = |chamfers| between_two_chamfers(f64::from(degrees).to_radians(), ALONG, chamfers);
            let close = |got: f64, want: f64| {
                assert!(
                    (got - want).abs() < 1e-6,
                    "{degrees}°, outer {outer}: {got} against {want}"
                );
            };
            // Of the four ways to lay the lengths on the sides of both edges, two give both walls the same length.
            let ways = [[long, short], [short, long]];
            let mut got: Vec<f64> = ways
                .iter()
                .flat_map(|&first| ways.iter().map(move |&second| [first, second]))
                .map(|lengths| {
                    let sections = lengths.map(|both| BlendSection::EdgeChord(EdgeChord::Lengths(both)));
                    blended_corner(degrees, ALONG, outer, sections)
                })
                .collect();
            let (top, wall) = ((long, short), (short, long));
            let mut want = [[top, top], [wall, wall], [top, wall], [wall, top]].map(expected);
            got.sort_by(f64::total_cmp);
            want.sort_by(f64::total_cmp);
            got.into_iter().zip(want).for_each(|(got, want)| close(got, want));
            // Equal chamfers, of one width and of two.
            let equal = |width: f64| BlendSection::Chamfer(Law::Constant(width), Law::Constant(width));
            for (first, second) in [(long, long), (long, short), (short, long)] {
                close(
                    blended_corner(degrees, ALONG, outer, [equal(first), equal(second)]),
                    expected([(first, first), (second, second)]),
                );
            }
        }
    }
}

#[test]
fn rounds_of_any_two_radii_meet_at_a_corner_of_every_opening_in_the_material_and_in_the_air() {
    // At the depth z a round of radius r has moved its wall by d = r − √(r² − (r − z)²) inwards, and between the two
    // moved lines and the corner lies the area of two chamfers besides the strips along the walls
    // ([`between_two_chamfers`]), integrated here with z = s², which takes the root at z = 0 away.
    const ALONG: f64 = 8.0;
    let moved = |r: f64, z: f64| if z < r { r - sqrt(z * (2.0 * r - z)) } else { 0.0 };
    for degrees in OPENINGS {
        let (sin, cos) = sin_cos(f64::from(degrees).to_radians());
        for (first, second) in [(1.0, 1.0), (1.0, 0.7), (0.7, 1.0)] {
            let lost = |s: f64| {
                let (a, b) = (moved(first, s * s), moved(second, s * s));
                (ALONG * (a + b) + (a * b + (a * a + b * b) * cos / 2.0) / sin) * 2.0 * s
            };
            let (shallow, deep) = (f64::min(first, second), f64::max(first, second));
            let want = integral(lost, 0.0, sqrt(shallow)) + integral(lost, sqrt(shallow), sqrt(deep));
            for outer in [false, true] {
                let sections = [first, second].map(|r| BlendSection::circular(Law::Constant(r)));
                let got = blended_corner(degrees, ALONG, outer, sections);
                assert!(
                    (got - want).abs() < 1e-5,
                    "{degrees}°, outer {outer}, radii {first} and {second}: {got} against {want}"
                );
            }
        }
    }
}

/// The block 40 × 40 × 20 with a through hole of radius 5 about the vertical axis through (20, 20), whose rim at the
/// top is chamfered by `width` × `width`: the body and the chamfer, a band between the ring on the top and the ring on
/// the wall of the hole.
pub(crate) fn chamfered_hole(world: &mut World, width: f64) -> (BodyId, FaceId) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
    let tool = column(world, 2, 20.0, 20.0, 5.0, -1.0, 22.0);
    let holed = world.boolean(body, &[tool], BoolOp::Subtract).expect("a hole").bodies[0];
    let rim = ring_at(world, holed, 20.0);
    let made = chamfer(world, holed, vec![rim], width, width).expect("the chamfer of the rim");
    (holed, made.faces[0])
}

/// The ring edge of `body` at the height `z`.
pub(crate) fn ring_at(world: &World, body: BodyId, z: f64) -> EdgeId {
    world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).z - z).abs() < 1e-9)
        .map(|e| e.id())
        .expect("a ring at that height")
}

/// The volume a chamfer takes off (or adds) about an axis: Pappus for the triangle at a rim of radius `at` with the
/// legs `along` radially and `height` along the axis, whose centroid lies a third of the radial leg from the rim,
/// inward for `inward`.
fn ring_of_triangle(at: f64, along: f64, height: f64, inward: bool) -> f64 {
    let centroid = if inward { at - along / 3.0 } else { at + along / 3.0 };
    2.0 * PI * centroid * along * height / 2.0
}

#[test]
fn a_convex_edge_of_a_cube_loses_a_prism_of_the_triangle_of_its_offsets() {
    for (left, right) in [(2.0, 2.0), (1.0, 3.0)] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let result = chamfer(&mut world, body, vec![edge], left, right).expect("the chamfer succeeds");
        assert_eq!(result.faces.len(), 1);
        assert_eq!(world.body(body).faces().count(), 7);
        assert!(matches!(world.face(result.faces[0]).surface(), Surface::Plane(_)));
        assert!(
            world
                .body(body)
                .edges()
                .filter(|e| e.lane_in(result.faces[0]).is_some())
                .all(|e| !e.is_smooth()),
            "every edge of a chamfer is sharp"
        );
        assert_valid_with_volume(&mut world, body, 1000.0 - left * right / 2.0 * 10.0);
    }
}

#[test]
fn a_chamfer_across_the_whole_end_of_a_tube_has_a_hole_of_four_sides() {
    // A square tube 10 x 10 with walls 2 thick, and a plane from the far side of the top to 3 below its near side. It
    // takes the prism of the wall section up to the mean height over that section, whose centroid lies under the middle
    // of the plane.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0));
    let tool = block(&mut world, 2, Vec3::new(2.0, 2.0, -5.0), Vec3::new(8.0, 8.0, 15.0));
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the tube");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = chamfer(&mut world, body, vec![edge], 3.0, 10.0).expect("the chamfer succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 64.0 * 10.0 - 64.0 * 3.0 / 2.0);
}

#[test]
fn a_chord_ends_at_a_crease_where_a_ball_would_not() {
    // Two chamfers of 10 down and 4 across at a corner of a block leave a ridge 29.5 degrees off its vertical edge, and
    // a crease of 21.8 degrees across it on each side. A chord along the vertical edge ends at their planes, where the
    // ball of a round would reach over the crease. The solid is convex: its volume by its height over the plan.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 12.0));
    name_all(&mut world);
    let across_y = edge_between(&world, body, Vec3::new(0.0, 0.0, 12.0), Vec3::new(20.0, 0.0, 12.0));
    chamfer(&mut world, body, vec![across_y], 10.0, 4.0).expect("the chamfer along x");
    name_all(&mut world);
    let across_x = edge_between(&world, body, Vec3::new(0.0, 4.0, 12.0), Vec3::new(0.0, 20.0, 12.0));
    let first = |world: &World| {
        world
            .body(body)
            .mass_properties(LINEAR_RESOLUTION)
            .expect("converges")
            .volume
    };
    let before = first(&world);
    chamfer(&mut world, body, vec![across_x], 10.0, 4.0).expect("the chamfer along y");
    name_all(&mut world);
    let corner = edge_between(&world, body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 2.0));
    chamfer(&mut world, body, vec![corner], 1.0, 1.0).expect("the chord along the corner");
    const STEPS: u32 = 400;
    let cell = 20.0 / f64::from(STEPS);
    let mut expected = 0.0;
    for i in 0..STEPS {
        for j in 0..STEPS {
            let (x, y) = ((f64::from(i) + 0.5) * cell, (f64::from(j) + 0.5) * cell);
            if x + y >= 1.0 {
                let slope = |d: f64| 2.0 + 2.5 * d;
                expected += slope(x).min(slope(y)).min(12.0) * cell * cell;
            }
        }
    }
    let volume = first(&world);
    assert!(before > volume, "{before} and {volume}");
    assert!((volume - expected).abs() < 0.2, "{volume} against {expected}");
    name_all(&mut world);
    assert_eq!(world.deep_check(None), vec![]);
}

#[test]
fn an_oblique_edge_chamfers_with_the_contact_points_of_the_ball() {
    // A prism with a corner of 120° between its faces at (10, 0): the normals at 60°, the contact points w · tan(30°)
    // from the edge along both faces. It loses the triangle of two legs of that length at the angle of 120°.
    for w in [1.0, 2.0] {
        let mut world = World::new();
        let dx = 10.0 * cos(PI / 3.0);
        let dy = 10.0 * sin(PI / 3.0);
        let body = prism(&mut world, &[(0.0, 0.0), (10.0, 0.0), (10.0 + dx, dy), (0.0, dy)]);
        let area = 10.0 * dy + 10.0 * dy / 2.0 - 10.0 * dy / 2.0 + dx * dy / 2.0;
        let edge = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 10.0));
        chamfer(&mut world, body, vec![edge], w, w).expect("the chamfer succeeds");
        let leg = w * tan(PI / 6.0);
        let lost = leg * leg * sin(2.0 * PI / 3.0) / 2.0 * 10.0;
        assert_valid_with_volume(&mut world, body, area * 10.0 - lost);
    }
}

#[test]
fn a_concave_edge_gains_a_prism_of_the_triangle_of_its_offsets() {
    for (left, right) in [(2.0, 2.0), (1.0, 3.0)] {
        let mut world = World::new();
        let body = l_block(&mut world);
        let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
        let result = chamfer(&mut world, body, vec![edge], left, right).expect("the chamfer succeeds");
        assert_eq!(result.faces.len(), 1);
        assert_valid_with_volume(&mut world, body, 640.0 + left * right / 2.0 * 10.0);
    }
}

#[test]
fn a_concave_top_edge_ending_at_a_cap_grows_it() {
    // The top edge of the L along y = 4 from x = 4 to 10, w = 2: the chamfer runs from the far face to the face x = 4
    // behind the vertex, which grows up to it.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0));
    let result = chamfer(&mut world, body, vec![edge], 2.0, 2.0).expect("the chamfer succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 640.0 - 2.0 * 6.0);
}

#[test]
fn the_rim_of_a_rod_chamfers_to_a_cone() {
    for (left, right) in [(2.0, 2.0), (1.0, 3.0), (3.0, 1.0)] {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
        name_all(&mut world);
        let rim = ring_at(&world, body, 10.0);
        let result = chamfer(&mut world, body, vec![rim], left, right).expect("the chamfer succeeds");
        assert_eq!(result.faces.len(), 1);
        assert!(matches!(world.face(result.faces[0]).surface(), Surface::Cone(_)));
        let (radial, axial) = rim_legs(&world, result.faces[0], 10.0, 10.0);
        assert!(
            (radial - left).abs() < 1e-9 && (axial - right).abs() < 1e-9
                || (radial - right).abs() < 1e-9 && (axial - left).abs() < 1e-9
        );
        let lost = ring_of_triangle(10.0, radial, axial, true);
        assert_valid_with_volume(&mut world, body, PI * 100.0 * 10.0 - lost);
    }
}

/// The legs of the chamfer `face` of the rim of radius `rim` at the height `top`, measured: how far its rims lie from
/// the rim radially, and along the axis.
fn rim_legs(world: &World, face: pm_topology::FaceId, rim: f64, top: f64) -> (f64, f64) {
    let (mut radial, mut axial) = (0.0, 0.0);
    for lane in world.face(face).lanes() {
        let p = lane.edge().curve().eval(lane.edge().t0());
        let rho = sqrt(p.x * p.x + p.y * p.y);
        radial = larger_exact(radial, (rim - rho).abs(), "measured legs in a test");
        axial = larger_exact(axial, (top - p.z).abs(), "measured legs in a test");
    }
    (radial, axial)
}

#[test]
fn the_rim_of_a_rod_chamfered_with_its_radius_ends_in_an_apex() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let result = chamfer(&mut world, body, vec![rim], 5.0, 5.0).expect("the cone");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 3, "the bottom, the wall and the cone");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Cone(_)));
    assert_valid_with_volume(&mut world, body, PI * 25.0 * 5.0 + PI * 25.0 * 5.0 / 3.0);
}

#[test]
fn a_chamfer_wider_than_a_rod_does_not_fit() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let error = chamfer(&mut world, body, vec![rim], 6.0, 6.0).expect_err("the contact point lies beyond the axis");
    assert!(matches!(error, BlendError::NoSection(e, _) if e == rim), "{error:?}");
}

#[test]
fn the_rim_of_a_hole_chamfers_to_a_cone() {
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let result = chamfer(&mut world, body, vec![rim], 1.0, 1.0).expect("the chamfer succeeds");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Cone(_)));
    assert_valid_with_volume(
        &mut world,
        body,
        1000.0 - PI * 90.0 - ring_of_triangle(3.0, 1.0, 1.0, false),
    );
}

#[test]
fn the_foot_of_a_boss_chamfers_to_a_cone_that_adds_material() {
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, 10.0, 5.0);
    world.boolean(body, &[tool], BoolOp::Unite).expect("the boss");
    name_all(&mut world);
    let foot = ring_at(&world, body, 10.0);
    chamfer(&mut world, body, vec![foot], 1.0, 1.0).expect("the chamfer succeeds");
    assert_valid_with_volume(
        &mut world,
        body,
        1000.0 + PI * 45.0 + ring_of_triangle(3.0, 1.0, 1.0, false),
    );
}

#[test]
fn a_radial_chamfer_between_two_cones_is_a_ring_in_a_plane() {
    // A groove of a right angle turned about the axis, its bottom at the radius 6: the chord between its flanks is
    // radial, a plane ring. The flanks rise at 45° from the circle.
    let mut world = World::new();
    let body = groove_about_y(&mut world);
    let bottom = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).y - 5.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the bottom of the groove");
    let result = chamfer(&mut world, body, vec![bottom], 1.0, 1.0).expect("the chamfer succeeds");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Plane(_)));
    // The flanks of the groove: at distance 1 along each, ±1/√2 about the bottom, at the height 1/√2 above it. The
    // triangle of area 1/2 has its centroid at the radius 6, so it adds 2π · 6 · 1/2.
    assert_valid_with_volume(&mut world, body, groove_volume() + 2.0 * PI * 6.0 * 0.5);
}

/// A groove of a right angle about y with its bottom at the radius 6 and the height 5: the polygon (1, 0), (10, 0),
/// (10, 8), (9, 8), (6, 5), (3, 8), (1, 8) in the plane z = 0 turned about the y axis, its objects named.
fn groove_about_y(world: &mut World) -> BodyId {
    let points = [
        (1.0, 0.0),
        (10.0, 0.0),
        (10.0, 8.0),
        (9.0, 8.0),
        (6.0, 5.0),
        (3.0, 8.0),
        (1.0, 8.0),
    ]
    .map(|(x, y)| Vec3::new(x, y, 0.0));
    let segments = (0..points.len())
        .map(|i| segment(points[i], points[(i + 1) % points.len()], i as u32 + 1))
        .collect();
    let profile = sheet(
        world,
        &[ProfileLoop {
            segments,
            corners: points.to_vec(),
        }],
    );
    let solid = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            2.0 * PI,
            Name::numbered(None, Token::Body, 2),
            crate::sweep_tests::by_cell,
        )
        .expect("the groove");
    world.remove_body(profile);
    name_all(world);
    solid
}

/// The volume of [`groove_about_y`]: the annulus less the triangle of area 9 with its centroid at the radius 6.
fn groove_volume() -> f64 {
    PI * 99.0 * 8.0 - 2.0 * PI * 6.0 * 9.0
}

#[test]
fn one_edge_of_a_rounded_rim_chamfers_around_it_in_planes_and_cones() {
    let w = 1.0;
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let result = chamfer(&mut world, body, vec![edge], w, w).expect("the chain around the rim");
    assert_eq!(result.faces.len(), 8, "one piece per edge of the rim");
    let cones = result
        .faces
        .iter()
        .filter(|&&f| matches!(world.face(f).surface(), Surface::Cone(_)))
        .count();
    assert_eq!(cones, 4, "the arcs");
    let lost = w * w / 2.0 * 36.0 + ring_of_triangle(3.0, w, w, true);
    assert_valid_with_volume(&mut world, body, rounded_block_volume() - lost);
}

#[test]
fn two_chamfers_at_a_corner_of_a_cube_meet_in_a_mitre() {
    // Two top edges at (0, 0, 10), w = 2, the vertical edge there left sharp: the prisms overlap in
    // ∫₀^w (w − c)² dc = w³/3.
    let w: f64 = 2.0;
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
    ];
    let result = chamfer(&mut world, body, edges, w, w).expect("the mitre");
    assert_eq!(result.faces.len(), 2);
    assert_valid_with_volume(&mut world, body, 1000.0 - 2.0 * w * w / 2.0 * 10.0 + w * w * w / 3.0);
}

#[test]
fn the_four_top_edges_of_a_cube_chamfer_in_mitres() {
    for w in [2.0_f64, 4.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        let edges = vec![
            edge_between(&world, body, p(0.0, 0.0), p(10.0, 0.0)),
            edge_between(&world, body, p(10.0, 0.0), p(10.0, 10.0)),
            edge_between(&world, body, p(10.0, 10.0), p(0.0, 10.0)),
            edge_between(&world, body, p(0.0, 10.0), p(0.0, 0.0)),
        ];
        let result = chamfer(&mut world, body, edges, w, w).expect("the mitres");
        assert_eq!(result.faces.len(), 4, "w = {w}");
        assert_valid_with_volume(
            &mut world,
            body,
            1000.0 - 4.0 * w * w / 2.0 * 10.0 + 4.0 * w * w * w / 3.0,
        );
    }
}

#[test]
fn a_chamfer_over_a_plate_thinner_than_it_notches_the_far_face() {
    // A plate 1 thick with the top edge chamfered by 2: the plane leaves through the bottom. Its cross section loses
    // ∫₀¹ (2 − c) dc = 1.5, the front face is gone, and the bottom shrinks up to the chamfer.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 1.0), Vec3::new(10.0, 0.0, 1.0));
    chamfer(&mut world, body, vec![edge], 2.0, 2.0).expect("the notch");
    assert_valid_with_volume(&mut world, body, 100.0 - 1.5 * 10.0);
}

#[test]
fn a_hole_in_the_strip_of_a_chamfer_shortens_by_what_the_strip_took_of_it() {
    // The top edge along x at y = 0 chamfered by 3, its plane y + c = 3, c below the top. The hole of radius 1 at
    // (5, y0) through the cube takes 10π, but where it lies in the strip that prism has already gone:
    // inside (y0 = 1.5) the disc of area π under the height 3 − 1.5; across the contact line (y0 = 3) the half disc
    // with ∫∫ s dA = 2/3.
    let inside = PI * 1.5;
    let across_contact = 2.0 / 3.0;
    for (y0, overlap) in [(1.5, inside), (3.0, across_contact)] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let tool = column(&mut world, 2, 5.0, y0, 1.0, -1.0, 12.0);
        world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
        name_all(&mut world);
        chamfer(&mut world, body, vec![edge], 3.0, 3.0).unwrap_or_else(|e| panic!("the chamfer at y0 = {y0}: {e:?}"));
        assert_valid_with_volume(&mut world, body, 1000.0 - PI * 10.0 - 4.5 * 10.0 + overlap);
    }
}

#[test]
fn a_notch_across_an_edge_ends_each_chamfer_at_the_section_of_its_end() {
    // A hole of radius 1 about (5, 0) takes half a disc out of the edge along x at y = 0, 5π in all. Both pieces of the
    // edge chamfer by 3 and end at the vertices of the notch, x = 4 and x = 6: the wall of the hole reaches y = 1 only,
    // so no face caps their contact lines at y = 3, and each ends at its cross section there with an end face. Between
    // the two the top stays: the prisms over the lengths 4 + 4.
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 0.0, 1.0, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(4.0, 0.0, 10.0)),
        edge_between(&world, body, Vec3::new(6.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0)),
    ];
    chamfer(&mut world, body, edges, 3.0, 3.0).expect("both pieces");
    assert_valid_with_volume(&mut world, body, 1000.0 - PI * 5.0 - 4.5 * 8.0);
}

#[test]
fn a_chamfer_runs_out_nowhere() {
    // Two equal cylinders crossing: where their edges meet at the top, the walls are tangent. A chamfer has no ball to
    // run out with.
    let mut world = World::new();
    let (body, edge) = crossed_cylinders(&mut world);
    match chamfer(&mut world, body, vec![edge], 1.0, 1.0) {
        Err(BlendError::CannotRunOut(e, _)) => assert_eq!(e, edge),
        other => panic!("cannot run out, got {other:?}"),
    }
}

/// Two cylinders of radius 5 that cross at a right angle, and an edge between their walls: where it ends, on top of the
/// crossing, the walls touch.
fn crossed_cylinders(world: &mut World) -> (BodyId, EdgeId) {
    let along = |axis: Vec3, x: Vec3| Frame::new(axis * -12.0, axis, x).expect("a frame");
    let body = column_on(world, 1, along(Vec3::X, Vec3::Y), 5.0, 24.0);
    let other = column_on(world, 2, along(Vec3::Y, Vec3::Z), 5.0, 24.0);
    world.boolean(body, &[other], BoolOp::Unite).expect("the crossing");
    name_all(world);
    let edge = world
        .body(body)
        .edges()
        .find(|e| e.faces().all(|f| matches!(f.surface(), Surface::Cylinder(_))) && !e.is_ring())
        .map(|e| e.id())
        .expect("an edge between the walls");
    (body, edge)
}

/// The section of a ball of this radius with this curve.
fn ball_section(radius: f64, curve: pm_geometry::BallCurve) -> Arc<BlendSection> {
    Arc::new(BlendSection::Ball {
        size: pm_geometry::BallSize::Radius(Law::Constant(radius)),
        curve,
    })
}

#[test]
fn the_bands_of_an_arc_a_conic_and_a_curvature_continuous_section_close_in_the_point_where_their_walls_touch() {
    // The contacts of every ball of a radius come together there. The volumes are an integral of their own over the
    // planes of the cross sections, which stand across the path of the centre of the ball: an ellipse in the plane
    // between both axes. The bands are no larger than 25, and all but that of the arc are fitted.
    let allowed = 25.0 * pm_numerics::FIT_ACCURACY;
    let conic = |rho| pm_geometry::BallCurve::Conic {
        rho: Law::Constant(rho),
    };
    let curves = [
        pm_geometry::BallCurve::Arc,
        pm_geometry::BallCurve::Curvature { shape: 0.5, g3: false },
        conic(0.2),
        conic(0.5),
        conic(0.8),
    ];
    for (radius, added) in [
        (
            1.0,
            [
                1.336_309_713,
                0.796_466_957,
                2.327_655_472,
                1.104_424_708,
                0.280_799_468,
            ],
        ),
        (
            0.5,
            [
                0.336_043_453,
                0.201_668_461,
                0.584_140_887,
                0.276_941_977,
                0.066_519_618,
            ],
        ),
    ] {
        for (curve, added) in curves.iter().zip(added) {
            let mut world = World::new();
            let (body, edge) = crossed_cylinders(&mut world);
            let counts = |world: &World| {
                let body = world.body(body);
                [body.faces().count(), body.edges().count(), body.vertices().count()]
            };
            let volume = |world: &World| world.body(body).mass_properties(1e-9).expect("converges").volume;
            let (before, volume_before) = (counts(&world), volume(&world));
            let sets = [(vec![edge], ball_section(radius, curve.clone()))];
            blend_sections(&mut world, body, &sets, BlendOptions::default())
                .unwrap_or_else(|error| panic!("{curve:?} of {radius}: {error:?}"));
            let got = volume(&world) - volume_before;
            assert!(
                (got - added).abs() < allowed,
                "{curve:?} of {radius} adds {got}, not {added}"
            );
            // The edge goes, a face between two contact curves comes.
            let [faces, edges, vertices] = before;
            assert_eq!(
                counts(&world),
                [faces + 1, edges + 1, vertices],
                "{curve:?} of {radius}"
            );
            assert_valid_with_volume(&mut world, body, volume_before + added);
        }
    }
}

#[test]
fn a_curvature_continuous_round_closes_in_the_point_where_a_post_touches_the_top_it_rolls_on() {
    // A block 40 long, 30 deep and 20 high, and through it a post of radius 8 whose top line lies on the top of the
    // block, from 5 before its front to 5 behind its back. The round along the front edge of the top leaves the top
    // with the third power of the way, the post with the second one: they cut in the two arms of a cusp, whose point is
    // where the round touches the top line of the post, and each arm ends there. The smaller the round, the further its
    // arms turn on their last way into that point. What the round takes is an integral of its own over the length of
    // the edge: the area between the round and the top at x, as far as it lies above the post.
    const POST: f64 = 8.0;
    let curve = pm_geometry::BallCurve::Curvature { shape: 0.5, g3: false };
    for (radius, taken) in [
        (0.5, 1.256_890_901),
        (1.0, 4.912_092_860),
        (1.2, 7.019_715_426),
        (1.5, 10.855_352_109),
        (1.8, 15.485_782_493),
        (2.0, 19.007_129_889),
        (2.2, 22.871_410_209),
        (2.5, 29.302_898_439),
        (3.0, 41.687_839_014),
    ] {
        let mut world = World::new();
        let block = boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
        let axis = Frame::new(Vec3::new(20.0, -5.0, 20.0 - POST), Vec3::Y, Vec3::X).expect("not parallel");
        let post = boolean_tests::column_on(&mut world, 2, axis, POST, 40.0);
        let body = world.boolean(block, &[post], BoolOp::Unite).expect("the union").bodies[0];
        name_all(&mut world);
        let touch = Vec3::new(20.0, 0.0, 20.0);
        let halves =
            [Vec3::new(0.0, 0.0, 20.0), Vec3::new(40.0, 0.0, 20.0)].map(|p| edge_between(&world, body, p, touch));
        let sets = [(halves.to_vec(), ball_section(radius, curve.clone()))];
        blend_sections(&mut world, body, &sets, BlendOptions::default())
            .unwrap_or_else(|error| panic!("a ball of {radius}: {error:?}"));
        let before = 40.0 * 30.0 * 20.0 + PI * POST * POST * 10.0;
        assert_valid_with_volume(&mut world, body, before - taken);
    }
}

/// A block of 10 × 8 under the plane y = 0, 5 deep in front of the plane z = 0, and behind it 5 more whose top falls away
/// from that plane by 4 (x / 10)^`power` over its depth: ruled at every x, from the x axis to a line, a parabola
/// or a cubic. The edge on the x axis opens from nothing at the origin, by the angle with the tangent
/// 0.8 (x / 10)^`power`. The objects are named.
fn block_with_a_fading_edge(world: &mut World, power: usize) -> (BodyId, EdgeId) {
    use crate::loft::tests::{polygon, sheet};
    let (length, height, depth, drop) = (10.0, 8.0, 5.0, 4.0);
    let front = [(0.0, -height), (length, -height), (length, 0.0), (0.0, 0.0)];
    let body = {
        let base = [-depth, 0.0].map(|z| sheet(world, &[polygon(&front, z)], z, false));
        let body = lofted_through(world, &base);
        for sheet in base {
            world.remove_body(sheet);
        }
        body
    };
    let mut back = polygon(&[front[0], front[1], (length, -drop), front[3]], depth);
    // From the far end back to the origin the Bézier values of x^power, none but the first below the axis.
    let points = (0..=power)
        .map(|i| {
            let share = 1.0 - i as f64 / power as f64;
            Vec3::new(length * share, if i == 0 { -drop } else { 0.0 }, depth)
        })
        .collect();
    let top = pm_geometry::NurbsCurve::new(
        Arc::new(pm_geometry::KnotVector::clamped_uniform(power, 1).expect("a clamped basis")),
        points,
        Vec::new(),
    );
    if power > 1 {
        back.segments[2].curve = Curve::Nurbs(Arc::new(top.expect("a curve")));
        (back.segments[2].t0, back.segments[2].t1) = (0.0, 1.0);
    }
    let sections = [
        sheet(world, &[polygon(&front, 0.0)], 0.0, false),
        sheet(world, &[back], depth, false),
    ];
    let behind = lofted_through(world, &sections);
    for sheet in sections {
        world.remove_body(sheet);
    }
    world.boolean(body, &[behind], BoolOp::Unite).expect("one block");
    name_all(world);
    let edge = edge_between(world, body, Vec3::ZERO, Vec3::new(length, 0.0, 0.0));
    let gone = drop * depth * length / (2.0 * (power as f64 + 1.0));
    assert_valid_with_volume(world, body, length * height * 2.0 * depth - gone);
    (body, edge)
}

#[test]
fn a_curvature_continuous_band_closes_where_its_walls_open_linearly_or_with_the_square_of_the_way() {
    // The volumes are an integral of their own: the ball below both walls by Newton, its section in the plane across
    // the path of its centre, and the height between the walls and the band over the xz plane up to the end at x = 10.
    // The bands are no larger than 16, and the curvature-continuous one is fitted.
    let allowed = 16.0 * pm_numerics::FIT_ACCURACY;
    let curves = [
        pm_geometry::BallCurve::Arc,
        pm_geometry::BallCurve::Curvature { shape: 0.5, g3: false },
    ];
    for (power, taken) in [(1, [0.156_062, 0.087_850]), (2, [0.091_691, 0.051_623])] {
        for (curve, taken) in curves.iter().zip(taken) {
            let mut world = World::new();
            let (body, edge) = block_with_a_fading_edge(&mut world, power);
            let volume = |world: &World| world.body(body).mass_properties(1e-9).expect("converges").volume;
            let before = volume(&world);
            let sets = [(vec![edge], ball_section(2.0, curve.clone()))];
            blend_sections(&mut world, body, &sets, BlendOptions::default())
                .unwrap_or_else(|error| panic!("{curve:?}, power {power}: {error:?}"));
            let got = before - volume(&world);
            assert!(
                (got - taken).abs() < allowed,
                "{curve:?}, power {power}: takes {got}, not {taken}"
            );
            assert_valid_with_volume(&mut world, body, before - taken);
        }
    }
}

#[test]
fn a_curvature_continuous_band_does_not_close_where_its_walls_open_with_the_third_power_of_the_way() {
    let mut world = World::new();
    let (body, edge) = block_with_a_fading_edge(&mut world, 3);
    let curve = pm_geometry::BallCurve::Curvature { shape: 0.5, g3: false };
    let sets = [(vec![edge], ball_section(2.0, curve))];
    let refused = blend_sections(&mut world, body, &sets, BlendOptions::default()).map(drop);
    assert_eq!(refused, Err(BlendError::Unsupported(BlendUnsupported::RunOut(edge))));
}

#[test]
fn a_conic_whose_rho_varies_or_whose_ends_are_closed_untold_is_refused_where_its_walls_touch() {
    use pm_geometry::Sample;
    let varying = Law::linear(Sample { at: 0.0, value: 0.3 }, Sample { at: 1.0, value: 0.6 });
    for (rho, tangent_ends) in [(varying, None), (Law::Constant(0.5), Some(TangentEnds::Closed))] {
        let mut world = World::new();
        let (body, edge) = crossed_cylinders(&mut world);
        let conic = pm_geometry::BallCurve::Conic { rho };
        let sets = [(vec![edge], ball_section(1.0, conic))];
        let options = BlendOptions {
            tangent_ends,
            ..BlendOptions::default()
        };
        let refused = blend_sections(&mut world, body, &sets, options).map(drop);
        assert_eq!(refused, Err(BlendError::Unsupported(BlendUnsupported::RunOut(edge))));
    }
}

/// How the edge between two crossed cylinders that [`cylinders_cut_beside_their_touch`] leaves lies on their walls.
#[derive(Clone, Copy, Debug)]
struct LooseEdge {
    /// How far one of the walls lies above the edge.
    lifted: f64,
    /// The tolerance of the edge and of its vertices, which holds that.
    known: f64,
}

/// The angle by which the walls of [`cylinders_cut_beside_their_touch`] open at both ends of the edge.
const OPENS_AT_THE_CUT: f64 = 5e-4;

/// Two cylinders of radius 5 that cross ([`crossed_cylinders`]), cut by an upright plane beside the points (0, 0, ±5)
/// where their walls touch. The one edge between the walls that is left, concave, runs in the plane x = y from the cut
/// near the one point to the cut near the other. At the distance s from the upright axis along x the walls open by
/// √2 · s / 5 there, and s = 1.77·10⁻³ at the cut. The edge is known as `loose` says.
fn cylinders_cut_beside_their_touch(world: &mut World, loose: LooseEdge) -> (BodyId, EdgeId) {
    let (body, _) = crossed_cylinders(world);
    let s = OPENS_AT_THE_CUT * 5.0 / sqrt(2.0);
    let outline = [(s + 40.0, s - 40.0), (s - 40.0, s + 40.0), (s - 80.0, s), (s, s - 80.0)];
    let rest = prism_at(world, 3, &outline, -10.0, 20.0);
    world.boolean(body, &[rest], BoolOp::Subtract).expect("the cut");
    name_all(world);
    let on_walls = |e: &EdgeRef<'_>| e.faces().all(|f| matches!(f.surface(), Surface::Cylinder(_)));
    let edge = world.body(body).edges().find(|e| on_walls(e) && e.faces().count() == 2);
    let edge = edge.map(|e| e.id()).expect("the edge between the walls");
    let wall = world.edge(edge).faces().next().expect("a wall").id();
    let moved = world
        .face(wall)
        .surface()
        .transformed(&Transform::from_translation(Vec3::Z * loose.lifted));
    world.face_mut(wall).set_surface(moved);
    let ends: Vec<VertexId> = world.edge(edge).vertices().map(|v| v.id()).collect();
    world.edge_mut(edge).set_tol(loose.known);
    for v in ends {
        world.vertex_mut(v).set_tol(loose.known);
    }
    (body, edge)
}

#[test]
fn a_round_closes_at_ends_that_its_walls_do_not_tell_only_where_it_fails_as_they_tell() {
    // One wall lies g = 1.35·10⁻⁶ above the edge, so that the walls cross g / θ beside it where they open by θ. A
    // contact point of a ball of radius r passes the edge where r · θ² / 2 = g and lies beyond it from there to the
    // end. At r = 0.1 the band is 5·10⁻⁴ wide there, a point for the edge, and ends there. At r = 0.3 it is 9·10⁻⁴
    // wide, too much for a vertex and too little for an edge ten times as long as the edge is known: as the walls tell,
    // the round has no end. At the cut its band is only r · 5·10⁻⁴ = 1.5·10⁻⁴ wide, less than the edge is known, and
    // the round closes there.
    let loose = LooseEdge {
        lifted: 1.35e-6,
        known: 2e-4,
    };
    let rounded = |r: f64| {
        let mut world = World::new();
        let (body, edge) = cylinders_cut_beside_their_touch(&mut world, loose);
        let volume = |world: &World| {
            let measured = world.body(body).mass_properties(VOLUME_TARGET * 1000.0);
            measured.expect("converges").volume
        };
        let before = volume(&world);
        let made = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "r = {r}");
        let calls: Vec<TangentEnds> = made
            .faces
            .iter()
            .filter_map(|&f| world.face(f).blend()?.call())
            .map(|call| call.tangent_ends)
            .collect();
        let b = world.body(body);
        let counts = [b.faces().count(), b.edges().count(), b.vertices().count()];
        (calls, counts, volume(&world) - before)
    };
    // What the ball adds along the whole edge of the crossing, from touch to touch: the regions between the walls and
    // the ball in the planes across the path of its centre, integrated along that path. Beyond the cuts, where the
    // walls open by less than 5·10⁻⁴, it adds no 10⁻¹⁵.
    let added_by_the_ball = [
        (0.1, TangentEnds::Told, 0.013_504_650_930),
        (0.3, TangentEnds::Closed, 0.121_258_750_774),
    ];
    // Half the ellipse with the axes 5 and 5√2, along which the band is about r wide.
    let length = 19.2;
    for (r, way, exact) in added_by_the_ball {
        let (calls, counts, added) = rounded(r);
        assert_eq!(calls, vec![way], "r = {r}, {counts:?}");
        let fitted = FIT_ACCURACY * length * r;
        assert!((added - exact).abs() < fitted, "r = {r}: {added} against {exact}");
        // The way follows from the body and the radius alone.
        assert_eq!(rounded(r), (calls, counts, added));
    }
}

/// How one wall of [`walls_that_cross_beside_their_edge`] waves beside the end at which both walls are tangent.
#[derive(Clone, Copy, Debug)]
struct Wave {
    /// How far the wall lies off the edge right beside that end, by the distance from it.
    slope: f64,
    /// The distance from that end from which on the wall lies on the edge.
    reach: f64,
}

impl Wave {
    /// The largest distance of the wall from the edge: that of the spline of [`walls_that_cross_beside_their_edge`],
    /// 0.206 · slope · reach, rounded up.
    fn largest(self) -> f64 {
        0.21 * self.slope.abs() * self.reach
    }
}

/// The body of [`pentagons_lofted`] whose walls at x = 10 open along the edge between them by 0.02 · s at the distance
/// s from the end at which they are tangent, at the top or at the foot (`at_top`), and that edge. The wall from y = 0
/// is a fitted surface that waves beside that end, so that the walls cross 50 · slope beside the edge there. The edge is
/// known as well as it lies on both walls.
fn walls_that_cross_beside_their_edge(world: &mut World, wave: Wave, at_top: bool) -> (BodyId, EdgeId) {
    use pm_geometry::{KnotVector, Line2, NurbsSurface, PCurve};
    use pm_numerics::Vec2;
    use pm_topology::Facing;
    const HEIGHT: f64 = 10.0;
    // How far the corner between the walls lies beyond x = 10 where they open most: they open by 2 · 0.5 / 5 there.
    const BEYOND: f64 = 0.5;
    let (below, above) = if at_top { (BEYOND, 0.0) } else { (0.0, BEYOND) };
    let body = pentagons_lofted(world, 10.0 + below, 10.0 + above, 0.0);
    name_all(world);
    let corners = [Vec3::new(10.0 + below, 5.0, 0.0), Vec3::new(10.0 + above, 5.0, HEIGHT)];
    let edge = edge_between(world, body, corners[0], corners[1]);
    let wall = world
        .edge(edge)
        .faces()
        .find(|f| f.lanes().all(|l| l.start_vertex().expect("a vertex").point().y < 6.0))
        .expect("the wall from y = 0");
    // u is s and v runs along y, in the direction in which the surface looks as the wall does: to x for one that looks
    // outwards.
    let height = |s: f64| if at_top { HEIGHT - s } else { s };
    let along_y = match (wall.facing(), at_top) {
        (Facing::Outward, true) | (Facing::Inward, false) => 1.0,
        (Facing::Outward, false) | (Facing::Inward, true) => -1.0,
    };
    let inner = [0.3, 0.6, 1.0].map(|part| part * wave.reach);
    let knots = [vec![0.0; 4], inner.to_vec(), vec![HEIGHT; 4]].concat();
    // Each control value of s is the mean of three knots in a row. The second and the third are off the edge by the
    // slope, the others not.
    let values: Vec<f64> = knots[1..knots.len() - 1]
        .windows(3)
        .map(|k| k.iter().sum::<f64>() / 3.0)
        .collect();
    let sides = if along_y > 0.0 { [-1.0, 6.0] } else { [6.0, -1.0] };
    let points = values
        .iter()
        .enumerate()
        .flat_map(|(i, &s)| {
            let off = if i == 1 || i == 2 { wave.slope * s } else { 0.0 };
            sides.map(|y| Vec3::new(10.0 + (BEYOND * s / HEIGHT + off) * y / 5.0, y, height(s)))
        })
        .collect();
    let clamped = |degree, values: Vec<f64>| Arc::new(KnotVector::new(degree, values, false).expect("clamped"));
    let [from, to] = sides.map(|y| along_y * y);
    let across = clamped(1, vec![from, from, to, to]);
    let fitted = NurbsSurface::new(clamped(3, knots), across, points, vec![1.0; 2 * values.len()]).expect("regular");
    let pcurves: Vec<_> = wall
        .lanes()
        .map(|lane| {
            let at = |t: f64| {
                let p = lane.edge().curve().eval(t);
                Vec2::new(height(p.z), along_y * p.y)
            };
            (lane.id(), PCurve::Line2(Line2::new(at(0.0), at(1.0) - at(0.0))))
        })
        .collect();
    let wall = wall.id();
    world.face_mut(wall).set_surface(Surface::Nurbs(Arc::new(fitted)));
    for (lane, pcurve) in pcurves {
        world.lane_mut(lane).set_pcurve(pcurve);
    }
    let known = LINEAR_RESOLUTION.max(wave.largest());
    let ends: Vec<VertexId> = world.edge(edge).vertices().map(|v| v.id()).collect();
    world.edge_mut(edge).set_tol(known);
    for v in ends {
        world.vertex_mut(v).set_tol(known);
    }
    (body, edge)
}

#[test]
fn a_contact_curve_that_passes_its_edge_beside_an_end_the_blend_closes_itself_lies_on_both_walls_there() {
    // The walls cross 1.5·10⁻³ to 3.5·10⁻³ beside the edge at the end where they are tangent. As they tell, the round
    // has no end there, and it closes there itself. Over the last 0.04 to 0.1 its contact curve on the wall that waves
    // lies beyond the edge, by up to 4·10⁻⁵ to 10⁻⁴, more than the contact curve and the edge are known to. The walls
    // open by at most 2·10⁻³ there, so that it lies on the other wall within the linear resolution.
    //
    // By hand the ball takes the region between the walls without the wave and the surface its path covers, integrated
    // over the planes of constant height. The wave lies within the accuracy of the round.
    let cases = [
        (1.0, 3e-5, 2.0, 0.000_828_021_004),
        (2.0, 5e-5, 1.0, 0.003_312_339_437),
        (3.0, 7e-5, 1.0, 0.007_453_328_799),
    ];
    for (r, slope, reach, taken_by_hand) in cases {
        for (slope, at_top) in [(slope, true), (-slope, true), (slope, false), (-slope, false)] {
            let case = format!("r = {r}, slope {slope}, at the top: {at_top}");
            let mut world = World::new();
            let (body, edge) = walls_that_cross_beside_their_edge(&mut world, Wave { slope, reach }, at_top);
            assert_eq!(world.deep_check(Some(body)), vec![], "{case}: the body before");
            let volume = |world: &World| world.body(body).mass_properties(1e-10).expect("converges").volume;
            let before = volume(&world);
            let made = fillet(&mut world, body, &[(vec![edge], r)]).unwrap_or_else(|e| panic!("{case}: {e:?}"));
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![], "{case}");
            let call = world.face(made.faces[0]).blend().and_then(|blend| blend.call());
            assert_eq!(call.map(|call| call.tangent_ends), Some(TangentEnds::Closed), "{case}");
            // The round adds a face to 7. The edge goes, two contact curves and the edge across the round at its wide
            // end come, and two vertices take the place of the one there: 15 − 1 + 3 edges, 10 − 1 + 2 vertices.
            let b = world.body(body);
            let counts = [b.faces().count(), b.edges().count(), b.vertices().count()];
            assert_eq!(counts, [8, 17, 11], "{case}");
            // The round is 10 long and 0.2 · r wide at its wide end.
            let fitted = FIT_ACCURACY * 10.0 * 0.2 * r / 2.0;
            let taken = before - volume(&world);
            assert!(
                (taken - taken_by_hand).abs() < fitted,
                "{case}: {taken} against {taken_by_hand}"
            );
        }
    }
}

#[test]
fn a_chord_width_runs_out_nowhere() {
    // The crossing of two equal cylinders: where the walls become tangent the ball of a width grows without bound, and
    // the band keeps its width there. It has a ball, but one that does not shrink.
    let mut world = World::new();
    let (body, edge) = crossed_cylinders(&mut world);
    let width = Arc::new(BlendSection::Ball {
        size: pm_geometry::BallSize::Width(Law::Constant(1.0)),
        curve: pm_geometry::BallCurve::Arc,
    });
    match blend_sections(&mut world, body, &[(vec![edge], width)], BlendOptions::default()) {
        Err(BlendError::CannotRunOut(e, _)) => assert_eq!(e, edge),
        other => panic!("cannot run out, got {other:?}"),
    }
}

/// The loft between two pentagons 10 apart, the square of 10 with a fifth corner on its side at x = 10, y = 5: at
/// x = 12 at z = 0 and at x = `top` at z = 10, with the side edge through that corner. Along the edge the corner moves
/// linearly, and the section of every side face at a height is straight (the faces are ruled between the sides of the
/// pentagons): the faces at the edge are tangent where the corner crosses x = 10, at z = 20 / (12 − `top`), convex
/// below and concave above for `top` < 10. The objects are named.
pub(crate) fn pentagon_loft(world: &mut World, top: f64) -> (BodyId, EdgeId) {
    let body = pentagons_lofted(world, 12.0, top, 0.0);
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(12.0, 5.0, 0.0), Vec3::new(top, 5.0, 10.0));
    (body, edge)
}

/// The solid lofted through the sheets `sections`, which stay. Its objects are not named.
fn lofted_through(world: &mut World, sections: &[BodyId]) -> BodyId {
    world
        .loft(
            sections,
            crate::LoftEnds::NONE,
            None,
            &[],
            &[],
            crate::GuideInfluence::ToNextSharp,
            Name::numbered(None, Token::Body, 2),
            crate::loft::operation_tests::namer(),
        )
        .expect("a loft of two sheets")
}

/// The loft of [`pentagon_loft`] from the pentagon with the fifth corner at x = `below` at the height `z` to the one
/// with the corner at x = `above` 10 higher. Lofts whose corners move along one line lie on the same ruled surfaces,
/// so that two of them one on the other join smoothly. Its objects are not named.
pub(crate) fn pentagons_lofted(world: &mut World, below: f64, above: f64, z: f64) -> BodyId {
    pentagons_lofted_with_corners(world, (below, 5.0), (above, 5.0), z)
}

/// [`pentagons_lofted`] with the fifth corner of the lower pentagon at `below` and that of the upper one at `above`
/// (x, y): off y = 5 the body is not symmetric about that plane.
pub(crate) fn pentagons_lofted_with_corners(world: &mut World, below: (f64, f64), above: (f64, f64), z: f64) -> BodyId {
    use crate::loft::tests::{polygon, sheet};
    let pentagon = |corner: (f64, f64)| [(0.0, 0.0), (10.0, 0.0), corner, (10.0, 10.0), (0.0, 10.0)];
    let sections = [
        sheet(world, &[polygon(&pentagon(below), z)], z, false),
        sheet(world, &[polygon(&pentagon(above), z + 10.0)], z + 10.0, false),
    ];
    let body = lofted_through(world, &sections);
    for s in sections {
        world.remove_body(s);
    }
    body
}

#[test]
fn a_round_of_an_edge_whose_faces_cross_each_other_is_two_blends_that_meet_where_the_faces_are_tangent() {
    // The side edge of the loft opens convex up to z = 5 and concave above: the blend runs out at the place where the
    // faces are tangent, from both sides, as two blends of one convexity each that meet in that point.
    let mut world = World::new();
    let (body, edge) = pentagon_loft(&mut world, 8.0);
    let faces = world.body(body).faces().count();
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET)
        .expect("converges")
        .volume;
    // The opening is largest at the caps, where the corner of the pentagon is farthest from x = 10.
    let e = world.edge(edge);
    let largest = e.opening(e.t0()).abs();
    let blends = fillet(&mut world, body, &[(vec![edge], 1.0)])
        .expect("both pieces")
        .faces;
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    assert_eq!(
        world.body(body).faces().count(),
        faces + 2,
        "two blends instead of the edge"
    );
    assert_eq!(blends.len(), 2);
    let place = Vec3::new(10.0, 5.0, 5.0);
    for &f in &blends {
        assert!(
            world
                .face(f)
                .lanes()
                .any(|l| l.start_vertex().is_some_and(|v| v.point().dist(place) < 1e-6)),
            "each blend ends in the place where the faces are tangent"
        );
    }
    // Each blend takes away or adds less than the spandrel of the largest opening along the edge.
    let after = world
        .body(body)
        .mass_properties(VOLUME_TARGET)
        .expect("converges")
        .volume;
    let spandrel = tan(largest / 2.0) - largest / 2.0;
    let length = Vec3::new(12.0, 5.0, 0.0).dist(Vec3::new(8.0, 5.0, 10.0));
    assert!(
        (after - before).abs() < spandrel * length,
        "the volume changes by {}",
        after - before
    );
}

#[test]
fn rounds_of_collinear_edges_whose_side_edge_opens_above_them_meet_in_a_mitre() {
    // The fifth corner of the pentagon lies on the side x = 10 at the bottom and at x = 12 at the top: the two halves
    // of the bottom edge at x = 10 are collinear, and the edge between their side faces is smooth at the bottom only.
    let mut world = World::new();
    let body = pentagons_lofted(&mut world, 10.0, 12.0, 0.0);
    name_all(&mut world);
    let corner = Vec3::new(10.0, 5.0, 0.0);
    let halves =
        [Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0)].map(|end| edge_between(&world, body, end, corner));
    let faces = world.body(body).faces().count();
    let volume = |w: &World| w.body(body).mass_properties(VOLUME_TARGET).expect("converges").volume;
    let before = volume(&world);
    let r = 1.0;
    let blends = fillet(&mut world, body, &[(halves.to_vec(), r)])
        .expect("two rounds")
        .faces;
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    assert_eq!(blends.len(), 2, "a round per half");
    assert_eq!(
        world.body(body).faces().count(),
        faces + 2,
        "two rounds instead of the two halves"
    );
    // The body is symmetric about the plane y = 5 through the corner, and so is the mitre: each round ends there in
    // an edge from the bottom to the side edge above the corner, which ends where the mitre meets it.
    for &f in &blends {
        let in_the_plane: Vec<Vec3> = world
            .face(f)
            .lanes()
            .filter_map(|l| l.start_vertex().map(|v| v.point()))
            .filter(|p| (p.y - 5.0).abs() < 1e-6)
            .collect();
        assert_eq!(
            in_the_plane.len(),
            2,
            "the mitre of {f:?} in the plane of symmetry: {in_the_plane:?}"
        );
        assert!(
            in_the_plane.iter().any(|p| p.z.abs() < 1e-6),
            "the mitre starts on the bottom"
        );
        assert!(
            in_the_plane.iter().any(|p| p.z > r / 2.0 && p.x > 10.0),
            "the mitre ends on the side edge, which leans outwards: {in_the_plane:?}"
        );
    }
    // The side faces lean outwards towards the corner: each round takes away less than the spandrel of a right angle.
    let removed = before - volume(&world);
    let right_angle = (1.0 - PI / 4.0) * r * r * 10.0;
    assert!(
        removed > right_angle / 2.0 && removed < right_angle,
        "removed {removed}"
    );
}

/// The loft from the circle of radius 40 about the origin at z = 0 to the square of side 65 at z = 60, with the four
/// arcs of its circle: its four side edges are smooth at the circle and open towards the corners of the square.
fn circle_to_square_loft(world: &mut World) -> (BodyId, Vec<EdgeId>) {
    circle_to_rectangle_loft(world, (32.5, 32.5))
}

/// The loft from the circle of radius 40 about the origin at z = 0 to the rectangle of the half sides `half` (along x
/// and y) at z = 60, with the four arcs of its circle: its four side edges are smooth at the circle and open towards
/// the corners of the rectangle. Symmetric about its diagonals only for a square.
pub(crate) fn circle_to_rectangle_loft(world: &mut World, (hx, hy): (f64, f64)) -> (BodyId, Vec<EdgeId>) {
    use crate::loft::tests::{polygon, sheet};
    let circle = ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(
                Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                40.0,
            )),
            t0: 0.0,
            t1: 2.0 * PI,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, 1),
        }],
        corners: vec![],
    };
    let sections = [
        sheet(world, &[circle], 0.0, false),
        sheet(
            world,
            &[polygon(&[(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)], 60.0)],
            60.0,
            false,
        ),
    ];
    let body = world
        .loft(
            &sections,
            crate::LoftEnds::NONE,
            None,
            &[],
            &[],
            crate::GuideInfluence::ToNextSharp,
            Name::numbered(None, Token::Body, 2),
            crate::loft::operation_tests::namer(),
        )
        .expect("a loft from a circle to a rectangle");
    for s in sections {
        world.remove_body(s);
    }
    name_all(world);
    let arcs: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.vertices().all(|v| v.point().z.abs() < 1e-9))
        .map(|e| e.id())
        .collect();
    assert_eq!(arcs.len(), 4, "the circle in four arcs");
    (body, arcs)
}

#[test]
fn the_rounds_of_the_circle_of_a_loft_to_a_square_meet_in_four_mitres_at_small_and_large_radii() {
    // The side edges of the loft open above the circle, so that its four arcs are four rounds that meet in mitres
    // in the planes of symmetry. Each round reaches beyond its mitres, at a large radius so far that the
    // continuations of the contact curves of opposite rounds on the bottom touch each other, an eighth of a turn
    // beyond the mitres: what a contact curve meets beyond the place where its mitre begins is cut away with it and
    // bounds nothing. The same faces, edges and vertices at every radius.
    let built = |r: f64| {
        let mut world = World::new();
        let (body, arcs) = circle_to_square_loft(&mut world);
        let before = world.body(body).faces().count();
        let blends = fillet(&mut world, body, &[(arcs, r)]).expect("four rounds").faces;
        name_all(&mut world);
        assert_eq!(
            world.deep_check(Some(body)),
            vec![],
            "the full check of the body at r = {r}"
        );
        assert_eq!(blends.len(), 4, "a round per arc at r = {r}");
        let b = world.body(body);
        (b.faces().count() - before, b.edges().count(), b.vertices().count())
    };
    let small = built(5.0);
    assert_eq!(
        small,
        (4, 20, 12),
        "four rounds, each mitre from the bottom to its side edge"
    );
    assert_eq!(built(20.0), small);
    assert_eq!(built(30.0), small);
}

#[test]
fn the_rounds_of_the_circle_of_a_loft_to_a_rectangle_meet_in_mitres_that_end_beside_their_side_edges() {
    // The mitres of the four rounds of the circle of a loft to a rectangle of 60 by 56 are not symmetric: each ends
    // on its side edge beside the place where the contact curve of the larger of its two rounds ends on that edge, at
    // two of them only 0.001 to 0.003 beside it, where the rim of that round between the two places is the side edge
    // itself. Four rounds, and per side edge a vertex and an edge more than on the loft to a square.
    let built = |r: f64| {
        let mut world = World::new();
        let (body, arcs) = circle_to_rectangle_loft(&mut world, (30.0, 28.0));
        let before = world.body(body).faces().count();
        let blends = fillet(&mut world, body, &[(arcs, r)]).expect("four rounds").faces;
        name_all(&mut world);
        assert_eq!(
            world.deep_check(Some(body)),
            vec![],
            "the full check of the body at r = {r}"
        );
        assert_eq!(blends.len(), 4, "a round per arc at r = {r}");
        let b = world.body(body);
        (b.faces().count() - before, b.edges().count(), b.vertices().count())
    };
    for r in [15.0, 20.0] {
        assert_eq!(built(r), (4, 24, 16), "at r = {r}");
    }
}

#[test]
fn rounds_whose_rims_end_on_a_side_edge_within_the_largest_local_tolerance_meet_like_symmetric_ones() {
    // The loft of the test before with the upper corner moved off the plane of symmetry by `off`: the side edge leans
    // sideways, and the mitre of the two rounds ends beside it. The contact curve of each round grazes the other
    // round there, at the slight kink of the two side faces, and its place along itself is known that much worse than
    // the curve. As long as the rims end on the side edge within the largest local tolerance of each other, one vertex
    // holds the mitre and both ends, as for the symmetric loft: they are 3·10⁻⁵ mm apart at 0.005 and 3.1·10⁻⁴ mm at
    // 0.05. At 0.3 they are 1.9·10⁻³ mm apart: the band of one round reaches into that of the other, and the larger one
    // gets a cap edge of its own.
    let built = |off: f64| {
        let mut world = World::new();
        let body = pentagons_lofted_with_corners(&mut world, (10.0, 5.0), (12.0, 5.0 + off), 0.0);
        name_all(&mut world);
        let corner = Vec3::new(10.0, 5.0, 0.0);
        let halves =
            [Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0)].map(|end| edge_between(&world, body, end, corner));
        let before = world.body(body).faces().count();
        fillet(&mut world, body, &[(halves.to_vec(), 1.0)]).expect("two rounds");
        name_all(&mut world);
        assert_eq!(
            world.deep_check(Some(body)),
            vec![],
            "the full check of the body at {off}"
        );
        let b = world.body(body);
        (b.faces().count() - before, b.edges().count(), b.vertices().count())
    };
    let symmetric = built(0.0);
    assert_eq!(symmetric.0, 2, "a round per half");
    for off in [0.005, 0.05] {
        assert_eq!(built(off), symmetric, "one vertex on the side edge at {off}");
    }
    assert_eq!(
        built(0.3),
        (symmetric.0, symmetric.1 + 1, symmetric.2 + 1),
        "the mitre ends beside the side edge: a cap edge and a vertex more"
    );
}

#[test]
fn a_chamfer_below_the_minimum_size_is_too_small() {
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let tiny = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;
    let error = chamfer(&mut world, body, vec![edge], tiny, 1.0).expect_err("one offset below the minimum size");
    assert!(matches!(error, BlendError::TooSmall(e) if e == edge), "{error:?}");
}

#[test]
fn a_chamfer_wider_than_a_cube_does_not_fit_or_lose_the_body() {
    for w in [50.0, 200.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let error = chamfer(&mut world, body, vec![edge], w, w).expect_err("nothing of the cube is left");
        assert!(
            matches!(
                error,
                BlendError::NoSection(..) | BlendError::ConsumesBody(_) | BlendError::Consumed(_)
            ),
            "w = {w}: {error:?}"
        );
    }
}

#[test]
fn a_line_between_two_cylinders_chamfers_with_the_feet_of_its_centre() {
    // A lens of two arcs of radius 13 about (0, ±5): its tips at (±12, 0). A chamfer of the tip at (12, 0): the centre
    // at the offset w inside both walls, on the x axis, where |C − (0, ∓5)| = 13 − w. The contact points are the feet
    // of it on the circles, and the lens loses the triangle of the tip and the contact points plus the two circular
    // segments between the arcs and the sides of that triangle.
    let (r, h, height) = (13.0_f64, 5.0_f64, 10.0_f64);
    let w = 1.0_f64;
    let mut world = World::new();
    let arc = |cy: f64, t0: f64, t1: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, cy, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
            r,
        )),
        t0,
        t1,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let half = atan2(h, 12.0);
    let (a, b) = (Vec3::new(12.0, 0.0, 0.0), Vec3::new(-12.0, 0.0, 0.0));
    let loops = [ProfileLoop {
        segments: vec![arc(-h, half, PI - half, 1), arc(h, PI + half, 2.0 * PI - half, 2)],
        corners: vec![a, b],
    }];
    let body = extruded(&mut world, 1, 0.0, &loops, height);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(12.0, 0.0, 0.0), Vec3::new(12.0, 0.0, height));
    let lens = 2.0 * (r * r * (PI - 2.0 * half) - 12.0 * 2.0 * h) / 2.0;
    let before = world.body(body).mass_properties(1e-7).expect("converges").volume;
    assert!(
        (before - lens * height).abs() < 1e-5,
        "{before} against {}",
        lens * height
    );
    let result = chamfer(&mut world, body, vec![edge], w, w).expect("the chamfer succeeds");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Plane(_)));
    // The centre on the x axis at distance 13 − w from (0, ±5).
    let cx = sqrt((r - w) * (r - w) - h * h);
    let foot = |cy: f64| {
        let d = Vec2::new(cx, -cy).normalized().expect("off the centre");
        Vec2::new(d.x * r, cy + d.y * r)
    };
    let (p, q, tip) = (foot(h), foot(-h), Vec2::new(12.0, 0.0));
    let triangle = ((p - tip).cross(q - tip) / 2.0).abs();
    let segment = |x: Vec2, y: Vec2| {
        let theta = 2.0 * asin((x - y).length() / (2.0 * r));
        r * r / 2.0 * (theta - sin(theta))
    };
    let lost = (triangle + segment(p, tip) + segment(q, tip)) * height;
    assert_valid_with_volume(&mut world, body, lens * height - lost);
}

/// A rod of the radius `r` about the y axis, cut by the plane through the z axis that is inclined by `phi` radians
/// against the cross section of the rod: around the rim of the cut the faces turn by π/2 − `phi` up to π/2 + `phi`. The
/// body and the rim, an ellipse.
pub(crate) fn oblique_rod(world: &mut World, r: f64, phi: f64) -> (BodyId, EdgeId) {
    let half = 4.0 * r * tan(phi);
    let axis = Frame::new(Vec3::new(0.0, -half, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
    let rod = boolean_tests::column_on(world, 1, axis, r, 2.0 * half);
    let (x, y) = (2.0 * r, 2.0 * r * tan(phi));
    let above = [(-x, -y), (x, y), (x, 2.0 * half), (-x, 2.0 * half)];
    let tool = boolean_tests::prism(world, 2, &above);
    world.boolean(rod, &[tool], BoolOp::Subtract).expect("a slanted cut");
    name_all(world);
    let rim = world
        .body(rod)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Ellipse(_)))
        .expect("the rim of the cut")
        .id();
    (rod, rim)
}

/// A rod of the radius `r` about the z axis from z = 0 to `height`, halved by the plane y = 0, with the half of y > 0
/// left: the body and its edge through (r, 0, 0), from which no point of the round side lies farther than 2 r in the
/// plane across it.
pub(crate) fn halved_rod(world: &mut World, r: f64, height: f64) -> (BodyId, EdgeId) {
    let rod = column(world, 1, 0.0, 0.0, r, 0.0, height);
    let half = block(
        world,
        2,
        Vec3::new(-2.0 * r, -2.0 * r, -1.0),
        Vec3::new(2.0 * r, 0.0, height + 1.0),
    );
    world.boolean(rod, &[half], BoolOp::Subtract).expect("half a rod");
    name_all(world);
    (rod, edge_between(world, rod, Vec3::X * r, Vec3::new(r, 0.0, height)))
}

/// The rounded block of [`rounded_prism`] with every straight side of its profile `against` running opposite to the
/// walk around the outline, so that the edges of a chain around its rim run both ways. Named.
pub(crate) fn rounded_block_of_mixed_edges(world: &mut World) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let arc = |cx: f64, cy: f64, t0: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(p(cx, cy), Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
        )),
        t0,
        t1: t0 + PI / 2.0,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let against = |a: Vec3, b: Vec3, n: u32| ProfileSegment {
        direction: Direction::Against,
        ..segment(b, a, n)
    };
    let loops = [ProfileLoop {
        segments: vec![
            segment(p(3.0, 0.0), p(17.0, 0.0), 1),
            arc(17.0, 3.0, -PI / 2.0, 2),
            against(p(20.0, 3.0), p(20.0, 7.0), 3),
            arc(17.0, 7.0, 0.0, 4),
            segment(p(17.0, 10.0), p(3.0, 10.0), 5),
            arc(3.0, 7.0, PI / 2.0, 6),
            against(p(0.0, 7.0), p(0.0, 3.0), 7),
            arc(3.0, 3.0, PI, 8),
        ],
        corners: vec![
            p(3.0, 0.0),
            p(17.0, 0.0),
            p(20.0, 3.0),
            p(20.0, 7.0),
            p(17.0, 10.0),
            p(3.0, 10.0),
            p(0.0, 7.0),
            p(0.0, 3.0),
        ],
    }];
    let body = extruded(world, 1, 0.0, &loops, 10.0);
    name_all(world);
    body
}

#[test]
fn a_chamfer_keeps_its_sides_along_a_chain_of_edges_running_both_ways() {
    // `left` is the offset from the support on the left of the direction of the chain, seen from outside, and the chain
    // takes its direction from the first edge given. A walk counterclockwise from above has the top on its left, so its
    // centre lies `left` below the top: the walls keep `left`, the top keeps `right`. The first edge running clockwise
    // exchanges them, around the whole rim, whichever way the edges between run.
    let (left, right) = (1.0, 2.0);
    let sides = [
        // Along the walk, counterclockwise.
        (Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0), true),
        (Vec3::new(17.0, 10.0, 10.0), Vec3::new(3.0, 10.0, 10.0), true),
        // Against the walk: an edge whose parameter runs clockwise.
        (Vec3::new(20.0, 3.0, 10.0), Vec3::new(20.0, 7.0, 10.0), false),
        (Vec3::new(0.0, 7.0, 10.0), Vec3::new(0.0, 3.0, 10.0), false),
    ];
    for (a, b, counterclockwise) in sides {
        let mut world = World::new();
        let body = rounded_block_of_mixed_edges(&mut world);
        let edge = edge_between(&world, body, a, b);
        let result = chamfer(&mut world, body, vec![edge], left, right).expect("the chain around the rim");
        assert_eq!(result.faces.len(), 8);
        let (inset, drop) = (chain_inset_on_top(&world, body), chain_drop_on_wall(&world, body));
        let (inset_exact, drop_exact) = if counterclockwise { (right, left) } else { (left, right) };
        assert!(
            (inset - inset_exact).abs() < 1e-9 && (drop - drop_exact).abs() < 1e-9,
            "the inset {inset} and the drop {drop} from the edge {a:?}"
        );
        assert_valid_with_volume(&mut world, body, rounded_block_volume() - chain_lost(inset, drop));
    }
}

#[test]
fn a_chamfer_keeps_its_sides_over_a_kink_between_edges_that_run_against_each_other() {
    // The top rim of a prism with a kink of 3° at (10, 0), over which the body read as given goes on, though the bands
    // share no cross section there: two chains, of which the caller gave an edge of one alone. The other one has the
    // direction in which the chain came to it, whichever way its own edge runs.
    let phi = 3.0 * PI / 180.0;
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let far = p(10.0 + 10.0 * cos(phi), 10.0 * sin(phi));
    let against = |a: Vec3, b: Vec3, n: u32| ProfileSegment {
        direction: Direction::Against,
        ..segment(b, a, n)
    };
    let corners = vec![p(0.0, 0.0), p(10.0, 0.0), far, p(far.x, 20.0), p(0.0, 20.0)];
    let up = Vec3::Z * 10.0;
    // The middle of each edge of the rim and the way from it into the top.
    let sides = [
        (p(0.0, 0.0), p(10.0, 0.0), Vec3::Y),
        (p(10.0, 0.0), far, Vec3::new(-sin(phi), cos(phi), 0.0)),
    ];
    for given in 0..2 {
        let mut world = World::new();
        let segments = vec![
            segment(corners[0], corners[1], 1),
            against(corners[1], corners[2], 2),
            segment(corners[2], corners[3], 3),
            segment(corners[3], corners[4], 4),
            segment(corners[4], corners[0], 5),
        ];
        let loops = [ProfileLoop {
            segments,
            corners: corners.clone(),
        }];
        let body = extruded(&mut world, 1, 0.0, &loops, 10.0);
        name_all(&mut world);
        let edges = sides.map(|(a, b, _)| edge_between(&world, body, a + up, b + up));
        let runs = |k: usize| world.edge(edges[k]).curve().derivative(world.edge(edges[k]).t0());
        assert!(runs(0).dot(runs(1)) < 0.0, "the edges run against each other");
        let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0])));
        let options = BlendOptions {
            propagation: Propagation::BodyAsGiven,
            ..BlendOptions::default()
        };
        let result = blend_sections(&mut world, body, &[(vec![edges[given]], section)], options).expect("both edges");
        assert_eq!(result.faces.len(), 2);
        let on_a_band = |p: Vec3| {
            let on = |f: &pm_topology::FaceId| {
                let mut lanes = world.face(*f).lanes();
                lanes.any(|l| l.edge().curve().project(p, l.edge().t0(), l.edge().t1()).1 < 1e-9)
            };
            result.faces.iter().any(on)
        };
        let insets = sides.map(|(a, b, inwards)| {
            let middle = (a + b) * 0.5 + up;
            [1.0, 2.0].map(|inset| on_a_band(middle + inwards * inset))
        });
        assert_eq!(
            insets[0], insets[1],
            "the edge {given} given: the same length on the top on both sides"
        );
        assert!(insets[0][0] != insets[0][1], "one of the lengths lies on the top");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    }
}

#[test]
fn a_chamfer_keeps_its_sides_on_a_ring_and_a_concave_edge() {
    // A ring runs counterclockwise from above: the top on its left, `left` below it on the wall.
    let (left, right) = (1.0, 2.0);
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let along_z = world
        .edge(rim)
        .curve()
        .derivative(0.0)
        .cross(world.edge(rim).curve().eval(0.0))
        .z
        < 0.0;
    let result = chamfer(&mut world, body, vec![rim], left, right).expect("the ring");
    let (radial, axial) = rim_legs(&world, result.faces[0], 10.0, 10.0);
    let (radial_exact, axial_exact) = if along_z { (right, left) } else { (left, right) };
    assert!(
        (radial - radial_exact).abs() < 1e-9 && (axial - axial_exact).abs() < 1e-9,
        "{radial}, {axial}"
    );
    // The concave edge of the L at (4, 4), from z = 0 up: air towards (1, 1, 0), so the left of the direction +z, seen
    // from the air, is the face y = 4 towards +x. The centre lies `left` above y = 4, and the contact point on x = 4 at
    // y = 4 + left, the one on y = 4 at x = 4 + right. Upside down the sides exchange.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
    let up = world.edge(edge).curve().derivative(world.edge(edge).t0()).z > 0.0;
    let result = chamfer(&mut world, body, vec![edge], left, right).expect("the chamfer succeeds");
    let (along_y, along_x) = if up { (left, right) } else { (right, left) };
    let on = |p: Vec3| {
        world
            .face(result.faces[0])
            .lanes()
            .any(|l| l.edge().curve().project(p, l.edge().t0(), l.edge().t1()).1 < 1e-9)
    };
    assert!(on(Vec3::new(4.0, 4.0 + along_y, 5.0)), "the contact line on x = 4");
    assert!(on(Vec3::new(4.0 + along_x, 4.0, 5.0)), "the contact line on y = 4");
    // An open chain of one edge: along +x on the top of the cube the left is the top, with the same sign as the rim.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let along_x = world.edge(edge).curve().derivative(world.edge(edge).t0()).x > 0.0;
    let result = chamfer(&mut world, body, vec![edge], left, right).expect("the chamfer succeeds");
    let (on_top, on_wall) = if along_x { (right, left) } else { (left, right) };
    let on = |p: Vec3| {
        world
            .face(result.faces[0])
            .lanes()
            .any(|l| l.edge().curve().project(p, l.edge().t0(), l.edge().t1()).1 < 1e-9)
    };
    assert!(on(Vec3::new(5.0, on_top, 10.0)), "the contact line on the top");
    assert!(on(Vec3::new(5.0, 0.0, 10.0 - on_wall)), "the contact line on the front");
}

#[test]
fn the_contact_edges_of_a_chamfer_are_sharp_and_its_joints_smooth() {
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let result = chamfer(&mut world, body, vec![edge], 1.0, 1.0).expect("the chain around the rim");
    let is_band = |f: pm_topology::FaceId| result.faces.contains(&f);
    let (mut joints, mut contacts) = (0, 0);
    for edge in world.body(body).edges() {
        let faces: Vec<_> = edge.faces().map(|f| f.id()).collect();
        match faces.iter().filter(|&&f| is_band(f)).count() {
            2 => {
                joints += 1;
                assert!(
                    edge.is_smooth(),
                    "a joint between a plane and a cone of a tangential chain"
                );
            }
            1 => {
                contacts += 1;
                assert!(!edge.is_smooth(), "a contact edge");
            }
            _ => {}
        }
    }
    assert_eq!((joints, contacts), (8, 16));
}

#[test]
fn a_rim_chamfered_with_the_radius_of_its_arcs_ends_in_apices_on_the_top() {
    // w = 3 on the arcs of radius 3: every arc is a cone up to its apex, where the straight contact lines on the top
    // meet.
    let w = 3.0;
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let result = chamfer(&mut world, body, vec![edge], w, w).expect("the chain around the rim");
    assert_eq!(result.faces.len(), 8);
    let lost = w * w / 2.0 * 36.0 + ring_of_triangle(3.0, w, w, true);
    assert_valid_with_volume(&mut world, body, rounded_block_volume() - lost);
}

/// The volume that a chamfer all around the rim of [`rounded_block`] takes off, `on_top` far on the top and `on_wall`
/// down the wall, from its slices: at the height z below the top the slice is the rounded rectangle inset by
/// d = `on_top`·(1 − z/`on_wall`), as in [`inset_volume`], with the area (20 − 2d)·(10 − 2d) − (4 − π)·max(3 − d, 0)².
/// With s = 1 − z/`on_wall` as the variable the parts are polynomials.
fn slices_of_a_chamfer(on_top: f64, on_wall: f64) -> f64 {
    let corner = 3.0;
    let outline = 200.0 - (4.0 - PI) * corner * corner;
    // ∫ (20 − 2as)·(10 − 2as) ds over [0, 1].
    let rectangle = 200.0 - 30.0 * on_top + 4.0 * on_top * on_top / 3.0;
    // ∫ (3 − as)² ds over [0, S] where as reaches 3 (or 1).
    let end = f64::min(1.0, corner / on_top);
    let left = corner - on_top * end;
    let corners = (corner * corner * corner - left * left * left) / (3.0 * on_top);
    on_wall * (outline - rectangle + (4.0 - PI) * corners)
}

/// The rim of [`rounded_block`] chamfered all around, `on_top` far on the top and `on_wall` down the wall, both
/// measured from the edge.
fn rim_of_a_rounded_block_chamfered(on_top: f64, on_wall: f64) -> Result<(World, BodyId, usize), BlendError> {
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    // Along +x the top lies on the left.
    let along_x = world.edge(edge).curve().derivative(world.edge(edge).t0()).x > 0.0;
    let lengths = if along_x { [on_top, on_wall] } else { [on_wall, on_top] };
    let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths)));
    let result = blend_sections(&mut world, body, &[(vec![edge], section)], BlendOptions::default())?;
    Ok((world, body, result.faces.len()))
}

#[test]
fn a_rim_chamfered_wider_than_its_corner_arcs_trims_their_bands_at_the_apex() {
    // The arcs of radius 3 at the corners with more than 3 on the top: their cones run up to an apex below the top, and
    // the planes of the straight edges beside them meet each other in a mitre from there to the crossing of their
    // contact lines on the top. Checked against the inset slices, the general case, below, at and above the radius.
    let mut before = 0.0;
    for (on_top, on_wall) in [
        (2.0, 1.5),
        (2.99, 1.5),
        (3.0, 1.5),
        (3.01, 1.5),
        (3.5, 1.5),
        (4.0, 1.5),
        (4.9, 1.5),
    ] {
        let (mut world, body, faces) = rim_of_a_rounded_block_chamfered(on_top, on_wall)
            .unwrap_or_else(|e| panic!("{on_top} by {on_wall}: {e:?}"));
        assert_eq!(faces, 8, "{on_top} by {on_wall}: one piece per edge of the rim");
        if on_top > 3.0 {
            let apex = Vec3::new(3.0, 3.0, 10.0 - on_wall * (1.0 - 3.0 / on_top));
            let crossing = Vec3::new(on_top, on_top, 10.0);
            let mitre = edge_between(&world, body, apex, crossing);
            assert!(
                !world.edge(mitre).is_smooth(),
                "{on_top} by {on_wall}: the mitre is sharp"
            );
        }
        let lost = slices_of_a_chamfer(on_top, on_wall);
        assert!(lost > before, "{on_top} by {on_wall}: a larger chamfer takes more");
        before = lost;
        assert_valid_with_volume(&mut world, body, rounded_block_volume() - lost);
    }
    for (on_top, on_wall) in [(4.0, 4.0), (3.5, 6.0), (4.0, 0.5)] {
        let (mut world, body, _) = rim_of_a_rounded_block_chamfered(on_top, on_wall)
            .unwrap_or_else(|e| panic!("{on_top} by {on_wall}: {e:?}"));
        assert_valid_with_volume(
            &mut world,
            body,
            rounded_block_volume() - slices_of_a_chamfer(on_top, on_wall),
        );
    }
}

#[test]
fn a_blend_wider_than_its_corner_arcs_by_less_than_the_least_size_is_refused_as_a_fold() {
    // On an arc of radius 3 the contact point on the top runs backwards on a circle as large as the blend is wider than
    // 3. Below the least size of a feature its corners fall into one: no trim, and no limit of the size either, since
    // a blend a little wider is built again.
    let ball = |r: f64| BlendSection::circular(Law::Constant(r));
    let chamfer = |on_top: f64| BlendSection::EdgeChord(EdgeChord::Lengths([on_top, 1.5]));
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let least = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    for (beyond, trimmed) in [(0.5 * least, false), (2.0 * least, true)] {
        for section in [ball(3.0 + beyond), chamfer(3.0 + beyond)] {
            let mut world = world.clone();
            let name = format!("{section:?}");
            let result = blend_sections(
                &mut world,
                body,
                &[(vec![edge], Arc::new(section))],
                BlendOptions::default(),
            );
            match result {
                Ok(_) => assert!(trimmed, "{name}"),
                Err(BlendError::Unsupported(BlendUnsupported::Fold(arc))) => {
                    assert!(!trimmed, "{name}");
                    assert!(matches!(world.edge(arc).curve(), Curve::Circle(_)), "{name}");
                }
                Err(other) => panic!("{name}: {other:?}"),
            }
        }
    }
}

#[test]
fn a_fold_at_an_arc_that_is_no_circle_is_no_proof_that_the_blend_is_too_large() {
    // The corners are quarters of ellipses, curved with the radius 1 where they meet the short walls. A blend wider than
    // that folds there, and the chain goes on at both ends of the arc: the blends beside it would close it, so nothing
    // is proven of the size.
    let sections = [(0.9, true), (1.5, false)].into_iter().flat_map(|(size, fits)| {
        [
            (BlendSection::circular(Law::Constant(size)), fits),
            (BlendSection::EdgeChord(EdgeChord::Lengths([size, size])), fits),
        ]
    });
    for (section, fits) in sections {
        let mut world = World::new();
        let body = block_with_elliptical_corners(&mut world, (4.0, 2.0));
        let edge = edge_between(&world, body, Vec3::new(4.0, 0.0, 10.0), Vec3::new(16.0, 0.0, 10.0));
        let name = format!("{section:?}");
        let result = blend_sections(
            &mut world,
            body,
            &[(vec![edge], Arc::new(section))],
            BlendOptions::default(),
        );
        match result {
            Ok(result) => assert!(fits && result.faces.len() == 8, "{name}: {} faces", result.faces.len()),
            Err(BlendError::Unsupported(BlendUnsupported::Fold(arc))) => {
                assert!(!fits, "{name} fits");
                assert!(matches!(world.edge(arc).curve(), Curve::Ellipse(_)), "{name}");
            }
            Err(other) => panic!("{name}: {other:?}"),
        }
    }
}

/// What a blend of an edge is refused with, or that it is built.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Refusal {
    None,
    Fold,
    Limit,
}

/// What the blend of `edge` with `section` alone is refused with, in a copy of `world`.
fn refusal_of(world: &World, body: BodyId, edge: EdgeId, section: BlendSection) -> Refusal {
    let mut world = world.clone();
    let name = format!("{section:?}");
    match blend_sections(
        &mut world,
        body,
        &[(vec![edge], Arc::new(section))],
        BlendOptions::default(),
    ) {
        Ok(_) => Refusal::None,
        Err(BlendError::Unsupported(BlendUnsupported::Fold(folded))) if folded == edge => Refusal::Fold,
        Err(BlendError::NoSection(limited, stop)) if limited == edge && stop.rejection.is_none() => Refusal::Limit,
        Err(other) => panic!("{name}: {other:?}"),
    }
}

/// The chamfer of `on_top` on the left of an edge, 1 on its right.
fn chamfer_on_top(on_top: f64) -> BlendSection {
    BlendSection::EdgeChord(EdgeChord::Lengths([on_top, 1.0]))
}

#[test]
fn a_fold_is_a_limit_of_the_size_only_where_it_takes_a_face_whole() {
    // The rim of an elliptic rod is curved with radii between 10²/12 = 8.33 at its tips and 12²/10 = 14.4 along its
    // flat sides. A chamfer runs backwards where the point it reaches on the top is farther than the radius: between
    // the two it still goes forward along the flat sides, beyond 14.4 nowhere. A ball between 8.33 and 10 rolls along
    // the flat sides only, and one larger than 10 crosses the opposite side from everywhere.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let outline = [ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Ellipse(Ellipse::new(frame, 12.0, 10.0)),
            t0: 0.0,
            t1: 2.0 * PI,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, 1),
        }],
        corners: vec![],
    }];
    let rod = extruded(&mut world, 1, 0.0, &outline, 20.0);
    name_all(&mut world);
    let rim = world
        .body(rod)
        .edges()
        .find(|e| e.is_ring() && e.middle().z > 10.0)
        .expect("the upper rim")
        .id();
    let ball = |r: f64| BlendSection::circular(Law::Constant(r));
    for (section, refused) in [
        (chamfer_on_top(7.0), Refusal::None),
        (chamfer_on_top(9.0), Refusal::Fold),
        // Forward only so close to the middles of the flat sides that no knot of the band need lie there.
        (chamfer_on_top(14.39), Refusal::Fold),
        (chamfer_on_top(14.41), Refusal::Limit),
        (chamfer_on_top(20.0), Refusal::Limit),
        (ball(7.0), Refusal::None),
        (ball(9.0), Refusal::Fold),
        (ball(9.99), Refusal::Fold),
        (ball(10.01), Refusal::Limit),
        (ball(20.0), Refusal::Limit),
        // So far beyond the rod that its contacts lie beside the rim from a part of it only.
        (ball(150.0), Refusal::Limit),
    ] {
        let name = format!("{section:?}");
        assert_eq!(refusal_of(&world, rod, rim, section), refused, "{name}");
    }
    // The wall of a bore along the axis ends every cross section before it comes to its contact point on the top.
    let bore = column(&mut world, 2, 0.0, 0.0, 7.0, -1.0, 22.0);
    world.boolean(rod, &[bore], BoolOp::Subtract).expect("a bore");
    for section in [chamfer_on_top(14.41), chamfer_on_top(20.0), ball(10.01), ball(20.0)] {
        let name = format!("{section:?}");
        assert_eq!(refusal_of(&world, rod, rim, section), Refusal::Fold, "{name}");
    }
}

#[test]
fn a_fold_on_an_arc_whose_face_ends_before_the_axis_is_no_limit_of_the_size() {
    // A pocket of radius 1.5 at the corner of a block, its axis beside the block: of its floor 0.8 at most is left
    // between the arc of its wall and the corner. A chamfer of 3 on the floor runs backwards there everywhere, beyond
    // the outline of the block, which ends it.
    let mut world = World::new();
    let body = prism(&mut world, &[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
    let pocket = column(&mut world, 2, -0.5, -0.5, 1.5, 5.0, 6.0);
    world.boolean(body, &[pocket], BoolOp::Subtract).expect("a pocket");
    name_all(&mut world);
    let arc = world
        .body(body)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Circle(_)) && (e.middle().z - 5.0).abs() < 1e-9)
        .expect("the arc around the floor")
        .id();
    let mut refused = [[3.0, 1.0], [1.0, 3.0]].map(|lengths| {
        let chamfer = BlendSection::EdgeChord(EdgeChord::Lengths(lengths));
        refusal_of(&world, body, arc, chamfer)
    });
    // On one side of the arc lies the wall, up which 3 are as good as 1.
    refused.sort_by_key(|&refusal| refusal == Refusal::Fold);
    assert_eq!(refused, [Refusal::None, Refusal::Fold]);
}

#[test]
fn a_length_beyond_the_apex_of_a_cone_is_a_limit_of_the_size_only_where_the_rim_bounds_the_cone_alone() {
    // A rod of radius 3 with a tip 4 high, along which the apex is 5 away from the rim. Cut off half way up, the tip ends
    // at a flat top 2.5 away from the rim, which ends a chamfer that is longer than that.
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    for (tip, whole) in [(vec![p(0.0, 14.0)], true), (vec![p(1.5, 12.0), p(0.0, 12.0)], false)] {
        let mut world = World::new();
        let mut corners = vec![p(0.0, 0.0), p(3.0, 0.0), p(3.0, 10.0)];
        corners.extend(tip);
        let body = turned(&mut world, &corners, 2.0 * PI);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && (e.middle().y - 10.0).abs() < 1e-9)
            .expect("the rim between the rod and its tip");
        // The lane along the rim has its face on the left of it, seen from outside.
        let tip_on_the_left = rim
            .lanes()
            .any(|lane| lane.direction() == Direction::Along && matches!(lane.face().surface(), Surface::Cone(_)));
        let rim = rim.id();
        for (length, fits) in [(2.0, true), (4.9, true), (5.1, false), (20.0, false)] {
            let lengths = if tip_on_the_left { [length, 1.0] } else { [1.0, length] };
            let result = blend_sections(
                &mut world.clone(),
                body,
                &[(
                    vec![rim],
                    Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths))),
                )],
                BlendOptions::default(),
            );
            match result {
                Ok(_) => assert!(fits, "{length}, whole {whole}"),
                Err(BlendError::NoSection(edge, stop)) => {
                    assert!(!fits && edge == rim, "{length}, whole {whole}: {stop:?}");
                    assert_eq!(stop.rejection.is_none(), whole, "{length}: {stop:?}");
                }
                Err(other) => panic!("{length}, whole {whole}: {other:?}"),
            }
        }
    }
}

#[test]
fn a_fold_inside_an_arc_that_ends_at_sharp_corners_is_no_limit_of_the_size() {
    // The arc of the segment of an ellipse is its whole chain. It is curved with the radius 12²/20 = 7.2 at the middle
    // and less towards its ends: the point 7.5 inwards of the edge runs backwards around the middle and forward again
    // before both ends. The arc runs against the clock seen from above, the top on its left.
    let mut world = World::new();
    let body = ellipse_segment(&mut world, 10.0);
    let rim = world
        .body(body)
        .edges()
        .find(|e| matches!(e.curve(), Curve::Ellipse(_)) && e.middle().z > 5.0)
        .expect("the upper rim of the arc")
        .id();
    assert_eq!(refusal_of(&world, body, rim, chamfer_on_top(6.5)), Refusal::None);
    assert_eq!(refusal_of(&world, body, rim, chamfer_on_top(7.5)), Refusal::Fold);
}

/// A prism 10 high whose top rim runs from (0, 0) to (10, 0) and goes on from there at the angle `phi`, 10 long: the
/// body, the first of the two edges, and the area of its outline.
fn prism_with_a_kinked_rim(world: &mut World, phi: f64) -> (BodyId, EdgeId, f64) {
    let far = (10.0 + 10.0 * cos(phi), 10.0 * sin(phi));
    let body = prism(world, &[(0.0, 0.0), (10.0, 0.0), far, (far.0, 20.0), (0.0, 20.0)]);
    let edge = edge_between(world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    (body, edge, (far.0 * 20.0) - 10.0 * cos(phi) * far.1 / 2.0)
}

#[test]
fn a_chain_goes_on_over_a_kink_as_far_as_its_propagation_takes_it_for_tangential() {
    // The rim kinks by 3°, between the narrow kink and the wide one. The wedge a round takes has the area
    // w = (1 − π/4) r² and, about the side of the first edge, the moment M = (5/6 − π/4) r³.
    //
    // Read as given, the chain goes on along the second edge and the rounds meet in a mitre: each is shorter by
    // y · tan(φ/2) at the depth y, and the second longer by y · tan φ at the far wall, which stands at φ to it.
    // Read as rounded, the chain ends at the kink: the round runs on straight and the side beyond the kink caps it,
    // at the depth y after y / tan φ, r / tan φ = 9.54 at most, before the far wall.
    // At half of the narrow kink the chain goes on either way, and its rounds share the cross section at the kink:
    // over the lever r / cos(45°) its angle moves their cross sections apart by 6·10⁻⁴, within the largest local
    // tolerance. The volume differs from that of a mitre in the third order of the kink.
    let r = 0.5;
    let (wedge, moment) = ((1.0 - PI / 4.0) * r * r, (5.0 / 6.0 - PI / 4.0) * r * r * r);
    let over_the_kink = |phi: f64| 20.0 * wedge + (tan(phi) - 2.0 * tan(phi / 2.0)) * moment;
    let up_to_the_kink = |phi: f64| 10.0 * wedge + moment / tan(phi);
    for (degrees, propagation, goes_on) in [
        (3.0, Propagation::BodyAsGiven, true),
        (3.0, Propagation::BodyAsRounded, false),
        (0.05, Propagation::BodyAsGiven, true),
        (0.05, Propagation::BodyAsRounded, true),
    ] {
        let phi = degrees * PI / 180.0;
        let mut world = World::new();
        let (body, edge, area) = prism_with_a_kinked_rim(&mut world, phi);
        let options = BlendOptions {
            propagation,
            ..BlendOptions::default()
        };
        let result = fillet_with(&mut world, body, &[(vec![edge], r)], options).expect("the round");
        let rounds = result
            .faces
            .iter()
            .filter(|&&f| world.face(f).blend().is_some())
            .count();
        let lost = if goes_on {
            over_the_kink(phi)
        } else {
            up_to_the_kink(phi)
        };
        assert_eq!(rounds, if goes_on { 2 } else { 1 }, "{degrees}°, {propagation:?}");
        assert_valid_with_volume(&mut world, body, area * 10.0 - lost);
    }
}

#[test]
fn a_round_goes_over_an_edge_without_a_side_whichever_way_its_faces_turn() {
    // The side faces turn by 10⁻⁴ rad at the kink of the rim, outwards or inwards: over a radius of 1 the edge between
    // them has no side, whatever the sign of the angle, and the round goes over it as over a smooth one. The lost
    // volume is that of a chain over a kink.
    let r = 1.0;
    let (wedge, moment) = ((1.0 - PI / 4.0) * r * r, (5.0 / 6.0 - PI / 4.0) * r * r * r);
    for phi in [1e-4, -1e-4] {
        for chosen in [1, 2] {
            let mut world = World::new();
            let (body, edge, area) = prism_with_a_kinked_rim(&mut world, phi);
            let kink = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 10.0));
            let kink = world.edge(kink);
            assert!(!kink.is_smooth() && kink.convexity(5.0, r).is_smooth(), "{phi}");
            let far = Vec3::new(10.0 + 10.0 * cos(phi), 10.0 * sin(phi), 10.0);
            let next = edge_between(&world, body, Vec3::new(10.0, 0.0, 10.0), far);
            // Chosen alone the chain goes on by its propagation, chosen both it is the same.
            let edges = [edge, next][..chosen].to_vec();
            let result = fillet(&mut world, body, &[(edges, r)]).expect("the round");
            let rounds = result
                .faces
                .iter()
                .filter(|&&f| world.face(f).blend().is_some())
                .count();
            assert_eq!(rounds, 2, "{phi}, {chosen} chosen");
            let lost = 20.0 * wedge + (tan(phi) - 2.0 * tan(phi / 2.0)) * moment;
            assert_valid_with_volume_to(&mut world, body, area * 10.0 - lost, 1e-7);
        }
    }
}

#[test]
fn a_slight_kink_in_a_chain_of_chamfers_is_a_sharp_mitre() {
    // A top rim of two lines with a kink of 3° at (10, 0): one chain where the body is read as given, whose wide kink
    // it lies within. The planes meet in a mitre: the prism at the distance s from the edge is shorter by
    // s · tan(φ/2) at the kink, on each side, so the triangle with its centroid at s = w/3 loses
    // 2 · (w/3) · tan(φ/2) of the length of both.
    let phi = 3.0 * PI / 180.0;
    let w = 1.0;
    let mut world = World::new();
    let (body, edge, area) = prism_with_a_kinked_rim(&mut world, phi);
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(w), Law::Constant(w)));
    let options = BlendOptions {
        propagation: Propagation::BodyAsGiven,
        ..BlendOptions::default()
    };
    let result = blend_sections(&mut world, body, &[(vec![edge], section)], options).expect("the chain over the kink");
    assert_eq!(result.faces.len(), 2, "both edges by propagation");
    let ridge = world
        .face(result.faces[0])
        .lanes()
        .find(|l| l.edge().faces().any(|f| f.id() == result.faces[1]))
        .map(|l| l.edge().id())
        .expect("the bands meet");
    assert!(!world.edge(ridge).is_smooth(), "the kink stays");
    // The far wall x = const stands at φ to the second edge: inwards that prism grows by s · tan φ.
    let lost = w * w / 2.0 * (20.0 - 2.0 * (w / 3.0) * tan(phi / 2.0) + (w / 3.0) * tan(phi));
    assert_valid_with_volume(&mut world, body, area * 10.0 - lost);
}

#[test]
fn a_round_after_a_chamfer_rounds_its_sharp_contact_edge() {
    // The chamfer of the top edge by 2, then a round of r = 1 of its contact edge on the top, an edge whose normals
    // stand at 45°: it loses r²·(tan(a/2) − a/2) over the length 10.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    chamfer(&mut world, body, vec![edge], 2.0, 2.0).expect("the chamfer");
    name_all(&mut world);
    let contact = edge_between(&world, body, Vec3::new(0.0, 2.0, 10.0), Vec3::new(10.0, 2.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![contact], 1.0)]).expect("the round");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Cylinder(_)));
    let a = PI / 4.0;
    assert_valid_with_volume(&mut world, body, 1000.0 - 20.0 - (tan(a / 2.0) - a / 2.0) * 10.0);
}

#[test]
fn a_chamfer_after_a_round_ends_on_it() {
    // The round of the top edge along x with r = 1, then the chamfer of the top edge along y at x = 0 with w = 1. The
    // prism a + c ≤ 1 overlaps the spandrel of area 1 − π/4 with its centroid at c = 1 − 1/(6·(1 − π/4)): (1 − c) over
    // it is 1/6, by the same centroid.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 1.0)]).expect("the round");
    name_all(&mut world);
    let side = edge_between(&world, body, Vec3::new(0.0, 1.0, 10.0), Vec3::new(0.0, 10.0, 10.0));
    let alone = BlendOptions {
        propagation: Propagation::None,
        ..BlendOptions::default()
    };
    let mut only = world.clone();
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    blend_sections(&mut only, body, &[(vec![side], section)], alone).expect("the chamfer of the edge alone");
    let c = 1.0 - spandrel_centroid(1.0);
    let overlap = spandrel(1.0) * (1.0 - c);
    assert_valid_with_volume(&mut only, body, 1000.0 - spandrel(1.0) * 10.0 - 0.5 * 10.0 + overlap);
    // With propagation the chain goes on over the arc of the round, a cone up to its apex on the axis of the round, and
    // down the vertical edge: the prism over 9 + 9 and a quarter of the triangle turned at 2/3.
    chamfer(&mut world, body, vec![side], 1.0, 1.0).expect("the chain");
    let lost = 0.5 * 18.0 + ring_of_triangle(1.0, 1.0, 1.0, true) / 4.0;
    assert_valid_with_volume(&mut world, body, 1000.0 - spandrel(1.0) * 10.0 - lost);
}

#[test]
fn a_chamfer_whose_contact_runs_onto_an_older_round_is_not_supported_yet() {
    // The contact line changes its support to a round, across a smooth edge: a chord over no line, no folded surface.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the round");
    name_all(&mut world);
    // The vertical edge up to the end of the round, without the arc beyond it: its contact line on the front runs up to
    // the smooth edge of the round and goes on there, on a chord between a plane and a cylinder off the edge.
    let far = edge_between(&world, body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 8.0));
    let alone = BlendOptions {
        propagation: Propagation::None,
        older_rounds: OlderRounds::Keep,
        ..BlendOptions::default()
    };
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    blend_sections(&mut world, body, &[(vec![far], section)], alone).expect("the plane ends on the round");
    // The prism a + b ≤ 1 up to the round, whose depth below the top at the distance b from the front is
    // 2 − √(4 − (2 − b)²) for b < 2, integrated over b in steps fine enough for the tolerance of the volume.
    let steps = 4000;
    let mut lost = 0.0;
    for i in 0..steps {
        let b = (f64::from(i) + 0.5) / f64::from(steps);
        let depth = 2.0 - sqrt(4.0 - (2.0 - b) * (2.0 - b));
        lost += (1.0 - b) * (10.0 - depth) / f64::from(steps);
    }
    assert_valid_with_volume(&mut world, body, 1000.0 - spandrel(2.0) * 10.0 - lost);
}

#[test]
fn a_chamfer_measured_from_its_edge_goes_on_around_a_round_smaller_than_it() {
    // The upper front edge of a cube has a round of 1. The vertical edge that ends at it gets a chamfer of 3 on the side
    // x = 0 by 2 on the front, and its chain goes on over the arc of the round and along the upper edge of that side.
    // Behind the arc the contact lines of both straight edges cross on the side, and their chamfers meet in an edge from
    // there to the apex of the arc.
    let mut world = World::new();
    let body = cube(&mut world);
    let upper = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    fillet(&mut world, body, &[(vec![upper], 1.0)]).expect("the round");
    name_all(&mut world);
    let vertical = edge_between(&world, body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 9.0));
    let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([3.0, 2.0])));
    let chamfered =
        blend_sections(&mut world, body, &[(vec![vertical], section)], BlendOptions::default()).expect("the chamfer");
    assert_eq!(chamfered.faces.len(), 3);
    // At the depth x behind the side the slice of the cube keeps d = 3 · (1 − x / 2) off both edges. Its corner of the
    // radius 1 leaves out c = 1 − π/4 of the square, and c · (1 − d)² of what is left where d < 1. Over x from 0 to 2,
    // so 2/3 of the integral over d from 0 to 3, the chamfer takes away 100 − c − (10 − d)² + c · max(1 − d, 0)².
    let c = spandrel(1.0);
    let lost = 2.0 / 3.0 * (90.0 - 9.0 - 3.0 * c + c / 3.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - 10.0 * c - lost);
}

#[test]
fn a_chamfer_measured_from_its_edge_is_none_where_an_older_round_built_again_makes_it_longer() {
    // A slot rises by 0.3 along x through a block. Its wall y = 0 ends at the top z = 0 in an edge that begins where the
    // roof of the slot comes out of the top and ends where the round at the foot of the wall comes up to it: there the
    // wall has no height left, and the contact point on it lies on the round. The chamfer of 4 at 60° builds on the
    // sharp edge under the round; the round built again takes the whole wall beside it, and the face of the chamfer
    // would go on beyond its contact point until it meets the round.
    let mut world = World::new();
    let body = block(
        &mut world,
        1,
        Vec3::new(-40.0, -20.0, -30.0),
        Vec3::new(60.0, 20.0, 0.0),
    );
    let front = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("perpendicular axes");
    let corners = [(-40.0, -24.0), (40.0, 0.0), (0.0, 0.0), (-40.0, -12.0)].map(|(x, z)| Vec3::new(x, 0.0, z));
    let slot = extruded_from(&mut world, 2, front, &[polygon(&corners)], 30.0);
    let body = world.boolean(body, &[slot], BoolOp::Subtract).expect("a slot").bodies[0];
    name_all(&mut world);
    let foot = edge_between(&world, body, Vec3::new(-40.0, 0.0, -24.0), Vec3::new(40.0, 0.0, 0.0));
    fillet(&mut world, body, &[(vec![foot], 4.0)]).expect("the round at the foot of the wall");
    name_all(&mut world);
    let upper = world
        .body(body)
        .edges()
        .find(|e| {
            let on_the_wall = |p: Vec3| p.y.abs() < 1e-9 && p.z.abs() < 1e-9;
            on_the_wall(e.curve().eval(e.t0())) && on_the_wall(e.curve().eval(e.t1()))
        })
        .map(|e| e.id())
        .expect("the upper edge of the wall");
    for side in [SupportSide::Left, SupportSide::Right] {
        let chord = EdgeChord::LengthAngle {
            side,
            length: 4.0,
            angle: 60f64.to_radians(),
        };
        let chains = [(vec![upper], Arc::new(BlendSection::EdgeChord(chord)))];
        let refused = blend_sections(&mut world.clone(), body, &chains, BlendOptions::default());
        assert!(
            matches!(
                refused,
                Err(BlendError::NoSection(_, SectionStop { rejection: None, .. }) | BlendError::AngleMisses(..))
            ),
            "{side:?}: {refused:?}"
        );
    }
}

#[test]
fn a_chamfer_whose_contact_line_crosses_onto_a_round_is_not_supported_yet() {
    // The top edge along x at y = 0 up to the smooth edge of the round of the edge x = 10: without the arc beyond it,
    // its contact line on the top runs on onto the round, off the edge, where the chord has no folded surface yet.
    let mut world = World::new();
    let body = cube(&mut world);
    let far = edge_between(&world, body, Vec3::new(10.0, 0.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
    fillet(&mut world, body, &[(vec![far], 2.0)]).expect("the round");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(8.0, 0.0, 10.0));
    let alone = BlendOptions {
        propagation: Propagation::None,
        older_rounds: OlderRounds::Keep,
        ..BlendOptions::default()
    };
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    match blend_sections(&mut world, body, &[(vec![edge], section)], alone) {
        Err(BlendError::Unsupported(_)) => {}
        Ok(_) => {
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![], "valid where it builds");
        }
        Err(other) => panic!("not supported or valid, got {other:?}"),
    }
}

#[test]
fn chamfers_of_a_rib_meet_in_a_ridge_where_they_overlap() {
    // A rib 4 wide and 10 high on the x axis, both top edges by 3: their planes cross at the depth 1. Over the width
    // the deeper cut counts: ∫₀⁴ max(3 − y, y − 1) dy = 8.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 4.0, 10.0));
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, Vec3::new(0.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0)),
    ];
    chamfer(&mut world, body, edges, 3.0, 3.0).expect("the ridge");
    assert_valid_with_volume(&mut world, body, 400.0 - 8.0 * 10.0);
}

#[test]
fn chamfers_of_exactly_the_width_of_a_rib_lose_its_top_or_refuse() {
    // Both by 2: the contact lines lie on each other on the top: a roof with its ridge there, losing 2 · 2 · 2 / 2 over
    // the length 10, or a chamfer without a face between that is refused as a strip.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 4.0, 10.0));
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, Vec3::new(0.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0)),
    ];
    match chamfer(&mut world, body, edges, 2.0, 2.0) {
        Ok(_) => assert_valid_with_volume(&mut world, body, 400.0 - 4.0 * 10.0),
        Err(BlendError::Unsupported(BlendUnsupported::Strip(_))) => {}
        other => panic!("a roof or a refused strip, got {other:?}"),
    }
}

#[test]
fn a_cliff_edge_is_no_option_of_a_chamfer() {
    // Whatever the options ask, a chamfer over a plate thinner than it notches; without notches it fails.
    let build = |options: BlendOptions, name_it: bool| {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        name_all(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 1.0), Vec3::new(10.0, 0.0, 1.0));
        let bottom = edge_between(&world, body, Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0));
        let options = BlendOptions {
            cliff_edges: if name_it { vec![bottom] } else { Vec::new() },
            ..options
        };
        let section = Arc::new(BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0)));
        blend_sections(&mut world, body, &[(vec![edge], section)], options)
            .map(|_| world.body(body).mass_properties(1e-7).expect("converges").volume)
    };
    let notched = 100.0 - 1.5 * 10.0;
    let keep_or_notch = BlendOptions {
        overflow: OverflowPolicy {
            keep: true,
            ..OverflowPolicy::default()
        },
        ..BlendOptions::default()
    };
    let keeping = build(keep_or_notch, false).expect("the notch");
    assert!((keeping - notched).abs() < 1e-6, "{keeping}");
    let named = build(BlendOptions::default(), true).expect("the notch");
    assert!((named - notched).abs() < 1e-6, "{named}");
    let no_notch = BlendOptions {
        overflow: OverflowPolicy {
            notch: false,
            ..OverflowPolicy::default()
        },
        ..BlendOptions::default()
    };
    assert!(matches!(build(no_notch, false), Err(BlendError::Overflow(..))));
}

#[test]
fn a_hole_through_the_cone_of_a_chamfered_rim_shortens_by_what_the_cone_took_of_it() {
    // The rim of a rod R = 10, H = 10 by 2, its depth at the radius ρ ≥ 8 being ρ − 8. A hole of radius 0.5 about (9,
    // 0) through the rod: the wall cuts the cone along a traced curve, and the overlap of the hole and the ring is the
    // depth integrated over the disc, in steps fine enough for the tolerance of the volume.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    let tool = column(&mut world, 2, 9.0, 0.0, 0.5, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let result = chamfer(&mut world, body, vec![rim], 2.0, 2.0).expect("the chamfer");
    assert!(matches!(world.face(result.faces[0]).surface(), Surface::Cone(_)));
    let steps = 400;
    let mut overlap = 0.0;
    for i in 0..steps {
        let r = 0.5 * (f64::from(i) + 0.5) / f64::from(steps);
        for j in 0..steps {
            let a = 2.0 * PI * (f64::from(j) + 0.5) / f64::from(steps);
            let rho = sqrt((9.0 + r * cos(a)) * (9.0 + r * cos(a)) + r * sin(a) * r * sin(a));
            overlap += (rho - 8.0) * r * (0.5 / f64::from(steps)) * (2.0 * PI / f64::from(steps));
        }
    }
    let volume = PI * 1000.0 - PI * 0.25 * 10.0 - ring_of_triangle(10.0, 2.0, 2.0, true) + overlap;
    assert_valid_with_volume(&mut world, body, volume);
}

#[test]
fn a_chamfer_that_cuts_a_body_in_two_says_so() {
    // A slot from below under a roof 1 thick: the chamfer of the top edge by 7 takes all of the roof.
    let mut world = World::new();
    let body = cube(&mut world);
    let slot = block(&mut world, 2, Vec3::new(-1.0, 4.0, -1.0), Vec3::new(11.0, 6.0, 9.0));
    world.boolean(body, &[slot], BoolOp::Subtract).expect("the slot");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let error = chamfer(&mut world, body, vec![edge], 7.0, 7.0).expect_err("the body falls apart");
    assert!(
        matches!(error, BlendError::SplitsBody(_) | BlendError::Breakthrough(_)),
        "{error:?}"
    );
}

#[test]
fn chamfers_of_mixed_convexity_at_a_vertex_build_in_two_rounds() {
    // The vertex (4, 4, 10) of the L: the concave vertical edge and the two convex top edges. The concave one goes
    // first, and the top edges run over the face it left. Valid, and the volume between what the edges take alone.
    let w = 1.0;
    let mut world = World::new();
    let body = l_block(&mut world);
    let at = Vec3::new(4.0, 4.0, 10.0);
    let edges = vec![
        edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), at),
        edge_between(&world, body, at, Vec3::new(10.0, 4.0, 10.0)),
        edge_between(&world, body, at, Vec3::new(4.0, 10.0, 10.0)),
    ];
    chamfer(&mut world, body, edges, w, w).expect("two rounds");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let got = world.body(body).mass_properties(1e-7).expect("converges").volume;
    let gained = w * w / 2.0 * 10.0;
    let lost = w * w / 2.0 * 12.0;
    assert!(got > 640.0 - lost && got < 640.0 + gained, "{got}");
}

#[test]
fn a_chamfer_draws_its_steps_without_a_circle() {
    // With every step asked for: the drawings of the chord take the same way as those of the circle.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = ring_at(&world, body, 10.0);
    let (result, recording) = pm_trace::Trace::record(
        pm_trace::TraceLevel::Full,
        "Chamfer".to_string(),
        pm_trace::monotonic_clock,
        || chamfer(&mut world, body, vec![rim], 1.0, 2.0),
    );
    assert!(result.is_ok());
    assert!(
        recording.is_some_and(|r| !r.entries.is_empty()),
        "the steps are recorded"
    );
}
/// How far the rim of the top face of the rounded block lies inside its outline, on every straight side alike or the
/// side changed along the chain.
fn chain_inset_on_top(world: &World, body: BodyId) -> f64 {
    let top = world
        .body(body)
        .faces()
        .find(|f| {
            matches!(f.surface(), Surface::Plane(_))
                && f.lanes()
                    .all(|l| (l.edge().curve().eval(l.edge().t0()).z - 10.0).abs() < 1e-9)
        })
        .expect("the top");
    let insets: Vec<f64> = top
        .lanes()
        .filter(|l| matches!(l.edge().curve(), Curve::Line(_)))
        .map(|l| {
            let p = l.edge().curve().eval(l.edge().t0());
            let q = l.edge().curve().eval(l.edge().t1());
            if (p.y - q.y).abs() < 1e-9 {
                p.y.min(10.0 - p.y)
            } else {
                p.x.min(20.0 - p.x)
            }
        })
        .collect();
    assert!(
        insets.iter().all(|i| (i - insets[0]).abs() < 1e-9),
        "the side stays: {insets:?}"
    );
    insets[0]
}

/// How far the rim of the walls of the rounded block lies below its top, as [`chain_inset_on_top`].
fn chain_drop_on_wall(world: &World, body: BodyId) -> f64 {
    let bottom_up: Vec<f64> = world
        .body(body)
        .edges()
        .filter(|e| {
            let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
            matches!(e.curve(), Curve::Line(_)) && (a.z - b.z).abs() < 1e-9 && a.z > 5.0 && (a.z - 10.0).abs() > 1e-9
        })
        .map(|e| 10.0 - e.curve().eval(e.t0()).z)
        .collect();
    assert!(!bottom_up.is_empty());
    assert!(
        bottom_up.iter().all(|d| (d - bottom_up[0]).abs() < 1e-9),
        "the side stays: {bottom_up:?}"
    );
    bottom_up[0]
}

/// The volume taken off the rounded block by the chamfer with the inset `inset` on the top and the drop `drop` on its
/// walls: straight sides 36 long, and about the arcs of radius 3 the triangle turned at 3 − inset/3.
fn chain_lost(inset: f64, drop: f64) -> f64 {
    inset * drop / 2.0 * 36.0 + ring_of_triangle(3.0, inset, drop, true)
}

#[test]
fn three_chamfers_at_a_corner_of_a_cube_end_in_a_flat_triangle() {
    // In the distances a, b, c from the three faces: the bands a + b = w etc. end at the lines through (0, w, w),
    // (w, 0, w), (w, w, 0), and the triangle a + b + c = 2w closes them. Of the box of side w at the corner only the
    // tetrahedron above the triangle stays, w³/6; beyond it each edge loses its prism over 10 − w.
    for w in [2.0_f64, 1.0] {
        let mut world = World::new();
        let body = cube(&mut world);
        let corner = Vec3::new(0.0, 0.0, 10.0);
        let edges = vec![
            edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
            edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
            edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
        ];
        let result = chamfer(&mut world, body, edges, w, w).expect("the corner");
        assert_eq!(result.faces.len(), 4, "three chamfers and the corner");
        let corner_face = world.face(result.faces[3]);
        assert_eq!(corner_face.blend(), Some(&pm_topology::BlendKind::Corner));
        assert_eq!(corner_face.lanes().count(), 3, "a triangle");
        let lost = 3.0 * w * w / 2.0 * (10.0 - w) + w * w * w * 5.0 / 6.0;
        assert_valid_with_volume(&mut world, body, 1000.0 - lost);
    }
}

#[test]
fn three_chamfers_with_different_offsets_end_in_a_triangle_through_the_meetings_of_their_contact_lines() {
    // Each edge has its own chain with left 1 and right 2, seen along the direction of that edge. The solid is the cube
    // less three half spaces and a fourth through the meetings: measured by the planes themselves, whichever way the
    // sides fall. Valid, and flat at the corner.
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    let chains: Vec<_> = edges.into_iter().map(|e| (vec![e], section.clone())).collect();
    let result = blend_sections(&mut world, body, &chains, BlendOptions::default()).expect("the corner");
    assert_eq!(result.faces.len(), 4, "three chamfers and the corner");
    assert!(
        world.face(result.faces[3]).lanes().count() == 3
            && matches!(world.face(result.faces[3]).surface(), Surface::Plane(_))
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    // Its corners lie on the faces of the cube, where the contact lines meet: no apex is left inside.
    for lane in world.face(result.faces[3]).lanes() {
        let p = lane.edge().curve().eval(lane.edge().t0());
        assert!(
            p.x.abs() < 1e-9 || p.y.abs() < 1e-9 || (p.z - 10.0).abs() < 1e-9,
            "a corner on a face of the cube: {p:?}"
        );
    }
}

#[test]
fn the_mitre_is_still_asked_for_explicitly_at_three_chamfers() {
    // The solid of the three half spaces a + b ≥ w, b + c ≥ w, a + c ≥ w in the corner: by the inclusion and exclusion
    // of the three prisms, 3·w²/2·10 − 3·w³/3 + (the part in all three, whose volume is w³/4).
    let w: f64 = 2.0;
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(w), Law::Constant(w)));
    let options = BlendOptions {
        corner: Some(crate::CornerStyle::Mitre),
        ..BlendOptions::default()
    };
    let result = blend_sections(&mut world, body, &[(edges, section)], options).expect("the mitre");
    assert_eq!(result.faces.len(), 3, "no corner face");
    let lost = 3.0 * w * w / 2.0 * 10.0 - w * w * w + w * w * w / 4.0;
    assert_valid_with_volume(&mut world, body, 1000.0 - lost);
}

#[test]
fn the_new_faces_of_a_chamfer_tessellate_around_their_apex_and_their_ring() {
    // The apex of a rod, the plane ring of a groove and the triangle of a corner: each mesh encloses the volume of the
    // body.
    let mut world = World::new();
    let rod = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = ring_at(&world, rod, 10.0);
    chamfer(&mut world, rod, vec![rim], 5.0, 5.0).expect("the cone");
    crate::tests::assert_mesh_encloses(&world, rod, PI * 25.0 * 5.0 + PI * 25.0 * 5.0 / 3.0);

    let mut world = World::new();
    let groove = groove_about_y(&mut world);
    let bottom = world
        .body(groove)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).y - 5.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the bottom of the groove");
    chamfer(&mut world, groove, vec![bottom], 1.0, 1.0).expect("the ring");
    crate::tests::assert_mesh_encloses(&world, groove, groove_volume() + 2.0 * PI * 6.0 * 0.5);

    let w: f64 = 2.0;
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    chamfer(&mut world, body, edges, w, w).expect("the corner");
    let lost = 3.0 * w * w / 2.0 * (10.0 - w) + w * w * w * 5.0 / 6.0;
    crate::tests::assert_mesh_encloses(&world, body, 1000.0 - lost);
}

#[test]
fn three_chamfers_of_a_concave_corner_end_in_a_flat_triangle_too() {
    // The inner corner of a box with a cavity: the three edges at the corner of a pocket in the cube, all concave. In
    // the air the same solid as at a convex corner, which the chamfer adds to the material: 3·w²/2·(4 − w) + 5w³/6
    // inside the pocket of 4 by 4 by 4.
    let w: f64 = 1.0;
    let mut world = World::new();
    let body = cube(&mut world);
    let pocket = block(&mut world, 2, Vec3::new(3.0, 3.0, 6.0), Vec3::new(7.0, 7.0, 11.0));
    world.boolean(body, &[pocket], BoolOp::Subtract).expect("the pocket");
    name_all(&mut world);
    let corner = Vec3::new(3.0, 3.0, 6.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(7.0, 3.0, 6.0)),
        edge_between(&world, body, corner, Vec3::new(3.0, 7.0, 6.0)),
        edge_between(&world, body, corner, Vec3::new(3.0, 3.0, 10.0)),
    ];
    let result = chamfer(&mut world, body, edges, w, w).expect("the corner");
    assert_eq!(result.faces.len(), 4, "three chamfers and the corner");
    let added = 3.0 * w * w / 2.0 * (4.0 - w) + w * w * w * 5.0 / 6.0;
    assert_valid_with_volume(&mut world, body, 1000.0 - 4.0 * 4.0 * 4.0 + added);
}

#[test]
fn three_chamfers_at_a_corner_on_a_cone_stay_on_the_sheet_of_its_loop() {
    // A rod of R = 5 with a flat at x = -3, its arc across the seam of its circle. Its top rim and the two vertical
    // edges of the flat meet in corners of a cone and two planes, whose cut runs along a generator of the cone.
    let (radius, flat, height) = (5.0_f64, -3.0_f64, 10.0_f64);
    let half = atan2(4.0, flat);
    let (a, b) = (Vec3::new(flat, 4.0, 0.0), Vec3::new(flat, -4.0, 0.0));
    let loops = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(
                    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
                    radius,
                )),
                t0: -half,
                t1: half,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(a, b, 2),
        ],
        corners: vec![b, a],
    }];
    let mut world = World::new();
    let body = extruded(&mut world, 1, 0.0, &loops, height);
    name_all(&mut world);
    let top = |p: Vec3| Vec3::new(p.x, p.y, height);
    // The arc and the line of the top rim have the same ends.
    let mut edges: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| {
            (e.curve().eval(e.t0()).z - height).abs() < 1e-9 && (e.curve().eval(e.t1()).z - height).abs() < 1e-9
        })
        .map(|e| e.id())
        .collect();
    assert_eq!(edges.len(), 2, "the arc and the line of the top rim");
    edges.push(edge_between(&world, body, a, top(a)));
    edges.push(edge_between(&world, body, b, top(b)));
    let full = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let result = chamfer(&mut world, body, edges, 1.0, 1.0).expect("the corners");
    assert_eq!(result.faces.len(), 6, "four bands and two triangles");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let left = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    assert!(left < full);
}

/// A block of 60 by 40 by 100 with the rim of its top chamfered by 5, its edges at the corner (60, 40) rounded as the
/// array says, each with r = 5: the sharp edge below the corner and the mitre between the two bands above it. Returns
/// the volume the rounds take off.
fn lost_to_rounds_at_a_vertex_of_four_edges(sharp_edge: bool, mitre: bool) -> f64 {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 100.0));
    name_all(&mut world);
    let top = |x: f64, y: f64| Vec3::new(x, y, 100.0);
    let rim = [
        edge_between(&world, body, top(0.0, 0.0), top(60.0, 0.0)),
        edge_between(&world, body, top(60.0, 0.0), top(60.0, 40.0)),
        edge_between(&world, body, top(60.0, 40.0), top(0.0, 40.0)),
        edge_between(&world, body, top(0.0, 40.0), top(0.0, 0.0)),
    ];
    chamfer(&mut world, body, rim.to_vec(), 5.0, 5.0).expect("the chamfer of the rim");
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let vertex = Vec3::new(60.0, 40.0, 95.0);
    let mut chains = Vec::new();
    if sharp_edge {
        let edge = edge_between(&world, body, Vec3::new(60.0, 40.0, 0.0), vertex);
        chains.push((vec![edge], 5.0));
    }
    if mitre {
        let edge = edge_between(&world, body, Vec3::new(55.0, 35.0, 100.0), vertex);
        chains.push((vec![edge], 5.0));
    }
    fillet(&mut world, body, &chains).expect("the rounds");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let after = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    before - after
}

#[test]
fn rounds_of_two_edges_opposite_each_other_at_a_vertex_of_four_meet_at_their_common_tip() {
    // The two rounds take off what each takes off alone, less what both take: the tip of the corner between the bands,
    // which lies within the ball of the sharp edge and beyond the contact curves of the mitre.
    let sharp_edge = lost_to_rounds_at_a_vertex_of_four_edges(true, false);
    let mitre = lost_to_rounds_at_a_vertex_of_four_edges(false, true);
    let both = lost_to_rounds_at_a_vertex_of_four_edges(true, true);
    assert!(
        both < sharp_edge + mitre,
        "the rounds overlap at the tip: {both} of {sharp_edge} and {mitre}"
    );
    assert!(
        both > sharp_edge.max(mitre),
        "each takes something off the other leaves: {both}"
    );
}

/// A plate with a boss of radius 20 on it, the top rim of the boss rounded with r = 3, and a rib from the wall of the
/// boss outwards, 6 wide and lower than where that round begins. Returns the body with the edges of the rib against the
/// boss and the rest of the foot of the boss.
fn boss_with_a_rib(world: &mut World) -> (BodyId, [EdgeId; 3]) {
    let body = block(world, 1, Vec3::new(-40.0, -40.0, 0.0), Vec3::new(70.0, 40.0, 10.0));
    let boss = column(world, 2, 0.0, 0.0, 20.0, 10.0, 40.0);
    world.boolean(body, &[boss], BoolOp::Unite).expect("the boss");
    name_all(world);
    let rim = ring_at(world, body, 50.0);
    fillet(world, body, &[(vec![rim], 3.0)]).expect("the round of the top of the boss");
    let rib = block(world, 3, Vec3::new(10.0, -3.0, 10.0), Vec3::new(60.0, 3.0, 45.0));
    world.boolean(body, &[rib], BoolOp::Unite).expect("the rib");
    name_all(world);
    let foot_x = sqrt(20.0 * 20.0 - 3.0 * 3.0);
    let up = |y: f64| edge_between(world, body, Vec3::new(foot_x, y, 10.0), Vec3::new(foot_x, y, 45.0));
    let foot = edge_between(world, body, Vec3::new(foot_x, -3.0, 10.0), Vec3::new(foot_x, 3.0, 10.0));
    (body, [up(-3.0), up(3.0), foot])
}

#[test]
fn rounds_of_a_rib_against_a_boss_end_at_the_top_of_the_rib_below_the_round_of_the_boss() {
    // The contact curve of each edge of the rib on the boss meets that of the foot far below the top of the rib, and
    // the contact curve of the foot leaves the boss across the edge of the rib and comes back beyond it, where it meets
    // the contact curve of the other edge. The top of the rib caps the edges of the rib before they reach the round of
    // the top of the boss. The rounds add material: less than the box around each of them holds.
    let mut world = World::new();
    let (body, [a, b, foot]) = boss_with_a_rib(&mut world);
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let r = 5.0;
    fillet(&mut world, body, &[(vec![a], r), (vec![b], r), (vec![foot], r)]).expect("the rounds");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let after = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let along_the_foot = 2.0 * PI * 25.0 * spandrel(r);
    let along_the_rib = 2.0 * 35.0 * spandrel(r);
    assert!(after > before, "the rounds add material: {before} to {after}");
    assert!(
        after - before < along_the_foot + along_the_rib,
        "{} added",
        after - before
    );
}

#[test]
fn rounds_of_both_rims_of_an_annulus_as_wide_as_twice_the_radius_share_a_contact_circle() {
    let (inner, outer, height, r) = (5.0, 9.0, 6.0, 2.0);
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, outer, 0.0, height);
    let bore = column(&mut world, 2, 0.0, 0.0, inner, -1.0, height + 2.0);
    world.boolean(body, &[bore], BoolOp::Subtract).expect("the bore");
    name_all(&mut world);
    let rims: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.is_ring())
        .map(|e| e.id())
        .collect();
    assert_eq!(rims.len(), 4, "two rims of each circle");
    let chains: Vec<(Vec<EdgeId>, f64)> = rims.into_iter().map(|e| (vec![e], r)).collect();
    fillet(&mut world, body, &chains).expect("the full rounds of both end faces");
    // Pappus for the section, a rectangle with four corners rounded, symmetric about the middle radius.
    let width = outer - inner;
    let section = width * height - (4.0 - PI) * r * r;
    assert_valid_with_volume(&mut world, body, 2.0 * PI * (inner + outer) / 2.0 * section);
}

/// A block of 40 by 30 by 20 with its top edge along x at y = 30 rounded with r, then the vertical edge at (40, 30),
/// which runs tangentially on over the end of that round on the face x = 40.
fn second_round_over_the_end_of_an_older_one(r: f64) -> (World, BodyId, Result<BlendResult, BlendError>) {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, 20.0));
    name_all(&mut world);
    let top = edge_between(&world, body, Vec3::new(0.0, 30.0, 20.0), Vec3::new(40.0, 30.0, 20.0));
    fillet(&mut world, body, &[(vec![top], r)]).expect("the older round");
    name_all(&mut world);
    let vertical = edge_between(
        &world,
        body,
        Vec3::new(40.0, 30.0, 0.0),
        Vec3::new(40.0, 30.0, 20.0 - r),
    );
    let result = fillet(&mut world, body, &[(vec![vertical], r)]);
    (world, body, result)
}

/// The vertical edge continues tangentially over the arc of the older round into the top edge at x = 40, so the chain
/// rounds that edge too. The result is the corner of a block with three rounded edges meeting in an octant of a ball:
/// each edge takes the spandrel over its length outside the corner cube (35, 15 and 25), the cube of side r loses all
/// but the octant, r^3 * (1 - pi / 6).
#[test]
fn a_round_over_the_end_of_an_older_round_of_its_radius_ends_in_a_sphere() {
    let r = 5.0;
    let (mut world, body, result) = second_round_over_the_end_of_an_older_one(r);
    result.expect("the second round");
    let removed = (35.0 + 15.0 + 25.0) * spandrel(r) + r * r * r * (1.0 - std::f64::consts::PI / 6.0);
    assert_valid_with_volume(&mut world, body, 40.0 * 30.0 * 20.0 - removed);
}

/// The outline of a prism with a corner of an interior angle other than a right one at (46, 30): the wall along x ends
/// at the wall x = 0 and the slanted wall at the wall from (40, 0) to (0, 8), both across them, so that their rounds
/// run out in whole cross sections.
const SLANTED_OUTLINE: [(f64, f64); 4] = [(0.0, 8.0), (40.0, 0.0), (46.0, 30.0), (0.0, 30.0)];

/// The area of [`SLANTED_OUTLINE`], by the shoelace formula.
fn slanted_outline_area() -> f64 {
    let c = SLANTED_OUTLINE;
    (0..c.len())
        .map(|i| c[i].0 * c[(i + 1) % c.len()].1 - c[(i + 1) % c.len()].0 * c[i].1)
        .sum::<f64>()
        / 2.0
}

/// What the rounds of `r` of a top rim corner of [`SLANTED_OUTLINE`] take away, for the two top edges at the corner
/// and, `side` long, the vertical edge below it. The vertical edge has the interior angle α, both top edges a right
/// one. The centre of the ball lies d = r / tan(α/2) along each top edge from the corner and r below the top. Per edge
/// the removed cross section over its length beyond the section through the centre; in the corner the solid over the
/// kite of area r · d in the top, r high, less what the ball keeps of it: the sector over the spherical triangle of the
/// outward normals, of solid angle π − α.
fn removed_at_slanted_corner(r: f64, side: f64) -> f64 {
    let (corner, to_x, to_slant) = (
        Vec3::new(46.0, 30.0, 0.0),
        Vec3::new(0.0, 30.0, 0.0),
        Vec3::new(40.0, 0.0, 0.0),
    );
    let (along_x, along_slant) = (to_x - corner, to_slant - corner);
    let opening = acos(along_x.dot(along_slant) / (along_x.length() * along_slant.length()));
    let d = r / tan(opening / 2.0);
    let at_side = r * r * (1.0 / tan(opening / 2.0) - (PI - opening) / 2.0);
    let kite = r * r * d - (PI - opening) * r * r * r / 3.0;
    spandrel(r) * (along_x.length() + along_slant.length() - 2.0 * d) + at_side * (side - r) + kite
}

/// The edge of `body` through `p`.
fn edge_through(world: &World, body: BodyId, p: Vec3) -> EdgeId {
    world
        .body(body)
        .edges()
        .find(|e| classify(e.curve().project(p, e.t0(), e.t1()).1, LINEAR_RESOLUTION) == Comparison::Within)
        .unwrap_or_else(|| panic!("an edge through {p:?}"))
        .id()
}

/// The prism of [`SLANTED_OUTLINE`] with the rounds of `r` through the points of `steps` in their order, each step one
/// blend, its result and the number of spheres at the end.
fn slanted_corner_in_steps(height: f64, r: f64, steps: &[&[Vec3]]) -> (World, BodyId, usize) {
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &SLANTED_OUTLINE, 0.0, height);
    name_all(&mut world);
    for step in steps {
        let edges: Vec<EdgeId> = step.iter().map(|&p| edge_through(&world, body, p)).collect();
        fillet(&mut world, body, &[(edges, r)]).unwrap_or_else(|e| panic!("the round through {step:?}: {e:?}"));
        name_all(&mut world);
    }
    let spheres = world
        .body(body)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
        .count();
    (world, body, spheres)
}

/// The three rounds of a slanted corner in every order. Where the last chain runs on over older rounds, its ball stands
/// still on them over the edges there; the result is the sphere of all three in one blend, the general case.
#[test]
fn rounds_of_a_slanted_corner_give_one_shape_whichever_went_first() {
    let (r, height) = (5.0, 20.0);
    let (x, slant, side) = (
        Vec3::new(10.0, 30.0, height),
        Vec3::new(43.0, 15.0, height),
        Vec3::new(46.0, 30.0, 5.0),
    );
    let orders: [&[&[Vec3]]; 7] = [
        &[&[x, slant, side]],
        &[&[x], &[side]],
        &[&[slant], &[side]],
        &[&[x], &[slant]],
        &[&[side], &[x]],
        &[&[x, slant], &[side]],
        &[&[x, side], &[slant]],
    ];
    let value = slanted_outline_area() * height - removed_at_slanted_corner(r, height);
    for (n, steps) in orders.iter().enumerate() {
        let (mut world, body, spheres) = slanted_corner_in_steps(height, r, steps);
        assert_eq!(
            spheres, 1,
            "order {n}: one sphere about the ball that touches all three faces"
        );
        assert_valid_with_volume(&mut world, body, value);
    }
}

/// The semi-axes of the ellipse of [`ellipse_segment`], along x and y.
const SEGMENT_AXES: (f64, f64) = (20.0, 12.0);

/// The parameters on that ellipse of the ends of the chord of [`ellipse_segment`], from below to above: the chord leans,
/// and the corners at its ends are oblique and differ.
const SEGMENT_ENDS: (f64, f64) = (-1.1, 1.4);

/// The point of the ellipse of [`ellipse_segment`] at the parameter `t`, at the height `z`.
fn on_the_segment(t: f64, z: f64) -> Vec3 {
    let (s, c) = sin_cos(t);
    Vec3::new(SEGMENT_AXES.0 * c, SEGMENT_AXES.1 * s, z)
}

/// A segment of an ellipse, cut off by a chord, extruded `height` high from z = 0: the rim of its arc is no line and no
/// circle, and neither is the path of a ball along it.
fn ellipse_segment(world: &mut World, height: f64) -> BodyId {
    let (from, to) = SEGMENT_ENDS;
    let ends = [on_the_segment(from, 0.0), on_the_segment(to, 0.0)];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let outline = [ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Ellipse(Ellipse::new(frame, SEGMENT_AXES.0, SEGMENT_AXES.1)),
                t0: from,
                t1: to,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            },
            segment(ends[1], ends[0], 2),
        ],
        corners: ends.to_vec(),
    }];
    let body = extruded(world, 1, 0.0, &outline, height);
    name_all(world);
    body
}

/// The volume of [`ellipse_segment`] with the rounds of `r` at its upper rim and its upright edges. The ball along the
/// rim runs on the core, the outline moved in by r: the slice at the depth t < r below the top is the core moved out by
/// ρ = √(r² − (r − t)²) with round corners, of the area A + P·ρ + π·ρ² (Steiner), and below r the core moved out by r.
/// Over the depth r the mean of ρ is π·r/4 and that of ρ² is 2·r²/3. The core is bounded by the parallel curve
/// Q(t) = P(t) − r·N(t) of the ellipse between its crossings with the chord moved in, of the speed w − r·a·b/w² for the
/// speed w of the ellipse, and its area is half the integral of Q × Q′, closed by the chord.
fn volume_of_the_rounded_segment(height: f64, r: f64) -> f64 {
    let (a, b) = SEGMENT_AXES;
    let speed = |t: f64| {
        let (s, c) = sin_cos(t);
        sqrt(a * a * s * s + b * b * c * c)
    };
    let parallel = |t: f64| {
        let (s, c) = sin_cos(t);
        on_the_segment(t, 0.0) - Vec3::new(b * c, a * s, 0.0) * (r / speed(t))
    };
    let (from, to) = SEGMENT_ENDS;
    let (below, above) = (on_the_segment(from, 0.0), on_the_segment(to, 0.0));
    // Into the segment, to the right of the way up the chord.
    let inward = (above - below).cross(Vec3::Z).normalized().expect("a chord");
    let crossing = |outside: f64| {
        let (mut out, mut inside) = (outside, (from + to) / 2.0);
        for _ in 0..100 {
            let middle = (out + inside) / 2.0;
            if (parallel(middle) - below).dot(inward) < r {
                out = middle;
            } else {
                inside = middle;
            }
        }
        (out + inside) / 2.0
    };
    let (t0, t1) = (crossing(from), crossing(to));
    let core_speed = |t: f64| speed(t) - r * a * b / (speed(t) * speed(t));
    let (q0, q1) = (parallel(t0), parallel(t1));
    let perimeter = length_of(core_speed, t0, t1) + q0.dist(q1);
    let swept = length_of(
        |t| {
            let (s, c) = sin_cos(t);
            let along = Vec3::new(-a * s, b * c, 0.0) * (core_speed(t) / speed(t));
            parallel(t).cross(along).z
        },
        t0,
        t1,
    );
    let area = (swept + q1.cross(q0).z) / 2.0;
    let below_the_rim = area + perimeter * r + PI * r * r;
    let along_the_rim = area + perimeter * PI * r / 4.0 + PI * 2.0 * r * r / 3.0;
    below_the_rim * (height - r) + along_the_rim * r
}

/// The rounds of a rim along an ellipse, of the chord that cuts it off and of the upright edges between them, in
/// several orders. Where the ball of an upright edge or of the chord stands still on the round of the arc, it stands on
/// a round whose path is neither a line nor a circle; the result is the one of all four in one blend, the general case.
#[test]
fn rounds_at_the_ends_of_an_elliptic_rim_give_one_shape_whichever_went_first() {
    let (r, height) = (3.0, 15.0);
    let (from, to) = SEGMENT_ENDS;
    let arc = on_the_segment((from + to) / 2.0, height);
    let chord = (on_the_segment(from, height) + on_the_segment(to, height)) * 0.5;
    let uprights = [from, to].map(|t| on_the_segment(t, height / 2.0));
    let [lower, upper] = uprights;
    let orders: [&[&[Vec3]]; 5] = [
        &[&[arc, chord, lower, upper]],
        &[&[arc], &[chord, lower, upper]],
        // The arc rounded, the chain of an upright edge runs on over the end of that round, the chord and the other one.
        &[&[arc], &[lower]],
        &[&[arc, chord], &[lower, upper]],
        &[&[lower, upper], &[arc]],
    ];
    let volume = volume_of_the_rounded_segment(height, r);
    for (n, steps) in orders.iter().enumerate() {
        let mut world = World::new();
        let body = ellipse_segment(&mut world, height);
        for step in *steps {
            let edges: Vec<EdgeId> = step.iter().map(|&p| edge_through(&world, body, p)).collect();
            fillet(&mut world, body, &[(edges, r)]).unwrap_or_else(|e| panic!("order {n}, through {step:?}: {e:?}"));
            name_all(&mut world);
        }
        let spheres = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .count();
        assert_eq!(spheres, 2, "order {n}: one ball at either end of the chord");
        assert_valid_with_volume(&mut world, body, volume);
    }
}

/// A plate as thick as twice the radius, its wall along x rounded fully, and then the end at the slanted wall: the ball
/// on that wall stands still on the full round. The wall goes whole, and the end is a lune between the cross curves of
/// the two rims and the half circle on the full round. Top and bottom are mirror images, with no vertical edge left.
#[test]
fn a_full_round_along_a_slanted_end_ends_in_a_lune_on_the_older_full_round() {
    let r = 3.0;
    let height = 2.0 * r;
    let x = |z: f64| Vec3::new(10.0, 30.0, z);
    let rim = |z: f64| Vec3::new(43.0, 15.0, z);
    let (mut world, body, spheres) =
        slanted_corner_in_steps(height, r, &[&[x(0.0), x(height)], &[rim(height), rim(0.0)]]);
    assert_eq!(spheres, 1, "one lune about the ball between both rims");
    let value = slanted_outline_area() * height - 2.0 * removed_at_slanted_corner(r, r);
    assert_valid_with_volume(&mut world, body, value);
}

/// A block whose bottom rim has a chamfer of 1, the rounds of 5 of its upper edge passing its lower edge, the chamfer
/// narrower than their reach: notching over that edge, the ball touches the wall and the plane of the chamfer below it,
/// with the contact on the wall r · tan(π/8) above the chamfer's edge; by default it rolls along that edge, with the
/// contact on the wall √(r² − (r − 1)²) above the bottom. Either way the round reaches the bottom and takes the chamfer
/// away; then the vertical edges. The ball of a vertical edge stands still at the height of the contact curves on the
/// walls, on the axes of both rounds beside it, and the bottom cuts its sphere. Slices of constant height integrate the
/// result: at the depth t below that height the outline is the core of (a − 2r) by (b − 2r) offset by ρ = √(r² − t²),
/// the same on walls and corners. The default leaves the rounds of the walls blend surfaces, which the mirror image
/// moves, so that the corners read their cross sections in the world.
#[test]
fn a_ball_standing_on_two_rounds_is_cut_by_the_plane_they_end_on() {
    let (a, b, height, r, inset) = (30.0, 26.0, 50.0, 5.0, 1.0);
    let notching = (notching_only(), inset + r * tan(PI / 8.0));
    let rolling = (BlendOptions::default(), sqrt(r * r - (r - inset) * (r - inset)));
    for (options, rise) in [notching, rolling] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(a, b, height));
        name_all(&mut world);
        let bottom: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| compare_with_tolerance(e.space_box().max.z, 0.0, LINEAR_RESOLUTION) == Comparison::Within)
            .map(|e| e.id())
            .collect();
        chamfer(&mut world, body, bottom, inset, inset).expect("the chamfer");
        name_all(&mut world);
        let walls: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| {
                let b = e.space_box();
                compare_with_tolerance(b.min.z, inset, LINEAR_RESOLUTION) == Comparison::Within
                    && compare_with_tolerance(b.max.z, inset, LINEAR_RESOLUTION) == Comparison::Within
            })
            .map(|e| e.id())
            .collect();
        assert_eq!(walls.len(), 4, "the upper edge of the chamfer on each wall");
        fillet_with(&mut world, body, &[(walls, r)], options).expect("the rounds over the chamfer");
        name_all(&mut world);
        let verticals: Vec<EdgeId> = [(0.0, 0.0), (a, 0.0), (a, b), (0.0, b)]
            .into_iter()
            .map(|(x, y)| edge_through(&world, body, Vec3::new(x, y, height / 2.0)))
            .collect();
        fillet(&mut world, body, &[(verticals, r)]).expect("the vertical edges");
        let spheres = world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .count();
        assert_eq!(spheres, 4, "one per corner");
        let (core_a, core_b) = (a - 2.0 * r, b - 2.0 * r);
        let t = rise;
        let rho_integral = t / 2.0 * sqrt(r * r - t * t) + r * r / 2.0 * asin(t / r);
        let rho_squared_integral = r * r * t - t * t * t / 3.0;
        let in_rise = core_a * core_b * rise + 2.0 * (core_a + core_b) * rho_integral + PI * rho_squared_integral;
        let above = (core_a * core_b + 2.0 * (core_a + core_b) * r + PI * r * r) * (height - rise);
        assert_valid_with_volume(&mut world, body, in_rise + above);
    }
}

/// An L-shaped prism whose foot is twice the radius wide: the rim of the long side runs the whole length, that of the
/// short side ends at the wall of the upright. Their contact curves lie on each other only up to that wall, the rest of
/// the long one bounds the top of the upright. Each rim takes its spandrel over its own length.
#[test]
fn rounds_of_rims_that_lie_on_each_other_along_a_part_share_that_part() {
    let (r, height) = (5.0, 12.0);
    let outline = [
        (0.0, 0.0),
        (30.0, 0.0),
        (30.0, 2.0 * r),
        (10.0, 2.0 * r),
        (10.0, 20.0),
        (0.0, 20.0),
    ];
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &outline, 0.0, height);
    name_all(&mut world);
    let long = edge_through(&world, body, Vec3::new(20.0, 0.0, height));
    let short = edge_through(&world, body, Vec3::new(20.0, 2.0 * r, height));
    fillet(&mut world, body, &[(vec![long, short], r)]).expect("the rounds");
    let area = 30.0 * 2.0 * r + 10.0 * (20.0 - 2.0 * r);
    assert_valid_with_volume(&mut world, body, area * height - spandrel(r) * (30.0 + 20.0));
}

/// A plate 30 × 20 × `thickness` with a step beside its long side: for y < 0 it reaches 5 farther to −x.
fn stepped_plate(world: &mut World, thickness: f64) -> BodyId {
    let outline = [
        (0.0, 0.0),
        (-5.0, 0.0),
        (-5.0, -10.0),
        (30.0, -10.0),
        (30.0, 10.0),
        (0.0, 10.0),
    ];
    let body = prism_at(world, 1, &outline, 0.0, thickness);
    name_all(world);
    body
}

const STEPPED_PLATE_AREA: f64 = 650.0;
const STEPPED_PLATE_RUN: f64 = 10.0;

#[test]
fn a_round_ends_at_a_wall_where_one_contact_curve_leaves_and_the_other_goes_on() {
    // A plate y in 0..1 carries a block y in 1..10, z in 10..20. The lower outer edge of the block ends at the wall
    // y = 1 under it. Its contact curve on the side x = 20 goes on over the plate; the other leaves its support at the
    // wall, which grows over the end of the round. The plate stays whole: only the spandrel over the block goes.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 1.0, 20.0));
    let on_it = block(&mut world, 2, Vec3::new(0.0, 1.0, 10.0), Vec3::new(20.0, 10.0, 20.0));
    world
        .boolean(body, &[on_it], BoolOp::Unite)
        .expect("the block on the plate");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(20.0, 1.0, 10.0), Vec3::new(20.0, 10.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the round");
    assert_eq!(result.faces.len(), 1, "the wall takes the end of the round");
    assert_valid_with_volume(&mut world, body, 400.0 + 1800.0 - spandrel(2.0) * 9.0);
}

#[test]
fn a_blend_ends_on_the_plane_of_a_step_that_its_cap_leaves_halfway() {
    // At x = 10 the front of a block steps back, and the plane of the step is that of the cross section there. The cap
    // runs from the contact on the front across the step, leaves it at its inner Edge and goes on in the same plane to
    // the contact on the top. The step is as deep as the middle of the section lies from the front: half the width of
    // the chamfer, or r · (1 − cos 45°) at the round, so that the middle of the cap is the place where it leaves the
    // step. Beside that depth nothing is different, a little lower and a little higher.
    const SIZE: f64 = 2.0;
    const LENGTH: f64 = 10.0;
    let size = Law::Constant(SIZE);
    let chamfer = BlendSection::Chamfer(size.clone(), size.clone());
    let round = BlendSection::circular(size);
    for (section, middle, area) in [
        (chamfer, SIZE / 2.0, SIZE * SIZE / 2.0),
        (round, SIZE * (1.0 - sqrt(0.5)), spandrel(SIZE)),
    ] {
        for depth in [middle, 0.9 * middle, 1.1 * middle] {
            let outline = [
                (0.0, 0.0),
                (LENGTH, 0.0),
                (LENGTH, depth),
                (40.0, depth),
                (40.0, 10.0),
                (0.0, 10.0),
            ];
            let mut world = World::new();
            let body = prism_at(&mut world, 1, &outline, 0.0, 10.0);
            name_all(&mut world);
            let edge = edge_through(&world, body, Vec3::new(LENGTH / 2.0, 0.0, 10.0));
            let blends = [(vec![edge], Arc::new(section.clone()))];
            let blend = blend_sections(&mut world, body, &blends, BlendOptions::default()).expect("the blend");
            assert_eq!(
                blend.faces.len(),
                2,
                "{depth} deep: the band and its end in the plane of the step"
            );
            let whole = 400.0 - (40.0 - LENGTH) * depth;
            assert_valid_with_volume(&mut world, body, 10.0 * whole - area * LENGTH);
        }
    }
}

#[test]
fn a_round_ends_at_a_wall_over_a_curved_edge_of_its_support() {
    // A block with a pocket of radius 10 down to z = 0 and everything beyond x = 5 cut away, through the block. The
    // edge of the pocket wall and the plane x = 5 ends at the floor of the pocket; its contact curve on the plane goes
    // on below the floor, the other leaves the pocket wall over the circle of the floor, in whose plane the end lies.
    let (pocket, ball, height) = (10.0, 3.0, 20.0);
    let mut world = World::new();
    let body = block(
        &mut world,
        1,
        Vec3::new(-20.0, -20.0, -10.0),
        Vec3::new(5.0, 20.0, height),
    );
    let tool = column(&mut world, 2, 0.0, 0.0, pocket, 0.0, height + 1.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the pocket");
    name_all(&mut world);
    let corner_y = -sqrt(pocket * pocket - 25.0);
    let edge = edge_through(&world, body, Vec3::new(5.0, corner_y, height / 2.0));
    let before = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    let result = fillet(&mut world, body, &[(vec![edge], ball)]).expect("the round");
    assert_eq!(result.faces.len(), 1, "the floor takes the end of the round");
    // In the plan: the centre of the ball C lies ball from the plane and pocket + ball from the axis. The piece that
    // goes is the quadrilateral C, the contact on the plane, the corner K and the contact on the pocket wall, less the
    // sector of the ball between its contacts and the segment of the pocket between K and that contact.
    let centre_x = 5.0 - ball;
    let centre_y = -sqrt((pocket + ball) * (pocket + ball) - centre_x * centre_x);
    let on_wall = (centre_x * pocket / (pocket + ball), centre_y * pocket / (pocket + ball));
    let on_plane = (5.0, centre_y);
    let corner = (5.0, corner_y);
    let cross = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    let centre = (centre_x, centre_y);
    let quadrilateral = (cross(centre, on_plane, corner).abs() + cross(centre, corner, on_wall).abs()) / 2.0;
    let at_ball = (on_plane.0 - centre.0) * (on_wall.0 - centre.0) + (on_plane.1 - centre.1) * (on_wall.1 - centre.1);
    let sector = ball * ball / 2.0 * acos(at_ball / (ball * ball));
    let at_axis = (corner.0 * on_wall.0 + corner.1 * on_wall.1) / (pocket * pocket);
    let angle = acos(at_axis);
    let segment = pocket * pocket / 2.0 * (angle - sin(angle));
    assert_valid_with_volume(&mut world, body, before - (quadrilateral - sector - segment) * height);
}

#[test]
fn rounds_from_both_faces_of_a_plate_thinner_than_their_width_pass_their_wall() {
    // Both edges of the side x = 0 of a plate 3 thick, rounded with 2: their strips overlap on that side, and the rims
    // on the wall would pass each other, so the sheets cut each other instead. Over the height z the round takes
    // 2 − √(4 − (2 − z)²) up to the middle, twice the integral from w = 0.5 to 2 of 2 − √(4 − w²).
    let (r, thickness) = (2.0, 3.0);
    let mut world = World::new();
    let body = stepped_plate(&mut world, thickness);
    let edges = [0.0, thickness].map(|z| edge_through(&world, body, Vec3::new(0.0, 5.0, z)));
    fillet(&mut world, body, &[(edges.to_vec(), r)]).expect("the rounds");
    let w: f64 = r - thickness / 2.0;
    let antiderivative = |w: f64| w / 2.0 * sqrt(r * r - w * w) + r * r / 2.0 * asin(w / r);
    let taken = 2.0 * (r * (r - w) - (antiderivative(r) - antiderivative(w)));
    assert_valid_with_volume(
        &mut world,
        body,
        STEPPED_PLATE_AREA * thickness - taken * STEPPED_PLATE_RUN,
    );
}

#[test]
fn rounds_that_share_the_whole_face_between_them_pass_their_wall() {
    // As before with a plate as thick as both rounds are wide: the contact curves on the side lie on each other.
    let (r, thickness) = (2.0, 4.0);
    let mut world = World::new();
    let body = stepped_plate(&mut world, thickness);
    let edges = [0.0, thickness].map(|z| edge_through(&world, body, Vec3::new(0.0, 5.0, z)));
    fillet(&mut world, body, &[(edges.to_vec(), r)]).expect("the rounds");
    assert_valid_with_volume(
        &mut world,
        body,
        STEPPED_PLATE_AREA * thickness - 2.0 * spandrel(r) * STEPPED_PLATE_RUN,
    );
}

/// An L-shaped block 6 high with a concave edge at (3, 8), and on it beside that edge a pad 0.2 high for x < 0.6, whose
/// side lies in the plane of the wall y = 8; `merged`: with the faces of one plane merged, as a union of a part
/// leaves them. The body and its concave edge.
fn block_with_a_pad_beside_its_concave_edge(world: &mut World, merged: bool) -> (BodyId, EdgeId) {
    let (height, pad) = (6.0, 0.2);
    let outline = [
        (-10.0, 0.0),
        (10.0, 0.0),
        (10.0, 20.0),
        (3.0, 20.0),
        (3.0, 8.0),
        (-10.0, 8.0),
    ];
    let body = prism_at(world, 1, &outline, 0.0, height);
    let on_top = block(
        world,
        2,
        Vec3::new(-10.0, 0.0, height),
        Vec3::new(0.6, 8.0, height + pad),
    );
    let united = world.boolean(body, &[on_top], BoolOp::Unite).expect("the pad");
    if merged {
        world.merge_faces_along(&united.edges);
    }
    name_all(world);
    (body, edge_through(world, body, Vec3::new(3.0, 8.0, height / 2.0)))
}

/// A square bar of the side 2 about the z axis from z = −10 to 0 that goes on from the plane z = 0, the mitre, 10
/// long along a direction bent from z by `bend` towards the diagonal (1, 1, 0): the body, its long edge through
/// (1, 1, −10) and the vertex (1, 1, 0) where that edge meets the mitre. All four sides crease across the mitre.
pub(crate) fn bent_bar(world: &mut World, bend: f64) -> (BodyId, EdgeId, pm_topology::VertexId) {
    let straight = block(world, 1, Vec3::new(-1.0, -1.0, -10.0), Vec3::new(1.0, 1.0, 0.0));
    let corners = [
        Vec3::new(-1.0, -1.0, 0.0),
        Vec3::new(1.0, -1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(-1.0, 1.0, 0.0),
    ];
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let (region, bar) = (
        Name::numbered(None, Token::Region, 2),
        Name::numbered(None, Token::Body, 2),
    );
    let sheet = world
        .planar_sheet(Plane::new(frame), &loops, region, bar.clone())
        .expect("a valid profile");
    let sideways = sin(bend) * std::f64::consts::FRAC_1_SQRT_2;
    let along = Vec3::new(sideways, sideways, cos(bend)) * 10.0;
    let feature = Name::numbered(None, Token::Extrude, 2);
    let leaning = world
        .extrude(sheet, along, bar, |w, cell| {
            let created = |role, sources| Some(Name::created(feature.clone(), role, sources));
            match cell {
                SweepCell::Side(e, _) => created(Token::Side, vec![w.edge(e).name().cloned().expect("named")]),
                SweepCell::Cap(_, SweepEnd::Start) => created(Token::Start, vec![]),
                SweepCell::Cap(_, SweepEnd::End) => created(Token::End, vec![]),
                SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
            }
        })
        .expect("a solid");
    world.remove_body(sheet);
    let united = world
        .boolean(straight, &[leaning], BoolOp::Unite)
        .expect("the two bars as one");
    world.merge_faces_along(&united.edges);
    name_all(world);
    let edge = edge_between(world, straight, Vec3::new(1.0, 1.0, -10.0), Vec3::new(1.0, 1.0, 0.0));
    let vertex = world
        .edge(edge)
        .vertices()
        .find(|v| v.point().z.abs() < 1e-9)
        .expect("on the mitre")
        .id();
    (straight, edge, vertex)
}

/// A prism over a footprint of `length` by `depth` along `up`, whose front side runs over the origin in its middle
/// and bends there, to the given places of its left and its right end across; the two front edges of its top. The two
/// front faces meet in a crease along `up`, hollow where the ends lie before the middle, at whose top end these edges
/// meet in a vertex of three edges.
fn prism_with_a_bent_front(
    world: &mut World,
    (length, depth): (f64, f64),
    [left, right]: [f64; 2],
    up: Vec3,
) -> (BodyId, Vec<EdgeId>) {
    let half = length / 2.0;
    let points = [
        Vec3::new(-half, left, 0.0),
        Vec3::ZERO,
        Vec3::new(half, right, 0.0),
        Vec3::new(half, depth, 0.0),
        Vec3::new(-half, depth, 0.0),
    ];
    let count = points.len();
    let loops = [ProfileLoop {
        segments: (0..count)
            .map(|i| segment(points[i], points[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners: points.to_vec(),
    }];
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = boolean_tests::extruded_along(world, 1, frame, &loops, up);
    name_all(world);
    let front: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| {
            let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
            ends.iter().all(|p| (p.z - up.z).abs() < 1e-9 && p.y < depth / 2.0)
                && ends.iter().any(|p| p.coincides(up, 1e-9))
        })
        .map(|e| e.id())
        .collect();
    assert_eq!(front.len(), 2, "the two front edges of the top");
    (body, front)
}

/// The volume that two rounds of the radius `r` take from the two front edges of the top of a prism: its front runs
/// from (-half, -half·tan(corner)) over the origin to (half, -half·tan(corner)), a hollow corner, and the prism goes up
/// along (slant, 0, 1). At every depth below the top each round moves the line of its front face inwards, the two
/// lines cross at the mitre or, below the end of one round, on the grown face of the other, and what is taken is the
/// polygon between the lines before and after, integrated over the angle of the arc by Simpson's rule on both sides of
/// the shallower contact.
fn taken_at_a_hollow_crease((half, corner): (f64, f64), slant: f64, r: f64) -> f64 {
    let up = Vec3::new(slant, 0.0, 1.0);
    let along = [
        Vec3::new(cos(corner), sin(corner), 0.0),
        Vec3::new(cos(corner), -sin(corner), 0.0),
    ];
    // Of the front faces: the way their line moves inwards per depth, and the angle of the arc between both contacts.
    let inwards = along.map(|d| Vec3::new(-d.y, d.x, 0.0));
    let lean = inwards.map(|n| -up.dot(n));
    let turn = lean.map(|m| PI / 2.0 + atan2(m, 1.0));
    let moved = |i: usize, angle: f64| {
        if angle >= turn[i] {
            return 0.0;
        }
        // The centre lies r off the face and r below the top.
        let centre = r * sqrt(1.0 + lean[i] * lean[i]) + lean[i] * r;
        centre - r * sin(angle) - lean[i] * r * (1.0 - cos(angle))
    };
    let polygon = |angle: f64| {
        let depth = r * (1.0 - cos(angle));
        let origin = Vec3::new(-slant * depth, 0.0, 0.0);
        let shift = [moved(0, angle), moved(1, angle)];
        let line = |i: usize, s: f64, x: f64| {
            // The point of the line i moved inwards by s at the place x.
            let p = origin + inwards[i] * s;
            p + along[i] * ((x - p.x) / along[i].x)
        };
        let (left, right) = (origin.x - half, origin.x + half);
        let (p, q) = (origin + inwards[0] * shift[0], origin + inwards[1] * shift[1]);
        let cross = along[0].cross(along[1]).z;
        let at = p + along[0] * ((q - p).cross(along[1]).z / cross);
        let ring = [
            line(0, 0.0, left),
            origin,
            line(1, 0.0, right),
            line(1, shift[1], right),
            at,
            line(0, shift[0], left),
        ];
        (0..ring.len())
            .map(|k| ring[k].cross(ring[(k + 1) % ring.len()]).z / 2.0)
            .sum::<f64>()
    };
    let simpson = |a: f64, b: f64| {
        let n = 400;
        let h = (b - a) / f64::from(n);
        (0..=n)
            .map(|k| {
                let angle = a + h * f64::from(k);
                let weight = if k == 0 || k == n {
                    1.0
                } else if k % 2 == 1 {
                    4.0
                } else {
                    2.0
                };
                weight * polygon(angle) * r * sin(angle)
            })
            .sum::<f64>()
            * h
            / 3.0
    };
    let (first, last) = (turn[0].min(turn[1]), turn[0].max(turn[1]));
    simpson(0.0, first) + simpson(first, last)
}

#[test]
fn two_rounds_whose_other_supports_meet_in_a_slight_crease_meet_in_a_mitre_that_ends_on_it() {
    // A footprint of 40 by 10 whose front side turns by a slight corner at the origin, extruded 10 up along a direction
    // slanted by half the height in x: the two front faces meet in a crease along that slanted direction, the right one
    // tilted against the top, and the two front edges of the top meet at the top end of the crease, a vertex of three
    // edges. Both rounded with r = 2. At 0.3° the contact curve of one round on its front face meets the other round
    // at about the angle of the crease, its place along the curve known to 2·10⁻³ mm only: the mitre ends where that
    // contact curve crosses the crease, the section of that round in the plane through the meeting of both contact
    // curves on the top, that crossing and the centre of the ball both rounds share there. At 3° the mitre is the cut
    // of both rounds. Either way the rounds take the spandrel of their wedge along each edge: the left one meets the
    // top at a right angle, the right one at the angle between the normals, and the slanted end faces lengthen the one
    // and shorten the other alike. Where both meet, within about a radius of the vertex, they turn by the corner
    // against the straight prisms of that count: by at most r³ times the corner.
    let (r, (length, depth, height), slant) = (2.0, (40.0, 10.0, 10.0), 0.5);
    // The area a round of radius `r` takes from the cross section of a wedge of the angle `angle`.
    let spandrel_of = |angle: f64| r * r * (cos(angle / 2.0) / sin(angle / 2.0) - (PI - angle) / 2.0);
    for degrees in [0.3_f64, 3.0] {
        let corner = degrees.to_radians();
        let half = length / 2.0;
        let mut world = World::new();
        let up = Vec3::new(slant * height, 0.0, height);
        let (body, front) = prism_with_a_bent_front(&mut world, (length, depth), [0.0, half * tan(corner)], up);
        fillet(&mut world, body, &[(front, r)]).expect("both rounds");
        assert_eq!(
            world.body(body).faces().count(),
            9,
            "the prism and two rounds, at {degrees}°"
        );
        // The right front face holds the direction of the footprint and the slanted direction of the extrusion.
        let normal = Vec3::new(cos(corner), sin(corner), 0.0)
            .cross(up)
            .normalized()
            .expect("not parallel");
        let wedge = PI - normal.angle(Vec3::Z);
        let prism = height * (length * depth - half * half * tan(corner) / 2.0);
        let expected = prism - spandrel_of(PI / 2.0) * half - spandrel_of(wedge) * half / cos(corner);
        let volume = world.body(body).mass_properties(1e-9).expect("a solid").volume;
        assert!(
            (volume - expected).abs() <= r * r * r * corner,
            "at {degrees}°: {volume} against {expected}"
        );
        assert_valid_with_volume(&mut world, body, volume);
    }
}

#[test]
fn two_rounds_whose_other_contact_curves_reach_a_hollow_crease_before_the_other_round_meet_in_a_mitre_on_it() {
    // A footprint of 40 by 10 whose front side bends inwards by a slight corner at the origin, extruded 10 up along a
    // direction slanted by half the height in x: the two front faces meet in a hollow crease along that direction,
    // the left one overhanging the top and the right one leaning back from it, and the two front edges of the top
    // meet at the top end of the crease, a vertex of three edges. Both rounded with r = 1. The contact curve of each
    // round on its front face reaches the crease before it meets the other round, the two 0.02 mm apart at 1°: the
    // rim of the one round ends on the crease 1.5·10⁻⁴ mm from the other round, 6.1·10⁻⁴ mm at 2°, which is Y of
    // their mitre; at 3° 1.4·10⁻³ mm, beyond the largest local tolerance, and the ends stay open for the sewing to
    // cut the two rounds with each other, the general case. Either way the rounds take the spandrel of their wedge
    // along each edge, the end faces slanted alike, and turn by the corner where they meet, by at most r³ times the
    // corner.
    let (r, (length, depth, height), slant) = (1.0, (40.0, 10.0, 10.0), 0.5);
    // The area a round of radius `r` takes from the cross section of a wedge of the angle `angle`.
    let spandrel_of = |angle: f64| r * r * (cos(angle / 2.0) / sin(angle / 2.0) - (PI - angle) / 2.0);
    for degrees in [1.0_f64, 2.0, 3.0] {
        let corner = degrees.to_radians();
        let half = length / 2.0;
        let mut world = World::new();
        let up = Vec3::new(slant * height, 0.0, height);
        let front = [-half * tan(corner); 2];
        let (body, front) = prism_with_a_bent_front(&mut world, (length, depth), front, up);
        fillet(&mut world, body, &[(front, r)]).expect("both rounds");
        assert_eq!(
            world.body(body).faces().count(),
            9,
            "the prism and two rounds, at {degrees}°"
        );
        // Each front face holds the direction of its half of the footprint and the slanted direction of the extrusion.
        let wedge = |along: Vec3| {
            let normal = along.cross(up).normalized().expect("not parallel");
            PI - normal.angle(Vec3::Z)
        };
        let (left, right) = (
            wedge(Vec3::new(cos(corner), sin(corner), 0.0)),
            wedge(Vec3::new(cos(corner), -sin(corner), 0.0)),
        );
        let prism = height * (length * depth + half * half * tan(corner));
        let expected = prism - (spandrel_of(left) + spandrel_of(right)) * half / cos(corner);
        let volume = world.body(body).mass_properties(1e-9).expect("a solid").volume;
        assert!(
            (volume - expected).abs() <= r * r * r * corner,
            "at {degrees}°: {volume} against {expected}"
        );
        assert_valid_with_volume(&mut world, body, volume);
    }
}

/// Both front edges of the top of a prism of 40 by 20 by 10 rounded with `r`, whose front bends inwards by twice
/// `degrees` in its middle, in a hollow crease of the tolerance `known` that leans by `slant` along the front. The
/// rounded body passes the full check, has 9 Faces and the volume computed by hand within 10⁻⁵ mm³. Its count of Edges
/// and Vertices and the largest tolerance of a Vertex.
fn rounded_at_a_hollow_crease((slant, degrees): (f64, f64), known: f64, r: f64) -> ([usize; 2], f64) {
    let what = format!("slant {slant}, corner {degrees}°, r = {r}");
    let (length, depth, height) = (40.0, 20.0, 10.0);
    let (half, corner) = (length / 2.0, degrees.to_radians());
    let mut world = World::new();
    let up = Vec3::new(slant * height, 0.0, height);
    let (body, front) = prism_with_a_bent_front(&mut world, (length, depth), [-half * tan(corner); 2], up);
    let crease = edge_between(&world, body, Vec3::ZERO, up);
    let ends: Vec<VertexId> = world.edge(crease).vertices().map(|v| v.id()).collect();
    world.edge_mut(crease).set_tol(known);
    for end in ends {
        world.vertex_mut(end).set_tol(known);
    }
    let taken = taken_at_a_hollow_crease((half, corner), slant, r);
    let expected = height * (length * depth + half * half * tan(corner)) - taken;
    fillet(&mut world, body, &[(front, r)]).unwrap_or_else(|why| panic!("both rounds, {what}: {why:?}"));
    name_all(&mut world);
    let wrong = world.deep_check(Some(body));
    assert!(wrong.is_empty(), "{what}: {wrong:?}");
    let rounded = world.body(body);
    assert_eq!(rounded.faces().count(), 9, "the prism and two rounds, {what}");
    let volume = rounded.mass_properties(1e-10).expect("a solid").volume;
    assert!((volume - expected).abs() <= 1e-5, "{what}: {volume} against {expected}");
    let widest = rounded.vertices().map(|v| v.tolerance()).fold(0.0, f64::max);
    ([rounded.edges().count(), rounded.vertices().count()], widest)
}

#[test]
fn a_mitre_that_ends_on_a_crease_beside_the_other_round_counts_each_distance_to_it_once() {
    // The contact curve of the one round crosses the crease 2·10⁻⁵ to 4.5·10⁻⁴ mm beside the other round, which it
    // pierces the given distance beyond the crease. The crossing is Y of the mitre, and its corner holds the end of the
    // cut of both rounds at that distance, and the distance of the crossing from the other round, each with a tolerance
    // of its own: the larger of the two, not one on top of the other, which would exceed the largest local tolerance at
    // each of these radii.
    for (slant, degrees, r, beyond) in [
        (0.1, 1.0, 3.0, 5.24e-4),
        (0.1, 1.5, 3.0, 7.86e-4),
        (0.03, 30.0, 1.0, 5.20e-4),
    ] {
        let (counts, widest) = rounded_at_a_hollow_crease((slant, degrees), LINEAR_RESOLUTION, r);
        let what = format!("slant {slant}, corner {degrees}°, r = {r}");
        assert_eq!(counts, [21, 14], "one corner on the crease, {what}");
        assert!(
            widest <= beyond + 2.0 * LINEAR_RESOLUTION,
            "{what}: a corner of {widest}"
        );
    }
}

#[test]
fn a_mitre_ends_on_a_crease_only_where_its_corner_leaves_the_edge_beside_it_long_enough() {
    // From the crossing the other round goes on along the crease to its own contact, 4.3·10⁻³, 2.1·10⁻³ and
    // 6.6·10⁻³ mm away. A corner that held the end of the cut there, 4.2·10⁻⁴, 2.1·10⁻⁴ and 9.4·10⁻⁴ mm beyond the
    // crease, would be wider than a tenth of that Edge. In the first prism the rounds cross at 4° and that end is known
    // to 1.4·10⁻⁴ mm: they meet there, beyond the crease, in a corner of their own. In the others they cross at 0.6°
    // and 1.2° and it is known to 9.5·10⁻⁴ and 4.8·10⁻⁴ mm only: the mitre is the plane section that ends in the
    // crossing.
    for (slant, degrees, r, counts) in [
        (0.2, 2.0, 0.3, [22, 15]),
        (0.2, 0.3, 1.0, [21, 14]),
        (0.3, 0.6, 1.0, [21, 14]),
    ] {
        let what = format!("slant {slant}, corner {degrees}°, r = {r}");
        let (found, widest) = rounded_at_a_hollow_crease((slant, degrees), LINEAR_RESOLUTION, r);
        assert_eq!(found, counts, "{what}");
        assert!(widest <= 5.0 * LINEAR_RESOLUTION, "{what}: a corner of {widest}");
    }
}

/// How far apart both rounds of [`rounded_at_a_hollow_crease`] cross its crease: each crosses it at the depth
/// r · (1 + sin a) below the top, with a the angle by which its front face leans out over the crease or back from it,
/// tan a = ±slant · sin(corner).
fn apart_on_a_hollow_crease((slant, degrees): (f64, f64), r: f64) -> f64 {
    let lean = slant * sin(degrees.to_radians());
    2.0 * r * lean / sqrt(1.0 + lean * lean) * sqrt(1.0 + slant * slant)
}

#[test]
fn two_rims_that_end_on_a_crease_within_the_largest_local_tolerance_end_in_one_corner_between_them() {
    // Both rims cross the crease 1.05·10⁻⁵ mm apart, not told from each other, and 1.05·10⁻⁴, 3.5·10⁻⁴ and 9.8·10⁻⁴ mm.
    // The place where a contact curve pierces the other round is known to several 10⁻³ mm along it, the crossing with
    // the crease as well as the curve. One corner holds both: on the middle between them it needs half that way and
    // what each crossing is known to, on one of them it would need the whole way.
    for (slant, degrees, r) in [(0.01, 0.1, 0.3), (0.01, 0.3, 1.0), (0.1, 0.1, 1.0), (0.5, 0.05, 1.0)] {
        let what = format!("slant {slant}, corner {degrees}°, r = {r}");
        let apart = apart_on_a_hollow_crease((slant, degrees), r);
        assert!(apart < MAX_LOCAL_TOL, "{what}: {apart}");
        let (counts, widest) = rounded_at_a_hollow_crease((slant, degrees), LINEAR_RESOLUTION, r);
        assert_eq!(counts, [20, 13], "{what}");
        assert!(
            widest <= apart / 2.0 + 2.0 * LINEAR_RESOLUTION,
            "{what}: a corner of {widest}"
        );
    }
}

#[test]
fn two_rims_that_end_on_a_crease_farther_apart_than_the_largest_local_tolerance_end_in_a_corner_each() {
    // 1.4·10⁻³ and 2.9·10⁻³ mm apart: two corners with an edge between them, no wider than a crossing needs.
    for (slant, degrees, r) in [(0.1, 0.4, 1.0), (0.5, 0.05, 3.0)] {
        let what = format!("slant {slant}, corner {degrees}°, r = {r}");
        let apart = apart_on_a_hollow_crease((slant, degrees), r);
        assert!((MAX_LOCAL_TOL..3.0 * MAX_LOCAL_TOL).contains(&apart), "{what}: {apart}");
        let (counts, widest) = rounded_at_a_hollow_crease((slant, degrees), LINEAR_RESOLUTION, r);
        assert_eq!(counts, [21, 14], "{what}");
        assert!(widest <= 2.0 * LINEAR_RESOLUTION, "{what}: a corner of {widest}");
    }
}

#[test]
fn two_rims_that_end_on_a_loose_crease_end_in_one_corner_or_in_two_by_what_its_tolerance_leaves() {
    // The crease is known to 1.5·10⁻⁴ mm, as one between two fitted faces. With r = 1 both rims cross it 9.8·10⁻⁴ mm
    // apart: a corner on one of the crossings would need 1.13·10⁻³ mm to hold the other, more than a vertex may have,
    // the one between them needs 6.4·10⁻⁴ mm. With r = 1.3 they are 1.27·10⁻³ mm apart, too near for an edge of its
    // tolerance, and one corner still holds both. With r = 2 they are 1.95·10⁻³ mm apart, and the edge is long enough.
    let (lean, known) = ((0.5, 0.05), 1.5e-4);
    for (r, counts, held) in [(1.0, [20, 13], 0.5), (1.3, [20, 13], 0.5), (2.0, [21, 14], 0.0)] {
        let apart = apart_on_a_hollow_crease(lean, r);
        assert!(apart + known > MAX_LOCAL_TOL, "r = {r}: {apart}");
        let (found, widest) = rounded_at_a_hollow_crease(lean, known, r);
        assert_eq!(found, counts, "r = {r}");
        assert!(
            widest <= held * apart + known + 2.0 * LINEAR_RESOLUTION,
            "r = {r}: a corner of {widest}"
        );
    }
}

#[test]
fn a_corner_on_a_loose_crease_counts_the_tolerance_of_the_crease_once() {
    // Both rims cross the crease 1.36·10⁻³ to 1.82·10⁻³ mm apart, too near for an edge of its tolerance of 1.9·10⁻⁴ or
    // 4·10⁻⁴ mm. The corner in the middle holds both ends with half the way between them, and the crease lies in it as
    // well: with the tolerance of the crease on top of that way it would need more than the largest local tolerance.
    for (lean, known, r) in [
        ((0.5, 0.05), 1.9e-4, 1.8),
        ((0.02, 2.0), 1.9e-4, 1.3),
        ((0.3, 0.3), 1.9e-4, 0.5),
        ((0.1, 0.3), 4.0e-4, 1.3),
        ((0.5, 0.05), 4.0e-4, 1.8),
    ] {
        let what = format!("{lean:?}, known to {known}, r = {r}");
        let apart = apart_on_a_hollow_crease(lean, r);
        assert!(
            apart < 10.0 * known || apart / 2.0 + known > MAX_LOCAL_TOL,
            "{what}: {apart}"
        );
        let (found, widest) = rounded_at_a_hollow_crease(lean, known, r);
        assert_eq!(found, [20, 13], "{what}");
        assert!(
            widest <= apart / 2.0 + 2.0 * LINEAR_RESOLUTION,
            "{what}: a corner of {widest}"
        );
    }
}

#[test]
fn a_rim_along_a_loose_crease_ends_in_corners_that_hold_the_crease_or_the_way_to_it() {
    // The rims cross the crease farther apart, and the larger tolerance of the crease and of the way from a corner to
    // it is what each corner has.
    for (lean, r, most) in [
        ((0.2, 2.0), 0.3, 4.0e-4),
        ((0.2, 6.0), 0.3, 4.0e-4),
        ((0.2, 6.0), 0.5, 4.5e-4),
    ] {
        let (found, widest) = rounded_at_a_hollow_crease(lean, 4.0e-4, r);
        assert_eq!(found, [21, 14], "{lean:?}, r = {r}");
        assert!(
            widest <= most + LINEAR_RESOLUTION,
            "{lean:?}, r = {r}: a corner of {widest}"
        );
    }
}

/// Where the crease up the middle of the front in [`rounded_beside_a_slight_crease`] runs: from (10 + `below`, 5) at
/// z = 0 to (10 + `above`, 5 + 10 · `lean`) at z = 10, with the tolerance `known`.
#[derive(Clone, Copy, Debug)]
struct SlightCrease {
    below: f64,
    above: f64,
    lean: f64,
    known: f64,
}

/// Both halves of the front edge at z = 0 of the loft between two pentagons rounded with `r`, whose front bends in a
/// slight crease up its middle. The rounded body passes the full check and has the volume computed by hand but for what
/// the gap between both cross sections at their joint leaves open. Its count of Faces, the angle by which the front
/// opens at the height r times r, which is how far both balls touch it apart there, and the largest tolerance of a
/// Vertex.
///
/// By hand the ball takes r²(1 − π/4) per length of the edge where the front stands upright. At the distance s from the
/// far end of its half the front leans by s · `above` / 50 if `below` is 0, which takes half as much less, in radians:
/// together r² · `above` / 4. The arcs of both balls at the joint leave a gap, half as wide in the middle, up to 7.1 mm
/// from the middle of the body. The volume within a shell with a gap misses a third of that distance times its area:
/// less than 2.5 · r times how far apart both touch the front.
///
/// # Preconditions
/// `below` is 0 or the same as `above`.
fn rounded_beside_a_slight_crease(crease: SlightCrease, r: f64) -> (usize, f64, f64) {
    let SlightCrease {
        below,
        above,
        lean,
        known,
    } = crease;
    let mut world = World::new();
    let ends = [
        Vec3::new(10.0 + below, 5.0, 0.0),
        Vec3::new(10.0 + above, 5.0 + 10.0 * lean, 10.0),
    ];
    let body = pentagons_lofted_with_corners(&mut world, (ends[0].x, ends[0].y), (ends[1].x, ends[1].y), 0.0);
    name_all(&mut world);
    let volume = |world: &World| world.body(body).mass_properties(1e-10).expect("a solid").volume;
    let before = volume(&world);
    let corners = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0)];
    let halves = corners.map(|end| edge_between(&world, body, end, ends[0]));
    let upright = edge_between(&world, body, ends[0], ends[1]);
    world.edge_mut(upright).set_tol(known);
    let vertices: Vec<VertexId> = world.edge(upright).vertices().map(|v| v.id()).collect();
    for v in vertices {
        world.vertex_mut(v).set_tol(known);
    }

    fillet(&mut world, body, &[(halves.to_vec(), r)]).unwrap_or_else(|why| panic!("{crease:?}, r = {r}: {why:?}"));
    name_all(&mut world);
    let wrong = world.deep_check(Some(body));
    assert!(wrong.is_empty(), "{crease:?}, r = {r}: {wrong:?}");

    let apart = r * 2.0 * (below + (above - below) * r / 10.0).abs() / 5.0;
    let length = ends[0].dist(corners[0]) + ends[0].dist(corners[1]);
    let expected = r * r * ((1.0 - PI / 4.0) * length - (above - below) / 4.0);
    let taken = before - volume(&world);
    assert!(
        (taken - expected).abs() <= 2.5 * r * apart + 1e-6,
        "{crease:?}, r = {r}: {taken} taken against {expected}"
    );
    let rounded = world.body(body);
    let widest = rounded.vertices().map(|v| v.tolerance()).fold(0.0, f64::max);
    (rounded.faces().count(), apart, widest)
}

#[test]
fn two_rounds_join_where_a_contact_passes_a_slight_crease_too_near_to_their_vertex_for_a_piece_between() {
    // The crease leans along the front, so that both balls pass it beside their common vertex, 10⁻³ to 5·10⁻³ mm along
    // the edge, and touch the front up to 5.6·10⁻⁴ mm apart. A piece from there to the vertex would have an edge
    // shorter than ten times the tolerance of its corner: the two rounds join at the crease, and one corner there holds
    // both. Where the piece is longer than that, it is a third band: 8·10⁻³ mm off, and already 10⁻³ mm off where the
    // balls touch the front only up to 8·10⁻⁵ mm apart.
    for (front, lean, r, faces) in [
        (0.0010, 0.002, 1.0, 9),
        (0.0010, -0.002, 1.0, 9),
        (-0.0010, 0.003, 1.0, 9),
        (-0.0010, -0.003, 1.0, 9),
        (0.0014, 0.005, 0.5, 9),
        (0.0014, 0.00105, 1.0, 9),
        (-0.0014, -0.00105, 1.0, 9),
        (0.0004, 0.002, 0.5, 10),
        (-0.0004, -0.0021, 0.5, 10),
        (0.0001, 0.002, 0.5, 10),
        (-0.0002, 0.002, 1.0, 10),
        (0.0010, 0.008, 1.0, 10),
        (-0.0010, -0.008, 1.0, 10),
    ] {
        let crease = SlightCrease {
            below: front,
            above: front,
            lean,
            known: LINEAR_RESOLUTION,
        };
        let (found, apart, widest) = rounded_beside_a_slight_crease(crease, r);
        assert_eq!(found, faces, "{crease:?}, r = {r}");
        assert!(
            widest <= apart + 2.0 * LINEAR_RESOLUTION,
            "{crease:?}, r = {r}: a corner of {widest}"
        );
    }
}

#[test]
fn two_rounds_join_at_a_loose_crease_whose_tolerance_a_corner_at_their_vertex_does_not_hold() {
    // The balls pass the crease 9·10⁻⁴ mm beside the vertex. A corner in the cross section through the vertex would
    // hold the crease at that distance, but not with its own tolerance of 1.5·10⁻⁴ mm on top. At the crease it needs
    // that tolerance and half the way between both contacts.
    let known = 1.5e-4;
    for (front, lean, r) in [
        (0.0004, 0.0009, 1.0),
        (0.0004, -0.0009, 1.0),
        (0.0001, 0.0003, 3.0),
        (-0.0001, -0.0003, 3.0),
    ] {
        let crease = SlightCrease {
            below: front,
            above: front,
            lean,
            known,
        };
        let (faces, apart, widest) = rounded_beside_a_slight_crease(crease, r);
        assert_eq!(faces, 9, "{crease:?}, r = {r}");
        let needed = (apart / 2.0 + known).max(apart + LINEAR_RESOLUTION);
        assert!(
            widest <= needed + 2.0 * LINEAR_RESOLUTION,
            "{crease:?}, r = {r}: a corner of {widest}"
        );
    }
}

#[test]
fn two_rounds_beside_a_crease_that_opens_with_the_depth_share_one_corner_or_meet_in_a_mitre() {
    // The front is flat at the edge and bends more and more above it, as two fitted faces do that are tangent at their
    // foot, and the crease between them is known to 1.55·10⁻⁴ mm. The larger the ball, the farther beside the vertex
    // it passes the crease, and the farther apart it touches both sides. Up to r = 1.3 one corner at the vertex holds
    // that, with a tolerance of up to 10⁻³ mm. From r = 2.3 on both contacts lie farther apart than that, and the two
    // are bands of their own that meet in a mitre, whose corners need no more than the crease does. Between those radii
    // neither is so.
    let crease = SlightCrease {
        below: 0.0,
        above: 4.79e-3,
        lean: 5.25e-4,
        known: 1.55e-4,
    };
    for (steps, corner) in [(5..=13, MAX_LOCAL_TOL), (23..=40, 1.1 * crease.known)] {
        for step in steps {
            let r = f64::from(step) / 10.0;
            let (faces, _, widest) = rounded_beside_a_slight_crease(crease, r);
            assert_eq!(faces, 9, "r = {r}");
            assert!(widest < corner, "r = {r}: a corner of {widest}");
        }
    }
}

#[test]
fn two_rounds_whose_contact_curves_meet_on_the_creases_at_their_vertex_meet_in_a_mitre() {
    // A square turned by 45° in the ground plane, swept up along z and on along a line turned about y by a slight
    // corner: the two faces beside its corner (0, 5) crease at the corner of the path, one as a ridge and one as a
    // valley, and the two edges of that corner meet at a vertex of four edges. Both rounded with r = 1: the contact
    // curves of both rounds meet on each crease, in the plane that halves the corner, and the two rounds meet in a
    // mitre between those two points. The rounds are cylinders cut by that plane, so the
    // volume is that of the straight prism, 50 · 40, less the round of 40 along its rim.
    let r = 1.0;
    for degrees in [0.3_f64, 3.0] {
        let corner = degrees.to_radians();
        let mut world = World::new();
        let square = [
            Vec3::new(5.0, 0.0, 0.0),
            Vec3::new(0.0, 5.0, 0.0),
            Vec3::new(-5.0, 0.0, 0.0),
            Vec3::new(0.0, -5.0, 0.0),
        ];
        let profile = sheet(&mut world, &[crate::sweep_tests::polygon(&square)]);
        let bend = Vec3::new(0.0, 0.0, 20.0);
        let on = bend + Vec3::new(sin(corner), 0.0, cos(corner)) * 20.0;
        let path = crate::sweep_tests::in_xz(
            vec![
                crate::sweep_tests::straight(Vec3::ZERO, bend),
                crate::sweep_tests::straight(bend, on),
            ],
            false,
        );
        let body = world
            .sweep(
                profile,
                &path,
                Name::numbered(None, Token::Body, 2),
                crate::sweep_tests::by_cell,
            )
            .expect("a swept prism");
        world.remove_body(profile);
        name_all(&mut world);
        let rim: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| e.vertices().all(|v| (v.point().y - 5.0).abs() < 1e-9))
            .map(|e| e.id())
            .collect();
        assert_eq!(rim.len(), 2, "the corner (0, 5) swept along both lines");
        fillet(&mut world, body, &[(rim, r)]).expect("both rounds");
        assert_eq!(
            world.body(body).faces().count(),
            12,
            "the prism and two rounds, at {degrees}°"
        );
        assert_valid_with_volume(&mut world, body, 2000.0 - (1.0 - PI / 4.0) * r * r * 40.0);
    }
}

#[test]
fn a_blend_stands_on_the_face_its_contact_point_lies_on_however_many_smooth_edges_away() {
    // A cube of 10 made of slabs side by side, the first ones 0.3 thick, united and not merged: its top and its walls
    // at y = 0 and y = 10 are strips of one plane each, with smooth edges between them. The round of r = 1 of the top
    // edge of the first slab has its contact line on the top 1 from that edge, beyond one smooth edge or two: the ball
    // never stands on the strips between and stands on the face beyond from the start, whatever its curve, and so does
    // the ball of a chamfer of equal widths. A chamfer of 1 and 0.7 keeps its chord, which ends on the same plane,
    // whether its sizes are offsets or lengths from the edge or one of them follows from an angle. At its ends the
    // walls of the slabs cut it, each where it lies on it. The body is the cube with that edge blended, as on the
    // merged cube.
    let r = 1.0;
    let rounded = |cuts: &[f64], merged: bool, section: &Arc<BlendSection>, taken: Option<f64>| {
        let mut world = World::new();
        let walls: Vec<f64> = std::iter::once(0.0).chain(cuts.iter().copied()).chain([10.0]).collect();
        let slabs: Vec<BodyId> = walls
            .windows(2)
            .zip(1..)
            .map(|(w, n)| block(&mut world, n, Vec3::new(w[0], 0.0, 0.0), Vec3::new(w[1], 10.0, 10.0)))
            .collect();
        let body = slabs[0];
        let united = world
            .boolean(body, &slabs[1..], BoolOp::Unite)
            .expect("slabs side by side");
        if merged {
            world.merge_faces_along(&united.edges);
        }
        name_all(&mut world);
        let on_the_top = world
            .body(body)
            .faces()
            .filter(|f| {
                f.lanes()
                    .all(|l| l.start_vertex().is_some_and(|v| (v.point().z - 10.0).abs() < 1e-9))
            })
            .count();
        assert_eq!(
            on_the_top,
            if merged { 1 } else { cuts.len() + 1 },
            "the strips of the top"
        );
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 10.0, 10.0));
        let chains = [(vec![edge], section.clone())];
        blend_sections(&mut world, body, &chains, BlendOptions::default()).expect("the blend of the top edge");
        let properties = world.body(body).mass_properties(VOLUME_TARGET).expect("converges");
        let volume = taken.map_or(properties.volume, |area| 1000.0 - area * 10.0);
        assert_valid_with_volume(&mut world, body, volume);
        (properties.volume, properties.centroid)
    };
    let chamfer = |left: f64, right: f64| BlendSection::Chamfer(Law::Constant(left), Law::Constant(right));
    let from_edge = BlendSection::EdgeChord;
    // The length 1 on one side, and the angle at which the chord ends 0.7 from the edge on the other.
    let at_an_angle = |side: SupportSide| {
        from_edge(EdgeChord::LengthAngle {
            side,
            length: 1.0,
            angle: atan2(0.7, 1.0),
        })
    };
    // The area that each section takes from the corner; that of the conic is not asked.
    let sections = [
        (BlendSection::circular(Law::Constant(r)), Some((1.0 - PI / 4.0) * r * r)),
        (BlendSection::conic(Law::Constant(r), Law::Constant(0.6)), None),
        (chamfer(1.0, 1.0), Some(0.5)),
        (chamfer(1.0, 0.7), Some(0.35)),
        (chamfer(0.7, 1.0), Some(0.35)),
        (from_edge(EdgeChord::Lengths([1.0, 0.7])), Some(0.35)),
        (from_edge(EdgeChord::Lengths([0.7, 1.0])), Some(0.35)),
        (at_an_angle(SupportSide::Left), Some(0.35)),
        (at_an_angle(SupportSide::Right), Some(0.35)),
    ];
    for (section, taken) in sections {
        let section = Arc::new(section);
        for cuts in [&[0.3][..], &[0.3, 0.6][..]] {
            let [general, special] = [true, false].map(|merged| rounded(cuts, merged, &section, taken));
            assert!(
                general.1.dist(special.1) < 1e-6 && (general.0 - special.0).abs() < 1e-6,
                "{special:?} and {general:?} for {cuts:?} and {section:?}"
            );
        }
    }
}

/// A plate of 10 × 10 with its top at z = 0, whose side x = 0 is `side` high and goes on in the round of `below` of
/// the lower edge, with the upper edge of that side.
fn plate_on_a_round(world: &mut World, side: f64, below: f64) -> (BodyId, EdgeId) {
    let bottom = -side - below;
    let body = block(world, 1, Vec3::new(0.0, 0.0, bottom), Vec3::new(10.0, 10.0, 0.0));
    name_all(world);
    let lower = edge_between(world, body, Vec3::new(0.0, 0.0, bottom), Vec3::new(0.0, 10.0, bottom));
    fillet(world, body, &[(vec![lower], below)]).expect("the round below the side");
    name_all(world);
    let upper = edge_between(world, body, Vec3::ZERO, Vec3::new(0.0, 10.0, 0.0));
    (body, upper)
}

/// The volume of the plate of [`plate_on_a_round`] with the upper edge of its side chamfered by `section`, checked,
/// with the chamfer in place of the side.
fn chamfered_plate(side: f64, below: f64, section: BlendSection) -> f64 {
    let mut world = World::new();
    let (body, edge) = plate_on_a_round(&mut world, side, below);
    let faces = world.body(body).faces().count();
    let chains = [(vec![edge], Arc::new(section))];
    blend_sections(&mut world, body, &chains, BlendOptions::default()).expect("the chamfer");
    assert_eq!(
        world.body(body).faces().count(),
        faces,
        "the chamfer in place of the side"
    );
    let properties = world.body(body).mass_properties(VOLUME_TARGET).expect("converges");
    assert_valid_with_volume(&mut world, body, properties.volume);
    properties.volume
}

#[test]
fn a_chamfer_wider_than_the_side_it_stands_on_stands_on_the_round_below_it() {
    // The side is 0.3 high and goes on in a round of 2 about (2, −0.3). Seen along y, the ball of the chamfer has its
    // centre w below the top and w inside the round; the contacts are the feet of the centre on both. The chamfer takes
    // the quadrilateral of the corner, the end of the side and both contacts, and the segment between the round and the
    // chord of its part.
    const SIDE: f64 = 0.3;
    const BELOW: f64 = 2.0;
    for w in [0.4, 0.5, 0.8, 1.0] {
        let (inner, drop) = (BELOW - w, w - SIDE);
        let from_axis = sqrt(inner * inner - drop * drop);
        let top = BELOW - from_axis;
        let share = BELOW / inner;
        let (x, z) = (BELOW - from_axis * share, -SIDE - drop * share);
        // The triangles (0, 0), (0, −side), (x, z) and (0, 0), (x, z), (top, 0).
        let corner = (SIDE * x - z * top) / 2.0;
        let turned = asin(drop / inner);
        let segment = BELOW * BELOW * (turned - sin(turned)) / 2.0;
        let plate = 10.0 * (SIDE + BELOW) - (1.0 - PI / 4.0) * BELOW * BELOW;
        let expected = 10.0 * (plate - corner - segment);
        let got = chamfered_plate(SIDE, BELOW, BlendSection::Chamfer(Law::Constant(w), Law::Constant(w)));
        assert!((got - expected).abs() < 1e-6, "{w}: {got} against {expected}");
    }
}

#[test]
fn a_chamfer_without_a_ball_for_the_round_below_a_side_keeps_its_chord_and_runs_past_it() {
    // The side is 0.3 high and goes on in a round. A chamfer of two widths keeps its chord from the top to the plane of
    // the side below the end of the side, and so does one of equal widths whose ball is larger than the round: the round
    // trims the chord. So does one whose widths are lengths from the edge, or a length and the angle that gives the
    // other: the lengths are those on the two faces of the edge.
    const SIDE: f64 = 0.3;
    let expected = |below: f64, down: f64, across: f64| {
        // What the chamfer takes at the depth d: it lies across · (1 − d / down) from the plane of the side.
        let taken = |d: f64| {
            let within = d - SIDE;
            let round = if within > 0.0 {
                below - sqrt(below * below - within * within)
            } else {
                0.0
            };
            across * (1.0 - d / down) - round
        };
        // The round meets the chamfer where nothing is left to take.
        let (mut lo, mut hi) = (SIDE, down.min(SIDE + below));
        for _ in 0..60 {
            let middle = (lo + hi) / 2.0;
            if taken(middle) > 0.0 {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        let area = Quadrature::integrate(taken, 0.0, SIDE, VOLUME_TARGET).expect("a line")
            + Quadrature::integrate(taken, SIDE, lo, VOLUME_TARGET).expect("a smooth integrand converges");
        10.0 * (10.0 * (SIDE + below) - (1.0 - PI / 4.0) * below * below - area)
    };
    let offsets = |left: f64, right: f64| BlendSection::Chamfer(Law::Constant(left), Law::Constant(right));
    let lengths = |left: f64, right: f64| BlendSection::EdgeChord(EdgeChord::Lengths([left, right]));
    let angle = |left: f64, right: f64| {
        BlendSection::EdgeChord(EdgeChord::LengthAngle {
            side: SupportSide::Right,
            length: right,
            angle: atan2(left, right),
        })
    };
    let measures: [&dyn Fn(f64, f64) -> BlendSection; 3] = [&offsets, &lengths, &angle];
    for (below, a, b) in [(2.0, 1.0, 0.4), (2.0, 0.8, 0.6), (0.5, 1.0, 0.6), (0.5, 1.0, 1.0)] {
        for of in measures {
            // The direction of the edge decides which width is that on the top: each of the two orders is one of the
            // two chamfers.
            let mut got = [
                chamfered_plate(SIDE, below, of(a, b)),
                chamfered_plate(SIDE, below, of(b, a)),
            ];
            let mut calculated = [expected(below, a, b), expected(below, b, a)];
            got.sort_by(f64::total_cmp);
            calculated.sort_by(f64::total_cmp);
            for (got, expected) in got.iter().zip(calculated) {
                assert!(
                    (got - expected).abs() < 1e-6,
                    "{:?} over a round of {below}: {got} against {expected}",
                    of(a, b)
                );
            }
        }
    }
}

#[test]
fn a_chamfer_of_two_lengths_wider_than_a_side_that_rises_in_an_inner_round_stands_on_the_round() {
    // Seen along z, the side y = 0 is 0.5 wide and rises beyond that in a round of 1.5 about (0.5, 1.5); the other side
    // is x = 0. On the plane of the first side the chord would end under the round, inside the material: it stands on the
    // round, as far from the edge as its length says. The chamfer takes the quadrilateral of the edge, both contacts and
    // the end of the side, without the segment between the round and the chord of its part. The same outline cut out of a
    // block has an inner edge there, and its chamfer fills as much.
    const WIDTH: f64 = 0.5;
    const ROUND: f64 = 1.5;
    let centre = Vec3::new(WIDTH, ROUND, 0.0);
    let outline = |z: f64| {
        let corners = [
            Vec3::ZERO,
            Vec3::new(0.0, -10.0, 0.0),
            Vec3::new(10.0, -10.0, 0.0),
            Vec3::new(10.0, 5.0, 0.0),
            Vec3::new(WIDTH + ROUND, 5.0, 0.0),
            Vec3::new(WIDTH + ROUND, ROUND, 0.0),
            Vec3::new(WIDTH, 0.0, 0.0),
        ]
        .map(|corner| corner + Vec3::Z * z)
        .to_vec();
        let mut segments: Vec<ProfileSegment> = (0..corners.len())
            .map(|i| segment(corners[i], corners[(i + 1) % corners.len()], i as u32 + 1))
            .collect();
        segments[5] = ProfileSegment {
            curve: Curve::Circle(Circle::new(
                Frame::new(centre + Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel"),
                ROUND,
            )),
            t0: -PI / 2.0,
            t1: 0.0,
            direction: Direction::Against,
            name: Name::numbered(None, Token::Circle, 6),
        };
        [ProfileLoop { segments, corners }]
    };
    let taken = |along: f64, down: f64| {
        // The contact p on the round: |p| = along and |p − centre| = ROUND.
        let from_edge = centre.dot(centre);
        let share = (along * along + from_edge - ROUND * ROUND) / 2.0;
        let across = sqrt(along * along * from_edge - share * share);
        let (x, y) = (
            (centre.x * share + centre.y * across) / from_edge,
            (centre.y * share - centre.x * across) / from_edge,
        );
        let chord = sqrt((x - WIDTH) * (x - WIDTH) + y * y);
        let turned = 2.0 * asin(chord / (2.0 * ROUND));
        (x * down - WIDTH * y) / 2.0 - ROUND * ROUND * (turned - sin(turned)) / 2.0
    };
    let height = 10.0;
    for inner in [false, true] {
        for (a, b) in [(1.0, 1.0), (1.2, 0.7), (0.7, 1.2)] {
            // Which of the two lengths lies on the round is decided by the direction of the edge.
            let mut got = Vec::new();
            for lengths in [[a, b], [b, a]] {
                let mut world = World::new();
                let body = if inner {
                    let body = block(
                        &mut world,
                        2,
                        Vec3::new(-5.0, -15.0, 0.0),
                        Vec3::new(15.0, 10.0, height),
                    );
                    let tool = extruded(&mut world, 1, -1.0, &outline(-1.0), height + 2.0);
                    world.boolean(body, &[tool], BoolOp::Subtract).expect("the pocket");
                    body
                } else {
                    extruded(&mut world, 1, 0.0, &outline(0.0), height)
                };
                name_all(&mut world);
                let volume_of = |world: &World| {
                    let properties = world.body(body).mass_properties(VOLUME_TARGET).expect("converges");
                    properties.volume
                };
                let before = volume_of(&world);
                let edge = edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, height));
                let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths)));
                blend_sections(&mut world, body, &[(vec![edge], section)], BlendOptions::default())
                    .unwrap_or_else(|failure| panic!("{lengths:?}, inner {inner}: {failure:?}"));
                let after = volume_of(&world);
                assert_valid_with_volume(&mut world, body, after);
                got.push(if inner { after - before } else { before - after });
            }
            let mut expected = [height * taken(a, b), height * taken(b, a)];
            got.sort_by(f64::total_cmp);
            expected.sort_by(f64::total_cmp);
            for (got, expected) in got.iter().zip(expected) {
                assert!(
                    (got - expected).abs() < 1e-6,
                    "{a} and {b}, inner {inner}: {got} against {expected}"
                );
            }
        }
    }
}

/// How far the contact points of the chamfer faces `chamfers` of `body` lie from the curves `rim` with their ranges,
/// the edges the chamfer replaced: the smallest and the largest distance at the contact points where `of` admits the
/// normal of the face beside the chamfer. A contact point lies on the edge between a chamfer face and a face that is
/// none, and in the plane across the rim at its own point, which is the nearest one where the rim bends less tightly
/// than the point is far.
fn contact_distances(
    world: &World,
    chamfers: &[FaceId],
    rim: &[(Curve, f64, f64)],
    of: impl Fn(Vec3) -> bool,
) -> (f64, f64) {
    /// The points of each contact edge that are measured, its ends among them.
    const POINTS: u32 = 9;
    let (mut smallest, mut largest) = (f64::INFINITY, 0.0_f64);
    for lane in chamfers.iter().flat_map(|&f| world.face(f).lanes().collect::<Vec<_>>()) {
        let edge = lane.edge();
        let beside = edge
            .lanes()
            .find(|l| !chamfers.contains(&l.face().id()))
            .map(|l| (l.face(), l.pcurve()));
        let Some((face, on_face)) = beside else {
            continue;
        };
        for i in 0..POINTS {
            let t = edge.t0() + (edge.t1() - edge.t0()) * f64::from(i) / f64::from(POINTS - 1);
            if !of(face.normal(on_face.eval(t))) {
                continue;
            }
            let p = edge.curve().eval(t);
            let distance = rim
                .iter()
                .map(|(curve, from, to)| curve.project(p, *from, *to).1)
                .fold(f64::INFINITY, f64::min);
            (smallest, largest) = (smallest.min(distance), largest.max(distance));
        }
    }
    (smallest, largest)
}

#[test]
fn a_chamfer_of_two_lengths_goes_on_over_the_edge_that_opens_from_a_joint_of_its_chain() {
    // Both halves of the straight edge at the foot of the loft, whose side faces are tangent at the vertex between the
    // halves and open above it. The edge between them rises across the halves or leaves their plane to one side, where
    // the contact on the side passes over it beside the joint. At the share s of a half, from its outer end to the
    // vertex, the side leaves the vertical by the slope 0.2 · s, and the section of the chamfer has the area
    // a · b / 2 · 1 / √(1 + 0.04 s²). Where the corner moves along the edge as well, the side faces at one height hold
    // the same slopes, spread over other parts of the edge, and the chamfer takes the same volume.
    let (a, b) = (1.0, 0.7);
    let halves_length = 10.0;
    // The mean of 1 / √(1 + 0.04 s²) for s from 0 to 1: asinh(0.2) / 0.2.
    let mean_sine = 0.993_450_551_746_207;
    let taken = halves_length * a * b / 2.0 * mean_sine;
    for corner in [(12.0, 5.0), (12.0, 9.0), (8.0, 5.0), (8.0, 9.0)] {
        for lengths in [[a, b], [b, a]] {
            let mut world = World::new();
            let body = pentagons_lofted_with_corners(&mut world, (10.0, 5.0), corner, 0.0);
            name_all(&mut world);
            let volume = world
                .body(body)
                .mass_properties(VOLUME_TARGET)
                .expect("converges")
                .volume;
            let middle = Vec3::new(10.0, 5.0, 0.0);
            let halves = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0)];
            let edges = halves.map(|end| edge_between(&world, body, end, middle));
            let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths)));
            blend_sections(&mut world, body, &[(edges.to_vec(), section)], BlendOptions::default())
                .unwrap_or_else(|failure| panic!("{lengths:?} to {corner:?}: {failure:?}"));
            assert_valid_with_volume(&mut world, body, volume - taken);
        }
    }
}

#[test]
fn a_chamfer_of_two_lengths_around_a_rim_with_one_corner_meets_itself_there_in_a_mitre() {
    // The rim of the drop is one chain that ends at its corner from both sides. The faces of its first and last edge
    // meet there in an edge as sharp as the corner, over which no contact passes: each band ends in the mitre. The
    // outline inset by d is the drop scaled by 1 − d / r about the centre of the arc, which all its edges touch, so
    // the chamfer takes the area of the drop times b · (a / r − (a / r)² / 3), a below and b up the walls.
    let area = DROP_RADIUS * DROP_RADIUS * (sqrt(3.0) + 2.0 * PI / 3.0);
    for (a, b) in [(1.0, 0.7), (0.7, 1.0)] {
        let mut taken = Vec::new();
        for lengths in [[a, b], [b, a]] {
            let mut world = World::new();
            let (body, rim) = drop_prism(&mut world);
            let section = Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths)));
            blend_sections(&mut world, body, &[(rim, section)], BlendOptions::default()).expect("the chamfer");
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
            let left = world
                .body(body)
                .mass_properties(VOLUME_TARGET)
                .expect("converges")
                .volume;
            taken.push(10.0 * area - left);
        }
        let expected = |a: f64, b: f64| {
            let inset = a / DROP_RADIUS;
            area * b * (inset - inset * inset / 3.0)
        };
        // Which side has the first length depends on the direction of the chain.
        let sides = [[expected(a, b), expected(b, a)], [expected(b, a), expected(a, b)]];
        assert!(
            sides.iter().any(|e| (0..2).all(|k| (taken[k] - e[k]).abs() < 1e-6)),
            "{taken:?} against {sides:?}"
        );
    }
}

#[test]
fn a_chamfer_of_two_lengths_goes_on_over_the_smooth_edges_of_a_slanted_rim_with_its_lengths() {
    // The whole rim of the slanted top of the rounded block chamfered from one edge by propagation. On a side the
    // contact curve crosses the vertical smooth edge to the cylinder of the corner beside the joint of the rim there,
    // before or behind it as the rim falls or rises. The cylinder is the next support on that side of the chain: the
    // chamfer goes on over it, and both pieces have the same contact points at the joint. The rim opens between 84° and
    // 96°, so constant offsets would miss the lengths by a tenth. The rim bends by at most 1/3 per unit and the contact
    // points lie at most 1 from it, so its nearest point to a contact point is their own point of the edge.
    let (long, short) = (1.0, 0.6);
    let mut found = Vec::new();
    for lengths in [[long, short], [short, long]] {
        let mut world = World::new();
        let body = slanted_rounded_block(&mut world);
        let around: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| {
                // The rim lies in the slanted plane, between 6.75 and 9.25 high.
                [e.t0(), (e.t0() + e.t1()) / 2.0].iter().all(|&t| {
                    let p = e.curve().eval(t);
                    (p.z - (SLANT.0 - SLANT.1 * p.x - SLANT.2 * p.y)).abs() < 1e-6
                })
            })
            .map(|e| e.id())
            .collect();
        assert_eq!(around.len(), 8, "four lines and four arcs");
        let rim: Vec<(Curve, f64, f64)> = around
            .iter()
            .map(|&e| {
                let e = world.edge(e);
                (e.curve().clone(), e.t0(), e.t1())
            })
            .collect();
        let chains = [(
            vec![around[0]],
            Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths(lengths))),
        )];
        let made = blend_sections(&mut world, body, &chains, BlendOptions::default()).expect("the chamfer");
        assert!(made.faces.len() >= 8, "a piece per edge, got {}", made.faces.len());
        let on_top = contact_distances(&world, &made.faces, &rim, |n| n.z.abs() > 0.5);
        let on_the_sides = contact_distances(&world, &made.faces, &rim, |n| n.z.abs() < 0.5);
        for (smallest, largest) in [on_top, on_the_sides] {
            assert!(
                largest - smallest < 1e-5,
                "one length on each side: {smallest} to {largest}"
            );
        }
        found.push([on_top.0, on_the_sides.0]);
        let properties = world.body(body).mass_properties(ROLLED_MASS_TARGET).expect("converges");
        assert_valid_with_volume_to(&mut world, body, properties.volume, ROLLED_MASS_TARGET);
    }
    // The direction of the first edge decides which length is that on the top: each of the two orders is one of the two
    // chamfers.
    found.sort_by(|a, b| a[0].total_cmp(&b[0]));
    for (got, expected) in found.iter().flatten().zip([short, long, long, short]) {
        assert!((got - expected).abs() < 1e-5, "{found:?}");
    }
}

#[test]
fn a_ball_that_stands_beyond_its_support_from_the_start_stands_where_its_other_side_holds_its_support() {
    // A cube of 10 made of four prisms, united and not merged, its top edge along y at x = 0 rounded with r = 1; the
    // edge runs from (0, 10, 10) to (0, 0, 10), and d below is the distance from its start. The top is a strip 0.3 wide
    // along the edge (its face), and beyond it a triangle that reaches x = 1 up to d = 2 and the rest of the top: the
    // contact line x = 1 lies beyond the strip over the whole edge, on the triangle up to d = 2 and on the rest beyond.
    // The wall x = 0 is cut along the line from (0, 10, 8.8) to the end (0, 0, 10) of the edge: its contact line z = 9
    // lies on the part that holds the edge up to d = 5/3 and on the other part beyond. The strip keeps its shape
    // between its corners at d = 0, 6 and 10; at its first station, d = 3, the contact point on the top lies on the rest
    // of the top, while the one on the wall lies off the face of the edge. Stood there, the piece held its two supports
    // nowhere (the wall leaves its face at 5/3, the top comes onto the rest at 2): the part kept up to 5/3 stood on the
    // rest with its contact curve on the triangle all along, the triangle was never cut, and the round failed with
    // `Unclosed`. Stood where the wall holds its face, on the triangle, every part stands on the faces its contact
    // curves lie on, and the body is the cube with that edge rounded, as on the cube of one Face per side.
    let r = 1.0;
    let rounded = |pieces: bool| {
        let mut world = World::new();
        let body = if pieces {
            let prism = |world: &mut World, n: u32, (normal, axis): (Vec3, Vec3), points: &[Vec3], by: Vec3| {
                let frame = Frame::new(Vec3::ZERO, normal, axis).expect("not parallel");
                let count = points.len();
                let loops = [ProfileLoop {
                    segments: (0..count)
                        .map(|i| segment(points[i], points[(i + 1) % count], i as u32 + 1))
                        .collect(),
                    corners: points.to_vec(),
                }];
                boolean_tests::extruded_along(world, n, frame, &loops, by)
            };
            let across = (Vec3::X, Vec3::Y);
            let up = (Vec3::Z, Vec3::X);
            let wall = |y: f64, z: f64| Vec3::new(0.0, y, z);
            let top = |x: f64, y: f64| Vec3::new(x, y, 0.0);
            let strip = Vec3::new(0.3, 0.0, 0.0);
            let height = Vec3::new(0.0, 0.0, 10.0);
            let holding = prism(
                &mut world,
                1,
                across,
                &[wall(10.0, 8.8), wall(10.0, 10.0), wall(0.0, 10.0)],
                strip,
            );
            let below = prism(
                &mut world,
                2,
                across,
                &[wall(0.0, 0.0), wall(10.0, 0.0), wall(10.0, 8.8), wall(0.0, 10.0)],
                strip,
            );
            let triangle = prism(
                &mut world,
                3,
                up,
                &[top(0.3, 10.0), top(0.3, 4.0), top(1.35, 10.0)],
                height,
            );
            let rest = prism(
                &mut world,
                4,
                up,
                &[
                    top(1.35, 10.0),
                    top(0.3, 4.0),
                    top(0.3, 0.0),
                    top(10.0, 0.0),
                    top(10.0, 10.0),
                ],
                height,
            );
            world
                .boolean(holding, &[below, triangle, rest], BoolOp::Unite)
                .expect("four prisms side by side");
            holding
        } else {
            block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0))
        };
        name_all(&mut world);
        let faces = world.body(body).faces().count();
        assert_eq!(faces, if pieces { 15 } else { 6 }, "the faces of the cube");
        let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 10.0, 10.0));
        fillet(&mut world, body, &[(vec![edge], r)]).expect("the round of the top edge");
        assert_valid_with_volume(&mut world, body, 1000.0 - (1.0 - PI / 4.0) * r * r * 10.0);
        world
            .body(body)
            .mass_properties(VOLUME_TARGET)
            .expect("converges")
            .centroid
    };
    let (general, special) = (rounded(false), rounded(true));
    assert!(general.dist(special) < 1e-6, "centroids {special:?} and {general:?}");
}

/// The slope per unit of height at which the front split of [`parallelepiped_cut_beside_a_vertex`] leans, and the
/// slope per unit of y at which its top split leans, both towards the end of the edge (x grows).
const TOP_LEAN: f64 = 0.5;

/// A parallelepiped of 10 (its base the square [0, 10]², sheared by `bx` in x over the height 10) cut by a plane
/// through the vertex V of its top front edge, whose two halves are united and not merged: the top and the front
/// are each two faces of one plane with a smooth edge between them, both from V. The top edge splits at V into two
/// edges. The contact curves of a round of radius `r` of the half beyond V cross the smooth edges at the distance
/// `r` · [`TOP_LEAN`] from V on the top, and `apart` before or after that on the front. The body and the two halves
/// of the top front edge, in the order of x.
fn parallelepiped_cut_beside_a_vertex(world: &mut World, r: f64, apart: f64) -> (BodyId, [EdgeId; 2]) {
    let front_lean = TOP_LEAN - apart / r;
    let shear = Vec3::new(-10.0 * front_lean, 0.0, 10.0);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let prism = |world: &mut World, n: u32, corners: &[(f64, f64)]| {
        let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
        let count = points.len();
        let loops = [ProfileLoop {
            segments: (0..count)
                .map(|i| segment(points[i], points[(i + 1) % count], i as u32 + 1))
                .collect(),
            corners: points.clone(),
        }];
        boolean_tests::extruded_along(world, n, frame, &loops, shear)
    };
    // The cut runs from (5, 0) to (10, 10) in the base, a slope of 1 / TOP_LEAN in y per x.
    let behind = prism(world, 1, &[(0.0, 0.0), (5.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
    let beyond = prism(world, 2, &[(5.0, 0.0), (10.0, 0.0), (10.0, 10.0)]);
    world
        .boolean(behind, &[beyond], BoolOp::Unite)
        .expect("the halves share their cut");
    name_all(world);
    let mut halves: Vec<(f64, EdgeId)> = world
        .body(behind)
        .edges()
        .filter(|e| {
            e.vertices()
                .all(|v| v.point().y.abs() < 1e-9 && (v.point().z - 10.0).abs() < 1e-9)
        })
        .map(|e| (e.vertices().map(|v| v.point().x).sum::<f64>(), e.id()))
        .collect();
    halves.sort_by(|a, b| a.0.total_cmp(&b.0));
    let ids: Vec<EdgeId> = halves.into_iter().map(|(_, e)| e).collect();
    (behind, [ids[0], ids[1]])
}

#[test]
fn the_changes_of_both_sides_within_the_minimum_size_are_one_change_and_give_the_body_of_changes_apart() {
    // The contact curves of the round of r = 1 of the half of the edge beyond V cross the smooth edges of the top and
    // of the front `apart` from each other along the edge, and the support of each side changes there. Where the
    // crossings lie within the minimum size of each other (10⁻⁴ mm for the linear resolution), the part of the round
    // between them is no part of its own: both sides change at once, and the body has no edge shorter than the
    // minimum size. The cut does not change the body: the round of the parallelepiped has its volume and its centre
    // however the top and the front are split (the shear that moves the crossings is taken off the centroid), so the
    // crossings certainly farther apart than the minimum size (one side at a time, with a part between them) give
    // the general case.
    let r = 1.0;
    let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    // The cross section of the round of an edge of 10 between two planes at a right angle, of the quarter cylinder.
    let expected = 1000.0 - (1.0 - PI / 4.0) * r * r * 10.0;
    let built = |apart: f64| {
        let mut world = World::new();
        let (body, halves) = parallelepiped_cut_beside_a_vertex(&mut world, r, apart);
        fillet(&mut world, body, &[(halves.to_vec(), r)]).expect("the round of both halves of the edge");
        assert_valid_with_volume(&mut world, body, expected);
        let shortest = world
            .body(body)
            .edges()
            .map(|e| e.curve().length(e.t0(), e.t1()).expect("an edge has a length"))
            .fold(f64::INFINITY, |least, length| least.min(length));
        // The body is sheared in x by its height, the more the closer the crossings lie: the centroid of the body
        // before the shear, which is the same for every cut.
        let centroid = world
            .body(body)
            .mass_properties(VOLUME_TARGET)
            .expect("converges")
            .centroid;
        let unsheared = Vec3::new(centroid.x + (TOP_LEAN - apart / r) * centroid.z, centroid.y, centroid.z);
        (world.body(body).faces().count(), shortest, unsheared)
    };
    let (general_faces, general_shortest, general) = built(0.01);
    assert_eq!(general_faces, 13, "the part between the changes is a piece of its own");
    assert!(
        general_shortest > minimum,
        "the part is longer than the minimum size: {general_shortest}"
    );
    for apart in [5e-5, -5e-5, 0.0] {
        let (faces, shortest, centroid) = built(apart);
        assert_eq!(faces, 12, "apart by {apart}: no part between the changes");
        assert!(
            shortest > minimum,
            "apart by {apart}: no edge shorter than the minimum size, got {shortest}"
        );
        assert!(
            centroid.dist(general) < 1e-6,
            "apart by {apart}: the centroid {centroid:?} against {general:?}"
        );
    }
    // A hair above the minimum size, certainly longer by the tolerance: a part of its own, as in the general case.
    let (faces, _, centroid) = built(minimum + 3.0 * LINEAR_RESOLUTION);
    assert_eq!(
        faces, 13,
        "farther apart than the minimum size by more than a tolerance"
    );
    assert!(centroid.dist(general) < 1e-6, "{centroid:?} against {general:?}");
}

/// A plate 10 by 10 and 2 thick with a gable roof 6 long on it, a triangle of the width of the plate with its apex
/// over the side y = 10 of the plate: the body and the ridge, from (0, 10, 2) to (0, 10, 8). The top of the plate
/// shows as two triangles beside the roof, which meet in the point where the ridge ends.
pub(crate) fn gable_on_a_plate(world: &mut World) -> (BodyId, EdgeId) {
    let plate = block(world, 1, Vec3::new(-5.0, 0.0, 0.0), Vec3::new(5.0, 10.0, 2.0));
    let roof = prism_at(world, 2, &[(-5.0, 0.0), (5.0, 0.0), (0.0, 10.0)], 2.0, 6.0);
    let united = world
        .boolean(plate, &[roof], BoolOp::Unite)
        .expect("the roof on the plate");
    world.merge_faces_along(&united.edges);
    name_all(world);
    let ridge = edge_between(world, plate, Vec3::new(0.0, 10.0, 2.0), Vec3::new(0.0, 10.0, 8.0));
    (plate, ridge)
}

#[test]
fn two_faces_on_one_plane_that_meet_at_the_end_of_a_ridge_cap_its_round_as_one_face() {
    // A plate 10 by 10 and 2 thick, and on it a gable roof 6 long: a triangle of the width of the plate with its apex
    // over the far side of the plate. The top of the plate shows as two triangles beside the roof, which meet in the
    // point where the ridge ends; the side of the plate lies between them around that point. The round of the ridge
    // is capped there by the top of the plate, by both triangles as one face: they are united under its end.
    //
    // The roof planes stand at α = 2 · atan(1/2) to each other, and the round takes r² · (cot(α/2) − (π − α)/2) =
    // r² · (2 − (π − α)/2) along the ridge, between two planes across it.
    let r = 1.0;
    let mut world = World::new();
    let (plate, ridge) = gable_on_a_plate(&mut world);
    let before = world.body(plate).faces().count();
    let on_the_top = |world: &World| {
        world
            .body(plate)
            .faces()
            .filter(|f| {
                f.lanes()
                    .all(|l| l.start_vertex().is_some_and(|v| (v.point().z - 2.0).abs() < 1e-9))
            })
            .count()
    };
    assert_eq!(on_the_top(&world), 2, "two triangles of the top beside the roof");
    let result = fillet(&mut world, plate, &[(vec![ridge], r)]).expect("the round of the ridge");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(on_the_top(&world), 1, "one face of the top under the end of the round");
    assert_eq!(world.body(plate).faces().count(), before, "one face more, one fewer");
    let alpha = 2.0 * atan2(1.0, 2.0);
    let lost = r * r * (2.0 - (PI - alpha) / 2.0) * 6.0;
    assert_valid_with_volume(&mut world, plate, 200.0 + 300.0 - lost);
}

#[test]
fn a_support_that_goes_on_past_the_end_of_the_chain_carries_the_round_as_far_as_it_reaches() {
    // The round of r = 6 of the concave edge touches the wall y = 8 at x = −3. The edge ends with the top at z = 6,
    // but beside the pad the wall goes on up to 6.2: there the round goes on with it, cut by the plane of the end of
    // the pad at x = 0.6 and closed by the top of the pad, and the top of the block caps the rest at z = 6. Over the
    // height of the pad that adds the part of the spandrel between the contact line and the end of the pad, a = 3.6
    // wide: r · a − (a/2 · √(r² − a²) + r²/2 · asin(a / r)).
    let (r, height, pad) = (6.0, 6.0, 0.2);
    let mut world = World::new();
    let (body, edge) = block_with_a_pad_beside_its_concave_edge(&mut world, true);
    fillet(&mut world, body, &[(vec![edge], r)]).expect("the round");
    let area = 20.0 * 8.0 + 7.0 * 12.0;
    let a: f64 = 0.6 - (3.0 - r);
    let beside_the_pad = r * a - (a / 2.0 * sqrt(r * r - a * a) + r * r / 2.0 * asin(a / r));
    let expected = area * height + 10.6 * 8.0 * pad + spandrel(r) * height + beside_the_pad * pad;
    assert_valid_with_volume(&mut world, body, expected);
}

#[test]
fn the_same_round_is_not_built_while_the_faces_of_the_wall_lie_apart() {
    // With the side of the pad and the wall below it as two faces of one plane, the edge between them is smooth by
    // measurement: the support goes on across it. The walk for the cap point stops at a smooth edge, the sheet is not
    // capped, and the sewing closes nothing: a clean failure, where the round of the merged body is the answer.
    let mut world = World::new();
    let (body, edge) = block_with_a_pad_beside_its_concave_edge(&mut world, false);
    let failed = fillet(&mut world, body, &[(vec![edge], 6.0)]);
    assert!(matches!(failed, Err(BlendError::Unclosed(..))), "{failed:?}");
}

/// The solid of the cage of nine quads that closes in both directions around a ring of three corners, the top vertex at
/// its corner on +x raised to z = 10, as one Face periodic in both directions, cut away above the plane z = 1: a planar
/// Face between two ring Edges, 1.8 wide on the narrow side of the ring. Returns the body and the outer ring Edge.
fn subd_ring_cut_at_one(world: &mut World) -> (BodyId, EdgeId) {
    let positions = [
        Vec3::new(36.216613595507184, 0.0, 0.0),
        Vec3::new(16.0, 0.0, 9.99687470534623),
        Vec3::new(24.216613595507194, 0.0, -3.4641016151377535),
        Vec3::new(-14.0, 24.2487113059643, 0.0),
        Vec3::new(-8.0, 13.856406460551034, 3.4641016151377544),
        Vec3::new(-8.0, 13.85640646055104, -3.464101615137754),
        Vec3::new(-5.783386404492809, -24.248711305964264, 0.0),
        Vec3::new(-8.0, -13.856406460551005, 3.4641016151377544),
        Vec3::new(0.21661359550718018, -13.856406460551003, -3.4641016151377544),
    ];
    let quads = [
        [1, 4, 5, 2],
        [2, 5, 6, 3],
        [3, 6, 4, 1],
        [4, 7, 8, 5],
        [5, 8, 9, 6],
        [6, 9, 7, 4],
        [7, 1, 2, 8],
        [8, 2, 3, 9],
        [9, 3, 1, 7],
    ];
    let mut builder = pm_subd::CageBuilder::new(&pm_subd::Cage::new());
    let ids: Vec<_> = positions.iter().map(|&p| builder.add_vertex(p)).collect();
    for quad in quads {
        builder.add_face(&quad.map(|k: usize| ids[k - 1]));
    }
    let cage = builder.finish().cage;
    let complex = cage
        .layout(pm_subd::SubdFaces::Merged)
        .expect("a layout")
        .surface(&cage.positions())
        .expect("a surface");
    let ring = world.subd_bodies(&complex, |cell| match cell {
        crate::SubdCell::Body(n) => Name::numbered(None, Token::Body, n as u32 + 1),
        crate::SubdCell::Face(n) => Name::numbered(None, Token::Face, n as u32 + 1),
    })[0];
    let top = block(world, 2, Vec3::new(-40.0, -40.0, 1.0), Vec3::new(40.0, 40.0, 11.0));
    let body = world.boolean(ring, &[top], BoolOp::Subtract).expect("the cut").bodies[0];
    name_all(world);
    let outer = world
        .body(body)
        .edges()
        .filter(|e| e.is_ring())
        .map(|e| (e.id(), e.space_box().diagonal()))
        .max_by(|a, b| a.1.partial_cmp(&b.1).expect("finite sizes"))
        .map(|(e, _)| e)
        .expect("a ring edge");
    (body, outer)
}

/// The volume the ball of r = 1 rolling along the outer rim of [`subd_ring_cut_at_one`] removes, in mm³: its cross
/// sections in the normal planes of the path of its centre (solved in the normal planes of the rim, 1 below the cut and
/// 1 from the ring), each the part of the body before the round between the two contact points outside the ball, cast
/// by rays from the centre, integrated along that path with its curvature. The envelope of the balls meets such a plane
/// in the circle of its ball, so the estimate is exact but for its sampling: 24.8446 at 800 sections of 240 rays,
/// 24.8450 at 400 of 120. No blend surface is built for it.
const NOTCHED_RING_ROUND_REMOVES: f64 = 24.8446;

/// How far the volume a round removes may lie from [`NOTCHED_RING_ROUND_REMOVES`], relative: the kernel removes 24.8476,
/// 1.2·10⁻⁴ of it off (the fit of the blend surface and the integration of the volume); about eight times that.
const NOTCHED_RING_ROUND_SHARE: f64 = 1e-3;

#[test]
fn a_round_notched_over_an_edge_onto_its_other_support_cuts_that_support_there() {
    // The round of r = 1 of the outer rim of the cut: on the narrow side of the ring its contact curve on the cut
    // crosses the inner rim, over which it is notched, and the face beyond is the Face of the ring, its other support.
    // The corners where the contact curve crosses the inner rim lie away from the contact curve on the ring, so the
    // sewing cuts the ring with the round there, with that contact curve handed over as a known branch: the Body has
    // the cut, the ring and the round, and the inner rim runs through the round between the two corners.
    let mut world = World::new();
    let (body, outer) = subd_ring_cut_at_one(&mut world);
    let before = world.body(body).mass_properties(1e-6).expect("converges").volume;
    fillet(&mut world, body, &[(vec![outer], 1.0)]).expect("the round");
    let shape = world.body(body);
    assert_eq!(
        (shape.faces().count(), shape.edges().count(), shape.vertices().count()),
        (3, 4, 2),
        "the cut, the ring and the round; the inner rim in two, at the corners of the notch"
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let lost = before - world.body(body).mass_properties(1e-6).expect("converges").volume;
    assert!(
        (lost / NOTCHED_RING_ROUND_REMOVES - 1.0).abs() < NOTCHED_RING_ROUND_SHARE,
        "removed {lost} against {NOTCHED_RING_ROUND_REMOVES}"
    );
}

#[test]
fn rounds_meeting_at_the_inner_corner_of_an_end_face_mitre_instead_of_ending_at_its_wall() {
    // An L-shaped bar, its end face z = 0 an L with the inner corner at (2, 2). The rims (5, 2)–(2, 2) and
    // (2, 2)–(2, 5) are rounded together. The second ends at the inner corner, where the face y = 2 lies in its cross
    // section and the top goes on: alone it would end there with that face growing over it. With the other round at
    // the same vertex both run on to the diagonal plane through the corner and meet there. Each round takes its
    // spandrel over its rim and, beyond, up to the diagonal: over a depth d below its face the length d more, d at its
    // centroid r − r/(6·(1 − π/4)).
    let r = 1.0;
    let (depth, short, long) = (40.0, 3.0, 3.0);
    let outline = [
        (0.0, 0.0),
        (2.0 + short, 0.0),
        (2.0 + short, 2.0),
        (2.0, 2.0),
        (2.0, 2.0 + long),
        (0.0, 2.0 + long),
    ];
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &outline, -depth, depth);
    name_all(&mut world);
    let short_rim = edge_through(&world, body, Vec3::new(3.0, 2.0, 0.0));
    let along = edge_through(&world, body, Vec3::new(2.0, 3.0, 0.0));
    fillet(&mut world, body, &[(vec![short_rim, along], r)]).expect("the rounds");
    let area = (2.0 + short) * 2.0 + 2.0 * long;
    let beyond = r - spandrel_centroid(r);
    let removed = spandrel(r) * (short + beyond) + spandrel(r) * (long + beyond);
    assert_valid_with_volume(&mut world, body, area * depth - removed);
}

#[test]
fn a_wide_chamfer_at_a_corner_runs_through_the_narrow_chamfer_around_the_plate() {
    // A plate 40 × 30 × 6, the four edges of its top chamfered by w = 0.5, then the vertical edge at (40, 30) by
    // c = 5. The wide chamfer ends at the corner of the narrow ones and runs on through both up to the top, which it
    // cuts: over its triangle (legs c) the plate is 6 high less what the narrow chamfers took, w − min(x, y) where the
    // smaller distance from the sides lies below w, which integrates to w²c − 2w³/3. The narrow chamfers took
    // (w²/2) · 140 less 4 · w³/3 where they meet at the corners.
    let (w, c, height) = (0.5, 5.0, 6.0);
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 30.0, height));
    name_all(&mut world);
    let top: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| compare_with_tolerance(e.space_box().min.z, height, LINEAR_RESOLUTION) == Comparison::Within)
        .map(|e| e.id())
        .collect();
    assert_eq!(top.len(), 4, "the rim of the top");
    chamfer(&mut world, body, top, w, w).expect("the narrow chamfers");
    name_all(&mut world);
    let corner = edge_through(&world, body, Vec3::new(40.0, 30.0, height / 2.0));
    chamfer(&mut world, body, vec![corner], c, c).expect("the wide chamfer");
    let narrow = w * w / 2.0 * 140.0 - 4.0 * w * w * w / 3.0;
    let wide = height * c * c / 2.0 - (w * w * c - 2.0 * w * w * w / 3.0);
    assert_valid_with_volume(&mut world, body, 40.0 * 30.0 * height - narrow - wide);
}

#[test]
fn a_chamfer_wider_than_both_faces_of_a_post_cuts_through_it_to_the_faces_behind() {
    // A post 3 × 3 × 20, its vertical edge at (3, 3) chamfered by w = 5 on both faces: the plane x + y = 1 runs
    // beyond both faces of the edge and cuts the faces behind them, which keep the triangle (0, 0), (1, 0), (0, 1).
    let (side, w, height) = (3.0, 5.0, 20.0);
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(side, side, height));
    name_all(&mut world);
    let edge = edge_through(&world, body, Vec3::new(side, side, height / 2.0));
    chamfer(&mut world, body, vec![edge], w, w).expect("the chamfer through the post");
    let leg = 2.0 * side - w;
    assert_valid_with_volume(&mut world, body, leg * leg / 2.0 * height);
}

#[test]
fn a_chamfer_wider_than_both_faces_of_a_post_on_a_plate_cuts_through_it_down_to_the_plate() {
    // The post 3 × 3 × 20 of the free post standing on a plate 20 × 20 × 5: the plane x + y = 21 cuts the post down to
    // the triangle (10, 10), (11, 10), (10, 11) and ends on the top of the plate, which grows over the rest of the
    // foot.
    let (side, w, height) = (3.0, 5.0, 20.0);
    let mut world = World::new();
    let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 5.0));
    let post = block(
        &mut world,
        2,
        Vec3::new(10.0, 10.0, 5.0),
        Vec3::new(10.0 + side, 10.0 + side, 5.0 + height),
    );
    let body = world.boolean(plate, &[post], BoolOp::Unite).expect("the union").bodies[0];
    name_all(&mut world);
    let edge = edge_through(&world, body, Vec3::new(10.0 + side, 10.0 + side, 5.0 + height / 2.0));
    chamfer(&mut world, body, vec![edge], w, w).expect("the chamfer through the post");
    let leg = 2.0 * side - w;
    assert_valid_with_volume(&mut world, body, 20.0 * 20.0 * 5.0 + leg * leg / 2.0 * height);
}

/// The plate of [`re_blend_plate`] with the rim of its top rounded with r = 2.5, and its two vertical edges at the end
/// y = 0, whose round of r = 5 the ball of does not fit the rim: an older round in the way.
pub(crate) fn rimmed_plate(world: &mut World) -> (BodyId, [EdgeId; 2]) {
    let top = |x: f64, y: f64| Vec3::new(x, y, 40.0);
    let body = re_blend_plate(world);
    let rim: Vec<(Vec<EdgeId>, f64)> = [
        (top(0.0, 0.0), top(10.0, 0.0)),
        (top(10.0, 0.0), top(10.0, 40.0)),
        (top(10.0, 40.0), top(0.0, 40.0)),
        (top(0.0, 40.0), top(0.0, 0.0)),
    ]
    .iter()
    .map(|&(a, b)| (vec![edge_between(world, body, a, b)], 2.5))
    .collect();
    fillet(world, body, &rim).expect("the rim");
    let left = edge_between(world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 37.5));
    let right = edge_between(world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 37.5));
    (body, [left, right])
}

/// The blend of the chains of `r` on `body` with `options` as the operation reports it, with its failure whole.
fn attempt(
    world: &mut World,
    body: BodyId,
    chains: &[(Vec<EdgeId>, f64)],
    options: BlendOptions,
) -> Result<BlendResult, BlendFailure> {
    let specs: Vec<BlendChainSpec> = chains
        .iter()
        .map(|(edges, r)| BlendChainSpec {
            edges: edges.clone(),
            section: radius(*r),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        })
        .collect();
    blend(world, body, &specs, options, |w: &World, cell| match cell {
        BlendCell::Blend(e) => w.edge_name(e),
        BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
    })
}

#[test]
fn a_failure_says_whether_the_rebuild_of_an_older_round_can_change_it() {
    let with = |older_rounds: OlderRounds| BlendOptions {
        older_rounds,
        ..BlendOptions::default()
    };
    // An older round in the way of a ball that does not fit it: the rebuild builds what the plain blend does not.
    let mut world = World::new();
    let (body, [left, right]) = rimmed_plate(&mut world);
    let chains = [(vec![left], 5.0), (vec![right], 5.0)];
    let failure = attempt(&mut world.clone(), body, &chains, with(OlderRounds::Keep)).expect_err("the rim in the way");
    assert!(failure.error.may_reach_an_older_round(), "{failure:?}");
    assert!(failure.may_come_from_an_older_round, "{failure:?}");
    attempt(&mut world.clone(), body, &chains, with(OlderRounds::Rebuild)).expect("the rebuild");

    // A failure before the chains are known: a radius below the minimum size, the older round beside it.
    let failure =
        attempt(&mut world.clone(), body, &[(vec![left], 1e-7)], with(OlderRounds::Keep)).expect_err("too small");
    assert_eq!(failure.error, BlendError::TooSmall(left));
    assert!(!failure.may_come_from_an_older_round);

    // No older round at all: the ball too big for a cube fails with an error that may come from one, and the rebuild
    // it rules out fails as well, with the body unchanged.
    let mut cube_world = World::new();
    let body = cube(&mut cube_world);
    let edge = edge_between(&cube_world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let failure = attempt(
        &mut cube_world.clone(),
        body,
        &[(vec![edge], 12.0)],
        with(OlderRounds::Keep),
    )
    .expect_err("too big");
    assert!(failure.error.may_reach_an_older_round(), "{failure:?}");
    assert!(!failure.may_come_from_an_older_round);
    let mut rebuilt = cube_world.clone();
    let refused = attempt(&mut rebuilt, body, &[(vec![edge], 12.0)], with(OlderRounds::Rebuild));
    assert!(
        matches!(&refused, Err(f) if matches!(f.error, BlendError::Unsupported(BlendUnsupported::Strip(_)))),
        "{refused:?}"
    );
    assert_eq!(
        rebuilt.body(body).faces().count(),
        cube_world.body(body).faces().count()
    );
    // The default rebuilds on its own where it can, and keeps the failure of the plain blend where it cannot.
    let failure = attempt(
        &mut cube_world,
        body,
        &[(vec![edge], 12.0)],
        with(OlderRounds::RebuildOnFailure),
    )
    .expect_err("too big");
    assert!(
        matches!(failure.error, BlendError::NoSection(e, _) if e == edge),
        "{failure:?}"
    );
}

#[test]
fn a_failure_that_met_no_older_round_of_the_opposite_convexity_fails_alike_with_its_rim_kept() {
    // Keeping the rim of an older round of the opposite convexity is read only where the ball meets one: a blend
    // that met none runs the same with it, the general case, and fails the same way. Every edge kept and none
    // allowed to stay or be notched: the round wider than the faces of the cube overflows them and fails.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let chains = [(vec![edge], 12.0)];
    let options = |keep_before_rounds: bool| BlendOptions {
        overflow: OverflowPolicy {
            cliff: false,
            notch: false,
            ..keeping(keep_before_rounds).overflow
        },
        ..keeping(keep_before_rounds)
    };
    let failure = attempt(&mut world.clone(), body, &chains, options(false)).expect_err("an overflow");
    assert!(!failure.met_opposite_round, "{failure:?}");
    assert_eq!(attempt(&mut world, body, &chains, options(true)), Err(failure));
}

/// The faces across the lanes of the blend face `face` that record `side`, each once.
fn recorded(world: &World, face: FaceId, side: Option<BlendSide>) -> Vec<FaceId> {
    let mut faces: Vec<FaceId> = world
        .face(face)
        .lanes()
        .filter(|l| l.blend_side() == side)
        .filter_map(|l| l.partner())
        .map(|p| p.face().id())
        .collect();
    faces.sort();
    faces.dedup();
    faces
}

#[test]
fn a_chamfer_records_on_its_contact_lanes_the_support_each_offset_belongs_to_and_its_caps_none() {
    // The chamfer of offsets 1 and 2 on the top edge along x at y = 0 of the cube of edge 10. Its centre lies 1 from
    // the support on its left and 2 from the one on its right, so at the right angle the left support loses the strip
    // 2 wide and the right one the strip 1 wide: 80 and 90 of their 100. The two caps record nothing.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let section = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    let result =
        blend_sections(&mut world, body, &[(vec![edge], section)], BlendOptions::default()).expect("a chamfer");
    let chamfer = result.faces[0];
    let area = |f: FaceId| world.face(f).area().expect("converges");
    let [left] = recorded(&world, chamfer, Some(BlendSide::Left))[..] else {
        panic!("one support on the left");
    };
    let [right] = recorded(&world, chamfer, Some(BlendSide::Right))[..] else {
        panic!("one support on the right");
    };
    assert!((area(left) - 80.0).abs() < 1e-9, "{}", area(left));
    assert!((area(right) - 90.0).abs() < 1e-9, "{}", area(right));
    // The face records the faces of its edge on the same sides, by their names.
    let Some(BlendKind::Section(_, Some(record))) = world.face(chamfer).blend() else {
        panic!("the faces of the edge recorded");
    };
    assert_eq!(record.face(BlendSide::Left), world.face(left).name());
    assert_eq!(record.face(BlendSide::Right), world.face(right).name());
    assert_eq!(
        world.face(chamfer).lanes().filter(|l| l.blend_side().is_none()).count(),
        2,
        "the caps"
    );
}

#[test]
fn the_bands_at_a_corner_record_their_supports_and_the_corner_records_none() {
    // The three rounds at (0, 0, 10) of the cube: each band stands on the two faces of its edge, one on each side, and
    // ends at the ball of the corner and at a cap; the corner face and the caps record no side.
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let ends = [Vec3::new(10.0, 0.0, 10.0), Vec3::new(0.0, 10.0, 10.0), Vec3::ZERO];
    let edges: Vec<EdgeId> = ends
        .iter()
        .map(|&end| edge_between(&world, body, corner, end))
        .collect();
    let supports: Vec<Vec<Name>> = edges
        .iter()
        .map(|&e| {
            let mut faces: Vec<Name> = world.edge(e).lanes().map(|l| l.face().name().clone()).collect();
            faces.sort();
            faces
        })
        .collect();
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    let mut bands = 0;
    for &face in &result.faces {
        let read = [
            recorded(&world, face, Some(BlendSide::Left)),
            recorded(&world, face, Some(BlendSide::Right)),
        ];
        match world.face(face).blend() {
            Some(BlendKind::Section(_, record)) => {
                let [[left], [right]] = [&read[0][..], &read[1][..]] else {
                    panic!("one support per side");
                };
                // The faces of its edge, recorded on the sides of its lanes.
                let record = record.as_ref().expect("the faces of the edge recorded");
                assert_eq!(record.face(BlendSide::Left), world.face(*left).name());
                assert_eq!(record.face(BlendSide::Right), world.face(*right).name());
                let mut pair = vec![world.face(*left).name().clone(), world.face(*right).name().clone()];
                pair.sort();
                assert!(
                    supports.contains(&pair),
                    "the faces of the edge of the band, by their names"
                );
                bands += 1;
            }
            Some(BlendKind::Corner) => assert!(read.iter().all(Vec::is_empty), "a corner has no supports"),
            other => panic!("a band or the corner, not {other:?}"),
        }
    }
    assert_eq!(bands, 3);
}

/// The block of 42 × 80 × 60 united with a column of radius 15.5 along x from its side at x = 0 up to `length`, whose
/// axis lies at y = 36 and z = 15: the column pokes 0.5 out of the bottom, nearer the side at y = 0 than the one at
/// y = 80, and its start is one face with the side at x = 0. The body, every cell named.
pub(crate) fn block_with_a_column_along_its_bottom(world: &mut World, length: f64) -> BodyId {
    let solid = block(world, 1, Vec3::ZERO, Vec3::new(42.0, 80.0, 60.0));
    let column = column_on(world, 2, column_along_the_bottom(), 15.5, length);
    let done = world
        .boolean(solid, &[column], BoolOp::Unite)
        .expect("the block with the column");
    world.merge_faces_along(&done.edges);
    name_all(world);
    let [body] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    body
}

/// The frame of the column of [`block_with_a_column_along_its_bottom`]: its axis along x through (0, 36, 15).
fn column_along_the_bottom() -> Frame {
    Frame::new(Vec3::new(0.0, 36.0, 15.0), Vec3::X, Vec3::Y).expect("not parallel")
}

#[test]
fn a_round_that_the_end_of_a_column_cuts_along_its_length_is_one_face() {
    // The column ends at x = 38 inside the block, the edge of the bottom at x = 42 rounded with 18: the ball runs over
    // the part of the column below the bottom, whose end grows up to the round and cuts it at x = 38 along its whole
    // length, past the column up to the side at y = 0. The round borders that part of the cut nowhere and is one
    // face. The column keeps its material in the corner the round takes: the general case is the block rounded first
    // and then united with the column.
    let mut world = World::new();
    let body = block_with_a_column_along_its_bottom(&mut world, 38.0);
    let edge = edge_between(&world, body, Vec3::new(42.0, 0.0, 0.0), Vec3::new(42.0, 80.0, 0.0));
    let result = fillet(&mut world, body, &[(vec![edge], 18.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert!(!boolean_tests::has_faces_side_by_side(&world, body));

    let mut apart = World::new();
    let solid = block(&mut apart, 1, Vec3::ZERO, Vec3::new(42.0, 80.0, 60.0));
    name_all(&mut apart);
    let edge = edge_between(&apart, solid, Vec3::new(42.0, 0.0, 0.0), Vec3::new(42.0, 80.0, 0.0));
    fillet(&mut apart, solid, &[(vec![edge], 18.0)]).expect("the block rounded");
    let column = column_on(&mut apart, 2, column_along_the_bottom(), 15.5, 38.0);
    let done = apart.boolean(solid, &[column], BoolOp::Unite).expect("united");
    apart.merge_faces_along(&done.edges);
    let [general] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    let counts = |world: &World, body: BodyId| {
        let body = world.body(body);
        (body.faces().count(), body.edges().count(), body.vertices().count())
    };
    assert_eq!(counts(&world, body), (10, 24, 16));
    assert_eq!(counts(&world, body), counts(&apart, general));
    let volume = apart
        .body(general)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    assert_valid_with_volume(&mut world, body, volume);
}

/// The radius of the arc in which the floor of [`arc_at_a_side`] ends.
const ARC_RADIUS: f64 = 4.0;

/// The wall beyond the arc of [`arc_at_a_side`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum ArcWall {
    /// The cylinder about the vertical axis of the arc, which goes on along the side.
    Upright,
    /// The sphere of radius 5 about a centre 3 from the floor: it leaves the floor at an angle.
    Round,
}

/// A side x = 0 and a floor z = 0 that meet in the edge from (0, 0, 0) to (0, 8, 0). The floor is the half disc of
/// [`ARC_RADIUS`] about (0, 4, 0) at x > 0: both ends of the edge lie on its arc, which starts there across the edge
/// and turns towards it. `convex`: the floor of a pocket sunk into the side of a block, over the block. Otherwise
/// the top of a boss on the side of a wall, and the edge is concave. With that edge.
pub(crate) fn arc_at_a_side(world: &mut World, wall: ArcWall, convex: bool) -> (BodyId, EdgeId) {
    let (near, up) = if convex { (0.0, 1.0) } else { (-20.0, -1.0) };
    let block = block(
        world,
        1,
        Vec3::new(near, -6.0, -10.0),
        Vec3::new(near + 20.0, 14.0, 10.0),
    );
    let round = match wall {
        ArcWall::Upright => column(world, 2, 0.0, ARC_RADIUS, ARC_RADIUS, 0.0, up * 5.0),
        ArcWall::Round => {
            let ball = boolean_tests::ball(world, 2, Vec3::new(0.0, ARC_RADIUS, 3.0 * up), 5.0);
            let (low, high) = if convex { (0.0, 9.0) } else { (-9.0, 0.0) };
            let half = boolean_tests::block(world, 3, Vec3::new(-6.0, -2.0, low), Vec3::new(6.0, 10.0, high));
            world
                .boolean(ball, &[half], BoolOp::Intersect)
                .expect("a part of a ball")
                .bodies[0]
        }
    };
    let op = if convex { BoolOp::Subtract } else { BoolOp::Unite };
    let done = world.boolean(block, &[round], op).expect("one solid");
    world.merge_faces_along(&done.edges);
    let [body] = done.bodies[..] else {
        panic!("one solid, got {:?}", done.bodies);
    };
    name_all(world);
    // The arc runs between the same Vertices.
    let middle = Vec3::new(0.0, ARC_RADIUS, 0.0);
    let edge = world
        .body(body)
        .edges()
        .find(|e| e.middle().coincides(middle, LINEAR_RESOLUTION))
        .expect("the straight edge of the floor")
        .id();
    (body, edge)
}

/// The volume between the faces of the edge of [`arc_at_a_side`] and a blend of it that lies `depth(x)` from the floor
/// at x, up to `width`: at x the arc leaves the length 2·√(R² − x²). With x = width·(1 − cos φ), over which the depth
/// of a round has no root at its end.
fn volume_over_the_arc(width: f64, depth: impl Fn(f64) -> f64) -> f64 {
    let at = |angle: f64| {
        let (s, c) = sin_cos(angle);
        let x = width * (1.0 - c);
        depth(x) * 2.0 * sqrt(ARC_RADIUS * ARC_RADIUS - x * x) * width * s
    };
    Quadrature::integrate(at, 0.0, PI / 2.0, VOLUME_TARGET).expect("a smooth integrand converges")
}

#[test]
fn a_blend_ends_in_a_face_through_the_curved_rim_its_contact_leaves_across() {
    // The contact on the floor leaves it across the arc before the ends of the edge, the one on the side stays there.
    // Each end is the arc carried down the side (up on the boss): over the place x on the floor the blend is as long
    // as the floor there. Where the wall beyond the arc goes on along the side it grows over both ends, elsewhere
    // two faces close them.
    const WIDTH: f64 = 2.0;
    let round = |x: f64| WIDTH - sqrt(WIDTH * WIDTH - (WIDTH - x) * (WIDTH - x));
    let flat = |x: f64| WIDTH - x;
    for (wall, ends) in [(ArcWall::Upright, 0), (ArcWall::Round, 2)] {
        for convex in [true, false] {
            for chamfered in [true, false] {
                let case = format!("{wall:?}, convex {convex}, chamfered {chamfered}");
                let mut world = World::new();
                let (body, edge) = arc_at_a_side(&mut world, wall, convex);
                let volume = |world: &World| {
                    let properties = world.body(body).mass_properties(VOLUME_TARGET * 1000.0);
                    properties.expect("converges").volume
                };
                let (before, faces) = (volume(&world), world.body(body).faces().count());
                let (result, part) = if chamfered {
                    let made = chamfer(&mut world, body, vec![edge], WIDTH, WIDTH);
                    (made, volume_over_the_arc(WIDTH, flat))
                } else {
                    let made = fillet(&mut world, body, &[(vec![edge], WIDTH)]);
                    (made, volume_over_the_arc(WIDTH, round))
                };
                let result = result.unwrap_or_else(|error| panic!("{case}: {error:?}"));
                assert_eq!(result.faces.len(), 1 + ends, "{case}: the blend and its ends");
                assert_eq!(world.body(body).faces().count(), faces + 1 + ends, "{case}");
                assert!(!boolean_tests::has_faces_side_by_side(&world, body), "{case}");
                let expected = if convex { before - part } else { before + part };
                name_all(&mut world);
                assert_eq!(world.deep_check(Some(body)), vec![], "{case}: the full check");
                let got = volume(&world);
                assert!(
                    (got - expected).abs() <= 1e-6,
                    "{case}: volume {got} against {expected}"
                );
            }
        }
    }
}

#[test]
fn a_curved_rim_that_turns_along_the_edge_carries_no_end_face() {
    // At the contact, 3 from the edge, the arc of radius 4 leans by asin(3/4) = 48.6° from the cross section, more than
    // the half of a right angle an end may lean; 2.5 from it by 38.7°.
    for (width, stands) in [(2.5, true), (3.0, false)] {
        let mut world = World::new();
        let (body, edge) = arc_at_a_side(&mut world, ArcWall::Round, true);
        let made = chamfer(&mut world, body, vec![edge], width, width);
        match made {
            Ok(result) => {
                assert!(stands, "{width}");
                assert_eq!(result.faces.len(), 3);
                name_all(&mut world);
                assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
            }
            Err(error) => {
                assert!(!stands, "{width}: {error:?}");
                assert!(matches!(error, BlendError::NoCap(_)), "{error:?}");
            }
        }
    }
}

#[test]
fn a_round_of_continuous_curvature_ends_at_the_floor_and_the_ceiling_of_a_notch() {
    // A round notch of radius 1 in the wall of an elliptic cylinder 12.5 high. A round of one of its upright edges
    // leaves the wall with the curvature of the wall. Where the notch has a floor and a ceiling, their planes cut the
    // wall in an ellipse that the rim of the round runs along beside their common point, within the tolerance over a
    // stretch far longer than that. The round takes away as much per height as along a notch that goes through.
    const HEIGHT: f64 = 12.5;
    let (a, b) = (23.5, 14.1);
    let section = Arc::new(BlendSection::Ball {
        size: BallSize::Radius(Law::Constant(0.5)),
        curve: BallCurve::Curvature { shape: 0.5, g3: false },
    });
    let taken = [(-1.0, HEIGHT + 2.0, HEIGHT), (2.5, 6.25, 6.25)].map(|(from, depth, length)| {
        let mut world = World::new();
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let rim = [ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Ellipse(Ellipse::new(frame, a, b)),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: vec![],
        }];
        let wall = extruded(&mut world, 1, 0.0, &rim, HEIGHT);
        let notch = column(&mut world, 2, 23.0, 0.0, 1.0, from, depth);
        name_all(&mut world);
        let body = world
            .boolean(wall, &[notch], BoolOp::Subtract)
            .expect("the notch cuts the wall")
            .bodies[0];
        name_all(&mut world);
        let before = world.body(body).mass_properties(1e-9).expect("a solid").volume;
        let upright = |e: &EdgeRef<'_>| {
            let ends = [e.start(), e.end()].map(|v| v.map(|v| v.point()));
            matches!(ends, [Some(p), Some(q)] if (p.x - q.x).abs() < 1e-6 && (p.y - q.y).abs() < 1e-6 && p.y > 0.5)
        };
        let edge = world.body(body).edges().find(upright).expect("an upright edge").id();
        blend_sections(
            &mut world,
            body,
            &[(vec![edge], section.clone())],
            BlendOptions::default(),
        )
        .unwrap_or_else(|error| panic!("{from}: {error:?}"));
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![], "{from}");
        (before - world.body(body).mass_properties(1e-9).expect("a solid").volume) / length
    });
    assert!((taken[0] - taken[1]).abs() < 1e-6, "{taken:?}");
}

#[test]
fn a_round_from_a_wall_to_a_smooth_edge_is_the_same_in_whatever_order_the_faces_were_made() {
    // The top edge at y = 20 from the wall x = 0 to the arc of radius 14 that rounds the corner, without the arc. At
    // the smooth edge at x = 6 the round runs on over the cylinder of the corner until its contacts leave it. That
    // cylinder also goes on the other way, inside the round and beyond the wall x = 0, across the end the round has
    // there. At the depth s below the wall the round takes the height r − √(r² − (r − s)²) over the length
    // 6 + √(R² − (R − s)²); with s = r·(1 − cos φ).
    const LENGTH: f64 = 6.0;
    const CORNER: f64 = 14.0;
    const R: f64 = 2.5;
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let corners = [p(0.0, 0.0), p(20.0, 0.0), p(20.0, 6.0), p(LENGTH, 20.0), p(0.0, 20.0)];
    let mut segments: Vec<ProfileSegment> = (0..corners.len())
        .map(|k| segment(corners[k], corners[(k + 1) % corners.len()], k as u32 + 1))
        .collect();
    segments[2] = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(p(LENGTH, 6.0), Vec3::Z, Vec3::X).expect("not parallel"),
            CORNER,
        )),
        t0: 0.0,
        t1: PI / 2.0,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, 3),
    };
    let at = |angle: f64| {
        let (s, c) = sin_cos(angle);
        let depth = R * (1.0 - c);
        let along = LENGTH + sqrt(CORNER * CORNER - (CORNER - depth) * (CORNER - depth));
        (R - R * s) * along * R * s
    };
    let part = Quadrature::integrate(at, 0.0, PI / 2.0, VOLUME_TARGET).expect("a smooth integrand converges");
    let expected = 10.0 * (400.0 - (1.0 - PI / 4.0) * CORNER * CORNER) - part;

    for first in 0..corners.len() {
        let mut loops = [ProfileLoop {
            segments: segments.clone(),
            corners: corners.to_vec(),
        }];
        loops[0].segments.rotate_left(first);
        loops[0].corners.rotate_left(first);
        let mut world = World::new();
        let body = extruded(&mut world, 1, 0.0, &loops, 10.0);
        name_all(&mut world);
        let edge = edge_between(&world, body, Vec3::new(0.0, 20.0, 10.0), Vec3::new(LENGTH, 20.0, 10.0));
        let options = BlendOptions {
            propagation: Propagation::None,
            ..BlendOptions::default()
        };
        fillet_with(&mut world, body, &[(vec![edge], R)], options)
            .unwrap_or_else(|error| panic!("from the segment {first}: {error:?}"));
        let body_ref = world.body(body);
        let counts = (
            body_ref.faces().count(),
            body_ref.edges().count(),
            body_ref.vertices().count(),
        );
        assert_eq!(counts, (8, 18, 12), "from the segment {first}");
        assert_valid_with_volume(&mut world, body, expected);
    }
}

/// The outer and the inner radius of the shell of [`shell_less_a_quarter`].
const SHELL_RADII: [f64; 2] = [45.0, 40.0];

/// A spherical shell about the origin with its poles on the z axis, less the quarter of space x > `x`, y < 0: its two
/// open ends lie in the planes x = `x` and y = 0, the second through the poles. Returns the body and the two edges
/// of the first end, a half circle of the outer and one of the inner sphere.
fn shell_less_a_quarter(world: &mut World, x: f64) -> (BodyId, [EdgeId; 2]) {
    let [outer, inner] = SHELL_RADII;
    let body = boolean_tests::ball(world, 1, Vec3::ZERO, outer);
    let cavity = boolean_tests::ball(world, 2, Vec3::ZERO, inner);
    let quarter = block(
        world,
        3,
        Vec3::new(x, -2.0 * outer, -2.0 * outer),
        Vec3::new(2.0 * outer, 0.0, 2.0 * outer),
    );
    world
        .boolean(body, &[cavity, quarter], BoolOp::Subtract)
        .expect("the shell with its open ends");
    name_all(world);
    let rims = SHELL_RADII.map(|r| {
        let lowest = Vec3::new(x, -sqrt(r * r - x * x), 0.0);
        world
            .body(body)
            .edges()
            .find(|e| e.curve().project(lowest, e.t0(), e.t1()).1 <= LINEAR_RESOLUTION)
            .map(|e| e.id())
            .expect("the rim through the lowest point of the end")
    });
    (body, rims)
}

/// The steps of the midpoint rule of [`rounded_shell_volume`]: its error falls with their square and lies far below the
/// relative tolerance of the volumes, 1e-6, also where the cross section bends at a rim of the end.
const SECTION_STEPS: u32 = 200_000;

/// The volume of [`shell_less_a_quarter`] with its end at x = `x` rounded by `r` at the rim of the outer sphere
/// (`outside`) or of the inner one. The round is half a ring about the x axis, which runs across that end, so what it
/// takes is π times the integral of the distance from that axis over its cross section. The ball touches the sphere of
/// the rim from inside the wall and the plane of the end, or where it is wider than the end, the other rim.
fn rounded_shell_volume(x: f64, r: f64, outside: bool) -> f64 {
    let [outer, inner] = SHELL_RADII;
    let cap = |radius: f64| PI * (radius - x) * (radius - x) * (2.0 * radius + x) / 3.0;
    let ball = |radius: f64| 4.0 / 3.0 * PI * radius * radius * radius;
    let shell = ball(outer) - ball(inner) - (cap(outer) - cap(inner)) / 2.0;
    // The cross section in polar coordinates about the centre of the spheres, the angle from the plane x = 0 into the
    // wall: the plane of the end lies at the height −x, the centre of the ball at the distance c.
    let (c, far) = if outside {
        (outer - r, inner)
    } else {
        (inner + r, outer)
    };
    let rim = sqrt(far * far - x * x);
    let on_plane = sqrt(c * c - (r - x) * (r - x));
    let over = if outside { on_plane < rim } else { on_plane > rim };
    let centre = if over {
        // At the distance c from the origin and r from the other rim.
        let along = (c * c + far * far - r * r) / (2.0 * far);
        atan2(sqrt(c * c - along * along), along) - asin(x / far)
    } else {
        atan2(r - x, on_plane)
    };
    let taken = |a: f64| {
        let b = c * cos(centre - a);
        let d = sqrt((b * b - c * c + r * r).max(0.0));
        let end = if a < 0.0 { x / sin(-a) } else { f64::INFINITY };
        let (lo, hi) = if outside {
            (inner.max(b + d), outer.min(end))
        } else {
            (inner, (b - d).min(end).min(outer))
        };
        (hi * hi * hi - lo * lo * lo).max(0.0) / 3.0 * cos(a)
    };
    let from = -asin(x / inner);
    let step = (centre - from) / f64::from(SECTION_STEPS);
    let sum: f64 = (0..SECTION_STEPS)
        .map(|k| taken(from + (f64::from(k) + 0.5) * step))
        .sum();
    shell - PI * sum * step
}

#[test]
fn a_round_wider_than_the_wall_of_a_shell_leaves_the_other_end_its_vertices_at_the_poles() {
    // The round takes the whole end at x = `x`, and the other one, in the plane y = 0 through the poles, grows up to it
    // along the two great circles that bound it. At x = 0 each grows from its corners at the poles, at x = 1 from
    // corners beside them and past the poles. The circle of the rounded sphere grows up to the contact curve of the
    // round and keeps a vertex at each pole, which no curve in the parameter plane passes; the round ends on the corners
    // of the other rim, whose circle does not grow.
    for x in [0.0, 1.0] {
        for outside in [true, false] {
            for r in [6.0, 12.0, 22.0] {
                let mut world = World::new();
                let (body, rims) = shell_less_a_quarter(&mut world, x);
                fillet(&mut world, body, &[(vec![rims[usize::from(!outside)]], r)]).expect("the round");
                let case = format!("x = {x}, outside {outside}, r = {r}");
                let b = world.body(body);
                assert_eq!(
                    (b.faces().count(), b.edges().count(), b.vertices().count()),
                    (4, 8, 6),
                    "{case}"
                );
                assert_eq!(b.vertices().filter(|v| v.carries_no_shape()).count(), 2, "{case}");
                assert!(
                    b.vertices()
                        .filter(|v| v.carries_no_shape())
                        .all(|v| v.lies_on_a_pole()),
                    "{case}"
                );
                for edge in b.edges() {
                    for lane in edge.lanes() {
                        assert!(
                            lane.face()
                                .surface()
                                .holds_pcurve(lane.pcurve(), (edge.t0(), edge.t1()), edge.tolerance()),
                            "{case}: the curve of a lane lies in the domain of its surface"
                        );
                    }
                }
                assert_valid_with_volume(&mut world, body, rounded_shell_volume(x, r, outside));
            }
        }
    }
}

#[test]
fn a_round_narrower_than_the_wall_of_a_shell_keeps_its_end() {
    for outside in [true, false] {
        let mut world = World::new();
        let (body, rims) = shell_less_a_quarter(&mut world, 0.0);
        fillet(&mut world, body, &[(vec![rims[usize::from(!outside)]], 2.0)]).expect("the round");
        assert_eq!(world.body(body).faces().count(), 5);
        assert_valid_with_volume(&mut world, body, rounded_shell_volume(0.0, 2.0, outside));
    }
}

/// What the rounds of `r` around one end take from a square bar of side 2 bent along a circle of radius `bend`: per
/// depth y below the end, in the section parallel to it, the rest is a rectangle again. Between the two flat sides it is
/// narrower by r - √(r² - (r - y)²) on each. Towards the outer side the ball rolls at the depth r with its centre on
/// the circle of radius `bend` + 1 - r, towards the inner one on that of `bend` - 1 + r; it touches the
/// outer side deeper than r and the inner one less deep, each where the line from the axis through its centre meets it.
fn taken_at_the_end_of_a_bent_bar(bend: f64, r: f64) -> f64 {
    let (outer, inner) = (bend + 1.0, bend - 1.0);
    let centre = |radius: f64| sqrt(radius * radius - r * r);
    let (from_outer, from_inner) = (centre(outer - r), centre(inner + r));
    // Down the rounds by the angle a of the ball: y = r · (1 - cos a).
    let at_contact = |depth: f64| acos(1.0 - depth / r);
    let (to_outer, to_inner) = (at_contact(r * outer / (outer - r)), at_contact(r * inner / (inner + r)));
    let taken = |a: f64| {
        let y = r * (1.0 - cos(a));
        let (far, near) = (sqrt(outer * outer - y * y), sqrt(inner * inner - y * y));
        let right = if a < to_outer { from_outer + r * sin(a) } else { far };
        let left = if a < to_inner { from_inner - r * sin(a) } else { near };
        let height = if a < PI / 2.0 {
            2.0 - 2.0 * r * (1.0 - sin(a))
        } else {
            2.0
        };
        (2.0 * (far - near) - height * (right - left)) * r * sin(a)
    };
    [0.0, to_inner, PI / 2.0, to_outer]
        .windows(2)
        .map(|w| Quadrature::integrate(taken, w[0], w[1], 1e-13).expect("a smooth integrand converges"))
        .sum()
}

#[test]
fn the_ends_of_a_bent_bar_are_rounded_with_one_corner_or_two_on_each_bent_edge() {
    // Each of the four long edges is an arc that leaves the end at a right angle. The round beside the flat side
    // crosses it at the depth r, the one beside the bent side deeper or less deep by r² / (bend ± (1 - r)): from
    // 2.5·10⁻⁶ to 6·10⁻² mm apart, not told from each other, nearer than the shortest edge of 10⁻⁴ mm, within the
    // largest local tolerance and beyond it.
    for bend in [5.0, 10.0, 50.0, 200.0, 1000.0] {
        for r in [0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5] {
            let what = format!("bent by {bend}, r = {r}");
            let mut world = World::new();
            let square = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
            let corners = square.map(|(x, y)| Vec3::new(bend + x, y, 0.0));
            let length = 20.0;
            let body = turned(&mut world, &corners, length / bend);
            let is_end =
                |f: &FaceRef<'_>| matches!(f.surface(), Surface::Plane(p) if p.frame().z().dot(Vec3::Y).abs() < 0.5);
            let ends: Vec<(Vec<EdgeId>, f64)> = world
                .body(body)
                .faces()
                .filter(is_end)
                .map(|f| (f.edges().map(|e| e.id()).collect(), r))
                .collect();
            assert_eq!(ends.len(), 2, "{what}");
            fillet(&mut world, body, &ends).unwrap_or_else(|why| panic!("{what}: {why:?}"));
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(body)), vec![], "{what}");

            // Four corners on each end face, and on each long edge one, or two where its crossings lie farther apart
            // than a vertex can hold.
            let on_edge = |apart: f64| if apart > MAX_LOCAL_TOL { 2 } else { 1 };
            let apart = [r * r / (bend + 1.0 - r), r * r / (bend - 1.0 + r)];
            let vertices = 2 * (4 + 2 * on_edge(apart[0]) + 2 * on_edge(apart[1]));
            let rounded = world.body(body);
            let counts = [
                rounded.faces().count(),
                rounded.edges().count(),
                rounded.vertices().count(),
            ];
            assert_eq!(counts, [14, vertices + 12, vertices], "{what}");

            let expected = 4.0 * length - 2.0 * taken_at_the_end_of_a_bent_bar(bend, r);
            let volume = rounded.mass_properties(1e-10).expect("converges").volume;
            assert!((volume - expected).abs() <= 1e-6, "{what}: {volume} against {expected}");
        }
    }
}
