//! Equilibrium and design tests on solids with analytic reference solutions.

pub(crate) mod beam;
mod prints;
mod regions;
mod skin;

use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape as Geometry};
use pm_geometry::{Circle, Curve, Frame, Line, Plane, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{MEASURE_ACCURACY, Vec3};
use pm_operations::prelude::*;
use pm_operations::{ProfileLoop, ProfileSegment, SweepCell};
use pm_topology::{BodyId, Direction, FaceId, World};

use crate::domain::Domain;
use crate::structure::Structure;
use crate::*;

fn name(i: u32) -> Name {
    Name::numbered(None, Token::Body, i)
}

fn prism(world: &mut World, frame: Frame, loops: &[ProfileLoop], depth: f64) -> BodyId {
    let sheet = world.planar_sheet(Plane::new(frame), loops, name(1), name(2)).unwrap();
    let mut next = 3;
    let body = world
        .extrude(sheet, frame.z() * depth, name(3), |_: &World, _: SweepCell| {
            next += 1;
            Some(name(next))
        })
        .unwrap();
    world.remove_body(sheet);
    body
}

pub(crate) fn block(world: &mut World, min: Vec3, size: Vec3) -> BodyId {
    let x = Vec3::X * size.x;
    let y = Vec3::Y * size.y;
    let corners = vec![min, min + x, min + x + y, min + y];
    plate(world, corners, size.z)
}

fn plate(world: &mut World, corners: Vec<Vec3>, depth: f64) -> BodyId {
    let frame = Frame::new(corners[0], Vec3::Z, Vec3::X).unwrap();
    polygon(world, corners, frame, depth)
}

fn polygon(world: &mut World, corners: Vec<Vec3>, frame: Frame, depth: f64) -> BodyId {
    let segments = (0..corners.len())
        .map(|i| {
            let (line, t1) = Line::from_to(corners[i], corners[(i + 1) % corners.len()]).unwrap();
            ProfileSegment {
                curve: Curve::Line(line),
                t0: 0.0,
                t1,
                direction: Direction::Along,
                name: name(i as u32 + 10),
            }
        })
        .collect();
    prism(world, frame, &[ProfileLoop { segments, corners }], depth)
}

fn wheel(world: &mut World) -> BodyId {
    washer(world, 10.0, 3.0, 4.0)
}

fn washer(world: &mut World, outer: f64, inner: f64, depth: f64) -> BodyId {
    let circles = [(outer, Direction::Along), (inner, Direction::Against)].map(|(r, direction)| ProfileLoop {
        corners: vec![],
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(Frame::WORLD, r)),
            t0: 0.0,
            t1: TAU,
            direction,
            name: name(r as u32),
        }],
    });
    prism(world, Frame::WORLD, &circles, depth)
}

pub(crate) fn planar(world: &World, body: BodyId, d: Vec3) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            matches!(world.shape(Element::Face(f.id())),
        Geometry::Plane { normal,.. } if normal.dot(d)>0.99)
        })
        .unwrap()
        .id()
}

fn aluminium() -> Material {
    Material {
        density: 2700.0,
        strength: 300.0,
        elasticity: Elasticity::Isotropic {
            young: 70000.0,
            poisson: 0.33,
        },
    }
}

/// The same uniform mesh is used for the search and final check on these
/// prints. Check the peak cells before display recovery.
fn check_stress(world: &World, study: &Study, solution: &Solution, mut visit: impl FnMut(Vec3, f64)) {
    let domain = Domain::new(world, study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (cut, occupied) = system.clipped(&domain, solution.prepared.body(solution.body)).unwrap();
    let response = cut.solve(&occupied).unwrap();
    let peak = solution.report.best.stress;
    assert_eq!(response.peak_stress(), peak);
    for (i, &stress) in response.stress.iter().enumerate() {
        if occupied[i] {
            visit(domain.centers[i], stress);
        }
    }
}

pub(crate) fn bar() -> (World, Study) {
    let mut world = World::new();
    let source = block(&mut world, Vec3::new(0.0, -2.0, -2.0), Vec3::new(12.0, 4.0, 4.0));
    let fixed = vec![planar(&world, source, -Vec3::X)];
    let end = planar(&world, source, Vec3::X);
    let study = Study {
        source,
        time_seconds: None,
        stiffness_loss: 3.0,
        minimum_feature: None,
        resolution: Resolution::Automatic(0),
        material: Material {
            density: 1000.0,
            strength: 25.0,
            elasticity: Elasticity::Isotropic {
                young: 2000.0,
                poisson: 0.0,
            },
        },
        retain: vec![],
        exclude: vec![],
        shapes: vec![],
        fixed,
        loads: vec![(vec![end], Action::Normal(16.0))],
        limits: vec![],
    };
    (world, study)
}

#[test]
fn the_assembled_bar_in_tension_and_compression() {
    let (world, mut study) = bar();
    for action in [
        Action::Normal(16.0),
        Action::Pressure(1.0),
        Action::Force(Vec3::X * 16.0),
    ] {
        study.loads[0].1 = action;
        let domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        assert_eq!(domain.grid.n, [12, 4, 4]);
        let result = system.solve(&domain.inside).unwrap();
        let direction = if matches!(action, Action::Pressure(_)) {
            -1.0
        } else {
            1.0
        };
        for (&p, u) in domain.nodes.iter().zip(result.displacement.iter()) {
            assert!(u.dist(Vec3::X * (p.x * direction / 2000.0)) < 1e-8, "{p:?} {u:?}");
        }
        assert!((result.peak_stress() - 1.0).abs() < 1e-5);
        assert!((result.peak_displacement() - 0.006).abs() < 1e-8);
        assert!((result.compliance - 0.096).abs() < 1e-6);
        assert!((domain.mass - 0.000192).abs() < 1e-12);
    }
}

#[test]
fn torque_is_a_pure_couple_even_about_an_oblique_axis() {
    let (world, mut study) = bar();
    let moment = Vec3::new(12.0, 3.0, 7.0);
    study.loads[0].1 = Action::Torque(moment);
    let domain = Domain::new(&world, &study).unwrap();
    let (f, m) = domain
        .nodes
        .iter()
        .zip(&domain.forces)
        .fold((Vec3::ZERO, Vec3::ZERO), |(f, m), (&p, &v)| (f + v, m + p.cross(v)));
    assert!(f.length() < 1e-12 && m.dist(moment) < 1e-10, "{f:?} {m:?}");
}

pub(crate) fn annulus() -> (World, Study) {
    let (mut world, mut study) = bar();
    study.source = wheel(&mut world);
    let cylinder = |radius: f64| {
        world
            .body(study.source)
            .faces()
            .find(|f| {
                matches!(
                    world.shape(Element::Face(f.id())), Geometry::Cylinder {radius:r,..} if (r-radius).abs()<1e-8
                )
            })
            .unwrap()
            .id()
    };
    study.fixed = vec![cylinder(3.0)];
    study.loads = vec![(vec![cylinder(10.0)], Action::Torque(Vec3::Z * 1000.0))];
    study.shapes = vec![
        Shape::Rotation(Line::new(Vec3::ZERO, Vec3::Z), 6),
        Shape::Extrude(Vec3::Z),
    ];
    (world, study)
}

#[test]
fn six_sectors_on_an_annulus_transfer_one_moment() {
    let (world, study) = annulus();
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    assert_eq!(domain.grid.n[1] % 6, 0);
    assert!(
        domain
            .grid
            .groups()
            .iter()
            .all(|g| g.len() % (6 * domain.grid.n[2]) == 0)
    );
    let result = system.solve(&domain.inside).unwrap();
    assert!(result.compliance > 0.0);
}

#[test]
fn a_ring_beside_an_opening_can_be_cut_even_with_the_spoke_in_the_middle_of_the_sector() {
    let (world, mut study) = annulus();
    study.resolution = Resolution::Automatic(2);
    let mut domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (rules, initial) = crate::design::Rules::new(&mut domain, &system).unwrap();
    let grid = &domain.grid;
    let period = grid.n[1] / grid.sectors;
    // The rings from the third to the last but one are open except for one column.
    let opened = 2..grid.n[0] - 1;
    assert!(opened.len() > 1 && period > 4);
    let material: Vec<_> = (0..grid.count())
        .map(|i| {
            let [x, y, _] = grid.coordinates(i);
            !opened.contains(&x) || y % period == period / 2
        })
        .collect();
    let design = rules.restore(grid, &initial, &material).unwrap();
    let ring = |x: usize| -> Vec<_> {
        (0..rules.groups.len())
            .filter(|&i| rules.groups[i].free && grid.coordinates(rules.groups[i].cells[0])[0] == x)
            .collect()
    };
    let order = ring(1);
    let target = design.mass - 0.5 * rules.groups[order[0]].mass;
    let mut cut = design.clone();
    rules.erode(grid, &mut cut, &order, target, 0);
    assert!(!cut.above(target));
    // Without an opening beside it a ring opens in the middle of the sector.
    let mut cut = initial.clone();
    rules.erode(
        grid,
        &mut cut,
        &order,
        initial.mass - 0.5 * rules.groups[order[0]].mass,
        0,
    );
    let gone: Vec<_> = (0..grid.count()).filter(|&i| !cut.material[i]).collect();
    assert!(gone.iter().all(|&i| grid.coordinates(i)[1] % period == period / 2));
}

#[test]
fn study_controls_validate_durations_percentages_and_lengths() {
    let (world, mut study) = bar();
    for seconds in [0, 14, 1801] {
        study.time_seconds = Some(seconds);
        assert!(matches!(study.start(&world), Err(Failure::Quantity)));
    }
    for (seconds, loss) in [(15, 0.0), (1800, 10.0)] {
        study.time_seconds = Some(seconds);
        study.stiffness_loss = loss;
        assert!(study.start(&world).is_ok());
    }
    for loss in [-0.5, 10.5, f64::NAN] {
        study.stiffness_loss = loss;
        assert!(matches!(study.start(&world), Err(Failure::Quantity)));
    }
    study.stiffness_loss = 3.0;
    for length in [-1.0, 0.0, f64::INFINITY] {
        study.minimum_feature = Some(length);
        assert!(matches!(study.start(&world), Err(Failure::Quantity)));
    }
}

#[test]
fn invalid_masks_selections_and_loads_are_refused() {
    let (mut world, mut study) = bar();
    let foreign = wheel(&mut world);
    let face = planar(&world, foreign, Vec3::Z);
    let rejects = |study: &Study| Domain::new(&world, study).unwrap_err();
    study.fixed.push(face);
    assert_eq!(rejects(&study), Failure::ForeignFace);
    study.fixed.pop();
    study.loads[0].0.push(face);
    assert_eq!(rejects(&study), Failure::ForeignFace);
    study.loads[0].0.pop();
    study.exclude.push(Region::Faces(study.fixed.clone(), 0.01));
    assert_eq!(rejects(&study), Failure::Conflict);
    study.exclude.clear();
    study.retain.push(Region::Body(study.source));
    assert_eq!(rejects(&study), Failure::Solid);
    study.retain.clear();
    study.resolution = Resolution::Volume(1e-9);
    assert_eq!(rejects(&study), Failure::Resolution);
    study.resolution = Resolution::Volume(1.0);
    study.loads.clear();
    assert_eq!(rejects(&study), Failure::Load);
    study.fixed.clear();
    assert_eq!(rejects(&study), Failure::Fixture);
}

fn characteristic(solution: &Solution) -> isize {
    let c = &solution.report.cage;
    (c.vertex_count() + c.face_count()) as isize - c.edge_count() as isize
}

/// Every native chart must belong to the same smooth, uncreased control net.
/// The original stock and the material tools may supply exact boundary Faces.
fn check_volume_cage(result: &Solution) {
    let cage = &result.report.cage;
    assert!(result.report.thickness.is_none());
    assert!(cage.edges().all(|(_, e)| e.sharpness() == pm_subd::Sharpness::Smooth));
    assert!(cage.vertices().all(|(_, v)| !v.is_corner()));
    let body = result.prepared.body(result.body);
    let mut source = None;
    let mut multichart = false;
    for region in body.model_faces() {
        let first = region.charts().next().unwrap();
        if let Surface::Subd(chart) = first.surface() {
            let surface = *source.get_or_insert(chart.surface());
            assert!(region.boundary().all(|lane| !lane.edge().is_chart_joint()));
            for face in region.charts() {
                let Surface::Subd(local) = face.surface() else {
                    panic!("all charts of a subdivision Face are native");
                };
                assert!(std::sync::Arc::ptr_eq(surface, local.surface()));
                multichart |= face.id() != first.id();
            }
        }
    }
    assert!(multichart);
    let surface = source.unwrap();
    assert_eq!(surface.positions, cage.positions());
    assert_eq!(surface.cage.face_numbers.len(), cage.face_count());
    for edge in body.edges().filter(|e| !e.is_smooth()) {
        assert!(
            edge.faces().any(|f| !matches!(f.surface(), Surface::Subd(_))),
            "{:?}",
            edge.id()
        );
    }
}

fn verify(world: &World, solution: &Solution) -> (World, BodyId) {
    let cage = &solution.report.cage;
    let layout = cage.compact_layout().expect("a manifold layout");
    let complex = layout.surface(&cage.positions()).expect("regular patches");
    assert_eq!(
        complex
            .components()
            .iter()
            .filter(|c| !complex.faces()[c.faces.start].reversed)
            .count(),
        1
    );
    assert!(complex.components().iter().all(|c| c.closed));
    let mut world = world.clone();
    let mut counter = 0;
    let id = solution.build(&mut world, name(300), |_| {
        counter += 1;
        name(counter)
    });
    // The full check requires names throughout the World, including the
    // input solids and new rims left for the feature to name.
    let mut next = || {
        counter += 1;
        name(counter)
    };
    for edge in world.edges().iter().map(|(e, _)| e).collect::<Vec<_>>() {
        if world.edge(edge).name().is_none() {
            world.edge_mut(edge).set_name(next());
        }
    }
    for vertex in world.vertices().iter().map(|(v, _)| v).collect::<Vec<_>>() {
        if world.vertex(vertex).name().is_none() {
            world.vertex_mut(vertex).set_name(next());
        }
    }
    let body = world.body(id);
    let failures = world.deep_check(Some(id));
    assert!(failures.is_empty(), "{:?} {}", failures.first(), failures.len());
    assert!(body.measure().unwrap().mass.unwrap().volume > 0.0);
    assert_eq!(
        body.measure().unwrap().mass.unwrap().volume,
        solution
            .prepared
            .body(solution.body)
            .measure()
            .unwrap()
            .mass
            .unwrap()
            .volume
    );
    (world, id)
}

#[test]
fn an_incremental_run_returns_the_best_feasible_design_and_its_fields() {
    let (world, mut study) = bar();
    study.loads[0].1 = Action::Force(-Vec3::Z);
    study.limits = vec![
        Limit::MassFraction(0.7),
        Limit::MassFraction(0.55),
        Limit::Displacement(1.0),
    ];
    let mut job = study.start(&world).unwrap();
    assert!(job.preview_mesh().is_none());
    let initial = job.advance().unwrap();
    let first = job.preview_mesh().unwrap();
    assert_eq!(first.triangles.len(), (2 * 4 * 4 + 4 * 4 * 12) * 2);
    assert!(first.normals.iter().all(|n| n.is_unit()));
    assert!(!initial.done);
    let result = job.finish().unwrap();
    assert!(result.report.history.last().unwrap().done);
    assert!(result.report.best.mass <= 0.55 * result.report.best.original_mass + 1e-12);
    assert!(result.report.best.compliance > initial.compliance);
    // The design decides which part of the support it uses. Wherever it touches, it is held.
    use pm_face_algorithms::{Containment3, prelude::*};
    let body = result.prepared.body(result.body);
    let mut held = 0;
    for i in 0..7 {
        for j in 0..7 {
            let p = Vec3::new(0.0, f64::from(i - 3) * 0.5, f64::from(j - 3) * 0.5);
            if !matches!(body.classify(p, None), Containment3::Outside) {
                assert!(result.report.fields.at(p).displacement < 1e-12, "{p:?}");
                held += 1;
            }
        }
    }
    assert!(held > 0);
    assert!(result.report.fields.at(Vec3::new(12.0, 0.0, 0.0)).displacement > 0.0);
    verify(&world, &result);
}

#[test]
fn the_sixfold_wheel_produces_a_solid_of_constant_section() {
    let (world, mut study) = annulus();
    study.resolution = Resolution::Volume(1.0);
    study.limits = vec![Limit::MassFraction(0.65)];
    let result = study.start(&world).unwrap().finish().unwrap();
    let (built, id) = verify(&world, &result);
    let body = built.body(id);
    assert_eq!(
        body.faces()
            .filter(|f| matches!(f.surface(), Surface::Plane(_)))
            .count(),
        2
    );
    let mut radii: Vec<_> = body
        .faces()
        .filter_map(|f| match f.surface() {
            Surface::Cylinder(c) => Some(c.radius()),
            _ => None,
        })
        .collect();
    radii.sort_by(f64::total_cmp);
    assert_eq!(radii, vec![3.0, 10.0]);
    assert!(result.report.mass <= result.report.best.original_mass * 0.65);
    // One through hole per sector and the bore give genus seven.
    assert_eq!(characteristic(&result), -12);
}

#[test]
fn simultaneous_limits_reject_unacceptable_designs() {
    let (world, mut study) = bar();
    for (limit, error) in [
        (Limit::MassFraction(0.01), Failure::Mass),
        (Limit::Stress(0.2), Failure::Stress),
        (Limit::StrengthFraction(0.01), Failure::Stress),
        (Limit::Displacement(0.001), Failure::Displacement),
        (Limit::Mass(0.0), Failure::Quantity),
    ] {
        study.limits = vec![limit];
        assert_eq!(study.start(&world).and_then(Job::finish).unwrap_err(), error);
    }
}

#[test]
fn mirror_print_and_extrusion_restrict_the_accepted_surface() {
    let (world, mut study) = bar();
    study.loads[0].1 = Action::Force(-Vec3::Z);
    study.limits = vec![Limit::MassFraction(0.7)];
    let plane = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).unwrap();
    for shapes in [
        vec![Shape::Mirror(plane)],
        vec![Shape::Print(Vec3::Z, std::f64::consts::FRAC_PI_4)],
        vec![Shape::Extrude(Vec3::Y)],
    ] {
        study.shapes = shapes.clone();
        let solution = study.start(&world).unwrap().finish().unwrap();
        verify(&world, &solution);
        let all: Vec<_> = solution.report.cage.vertices().map(|(_, v)| v.position()).collect();
        match shapes[0] {
            Shape::Mirror(_) => {
                for p in &all {
                    assert!(all.iter().any(|q| q.dist(Vec3::new(p.x, -p.y, p.z)) < 1e-8));
                }
            }
            Shape::Print(..) => {
                let base = planar(&solution.prepared, solution.body, -Vec3::Z);
                let Surface::Plane(bed) = solution.prepared.face(base).surface() else {
                    unreachable!()
                };
                assert!((bed.frame().origin().z + 2.0).abs() < 1e-8);
            }
            Shape::Extrude(_) => {
                for p in &all {
                    if p.y.abs() < 1.99 {
                        for y in [-2.0, 2.0] {
                            assert!(all.iter().any(|q| q.dist(Vec3::new(p.x, y, p.z)) < 1e-8));
                        }
                    }
                }
            }
            Shape::Rotation(..) => unreachable!(),
        }
    }
}

#[test]
fn unsupported_shapes_and_empty_required_intersections_explain_failure() {
    let (mut world, mut study) = bar();
    let far = block(&mut world, Vec3::X * 40.0, Vec3::new(1.0, 1.0, 1.0));
    study.shapes = vec![Shape::Extrude(Vec3::X), Shape::Print(Vec3::Y, 0.0)];
    assert_eq!(study.start(&world).unwrap_err(), Failure::Shapes);
    study.shapes = vec![Shape::Rotation(Line::new(Vec3::ZERO, Vec3::Z), 1)];
    assert_eq!(study.start(&world).unwrap_err(), Failure::Quantity);
    study.shapes.clear();
    study.retain.push(Region::Body(far));
    assert_eq!(study.start(&world).unwrap_err(), Failure::Resolution);
}

#[test]
fn multiple_regions_protect_and_remove_distinct_portions_of_the_domain() {
    let (mut world, mut study) = bar();
    let kept = block(&mut world, Vec3::new(1.0, -2.0, -2.0), Vec3::new(2.0, 4.0, 4.0));
    let cut = block(&mut world, Vec3::new(5.0, -2.0, 0.0), Vec3::new(1.0, 4.0, 3.0));
    study.retain = vec![Region::Body(kept), Region::Faces(study.loads[0].0.clone(), 1.5)];
    study.exclude = vec![Region::Body(cut)];
    let domain = Domain::new(&world, &study).unwrap();
    for (i, p) in domain.centers.iter().enumerate() {
        if (p.x > 1.0 && p.x < 3.0) || p.x > 10.0 {
            assert!(domain.required[i]);
        }
        if (p.x - 5.5).abs() < 0.01 && p.z > 0.0 {
            assert!(!domain.inside[i]);
        }
    }
    let solution = study.start(&world).unwrap().finish().unwrap();
    verify(&world, &solution);

    // In a mass-limited search both tools must survive trimming the
    // fitted net. Probe the interior of each tool away from its walls.
    use pm_face_algorithms::{Containment3, prelude::*};
    study.limits = vec![Limit::MassFraction(0.75)];
    let optimized = study.solve(&world, None).unwrap();
    check_volume_cage(&optimized);
    let (built, id) = verify(&world, &optimized);
    let body = built.body(id);
    assert!(matches!(
        body.classify(Vec3::new(2., 0., 1.), None),
        Containment3::Inside
    ));
    assert!(matches!(
        body.classify(Vec3::new(5.5, 0., 1.), None),
        Containment3::Outside
    ));
}

#[test]
fn rotation_alone_accepts_a_wheel() {
    let (world, mut study) = annulus();
    study.shapes.pop();
    study.resolution = Resolution::Automatic(1);
    study.limits.push(Limit::MassFraction(0.7));
    let solution = study.start(&world).unwrap().finish().unwrap();
    verify(&world, &solution);
}

#[test]
fn an_internal_exclusion_becomes_a_cavity_in_the_same_solid() {
    let (mut world, mut study) = bar();
    let centre = Vec3::new(6.0, 0.0, 0.0);
    let extent = Vec3::new(2.0, 2.0, 2.0);
    let full = study.start(&world).unwrap().finish().unwrap();
    let mask = block(&mut world, centre - extent * 0.5, extent);
    study.exclude.push(Region::Body(mask));
    let cut = study.start(&world).unwrap().finish().unwrap();
    assert!(cut.report.mass < full.report.mass);
    let (after, id) = verify(&world, &cut);
    let result = after.body(id);
    assert_eq!(result.shells().count(), 2);
    use pm_face_algorithms::prelude::*;
    assert!(matches!(
        result.classify(centre, None),
        pm_face_algorithms::Containment3::Outside
    ));
    assert!(matches!(
        result.classify(centre + Vec3::X * 2.0, None),
        pm_face_algorithms::Containment3::Inside
    ));
}

#[test]
fn the_mirrored_fixture_keeps_its_shape_but_does_not_constrain_the_other_end() {
    let (world, mut study) = bar();
    let top = planar(&world, study.source, Vec3::Z);
    study.loads = vec![(vec![top], Action::Pressure(0.1))];
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::X * 6.0, Vec3::X, Vec3::Y).unwrap())];
    study.limits = vec![Limit::MassFraction(0.75)];
    let domain = Domain::new(&world, &study).unwrap();
    let end = planar(&world, study.source, Vec3::X);
    assert!(domain.interfaces.values().any(|&id| id == end));
    assert!(
        domain
            .nodes
            .iter()
            .zip(&domain.fixed)
            .all(|(p, &fixed)| !fixed || p.x.abs() < 1e-10)
    );
    let solution = study.start(&world).unwrap().finish().unwrap();
    let all: Vec<_> = solution.report.cage.vertices().map(|(_, v)| v.position()).collect();
    for p in &all {
        assert!(
            all.iter().any(|q| q.dist(Vec3::new(12.0 - p.x, p.y, p.z)) < 1e-8),
            "{p:?}"
        );
    }
    let (world, id) = verify(&world, &solution);
    // The design chooses its part of the fixture, and the mirror gives the other end the same.
    let [fixed, free] = [-Vec3::X, Vec3::X].map(|n| world.face(planar(&world, id, n)).area().unwrap());
    assert!(
        fixed > 8.0 && fixed <= 16.0 && (fixed - free).abs() < 1e-5,
        "{fixed} {free}"
    );
}

#[test]
fn a_section_has_no_taper_or_ripples_between_the_end_planes() {
    use pm_oriented_geometry::prelude::*;
    let (world, mut study) = annulus();
    study.resolution = Resolution::Volume(1.0);
    study.limits = vec![Limit::MassFraction(0.65)];
    let solution = study.start(&world).unwrap().finish().unwrap();
    let (world, id) = verify(&world, &solution);
    for f in world.body(id).faces() {
        if let Some(n) = f.surface().spline_net() {
            let at = n.knot_range().center();
            assert!(f.normal(at).z.abs() < 1e-8, "{:?}", f.normal(at));
            let points = n.points();
            for p in points {
                assert!(
                    points
                        .iter()
                        .any(|q| (q.xy() - p.xy()).length() < 1e-8 && (q.z - p.z).abs() > 1e-5),
                    "{p:?}"
                );
            }
        }
    }
}

#[test]
fn material_intersections_between_centres_are_still_a_conflict() {
    let (mut world, mut s) = bar();
    let first = block(&mut world, Vec3::new(1.0, -2.0, -2.0), Vec3::new(2.2, 4.0, 4.0));
    let second = block(&mut world, Vec3::new(3.1, -2.0, 0.0), Vec3::new(1.4, 4.0, 2.0));
    s.retain.push(Region::Body(first));
    s.exclude.push(Region::Body(second));
    assert_eq!(s.start(&world).unwrap_err(), Failure::Conflict);
}

#[test]
fn exact_tools_restore_a_rim_and_a_slot_off_the_lattice() {
    use pm_face_algorithms::{Containment3, prelude::*};
    let (mut world, mut s) = bar();
    let first = block(&mut world, Vec3::new(1.0, -2.0, -2.0), Vec3::new(2.2, 4.0, 4.0));
    let second = block(&mut world, Vec3::new(4.2, -2.0, -0.75), Vec3::new(2.0, 4.0, 4.0));
    s.retain.push(Region::Body(first));
    s.exclude.push(Region::Body(second));
    let answer = s.start(&world).unwrap().finish().unwrap();
    let (after, id) = verify(&world, &answer);
    assert!(matches!(
        after.body(id).classify(Vec3::new(3.19, 1.99, 1.99), None),
        Containment3::Inside
    ));
    assert!(matches!(
        after.body(id).classify(Vec3::new(6.1, 0.0, -0.74), None),
        Containment3::Outside
    ));
    assert!(after.clone().shared_region(id, second).unwrap().faces.is_empty());
    let mut cut = after.clone();
    assert!(
        cut.boolean(first, &[id], pm_operations::BoolOp::Subtract)
            .unwrap()
            .bodies
            .is_empty()
    );
}

#[test]
fn a_short_off_axis_region_cuts_the_whole_column_and_its_mirror() {
    use pm_face_algorithms::{Containment3, prelude::*};
    let (mut world, mut s) = bar();
    let tool = block(&mut world, Vec3::new(2.7, -1.0, 0.1), Vec3::new(1.5, 2.0, 3.0));
    s.shapes = vec![
        Shape::Mirror(Frame::new(Vec3::X * 6.0, Vec3::X, Vec3::Y).unwrap()),
        Shape::Extrude(Vec3::Y),
    ];
    s.exclude.push(Region::Body(tool));
    let answer = s.start(&world).unwrap().finish().unwrap();
    let (after, id) = verify(&world, &answer);
    for x in [2.8, 9.2] {
        for y in [-1.9, 0.0, 1.9] {
            assert!(matches!(
                after.body(id).classify(Vec3::new(x, y, 0.2), None),
                Containment3::Outside
            ));
        }
    }
}

#[test]
fn the_source_bounds_apply_to_the_smooth_skin_and_the_kept_tilted_face() {
    let (mut world, mut s) = bar();
    s.source = plate(
        &mut world,
        vec![Vec3::ZERO, Vec3::X * 12.0, Vec3::new(12.0, 3.0, 0.0), Vec3::Y * 6.0],
        4.0,
    );
    s.fixed = vec![planar(&world, s.source, -Vec3::X)];
    s.loads = vec![(vec![planar(&world, s.source, Vec3::X)], Action::Force(-Vec3::Y * 5.0))];
    let slope = Vec3::new(1.0, 4.0, 0.0).normalized().unwrap();
    let face = planar(&world, s.source, slope);
    let area = world.face(face).area().unwrap();
    s.retain = vec![Region::Faces(vec![face], 0.7)];
    s.limits = vec![Limit::MassFraction(0.65)];
    for shapes in [vec![], vec![Shape::Extrude(Vec3::Z)]] {
        s.shapes = shapes;
        let solution = s.start(&world).unwrap().finish().unwrap();
        let (mut part, id) = verify(&world, &solution);
        let retained = part.face(planar(&part, id, slope)).area().unwrap();
        assert!((retained - area).abs() < 1e-6, "{area} {retained}");
        let outside = part.boolean(id, &[s.source], pm_operations::BoolOp::Subtract).unwrap();
        assert!(outside.bodies.is_empty());
    }
}

#[test]
fn a_longer_run_resolves_smaller_features_of_a_free_volume() {
    let (mut world, mut s) = bar();
    s.source = block(&mut world, Vec3::ZERO, Vec3::new(200.0, 100.0, 100.0));
    s.fixed = vec![planar(&world, s.source, -Vec3::X)];
    s.loads = vec![(vec![planar(&world, s.source, Vec3::X)], Action::Force(-Vec3::Z))];
    s.resolution = Resolution::Adaptive;
    let mut least = |seconds, shapes: &[Shape]| {
        s.time_seconds = Some(seconds);
        s.shapes = shapes.to_vec();
        s.guides(&world).unwrap().least_feature
    };
    let [short, long] = [60, 1800].map(|seconds| least(seconds, &[]).unwrap());
    assert!(long < 0.5 * short && long > 0.0, "{short} {long}");
    assert_eq!(least(1800, &[Shape::Extrude(Vec3::Z)]), None);
}

#[test]
fn fitting_a_rotated_block_preserves_the_loaded_ends() {
    use pm_numerics::Transform;
    let (mut world, s) = bar();
    let motion = Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, 0.4);
    world.transform_body(s.source, &motion).unwrap();
    let grid = s.guides(&world).unwrap();
    assert_eq!(grid.dimensions, [12, 4, 4]);
    let solution = s.start(&world).unwrap().finish().unwrap();
    let (part, id) = verify(&world, &solution);
    let axis = motion.apply_vector(Vec3::X);
    for d in [axis, -axis] {
        let area = part.face(planar(&part, id, d)).area().unwrap();
        assert!((area - 16.0).abs() < 1e-8);
    }
    assert!((solution.report.best.displacement - 0.006).abs() < 1e-8);
}

#[test]
fn a_bore_with_an_off_grid_offset_survives_without_a_repetition_constraint() {
    use pm_face_algorithms::{Containment3, prelude::*};
    let (world, mut s) = annulus();
    s.shapes.clear();
    s.retain = vec![Region::Faces(s.fixed.clone(), 1.25)];
    s.limits = vec![Limit::MassFraction(0.8)];
    s.resolution = Resolution::Volume(1.0);
    let solution = s.start(&world).unwrap().finish().unwrap();
    let (part, id) = verify(&world, &solution);
    let body = part.body(id);
    assert_eq!(
        body.faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .count(),
        2
    );
    for angle in 0..12 {
        let (sine, cosine) = pm_numerics::sin_cos(TAU * angle as f64 / 12.0);
        for z in [0.01, 2.0, 3.99] {
            let at = |r| Vec3::new(cosine * r, sine * r, z);
            assert!(matches!(body.classify(at(4.24), None), Containment3::Inside));
            assert!(matches!(body.classify(at(2.99), None), Containment3::Outside));
        }
    }
}

#[test]
fn coarse_and_medium_profiles_still_carry_bending_and_torque_at_low_mass() {
    let (world, mut study) = bar();
    study.material = aluminium();
    study.loads[0].1 = Action::Force(-Vec3::Z * 100.0);
    study.shapes.push(Shape::Extrude(Vec3::Y));
    let (wheel, mut annular) = annulus();
    for level in 0..=1 {
        for (domain, s) in [(&world, &mut study), (&wheel, &mut annular)] {
            s.resolution = Resolution::Automatic(level);
            s.limits = vec![Limit::MassFraction(0.4)];
            let result = s.start(domain).unwrap().finish().unwrap();
            assert!(result.report.mass <= result.report.best.original_mass * 0.4);
            if s.shapes.len() == 1 {
                // A beam with just the lower skin still connects both ends, but
                // loses much more than the load path through the upper skin.
                assert!(
                    result.report.best.compliance < 5.0 * result.report.history[0].compliance,
                    "level {level}: {:?}",
                    (result.report.best, result.report.history[0])
                );
            } else {
                assert_eq!(characteristic(&result), -12);
            }
        }
    }
}

#[test]
fn trilinear_sampling_reproduces_tension_and_projects_from_outside() {
    let (world, s) = bar();
    let solution = s.start(&world).unwrap().finish().unwrap();
    let fields = &solution.report.fields;
    for x in [0.0, 0.2, 3.8, 11.3, 12.0] {
        for y in [-3.0, 0.0, 0.31, 1.96] {
            let at = fields.at(Vec3::new(x, y, 0.47));
            assert!((at.displacement - x / 2000.0).abs() < 1e-8, "{at:?}");
            assert!((at.stress - 1.0).abs() < 1e-5, "{at:?}");
        }
    }
}

#[test]
fn trilinear_sampling_uses_chord_coordinates_even_across_the_periodic_seam() {
    let (world, s) = annulus();
    let mut domain = Domain::new(&world, &s).unwrap();
    let grid = domain.grid.clone();
    let system = Structure::new(&domain, s.material.law().unwrap()).unwrap();
    let (_, design) = crate::design::Rules::new(&mut domain, &system).unwrap();
    let response = system.solve(&design.material).unwrap();
    let fields = Fields::new(&domain, &design.material, &system, &response);
    for column in [0, 1, grid.n[1] - 1] {
        let nodes = grid.nodes(grid.index([2, column, 0]));
        for at in [Vec3::ZERO, Vec3::new(0.25, 0.6, 0.73), Vec3::new(1.0, 1.0, 1.0)] {
            let blend = |points: &[Vec3]| {
                nodes
                    .iter()
                    .zip(crate::element::Brick::weights(at))
                    .fold(Vec3::ZERO, |p, (&id, w)| p + points[id] * w)
            };
            let point = blend(&domain.nodes);
            let displacement = blend(&response.displacement).length();
            let value = fields.at(point);
            assert!(
                (value.displacement - displacement).abs() < 1e-10,
                "{value:?} {displacement}"
            );
            assert!(value.stress > 0.0 && value.stress <= response.peak_stress());
        }
    }
}

#[test]
fn only_the_print_bed_is_exempt_and_the_overhang_is_measured_from_vertical() {
    use crate::printing::Printing;
    use std::f64::consts::FRAC_PI_4;
    let mut world = World::new();
    let ramp = plate(
        &mut world,
        vec![Vec3::ZERO, Vec3::X * 2.0, Vec3::new(4.0, 2.0, 0.0), Vec3::Y * 2.0],
        2.0,
    );
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).unwrap();
    let check = |bed, angle| Printing::new(frame, bed, 1.0, angle).check(world.body(ramp));
    assert_eq!(check(0.0, FRAC_PI_4), Ok(()));
    assert_eq!(check(0.0, FRAC_PI_4 * 0.99), Err(Failure::Unsupported));
    assert_eq!(check(0.0, 0.0), Err(Failure::Unsupported));
    assert_eq!(check(-1.0, FRAC_PI_4), Err(Failure::Unsupported));
}

#[test]
fn every_accepted_print_angle_holds_on_the_finished_solid() {
    let (world, mut s) = bar();
    s.loads[0].1 = Action::Force(-Vec3::Z * 5.0);
    s.limits = vec![Limit::MassFraction(0.6)];
    for angle in [0.0, std::f64::consts::FRAC_PI_4] {
        s.shapes = vec![Shape::Print(Vec3::Z, angle)];
        let mut job = s.start(&world).unwrap();
        let mut steps = 0;
        loop {
            let p = job.advance().unwrap();
            // A request of the net fit repeats the last equilibrium.
            assert!(p.iteration == steps + 1 || p.iteration == steps && steps > 0);
            steps = p.iteration;
            if p.done {
                assert_eq!(p.total, steps);
                assert_eq!(job.advance().unwrap(), p);
                break;
            }
            assert!(p.total > steps);
        }
        let solution = job.finish().unwrap();
        assert_eq!(solution.report.history.len(), steps);
        let print = crate::printing::Printing::new(Frame::WORLD, -2.0, 1.0, angle);
        print.check(solution.prepared.body(solution.body)).unwrap();
    }
}
#[test]
fn saved_equilibrium_reuses_the_design_and_discards_stale_or_damaged_records() {
    use std::sync::Arc;
    let (world, mut study) = bar();
    study.limits = vec![Limit::MassFraction(0.65)];
    let solved = study.solve(&world, None).unwrap();
    let checkpoint = &solved.report.checkpoint;
    assert!(!checkpoint.is_empty());
    let reopened = study.restore(&world, checkpoint).unwrap();
    let mut changed = study.clone();
    changed.time_seconds = Some(120);
    assert!(changed.restore(&world, checkpoint).is_none());
    changed = study.clone();
    changed.stiffness_loss = 0.0;
    assert!(changed.restore(&world, checkpoint).is_none());
    changed = study.clone();
    changed.minimum_feature = Some(1.0);
    assert!(changed.restore(&world, checkpoint).is_none());
    assert!(Arc::ptr_eq(checkpoint, &reopened.report.checkpoint));
    assert_eq!(solved.report.best, reopened.report.best);
    assert_eq!(solved.report.history, reopened.report.history);
    for p in [Vec3::ZERO, Vec3::X * 6.0, Vec3::X * 12.0] {
        assert_eq!(solved.report.fields.at(p), reopened.report.fields.at(p));
    }
    let mut damaged = checkpoint.to_vec();
    let mid = damaged.len() / 2;
    damaged[mid] ^= 1;
    for record in [
        Arc::from(&checkpoint[..checkpoint.len() - 1]),
        Arc::from(damaged),
        Arc::from([]),
    ] {
        assert!(study.restore(&world, &record).is_none());
        let again = study.solve(&world, Some(&record)).unwrap();
        let replay = study.restore(&world, &again.report.checkpoint).unwrap();
        assert_eq!(again.report.best, replay.report.best);
        assert_eq!(again.report.cage.positions(), replay.report.cage.positions());
        assert!(!Arc::ptr_eq(&again.report.checkpoint, &record));
    }
    let old = study.loads[0].1;
    study.loads[0].1 = Action::Normal(17.0);
    assert!(study.restore(&world, checkpoint).is_none());
    let scaled = study.solve(&world, Some(checkpoint)).unwrap();
    assert_ne!(scaled.report.best, solved.report.best);
    study.loads[0].1 = old;
    study.limits = vec![Limit::MassFraction(0.8)];
    let relaxed = study.solve(&world, Some(checkpoint)).unwrap();
    assert!(relaxed.report.best.mass > solved.report.best.mass);
    study.fixed.clear();
    assert_eq!(study.solve(&world, Some(checkpoint)).unwrap_err(), Failure::Fixture);
}

pub(crate) fn drilled_bracket() -> (World, Study) {
    let mut world = World::new();
    let mut body = block(&mut world, Vec3::new(-20., -100., -75.), Vec3::new(40., 200., 150.));
    for z in [-60., 60.] {
        for (r, depth) in [(6., 191.), (3., 202.)] {
            let frame = Frame::new(Vec3::new(0., 101., z), -Vec3::Y, Vec3::X).unwrap();
            let circle = Circle::new(frame, r);
            let section = ProfileLoop {
                corners: vec![],
                segments: vec![ProfileSegment {
                    curve: Curve::Circle(circle),
                    t0: 0.,
                    t1: TAU,
                    direction: Direction::Along,
                    name: name(10),
                }],
            };
            let tool = prism(&mut world, frame, &[section], depth);
            body = world
                .boolean(body, &[tool], pm_operations::BoolOp::Subtract)
                .unwrap()
                .bodies[0];
        }
    }
    let (_, mut study) = bar();
    study.source = body;
    study.loads = vec![(vec![planar(&world, body, Vec3::Z)], Action::Force(-Vec3::Z * 400.0))];
    study.fixed = world
        .body(body)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Plane(_)) && f.area().unwrap() < 100.0)
        .map(|f| f.id())
        .collect();
    assert_eq!(study.fixed.len(), 2);
    let mut kept = study.fixed.clone();
    kept.extend(
        world
            .body(body)
            .faces()
            .filter(|f| matches!(f.surface(),Surface::Cylinder(c) if c.radius()<4.0))
            .map(|f| f.id()),
    );
    study.retain = vec![
        Region::Faces(kept, 2.),
        Region::Faces(vec![planar(&world, body, -Vec3::Y)], 5.),
    ];
    study.material = aluminium();
    study.limits = vec![Limit::MassFraction(0.30)];
    study.shapes = vec![Shape::Extrude(Vec3::X)];
    study.resolution = Resolution::Automatic(3);
    (world, study)
}

#[test]
fn the_swept_section_restores_the_original_stepped_bores_after_extrusion() {
    let (world, mut study) = drilled_bracket();
    for resolution in [Resolution::Automatic(3), Resolution::Volume(30.)] {
        study.resolution = resolution;
        let solution = study.start(&world).unwrap().finish().unwrap();
        let (part, id) = verify(&world, &solution);
        assert!(solution.report.mass <= solution.report.best.original_mass * 0.30);
        for expected in [3.0, 6.0] {
            let count = part
                .body(id)
                .faces()
                .filter(|f| matches!(f.surface(),Surface::Cylinder(c) if (c.radius()-expected).abs()<1e-8))
                .count();
            assert!(count >= 2, "radius {expected}, count {count}");
        }
    }
}

#[test]
fn tighter_response_bounds_retain_more_mass_and_survive_reopening() {
    let (world, mut study) = bar();
    let mut run = |limits: Vec<Limit>| {
        study.limits = limits;
        let solved = study.solve(&world, None).unwrap();
        let best = solved.report.best;
        assert_eq!(
            best,
            study.restore(&world, &solved.report.checkpoint).unwrap().report.best
        );
        assert!(best.done);
        best
    };
    let strong = run(vec![Limit::Stress(2.0)]);
    let light = run(vec![Limit::StrengthFraction(0.16)]);
    assert!(strong.stress <= 2.0 && light.stress <= 4.0 && light.stress > 2.0);
    assert!(light.mass < strong.mass);
    let stiff = run(vec![Limit::Displacement(0.012)]);
    let flexible = run(vec![Limit::Displacement(0.03)]);
    assert!(stiff.displacement <= 0.012 && flexible.displacement <= 0.03 && flexible.displacement > 0.012);
    assert!(flexible.mass < stiff.mass);
    let both = run(vec![
        Limit::Stress(4.0),
        Limit::Displacement(0.012),
        Limit::MassFraction(0.95),
    ]);
    assert!(both.displacement <= 0.012 && both.stress <= 4.0 && both.mass <= 0.95 * both.original_mass);
}

#[test]
fn resolving_a_limit_at_the_full_axial_response_preserves_the_feasible_endpoint() {
    let (world, mut study) = bar();
    study.limits = vec![Limit::Stress(1.0), Limit::Displacement(0.006)];
    let result = study.solve(&world, None).unwrap();
    let p = result.report.best;
    assert!((p.stress - 1.0).abs() <= MEASURE_ACCURACY);
    assert!((p.displacement - 0.006).abs() <= 0.006 * MEASURE_ACCURACY);
}
