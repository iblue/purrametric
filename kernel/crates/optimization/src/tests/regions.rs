//! Exact offset volumes at the concave Edges and Vertices of a loaded Body.

use super::*;
use crate::masks::Masks;
use pm_numerics::{LINEAR_RESOLUTION, MEASURE_ACCURACY};
use pm_operations::BoolOp;

// A 40 × 200 × 45 mm blank with a shallow step at the load, between grid planes.
const STEP_AT: f64 = 72.5553519611429;
const STEP_DEPTH: f64 = 2.;
const END: f64 = 100.;
const WIDTH: f64 = 40.;
const TOP: f64 = 22.5;
const MASS_FRACTION: f64 = 0.6;

/// Locate a Face whose area is unique on this Body.
fn with_area(world: &World, body: BodyId, area: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| (f.area().unwrap() - area).abs() < MEASURE_ACCURACY * area)
        .unwrap()
        .id()
}

/// A cantilever with a shallow ledge at the free end. Its load is applied to the ledge.
fn stepped_beam(extrude: bool) -> (World, Study) {
    let mut world = World::new();
    let blank = block(
        &mut world,
        Vec3::new(-WIDTH / 2., -END, -TOP),
        Vec3::new(WIDTH, 2. * END, 2. * TOP),
    );
    let tool = block(
        &mut world,
        Vec3::new(-WIDTH / 2., STEP_AT, TOP - STEP_DEPTH),
        Vec3::new(WIDTH, END - STEP_AT, STEP_DEPTH),
    );
    let body = world.boolean(blank, &[tool], BoolOp::Subtract).unwrap().bodies[0];
    let by_area = |area| with_area(&world, body, area);
    let ledge = by_area(WIDTH * (END - STEP_AT));
    let riser = by_area(WIDTH * STEP_DEPTH);
    let fixed = planar(&world, body, -Vec3::Y);
    let top = by_area(WIDTH * (END + STEP_AT));
    let mut faces = vec![ledge, riser, fixed];
    if !extrude {
        faces.push(top);
    }
    let study = Study {
        source: body,
        time_seconds: None,
        stiffness_loss: 3.0,
        minimum_feature: None,
        resolution: Resolution::Automatic(if extrude { 2 } else { 3 }),
        material: aluminium(),
        retain: vec![Region::Faces(faces, if extrude { 10. } else { 4. })],
        exclude: vec![],
        shapes: if extrude { vec![Shape::Extrude(Vec3::X)] } else { vec![] },
        fixed: vec![fixed],
        loads: vec![(vec![ledge], Action::Force(-Vec3::Z * 1000.))],
        limits: vec![Limit::MassFraction(MASS_FRACTION)],
    };
    (world, study)
}

/// The retained Faces must still lie on their original planes, with their full area.
fn check_step(extrude: bool) {
    let (world, study) = stepped_beam(extrude);
    let solution = study.start(&world).unwrap().finish().unwrap();
    // At the root the full-section bending stress is 6 F L / (b h²).
    // Compare the swept web to the full root with local restraint.
    // The volume fit can thin the section at the root. It must still
    // outperform a beam with its height reduced in the mass ratio.
    let nominal = 6.0 * 1000.0 * (2.0 * END) / (WIDTH * 4.0 * TOP * TOP);
    let factor = if extrude {
        1.25
    } else {
        1.0 / (MASS_FRACTION * MASS_FRACTION)
    };
    assert!(
        solution.report.best.stress < factor * nominal,
        "{:?}",
        solution.report.best
    );
    if !extrude {
        check_volume_cage(&solution);
        // The entire volume cage represents the exposed boundary.
        // On this broad beam its control count stays below the number
        // of occupied verification cells.
        assert!(solution.report.cage.vertex_count() < solution.report.best.cells);
    }
    let (mut after, body) = verify(&world, &solution);
    let Region::Faces(faces, _) = &study.retain[0] else {
        unreachable!()
    };
    for &face in faces {
        let source = world.face(face);
        let Surface::Plane(original) = source.surface() else {
            unreachable!()
        };
        let area = source.area().unwrap();
        assert!(
            after.body(body).faces().any(|f| {
                let Surface::Plane(plane) = f.surface() else {
                    return false;
                };
                plane
                    .frame()
                    .z()
                    .is_parallel_within(original.frame().z(), WIDTH, LINEAR_RESOLUTION)
                    && plane.frame().local(original.frame().origin()).z.abs() <= LINEAR_RESOLUTION
                    && (f.area().unwrap() - area).abs() <= MEASURE_ACCURACY * area
            }),
            "missing retained plane {face:?}"
        );
    }
    assert!(
        after
            .boolean(body, &[study.source], BoolOp::Subtract)
            .unwrap()
            .bodies
            .is_empty()
    );
    assert!(solution.report.mass <= solution.report.best.original_mass * MASS_FRACTION);
}

#[test]
fn the_extruded_beam_preserves_the_ledge_and_its_riser() {
    check_step(true);
}

#[test]
fn the_free_beam_preserves_the_ledge_riser_and_top() {
    check_step(false);
}

#[test]
fn unequal_offsets_include_the_same_round_join_for_required_and_excluded_material() {
    let (world, mut study) = stepped_beam(true);
    let Region::Faces(faces, _) = study.retain.remove(0) else {
        unreachable!()
    };
    let (ledge, riser) = (faces[0], faces[1]);
    study.loads[0].0 = vec![planar(&world, study.source, -Vec3::Z)];
    // A circular segment of the larger disk also lies beyond the shallower slab.
    // The shallow depth is half the radius so its angle at the centre is 2π/3.
    let radius = STEP_DEPTH;
    let shallow = radius / 2.;
    let angle = TAU / 3.;
    let segment = radius * radius * (angle - pm_numerics::sin(angle)) / 2.;
    let quarter_disk = TAU * radius * radius / 8.;
    let original = world.body(study.source).measure().unwrap().mass.unwrap().volume;
    for (a, b) in [(shallow, radius), (radius, shallow)] {
        let area = a * (END - STEP_AT) + b * STEP_DEPTH + quarter_disk + segment / 2.;
        let regions = vec![Region::Faces(vec![riser], b), Region::Faces(vec![ledge], a)];
        for exclude in [false, true] {
            study.retain.clear();
            study.exclude.clear();
            if exclude {
                study.exclude = regions.clone();
            } else {
                study.retain = regions.clone();
            }
            let domain = Domain::new(&world, &study).unwrap();
            let masks = Masks::new(&world, &study, &domain.grid).unwrap();
            let mut work = masks.world.clone();
            let skin = if exclude {
                work.copy_body(study.source)
            } else {
                // A section wholly inside the ledge. The offset alone must join the riser.
                block(
                    &mut work,
                    Vec3::new(-WIDTH / 2., END - a, TOP - STEP_DEPTH - a),
                    Vec3::new(WIDTH, a, a),
                )
            };
            let body = masks.finish(&mut work, skin, &domain, true, None).unwrap();
            let volume = work.body(body).measure().unwrap().mass.unwrap().volume;
            let changed = if exclude { original - volume } else { volume };
            assert!(
                (changed - area * WIDTH).abs() < MEASURE_ACCURACY * original,
                "{changed} vs {}",
                area * WIDTH
            );
        }
    }
}

/// A unit depth around the selected Faces. A unit cube in that layer supplies
/// a connected seed without adding any volume of its own.
fn retained_volume(world: &World, source: BodyId, faces: Vec<FaceId>, load: FaceId, seed: Vec3) -> f64 {
    let (_, mut study) = bar();
    study.source = source;
    study.fixed = vec![planar(world, source, -Vec3::Z)];
    study.loads[0].0 = vec![load];
    study.resolution = Resolution::Automatic(2);
    study.retain = vec![Region::Faces(faces, 1.)];
    let domain = Domain::new(world, &study).unwrap();
    let masks = Masks::new(world, &study, &domain.grid).unwrap();
    let mut work = masks.world.clone();
    let skin = block(&mut work, seed, Vec3::new(1., 1., 1.));
    let body = masks.finish(&mut work, skin, &domain, true, None).unwrap();
    work.body(body).measure().unwrap().mass.unwrap().volume
}

#[test]
fn the_floor_and_walls_of_a_square_pocket_keep_a_spherical_octant_at_each_corner() {
    // An 8 mm square pocket, 4 mm deep, centred in a 20 mm square block.
    let mut world = World::new();
    let base = block(&mut world, Vec3::new(-10., -10., -8.), Vec3::new(20., 20., 8.));
    let cut = block(&mut world, Vec3::new(-4., -4., -4.), Vec3::new(8., 8., 4.));
    let body = world.boolean(base, &[cut], BoolOp::Subtract).unwrap().bodies[0];
    let floor_area = 8. * 8.;
    let wall_area = 8. * 4.;
    let floor = with_area(&world, body, floor_area);
    let walls = world
        .body(body)
        .faces()
        .filter(|f| (f.area().unwrap() - wall_area).abs() < MEASURE_ACCURACY * wall_area)
        .map(|f| f.id());
    let faces = walls.chain(std::iter::once(floor)).collect();
    let volume = retained_volume(&world, body, faces, floor, Vec3::new(0., 0., -5.));
    let slabs = floor_area + 4. * wall_area;
    let quarter_tubes = 4. * (8. + 4.) * TAU / 8.;
    let four_octants = TAU / 3.;
    let expected = slabs + quarter_tubes + four_octants;
    assert!(
        (volume - expected).abs() < MEASURE_ACCURACY * expected,
        "{volume} vs {expected}"
    );
}

#[test]
fn a_closed_circular_rim_uses_a_quarter_torus_with_no_end_caps() {
    // A circular boss, radius 4 mm, on a 20 mm square base.
    let mut world = World::new();
    let base = block(&mut world, Vec3::new(-10., -10., -6.), Vec3::new(20., 20., 6.));
    let radius = 4.;
    let height = 3.;
    let section = ProfileLoop {
        corners: vec![],
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(Frame::WORLD, radius)),
            direction: Direction::Along,
            name: name(10),
            t0: 0.,
            t1: TAU,
        }],
    };
    let boss = prism(&mut world, Frame::WORLD, &[section], height);
    let body = world.boolean(base, &[boss], BoolOp::Unite).unwrap().bodies[0];
    let top_area = TAU * radius * radius / 2.;
    let base_area = 20. * 20. - top_area;
    let floor = with_area(&world, body, base_area);
    let wall = with_area(&world, body, TAU * radius * height);
    let load = with_area(&world, body, top_area);
    let volume = retained_volume(&world, body, vec![floor, wall], load, Vec3::new(7., 0., -1.));
    let wall_volume = TAU * height * (radius - 0.5);
    // Rotate a unit quadrant towards the axis. Its first moment is 1/3.
    let quarter_torus = TAU * (radius * TAU / 8. - 1. / 3.);
    // The plate behind the loaded top is half a millimetre deep, a fortieth of the longest
    // side. The skin of the wall already contains its outer ring.
    let plate = TAU * (radius - 1.) * (radius - 1.) / 2. * 0.5;
    let expected = base_area + wall_volume + quarter_torus + plate;
    assert!(
        (volume - expected).abs() < MEASURE_ACCURACY * expected,
        "{volume} vs {expected}"
    );
}

fn bore(world: &mut World, origin: Vec3, normal: Vec3, x: Vec3, r: f64, length: f64) -> BodyId {
    let frame = Frame::new(origin, normal, x).unwrap();
    let section = ProfileLoop {
        corners: vec![],
        segments: vec![ProfileSegment {
            curve: Curve::Circle(Circle::new(frame, r)),
            direction: Direction::Along,
            name: name(10),
            t0: 0.,
            t1: TAU,
        }],
    };
    prism(world, frame, &[section], length)
}

/// A pair of loaded transverse through bores and two perpendicular blind seats.
fn drilled_mount(level: u32, fraction: f64) -> (World, Study) {
    mount_with_clearance(level, fraction, [0.0; 2])
}

/// Optional clearance holes continue through both seats and the crossed load bores.
fn mount_with_clearance(level: u32, fraction: f64, holes: [f64; 2]) -> (World, Study) {
    let (mut world, mut study) = bar();
    let (y0, y1) = (-82.91051660516605, 113.35332103321034);
    let (z0, z1) = (-73.20110560343275, 66.55904199804327);
    let bores = [
        (-43.011992619926204, 40.49815638918719, 9.935728426447422),
        (-35.40129151291513, -39.990773500111715, 14.948136921677866),
    ];
    let seats = [
        (25.38309867091725, 41.09536493139621, 10.475564530854735),
        (-36.180988264259824, -38.357762971855884, 11.258330427177118),
    ];
    let width = 100.;
    let blank = block(
        &mut world,
        Vec3::new(-width / 2., y0, z0),
        Vec3::new(width, y1 - y0, z1 - z0),
    );
    let mut tools = Vec::new();
    for (y, z, r) in bores {
        tools.push(bore(
            &mut world,
            Vec3::new(-width / 2., y, z),
            Vec3::X,
            Vec3::Y,
            r,
            width,
        ));
    }
    for (x, z, r) in seats {
        tools.push(bore(&mut world, Vec3::new(x, y1, z), Vec3::Y, -Vec3::X, r, -10.));
    }
    let body = world.boolean(blank, &tools, BoolOp::Subtract).unwrap().bodies[0];
    let mut cuts = Vec::new();
    for ((x, z, _), r) in seats.into_iter().zip(holes) {
        if r > 0.0 {
            cuts.push(bore(&mut world, Vec3::new(x, y1, z), Vec3::Y, -Vec3::X, r, y0 - y1));
        }
    }
    let body = if cuts.is_empty() {
        body
    } else {
        world.boolean(body, &cuts, BoolOp::Subtract).unwrap().bodies[0]
    };
    let loaded = bores.map(|(_, _, r)| {
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(),Surface::Cylinder(c) if (c.radius()-r).abs()<1e-8))
            .unwrap()
            .id()
    });
    let fixed = std::array::from_fn::<_, 2, _>(|i| {
        with_area(
            &world,
            body,
            TAU * (seats[i].2 * seats[i].2 - holes[i] * holes[i]) / 2.0,
        )
    });
    study.source = body;
    study.material = aluminium();
    study.resolution = Resolution::Automatic(level);
    study.fixed = fixed.to_vec();
    study.retain = vec![Region::Faces(loaded.to_vec(), 4.), Region::Faces(fixed.to_vec(), 5.)];
    study.loads = loaded
        .into_iter()
        .zip([Vec3::Y, -Vec3::Y])
        .map(|(face, d)| (vec![face], Action::Force((d - Vec3::Z).normalized().unwrap() * 100.)))
        .collect();
    study.limits = vec![Limit::MassFraction(fraction)];
    (world, study)
}

/// Both through bores and both blind seats must keep their original areas on
/// the original analytical surfaces. The final mass is measured after clipping.
fn check_mount(level: u32, fraction: f64) {
    let (world, study) = drilled_mount(level, fraction);
    let solution = study.start(&world).unwrap().finish().unwrap();
    check_interfaces(&world, &study, &solution);
}

fn check_interfaces(world: &World, study: &Study, solution: &Solution) {
    use pm_face_algorithms::FaceAlgorithmsFaceRef;
    check_volume_cage(solution);
    let (after, body) = verify(world, solution);
    assert!(solution.report.mass <= solution.report.mass_limit.unwrap());
    for id in study.fixed.iter().chain(study.loads.iter().map(|(faces, _)| &faces[0])) {
        let source = after.face(*id);
        let area = source.area().unwrap();
        assert!(
            after.body(body).faces().any(
                |f| f.shares_surface(source).unwrap() && (f.area().unwrap() - area).abs() < MEASURE_ACCURACY * area
            ),
            "missing original interface {id:?}"
        );
    }
}

#[test]
fn two_loaded_bores_preserve_the_perpendicular_seats() {
    check_mount(2, 0.6);
}

#[test]
fn two_loaded_bores_preserve_the_seats_at_low_mass_and_higher_resolution() {
    check_mount(3, 0.3);
}

#[test]
fn the_exact_seat_can_lie_behind_the_last_layer_of_samples() {
    // At a one millimetre pitch, the recessed seat is represented on
    // the same boundary sides as the plateau, a quarter cell higher.
    let (mut world, mut study) = bar();
    let recess = block(&mut world, Vec3::new(5., -2., 1.75), Vec3::new(7., 4., 0.25));
    let body = world.boolean(study.source, &[recess], BoolOp::Subtract).unwrap().bodies[0];
    study.source = body;
    study.fixed = vec![planar(&world, body, -Vec3::X)];
    let seat = with_area(&world, body, 7. * 4.);
    study.loads = vec![(vec![seat], Action::Pressure(1.))];
    let domain = Domain::new(&world, &study).unwrap();
    assert_eq!(domain.grid.n, [12, 4, 4]);
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (cut, material) = system.clipped(&domain, world.body(body)).unwrap();
    assert!(material.iter().all(|&m| m));
    assert!((cut.volume(domain.grid.index([8, 2, 3])) - 0.75).abs() < 1e-8);
}

#[test]
fn the_edited_body_keeps_a_ledge_without_filling_the_search_cells_beyond_its_rim() {
    let (mut world, mut study) = bar();
    study.fixed = vec![planar(&world, study.source, -Vec3::Z)];
    let base = study.start(&world).unwrap().finish().unwrap();

    // Give the stock a step at x=5. The selected ledge at z=2
    // thickens down into the bar. Its one millimetre search band
    // also includes the row above the bar beside the riser.
    let stock = world.copy_body(study.source);
    let step = block(&mut world, Vec3::new(0., -2., 2.), Vec3::new(5., 4., 2.));
    let union = world.boolean(stock, &[step], BoolOp::Unite).unwrap();
    world.merge_faces_along(&union.edges);
    let body = union.bodies[0];
    study.source = body;
    study.fixed = vec![planar(&world, body, -Vec3::Z)];
    study.loads[0].0 = vec![with_area(&world, body, 4. * 4.)];
    study.retain = vec![Region::Faces(vec![with_area(&world, body, 7. * 4.)], 1.)];
    let domain = Domain::new(&world, &study).unwrap();
    assert!(
        domain
            .required
            .iter()
            .zip(&domain.centers)
            .any(|(&need, p)| need && p.z > 2.)
    );

    let edited = study.evaluate_cages(&world, base.report.cage, None).unwrap();
    assert_eq!(edited.report.mass, base.report.mass);
    assert_eq!(edited.report.best.cells, base.report.best.cells);
    assert!((edited.report.best.compliance - base.report.best.compliance).abs() < 1e-8);
}

#[test]
fn an_edited_profile_crossing_the_outer_plane_is_clipped_to_the_solid() {
    use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement};
    let (world, mut study) = drilled_mount(2, 0.6);
    study.retain.clear();
    let domain = Domain::new(&world, &study).unwrap();
    // Without the plates behind the loads the cube is the entire result.
    study.loads.clear();
    let masks = Masks::new(&world, &study, &domain.grid).unwrap();
    let mut work = masks.world.clone();
    // A round cube centred exactly on the x=50 stock plane. Its controls
    // straddle the plane, far from all the holes.
    let frame = Frame::new(Vec3::new(45., -5., -5.), Vec3::Z, Vec3::X).unwrap();
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame,
            anchor: Anchor::Corner,
        },
        length: 10.,
        width: 10.,
        height: 10.,
        faces: [1; 3],
    });
    let cage = Cage::new().apply(&op, &NoGeometry).unwrap().cage;
    let skin = domain.edited(&mut work, &cage, None).unwrap();
    let volume = work.body(skin).measure().unwrap().mass.unwrap().volume;
    let clipped = masks.finish(&mut work, skin, &domain, true, Some(&cage)).unwrap();
    let measured = work.body(clipped).measure().unwrap().mass.unwrap().volume;
    assert!(
        (measured - volume / 2.).abs() < MEASURE_ACCURACY * volume,
        "{measured} vs {volume}"
    );
}

#[test]
fn the_lightly_loaded_mount_can_remove_material_under_a_strength_limit() {
    let (world, mut study) = drilled_mount(3, 0.6);
    for (_, action) in &mut study.loads {
        if let Action::Force(f) = action {
            *f = *f * 0.01;
        }
    }
    study.limits = vec![Limit::StrengthFraction(1.0)];
    let result = study.start(&world).unwrap().finish().unwrap();
    assert!(result.report.mass < 0.3 * result.report.best.original_mass);
    assert!(result.report.best.stress <= study.material.strength);
    verify(&world, &result);
}

#[test]
fn the_cross_drilled_mount_keeps_analytic_bores_and_an_editable_cage_at_low_mass() {
    let (world, mut study) = mount_with_clearance(3, 0.09, [5.121825367163215, 5.512606727132648]);
    study.resolution = Resolution::Volume(18.);
    let result = study.solve(&world, None).unwrap();
    check_interfaces(&world, &study, &result);
    // Each original bore has two transverse openings. The number of
    // modelling Faces stays on the scale of the stock intersections.
    assert!(result.prepared.body(result.body).model_faces().count() < 100);
    let restored = study.restore(&world, &result.report.checkpoint).unwrap();
    assert_eq!(restored.report.best, result.report.best);
    let reopened = study
        .evaluate_cages(&world, result.report.cage, result.report.thickness)
        .unwrap();
    assert_eq!(
        reopened.report.best,
        Progress {
            iteration: 1,
            total: 1,
            ..result.report.best
        }
    );
}

#[test]
fn a_manual_pitch_resolves_a_shallow_seat_and_an_opposite_loaded_pin() {
    let (mut world, mut study) = bar();
    let blank = block(&mut world, Vec3::new(-100., -25., -50.), Vec3::new(200., 50., 100.));
    let seat = Vec3::new(-69.73319473319474, 0., 50.);
    let end = Vec3::new(100., 0., 28.55166122044751);
    let r = 13.501692614636168;
    let hole = 6.092300710198409;
    let pin = 4.965521591285277;
    let recess = bore(&mut world, end, Vec3::X, Vec3::Y, 8.591641040957441, -1.);
    let pocket = bore(&mut world, seat, Vec3::Z, Vec3::X, r, -1.);
    let body = world
        .boolean(blank, &[recess, pocket], BoolOp::Subtract)
        .unwrap()
        .bodies[0];
    let through = bore(&mut world, seat, Vec3::Z, Vec3::X, hole, -100.);
    let body = world.boolean(body, &[through], BoolOp::Subtract).unwrap().bodies[0];
    let boss = bore(&mut world, end - Vec3::X, Vec3::X, Vec3::Y, pin, 10.);
    let body = world.boolean(body, &[boss], BoolOp::Unite).unwrap().bodies[0];
    let floor = with_area(&world, body, TAU * (r * r - hole * hole) / 2.);
    let rim = with_area(&world, body, TAU * r);
    let loaded = with_area(&world, body, TAU * pin * 10.);
    let tip = with_area(&world, body, TAU * pin * pin / 2.);
    study.source = body;
    study.resolution = Resolution::Volume(20.);
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap())];
    study.fixed = vec![floor];
    study.loads = vec![(vec![loaded], Action::Force(-Vec3::Z * 100.))];
    study.retain = vec![Region::Faces(vec![floor, rim, loaded, tip], 1.)];
    study.limits = vec![Limit::MassFraction(0.1)];
    study.material = aluminium();
    let mut job = study.start(&world).unwrap();
    let first = job.advance().unwrap();
    assert!(first.compliance > 0.0);
    let solution = job.finish().unwrap();
    let result = &solution.report;
    let (built, id) = verify(&world, &solution);
    assert!(built.body(id).model_faces().count() < 80);
    check_volume_cage(&solution);
    assert!(result.mass <= result.best.original_mass * 0.10);
    assert!(result.mass > result.best.original_mass * 0.099);
    // The net meets the stock at the rim of the seat, where the stress peaks.
    assert!(result.best.stress < 20.0, "{:?}", result.best);
    assert!(result.best.displacement < 0.04);
    assert!(result.best.compliance < 3.5);
}

/// A pair of fixed through holes and a loaded seat at the end of a transverse arm.
fn crossing_mount() -> (World, Study) {
    let (mut world, mut study) = bar();
    let (back, front, tip) = (-73.22416974169744, -58.92527675276753, 128.34409594095942);
    let (bottom, bottom_arm, top_arm, top) = (
        -96.03320892446595,
        -75.9686332787095,
        51.5682670902942,
        72.78597926741597,
    );
    let profile = [
        (back, bottom),
        (front, bottom),
        (front, bottom_arm),
        (tip, bottom_arm),
        (tip, top_arm),
        (front, top_arm),
        (front, top),
        (back, top),
    ];
    let corners: Vec<_> = profile.iter().map(|&(y, z)| Vec3::new(-20., y, z)).collect();
    let frame = Frame::new(corners[0], Vec3::X, Vec3::Y).unwrap();
    let blank = polygon(&mut world, corners, frame, 40.);
    let rt = 6.156825227340022;
    let rb = 6.430795124930261;
    let r = 13.068697806717248;
    let hole = 7.354855744751049;
    let origin = Vec3::new(0., 107.88975785011395, top_arm);
    let tools = [(62.079044715551895, rt), (-86.26069643527954, rb)]
        .map(|(z, r)| bore(&mut world, Vec3::new(0., front + 1., z), Vec3::Y, -Vec3::X, r, -20.));
    let body = world.boolean(blank, &tools, BoolOp::Subtract).unwrap().bodies[0];
    let tool = bore(&mut world, origin, Vec3::Z, Vec3::X, r, -10.);
    let body = world.boolean(body, &[tool], BoolOp::Subtract).unwrap().bodies[0];
    let tool = bore(&mut world, origin, Vec3::Z, Vec3::X, hole, -150.);
    let body = world.boolean(body, &[tool], BoolOp::Subtract).unwrap().bodies[0];
    let topwall = with_area(&world, body, 40. * (top - top_arm) - TAU * rt * rt / 2.);
    let botwall = with_area(&world, body, 40. * (bottom_arm - bottom) - TAU * rb * rb / 2.);
    let bore1 = with_area(&world, body, (front - back) * TAU * rt);
    let bore2 = with_area(&world, body, (front - back) * TAU * rb);
    let loaded = with_area(&world, body, TAU * (r * r - hole * hole) / 2.);
    let side = with_area(&world, body, TAU * r * 10.);
    study.source = body;
    study.material = aluminium();
    study.resolution = Resolution::Volume(10.);
    study.fixed = vec![bore1, bore2];
    study.loads = vec![(vec![loaded], Action::Force(-Vec3::Z * 100.))];
    study.retain = vec![Region::Faces(vec![bore1, bore2, loaded, side, topwall, botwall], 5.)];
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap())];
    study.limits = vec![Limit::MassFraction(0.10)];
    (world, study)
}

#[test]
fn the_rounded_slot_carries_load_through_both_side_walls() {
    let (world, study) = crossing_mount();
    let solution = study.solve(&world, None).unwrap();
    let best = solution.report.best;
    assert!(best.mass <= best.original_mass * 0.1);
    assert!(best.compliance < 0.61, "{best:?}");
    check_volume_cage(&solution);
    let mut walls = [0.0f64; 2];
    let mut bridge = 0.0f64;
    let centre = Vec3::new(0., -67.16, -73.68);
    // Inspect the lower bend where the two walls diverge, then the
    // central bridge within the depth of the preserved seat.
    check_stress(&world, &study, &solution, |p, s| {
        if (-45.0..-15.0).contains(&p.y) && p.z < -40.0 {
            let wall = &mut walls[usize::from(p.x > 0.)];
            *wall = wall.max(s);
        }
        if (p - centre).length() < 5. {
            bridge = bridge.max(s);
        }
    });
    for stress in walls {
        assert!(stress > 0. && stress < 1.6, "{stress}");
    }
    // Both the central bridge and its side walls lie in the same web.
    assert!(bridge > 0. && bridge < 1.6 && bridge < best.stress, "{bridge}");
}

/// Three open bearings through the thickness of a rectangular plate.
fn bearing_plate(offset: f64) -> (World, Study, [FaceId; 3]) {
    let (mut world, mut study) = bar();
    let half = Vec3::new(92.13560885608857, 30., 73.93911579878129);
    let blank = block(&mut world, -half, half * 2.);
    let holes = [
        (-62.83801838920565, -48.15591861486797, 10.573850380977243),
        (-57.5517807499509, 45.4616447383855, 12.414319649879165),
        (72.5578746936418, -23.600492161555582, 12.893448352040663),
    ];
    let tools = holes.map(|(x, z, radius)| {
        bore(
            &mut world,
            Vec3::new(x, -half.y - 1., z),
            Vec3::Y,
            Vec3::X,
            radius,
            2. * (half.y + 1.),
        )
    });
    let body = world.boolean(blank, &tools, BoolOp::Subtract).unwrap().bodies[0];
    let walls = holes.map(|(_, _, radius)| with_area(&world, body, TAU * radius * 2. * half.y));
    study.source = body;
    study.material = aluminium();
    study.retain = vec![Region::Faces(walls.to_vec(), offset)];
    study.limits = vec![Limit::MassFraction(0.20)];
    (world, study, walls)
}

#[test]
fn three_retained_bores_share_one_smooth_subdivision_web() {
    // At this offset the sleeve around the rightmost bore reaches the side of the stock.
    let (world, mut study, walls) = bearing_plate(10.);
    // A little over two cell widths through each required sleeve.
    study.resolution = Resolution::Volume(80.);
    study.fixed = vec![walls[1], walls[0]];
    study.loads = vec![(vec![walls[2]], Action::Force(-Vec3::Z * 100.))];
    let solution = study.solve(&world, None).unwrap();
    check_interfaces(&world, &study, &solution);
    let best = solution.report.best;
    assert!(best.mass > 0.99 * solution.report.mass_limit.unwrap(), "{best:?}");
    assert!(best.stress < 0.6 && best.compliance < 0.11, "{best:?}");
    let restored = study.restore(&world, &solution.report.checkpoint).unwrap();
    assert_eq!(restored.report.cage.positions(), solution.report.cage.positions());
}

#[test]
fn the_printed_plate_settles_with_two_loaded_sleeves() {
    let (world, mut study, walls) = bearing_plate(6.);
    study.resolution = Resolution::Automatic(3);
    study.shapes = vec![Shape::Print(-Vec3::Y, 20.0f64.to_radians())];
    study.fixed = vec![walls[0]];
    study.loads = vec![(vec![walls[2], walls[1]], Action::Force(-Vec3::Z * 100.))];
    let solution = study.solve(&world, None).unwrap();
    let report = &solution.report;
    let best = report.best;
    let limit = report.mass_limit.unwrap();
    // The projected density uses the target from its first update.
    // The last discrete and measured verification steps can differ at
    // the boundary. The intermediate mass follows the projection.
    assert!(report.history[0].mass > limit);
    for step in &report.history[1..report.history.len() - 2] {
        assert!(step.mass <= limit * (1.0 + 0.01), "{step:?}");
    }
    assert!(best.done && best.mass <= limit && best.mass >= 0.99 * limit, "{best:?}");
    // The elements are as large as the turns at the sleeves, so the peak there varies
    // by half its value with the number of density steps.
    assert!(best.stress < 1.3 && best.compliance < 0.13, "{best:?}");
    let (built, id) = verify(&world, &solution);
    let domain = crate::domain::Domain::new(&world, &study).unwrap();
    domain.grid.support.unwrap().check(built.body(id)).unwrap();
}

/// A plate drilled on an inclined axis. Three shallow pads on the front
/// are clamped, a fourth pad on top carries the load.
fn three_pad_mount() -> (World, Study) {
    let (mut world, mut study) = bar();
    let x = 46.47140221402214;
    let z = 43.035056758190876;
    let blank = block(&mut world, Vec3::new(-x, -100., -z), Vec3::new(2. * x, 100., 2. * z));
    let (s, c) = pm_numerics::sin_cos(20.0f64.to_radians());
    let axis = Vec3::new(s, 0., c);
    let centre = Vec3::new(-6.679035378141561 / c, -71.3432858299667, 0.);
    let tool = bore(&mut world, centre - axis * 100., axis, Vec3::Y, 8.752767059607757, 200.);
    let drilled = world.boolean(blank, &[tool], BoolOp::Subtract).unwrap().bodies[0];
    let pads = [
        (33.89407746466324, 29.834728822110705, 5.103449657690765),
        (-34.7873328004816, 25.26920155015021, 6.403009521240366),
        (26.847285370985087, -31.303636385012453, 5.856626025574607),
    ];
    let feet = pads.map(|(x, z, r)| bore(&mut world, Vec3::new(x, 0., z), Vec3::Y, -Vec3::X, r, 4.));
    let backed = world.boolean(drilled, &feet, BoolOp::Unite).unwrap().bodies[0];
    let centre = Vec3::new(-13.731549815498155, -79.10885535658946, z);
    let radius = 6.357219839449502;
    let pin = bore(&mut world, centre, Vec3::Z, Vec3::X, radius, 10.);
    let body = world.boolean(backed, &[pin], BoolOp::Unite).unwrap().bodies[0];
    let end = |r| with_area(&world, body, TAU * r * r / 2.);
    study.source = body;
    study.material = aluminium();
    study.fixed = pads.map(|(_, _, r)| end(r)).to_vec();
    study.loads = vec![(vec![end(radius)], Action::Force(-Vec3::Z * 100.))];
    study.limits = vec![Limit::MassFraction(0.20)];
    study.resolution = Resolution::Automatic(4);
    (world, study)
}

#[test]
fn the_three_pad_mount_keeps_a_smooth_compact_web() {
    use pm_subd::{CageOp, EdgeIndex, NoGeometry, SubdivideKind, SubdivideParameters, VertexIndex};
    let (world, study) = three_pad_mount();
    let solution = study.solve(&world, None).unwrap();
    let best = solution.report.best;
    let cage = &solution.report.cage;
    assert!(
        best.mass <= best.original_mass * 0.20 && best.mass >= best.original_mass * 0.19,
        "{best:?}"
    );
    assert!(best.stress < 4.5 && best.compliance < 0.15, "{best:?}");
    check_volume_cage(&solution);
    // Fewer controls than occupied analysis cells.
    assert!(cage.vertex_count() < best.cells, "{} controls", cage.vertex_count());
    // In the free span between pads and bore, compare the limit normal
    // to the mean direction across each ring. A smooth bend has nearly
    // equal turns on both sides. A staircase reverses at each step.
    // Evaluate curvature on the same limit surface at a sampling
    // density comparable to the analysis mesh, independent of thinning.
    let mut cage = cage.as_ref().clone();
    while cage.vertex_count() * 4 < best.cells {
        let op = CageOp::Subdivide(SubdivideParameters {
            faces: cage.faces().map(|(id, _)| id).collect(),
            kind: SubdivideKind::Exact,
        });
        cage = cage.apply(&op, &NoGeometry).unwrap().cage;
    }
    let topology = cage.topology();
    let layout = cage.compact_layout().unwrap();
    let positions = cage.positions();
    let surface = layout.surface(&positions).unwrap();
    let normals: Vec<_> = (0..positions.len())
        .map(|i| layout.limit_normal(&surface, VertexIndex::from_at(i)).unwrap())
        .collect();
    let mut sum = vec![Vec3::ZERO; positions.len()];
    for i in 0..cage.edge_count() {
        let [a, b] = topology.edge_ends(EdgeIndex::from_at(i)).map(|v| v.at());
        sum[a] = sum[a] + normals[b];
        sum[b] = sum[b] + normals[a];
    }
    let mut squared = 0.0;
    let mut count = 0;
    for (i, &normal) in normals.iter().enumerate() {
        let p = layout.limit_position(VertexIndex::from_at(i), &positions);
        if (-65.0..-35.0).contains(&p.y) && p.z.abs() < 20.0 {
            let difference = normal - sum[i].normalized().unwrap();
            squared += difference.dot(difference);
            count += 1;
        }
    }
    assert!(count > 100);
    let rms = pm_numerics::sqrt(squared / count as f64);
    assert!(rms < 3.0f64.to_radians(), "normal ripple {rms}");
}

/// A through channel with two shallow fixture seats across the bottom.
fn channel_beam() -> (World, Study) {
    let (mut world, mut study) = bar();
    let half = Vec3::new(50., 156.25, 36.80811948881818);
    let blank = block(&mut world, -half, half * 2.);
    let left = -17.80145530280665;
    let right = 17.801455300329174;
    let seat = 126.82454088704088;
    let floor = -32.59268719044643;
    let channel = block(
        &mut world,
        Vec3::new(left, -half.y - 1., 0.),
        Vec3::new(right - left, 2. * (half.y + 1.), half.z + 1.),
    );
    let cut = |world: &mut World, y| {
        block(
            world,
            Vec3::new(-half.x - 1., y, -half.z - 1.),
            Vec3::new(2. * (half.x + 1.), half.y - seat + 1., floor + half.z + 1.),
        )
    };
    let tools = [channel, cut(&mut world, -half.y - 1.), cut(&mut world, seat)];
    let body = world.boolean(blank, &tools, BoolOp::Subtract).unwrap().bodies[0];
    let load = with_area(&world, body, (right - left) * 2. * half.y);
    let area = (half.y - seat) * 2. * half.x;
    study.source = body;
    study.material = aluminium();
    study.fixed = world
        .body(body)
        .faces()
        .filter(|f| (f.area().unwrap() - area).abs() < area * MEASURE_ACCURACY)
        .map(|f| f.id())
        .collect();
    assert_eq!(study.fixed.len(), 2);
    study.loads = vec![(vec![load], Action::Force(-Vec3::Z * 100.))];
    study.limits = vec![Limit::MassFraction(0.20)];
    (world, study)
}

#[test]
fn the_channel_floor_connects_both_recessed_seats() {
    use pm_face_algorithms::{Containment3, FaceIndex, prelude::*};
    let (world, mut study) = channel_beam();
    for resolution in [Resolution::Volume(60.), Resolution::Automatic(3)] {
        study.resolution = resolution;
        let solution = study.solve(&world, None).unwrap();
        let best = solution.report.best;
        assert!(
            best.mass <= best.original_mass * 0.20 && best.mass >= best.original_mass * 0.19,
            "{best:?}"
        );
        // The load plate takes a quarter of the mass on the coarse lattice.
        assert!(best.stress < 0.4 && best.compliance < 0.035, "{best:?}");
        check_volume_cage(&solution);
        let domain = crate::domain::Domain::new(&world, &study).unwrap();
        let body = solution.prepared.body(solution.body);
        let index = FaceIndex::new(body);
        for c in &domain.contacts {
            assert_ne!(body.classify(c.point, Some(&index)), Containment3::Outside, "{c:?}");
        }
        let restored = study.restore(&world, &solution.report.checkpoint).unwrap();
        assert_eq!(restored.report.cage.positions(), solution.report.cage.positions());
    }
}
