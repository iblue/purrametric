//! Surface reconstruction and equilibrium on solids with thin features.

use super::*;
use crate::design::Rules;
use crate::printing::Printing;

fn check_peak(world: &World, study: &Study, solution: &Solution, near: impl Fn(Vec3) -> bool) {
    check_stress(world, study, solution, |p, stress| {
        if stress == solution.report.best.stress {
            assert!(near(p), "unexpected peak at {p:?}");
        }
    });
}

fn return_plate() -> (World, Study) {
    let (mut world, mut study) = bar();
    let frame = Frame::new(-Vec3::X * 20., Vec3::X, Vec3::Y).unwrap();
    // Keep the small angular offset of the sketch relative to the build frame.
    let corners = vec![
        Vec3::new(-20., -100.00000000321724, -75.),
        Vec3::new(-20., 100.00000000193035, -75.),
        Vec3::new(-20., 100.00000000064345, 74.99999999999999),
        Vec3::new(-20., -100.00000000193035, 74.99999999999999),
    ];
    let source = polygon(&mut world, corners, frame, 40.);
    study.source = source;
    study.fixed = vec![planar(&world, source, -Vec3::Y)];
    study.loads = vec![(vec![planar(&world, source, Vec3::Z)], Action::Force(-Vec3::Z * 1000.))];
    study.material = aluminium();
    (world, study)
}

#[test]
fn the_mirrored_return_closes_after_mass_correction() {
    let (world, mut study) = return_plate();
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap())];
    study.resolution = Resolution::Volume(10.);
    study.limits = vec![Limit::MassFraction(0.30)];
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.mass <= 0.30 * report.best.original_mass);
    assert!(report.thickness.is_none());
    // Each mass correction cuts new curves across the chart boundaries.
    // The final trim must leave every Edge long enough for its tolerances.
    let world = &solution.prepared;
    let faces: Vec<_> = world.body(solution.body).faces().map(|f| f.id()).collect();
    assert!(world.check_faces(&faces).is_empty());
}

#[test]
fn the_printed_return_keeps_the_stress_peak_at_the_fixture() {
    let (world, mut study) = return_plate();
    study.shapes = vec![Shape::Print(Vec3::X, 20.0f64.to_radians())];
    study.resolution = Resolution::Volume(12.0);
    study.limits = vec![Limit::MassFraction(0.43)];
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.mass <= 0.43 * report.best.original_mass);
    assert!(report.best.stress < 3.3, "{:?}", report.best);
    assert!(report.best.compliance < 2.65);
    assert!(report.thickness.is_none(), "one smooth net bounds the print");
    assert!(report.control_points <= 3500, "{}", report.control_points);
    check_peak(&world, &study, &solution, |p| p.y < -98.);
}

#[test]
fn a_printed_cantilever_has_regular_sheets_a_flat_bed_and_two_exact_end_faces() {
    let (mut world, mut study) = bar();
    let b = block(&mut world, Vec3::ZERO, Vec3::new(20.0, 10.0, 10.0));
    study.source = b;
    study.loads = vec![(vec![planar(&world, b, Vec3::X)], Action::Force(-Vec3::Z * 100.0))];
    study.fixed = vec![planar(&world, b, -Vec3::X)];
    study.material = aluminium();
    study.limits = vec![Limit::MassFraction(0.60)];
    let angle = 10.0f64.to_radians();
    study.shapes = vec![Shape::Print(Vec3::Z, angle)];
    study.resolution = Resolution::Automatic(3);
    let answer = study.start(&world).unwrap().finish().unwrap();
    let report = &answer.report;
    assert!(report.mass <= 0.60 * report.best.original_mass);
    assert!(report.mass > 0.599 * report.best.original_mass, "{}", report.mass);
    // Check peak utilization as well as stiffness. Under this load even
    // the thin section at a brace stays far below one tenth of strength.
    assert!(report.best.stress < 0.07 * study.material.strength, "{:?}", report.best);
    assert!(report.best.compliance < 0.89, "{}", report.best.compliance);
    let cage = report.thickness.as_ref().unwrap_or(&report.cage);
    let topology = cage.topology();
    let irregular = cage
        .vertices()
        .filter(|(id, _)| topology.valence(topology.vertex_index(*id).unwrap()) != 4)
        .count();
    // Extraordinary points belong at the turns of the perimeter and openings.
    // The roof is one regular sheet even where the height changes every cell.
    assert!(irregular * 10 < cage.vertex_count(), "{irregular} irregular vertices");
    let (part, id) = verify(&world, &answer);
    let body = part.body(id);
    assert!(body.faces().count() < cage.face_count());
    // Bending peaks at the fixed end or on the top fibre between it and the middle of the span.
    check_peak(&world, &study, &answer, |p| p.x < 0.6 || (p.z > 9.0 && p.x < 12.0));
    Printing::new(Frame::WORLD, 0.0, 1.0, angle).check(body).unwrap();
    for axis in [Vec3::X, -Vec3::X] {
        let end = part.face(planar(&part, id, axis));
        assert!((end.area().unwrap() - 100.0).abs() < 1e-8);
    }
}

#[test]
fn a_bending_section_crossing_the_response_limit_is_sized_on_the_finished_body() {
    let (mut world, mut study) = bar();
    let source = block(&mut world, Vec3::ZERO, Vec3::new(20., 10., 5.));
    let fixed = planar(&world, source, -Vec3::X);
    let loaded = planar(&world, source, Vec3::X);
    study.source = source;
    study.material.strength = 30.;
    study.fixed = vec![fixed];
    study.retain = vec![Region::Faces(vec![fixed], 1.)];
    study.shapes = vec![Shape::Extrude(Vec3::Z)];
    study.limits = vec![
        Limit::MassFraction(0.7),
        Limit::StrengthFraction(1.0),
        Limit::Displacement(25.4),
    ];
    for force in [5., 10.] {
        study.loads = vec![(vec![loaded], Action::Force(Vec3::Y * force))];
        let result = study.solve(&world, None).unwrap();
        let best = result.report.best;
        assert!(best.mass <= 0.7 * best.original_mass && best.stress <= 30. && best.displacement <= 25.4);
        assert!(best.done);
        assert_eq!(
            study.restore(&world, &result.report.checkpoint).unwrap().report.best,
            best
        );
    }
}

fn verify_free_skin(world: &World, study: &Study, result: &Solution) -> (World, BodyId) {
    use pm_face_algorithms::FaceAlgorithmsFaceRef;
    check_volume_cage(result);
    let (part, id) = verify(world, result);
    let original = world.body(study.source);
    let body = part.body(id);
    assert!(
        body.faces()
            .all(|face| matches!(face.surface(), Surface::Plane(_) | Surface::Subd(_)))
    );
    // A load plate may show beside the net, with its inner side parallel to the Face or a
    // side through one of the Edges.
    let grid = Domain::new(world, study).unwrap().grid;
    let plates: Vec<_> = study
        .plates(world, &grid)
        .into_iter()
        .filter_map(|region| match region {
            Region::Faces(faces, depth) => Some((faces[0], depth)),
            Region::Body(_) => None,
        })
        .collect();
    let backs_a_load = |plane: &pm_geometry::Plane| {
        plates.iter().any(|&(face, depth)| {
            let Surface::Plane(loaded) = world.face(face).surface() else {
                return false;
            };
            let gap = loaded.frame().local(plane.frame().origin()).z.abs();
            let inner = loaded.frame().z().cross(plane.frame().z()).length() < 1e-9 && (gap - depth).abs() < 1e-6;
            let side = world.face(face).edges().any(|edge| {
                edge.vertices().count() == 2 && edge.vertices().all(|v| plane.frame().local(v.point()).z.abs() < 1e-6)
            });
            inner || side
        })
    };
    for edge in body.edges().filter(|e| !e.is_smooth()) {
        assert!(
            edge.faces().any(|f| match f.surface() {
                Surface::Plane(plane) =>
                    original.faces().any(|stock| f.shares_surface(stock).unwrap()) || backs_a_load(plane),
                _ => false,
            }),
            "{:?} between {:?}",
            edge.id(),
            edge.faces().map(|f| f.surface()).collect::<Vec<_>>()
        );
    }
    (part, id)
}

#[test]
fn a_free_cantilever_bounds_one_shell_within_the_measured_mass() {
    let (mut world, mut study) = bar();
    let source = block(&mut world, Vec3::ZERO, Vec3::new(20., 10., 10.));
    study.source = source;
    study.material = aluminium();
    study.fixed = vec![planar(&world, source, -Vec3::X)];
    study.loads = vec![(vec![planar(&world, source, Vec3::X)], Action::Force(-Vec3::Z * 100.))];
    study.limits = vec![Limit::MassFraction(0.60)];
    study.resolution = Resolution::Automatic(1);
    let result = study.solve(&world, None).unwrap();
    let best = result.report.best;
    assert!(best.mass <= best.original_mass * 0.60);
    assert!(best.mass > best.original_mass * 0.59);
    let (part, id) = verify_free_skin(&world, &study, &result);
    let cage = &result.report.cage;
    let body = part.body(id);
    let regions: Vec<_> = body.model_faces().collect();
    let skin: Vec<_> = regions
        .iter()
        .filter(|region| region.name().subd_seed().is_some())
        .collect();
    // Stock intersections can split the native charts into several
    // regions. They must still bound one connected Shell.
    assert_eq!(body.shells().count(), 1);
    assert!(!skin.is_empty());
    assert!(skin.iter().all(|region| region.charts().count() > 0));
    let restored = study.restore(&world, &result.report.checkpoint).unwrap();
    assert_eq!(restored.report.best, best);
    assert_eq!(restored.report.cage.positions(), cage.positions());
    let rebuilt = study.evaluate_cages(&world, cage.clone(), None).unwrap();
    assert_eq!(rebuilt.report.mass, best.mass);
    assert_eq!(rebuilt.report.best.stress, best.stress);
}

#[test]
fn the_volume_fit_keeps_resolved_slots_between_paired_intervals() {
    use pm_face_algorithms::{Containment3, prelude::*};

    let (world, mut study) = bar();
    study.resolution = Resolution::Volume(0.125);
    let mut domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
    let grid = &domain.grid;
    assert_eq!(grid.n, [24, 8, 8]);
    let masks = crate::masks::Masks::new(&world, &study, grid).unwrap();
    // In the first two cases both pairs meeting the slot contain
    // material. The third slot occupies a whole pair.
    for slot in [2..3, 2..4, 3..5] {
        let material: Vec<_> = (0..grid.count())
            .map(|i| {
                let [x, y, _] = grid.coordinates(i);
                !(4..20).contains(&x) || !slot.contains(&y)
            })
            .collect();
        let design = rules.restore(grid, &initial, &material).unwrap();
        let solid = domain
            .contour(&design, &rules, &masks, None, crate::surface::ContactFit::Field)
            .unwrap();
        let cage = &solid.cage;
        assert_eq!(cage.vertex_count() + cage.face_count(), cage.edge_count());
        // Opening the slot should refine its normal intervals only. The
        // paired exterior and slot need fewer quads than the fine box alone.
        let [x, y, z] = grid.n;
        assert!(cage.face_count() < 2 * (x * y + x * z + y * z), "{}", cage.face_count());
        let y = (grid.at(1, slot.start) + grid.at(1, slot.end)) * 0.5;
        let gap = grid
            .frame
            .global(Vec3::new((grid.at(0, 0) + grid.at(0, grid.n[0])) * 0.5, y, 0.0));
        assert!(matches!(
            solid.prepared.body(solid.body).classify(gap, None),
            Containment3::Outside
        ));
    }
}

#[test]
fn one_cell_struts_and_slots_keep_their_separation_in_the_general_net() {
    let (world, study) = bar();
    let mut domain = Domain::new(&world, &study).unwrap();
    let [nx, ny, nz] = domain.grid.n;
    assert_eq!([nx, ny, nz], [12, 4, 4]);
    // Four parallel square struts connect solid end plates. No axis can
    // represent the whole design by a single interval at each column.
    for (i, present) in domain.inside.iter_mut().enumerate() {
        let [x, y, z] = domain.grid.coordinates(i);
        *present = x == 0 || x + 1 == nx || ((y == 0 || y + 1 == ny) && (z == 0 || z + 1 == nz));
    }
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (_, design) = Rules::new(&mut domain, &system).unwrap();
    let (boundary, complex) = domain.skin(&design).unwrap();
    let cage = &boundary.cage;
    assert_eq!(complex.components().len(), 1);
    assert_eq!(cage.vertex_count() + cage.face_count() + 4, cage.edge_count());
    let mut middle = 0;
    for (_, vertex) in cage.vertices() {
        let p = vertex.position();
        if (p.x - 6.0).abs() < 0.5 {
            middle += 1;
            for d in [p.y.abs(), p.z.abs()] {
                assert!((d - 1.0).abs() < 0.25 || (d - 2.0).abs() < 0.25, "{p:?}");
            }
        }
    }
    assert_eq!(middle, 16);
}

#[test]
fn a_native_edit_recomputes_structural_fields_and_does_not_inherit_the_search() {
    let (world, mut study) = bar();
    let original = study.start(&world).unwrap().finish().unwrap();
    let cage = original.report.cage;
    study.loads[0].1 = Action::Normal(32.0);
    let response = study.evaluate_cages(&world, cage.clone(), None).unwrap();
    let report = &response.report;
    assert!(report.checkpoint.is_empty());
    assert_eq!(report.history, [report.best]);
    assert!(report.best.done);
    assert!((report.best.compliance / original.report.best.compliance - 4.0).abs() < 1e-6);
    assert!((report.fields.at(Vec3::X * 6.0).stress - 2.0).abs() < 1e-5);
    assert_eq!(report.mass, original.report.mass);
    verify(&world, &response);
    let empty = std::sync::Arc::new(pm_subd::Cage::new());
    assert!(matches!(
        study.evaluate_cages(&world, empty.clone(), None),
        Err(Failure::Surface)
    ));
    assert!(matches!(
        study.evaluate_cages(&world, cage, Some(empty)),
        Err(Failure::Surface)
    ));
}

/// A through opening and a second set of parallel slots in a plate.
fn slotted_plate(cut: impl Fn(f64) -> bool) -> (World, Domain, crate::design::Design) {
    let (mut world, mut study) = bar();
    let source = block(&mut world, Vec3::new(-6.0, -20.0, -15.0), Vec3::new(12.0, 40.0, 30.0));
    study.source = source;
    study.fixed = vec![planar(&world, source, -Vec3::Y)];
    study.loads = vec![(vec![planar(&world, source, Vec3::Z)], Action::Force(-Vec3::Z * 100.0))];
    study.resolution = Resolution::Volume(1.0);
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap())];
    let mut domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
    let material: Vec<_> = domain
        .centers
        .iter()
        .map(|p| {
            let hole = (p.y + 8.0).abs() < 5.0 && p.z.abs() < 6.0;
            let slot = p.y > 6.0 && p.z.abs() < 9.0 && cut(p.x.abs());
            // An isolated recess in the last row is surrounded on all three
            // inside edges. Only one column has an internal gap here.
            let notch = p.z < -14.0 && (p.y + 9.5).abs() < 0.5 && p.x.abs() < 2.0;
            !(hole || slot || notch)
        })
        .collect();
    let mut design = rules.restore(&domain.grid, &initial, &material).unwrap();
    design
        .set_level(&rules, |g| Some(if material[g.cells[0]] { 1.0 } else { 0.0 }))
        .unwrap();
    (world, domain, design)
}

#[test]
fn an_isolated_exterior_recess_keeps_one_pair_of_sheets() {
    let (mut world, domain, design) = slotted_plate(|x| x > 3.0);
    let (id, _, tool) = domain.trimmed(&design, &mut world, None).unwrap();
    let net = tool.compact_layout().unwrap().surface(&tool.positions()).unwrap();
    assert_eq!(net.components().len(), 1);
    let body = world.body(id);
    assert!(body.faces().count() < 20);
    assert_eq!(body.edges().filter(|e| e.is_ring()).count(), 2);
    for (axis, area) in [(-Vec3::Y, 360.0), (Vec3::Z, 480.0)] {
        let face = world.face(planar(&world, id, axis));
        assert!((face.area().unwrap() - area).abs() < 1e-8);
    }
}

#[test]
fn three_separate_runs_retain_the_central_web_and_both_openings() {
    let (mut world, domain, design) = slotted_plate(|x| (1.0..4.0).contains(&x));
    let (id, _, tool) = domain.trimmed(&design, &mut world, None).unwrap();
    let net = tool.compact_layout().unwrap().surface(&tool.positions()).unwrap();
    assert_eq!(net.components().len(), 4);
    let end = world.face(planar(&world, id, Vec3::Y));
    assert_eq!(end.loops().count(), 3);
}

#[test]
fn paired_sheets_rebuild_from_editable_cages_and_the_rim_accepts_a_fillet() {
    use pm_geometry::{BlendSection, Law};
    use pm_operations::{BlendChainSpec, BlendOptions, SectionCourses};
    let (world, domain, design) = slotted_plate(|x| x < 3.0);
    let mut w = world.clone();
    let (id, profile, tool) = domain.trimmed(&design, &mut w, None).unwrap();
    let net = tool.compact_layout().unwrap().surface(&tool.positions()).unwrap();
    assert_eq!(net.components().len(), 2);
    let body = w.body(id);
    assert!(body.faces().count() < 20);
    assert!(body.vertices().all(|v| v.edges().count() == 3));
    let mut rebuilt = world.clone();
    let result = domain.edited(&mut rebuilt, &profile, Some(&tool)).unwrap();
    let solid = rebuilt.body(result);
    for axis in [Vec3::X, -Vec3::X, -Vec3::Y, Vec3::Z] {
        let expected = world.face(planar(&world, domain.source, axis)).name();
        assert_eq!(w.face(planar(&w, id, axis)).name(), expected);
        assert_eq!(rebuilt.face(planar(&rebuilt, result, axis)).name(), expected);
    }
    let volume = body.measure().unwrap().mass.unwrap().volume;
    let rebuilt_volume = solid.measure().unwrap().mass.unwrap().volume;
    assert!((volume - rebuilt_volume).abs() < 1e-8);
    let rings: Vec<_> = solid.edges().filter(|e| e.is_ring()).map(|e| e.id()).collect();
    assert_eq!(rings.len(), 2);
    let chain = BlendChainSpec {
        edges: vec![rings[0]],
        section: std::sync::Arc::new(BlendSection::circular(Law::Constant(1.0))),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    };
    let blend = rebuilt
        .blend(result, &[chain], BlendOptions::default(), |_, _| Some(name(999)))
        .unwrap();
    assert_eq!(blend.faces.len(), 1);
    assert!(rebuilt.deep_check(Some(result)).iter().all(|e| matches!(
        e,
        pm_analysis::DeepCheckError::Topology(pm_topology::CheckError::Unnamed { .. })
    )));
    // Widen the gap in the edited tool without moving its outer planes.
    let mut edit = pm_subd::CageBuilder::new(&tool);
    for (i, vertex) in tool.vertices() {
        let mut p = vertex.position();
        if (1.0..5.0).contains(&p.x.abs()) {
            p.x *= 1.1;
            edit.set_position(i, p);
        }
    }
    let mut changed = world.clone();
    let thinner = domain
        .edited(&mut changed, &profile, Some(&edit.finish().cage))
        .unwrap();
    assert!(changed.body(thinner).measure().unwrap().mass.unwrap().volume < volume);
    let mut invalid = world.clone();
    assert!(
        domain
            .edited(&mut invalid, &profile, Some(&pm_subd::Cage::new()))
            .is_err()
    );
}

/// The two side walls of a through slot approach one another at the
/// centre of a reflected bar. The stock at both ends remains connected.
fn fork(normal: Vec3, paired: bool) -> (World, Domain, crate::design::Design) {
    let (world, mut study) = bar();
    study.resolution = Resolution::Volume(0.25 * 0.25 * 0.25);
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, normal, Vec3::X).unwrap())];
    let mut domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
    let material: Vec<_> = domain
        .centers
        .iter()
        .map(|&p| {
            let lateral = p.dot(normal.cross(Vec3::X)).abs();
            let depth = p.dot(normal).abs();
            let x = (p.x - 6.0).abs();
            let span = if paired {
                (1.0..4.0).contains(&x)
            } else {
                x < 3.0 + lateral * 0.5
            };
            !span || depth >= 0.75 + lateral * 0.25
        })
        .collect();
    let mut design = rules.restore(&domain.grid, &initial, &material).unwrap();
    design
        .set_level(&rules, |g| Some(if material[g.cells[0]] { 1.0 } else { 0.0 }))
        .unwrap();
    (world, domain, design)
}

#[test]
fn the_turn_around_a_mirrored_slot_is_one_smooth_wall_between_two_real_rims() {
    use pm_face_algorithms::{Containment3, prelude::*};
    for normal in [Vec3::Y, Vec3::Z] {
        let (world, domain, design) = fork(normal, false);
        let mut built = world.clone();
        let (id, profile, tool) = domain.trimmed(&design, &mut built, None).unwrap();
        let net = tool.compact_layout().unwrap().surface(&tool.positions()).unwrap();
        assert_eq!(net.components().len(), 2);
        let cuts = net
            .components()
            .iter()
            .filter(|c| net.faces()[c.faces.start].reversed)
            .count();
        assert_eq!(cuts, 1);
        let mut edited = world.clone();
        let again = domain.edited(&mut edited, &profile, Some(&tool)).unwrap();
        for body in [built.body(id), edited.body(again)] {
            // Six planar stock Faces and a single periodic slot Face.
            assert_eq!(body.faces().count(), 7);
            assert_eq!(body.edges().filter(|e| e.is_ring()).count(), 2);
            assert_eq!(body.vertices().count(), 8);
            for x in [2.0, 10.0] {
                assert!(matches!(body.classify(Vec3::X * x, None), Containment3::Inside));
            }
            assert!(matches!(body.classify(Vec3::X * 6.0, None), Containment3::Outside));
            for sign in [-1.0, 1.0] {
                let p = Vec3::X * 6.0 + normal * (sign * 1.5);
                assert!(matches!(body.classify(p, None), Containment3::Inside));
            }
        }
        let volume = built.body(id).measure().unwrap().mass.unwrap().volume;
        let rebuilt = edited.body(again).measure().unwrap().mass.unwrap().volume;
        assert!((volume - rebuilt).abs() < 1e-8);
    }
}

#[test]
fn a_second_resolved_slot_is_kept_open_across_the_web() {
    use pm_face_algorithms::{Containment3, prelude::*};
    let (mut world, domain, design) = fork(Vec3::Z, true);
    let (id, _, _) = domain.trimmed(&design, &mut world, None).unwrap();
    let body = world.body(id);
    for x in [3.0, 9.0] {
        assert!(matches!(body.classify(Vec3::X * x, None), Containment3::Outside));
    }
    assert!(matches!(body.classify(Vec3::X * 6.0, None), Containment3::Inside));
}

#[test]
fn the_printed_plate_connects_each_layer_to_the_loaded_flange() {
    let (mut world, mut study) = bar();
    let half = Vec3::new(106.66512915129152, 10.0, 75.78413424896578);
    let source = block(&mut world, -half, half * 2.0);
    let fixed = planar(&world, source, -Vec3::X);
    let loaded = planar(&world, source, Vec3::Z);
    study.source = source;
    study.fixed = vec![fixed];
    study.loads = vec![(vec![loaded], Action::Force(-Vec3::Z * 100.0))];
    study.retain = vec![Region::Faces(vec![fixed, loaded], 3.0)];
    study.shapes = vec![Shape::Print(Vec3::X, 10.0f64.to_radians())];
    study.resolution = Resolution::Volume(6.0);
    study.limits = vec![Limit::MassFraction(0.10)];
    study.material = aluminium();
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.mass <= report.best.original_mass * 0.10);
    assert!(report.mass > report.best.original_mass * 0.095);
    // Compare the stiffness of the finished rib to the last sharp trial.
    // The projected limit must still carry the load out to the free end.
    assert!(report.best.compliance < 1.0, "{:?}", report.best);
    assert!(report.best.stress < 0.1 * study.material.strength, "{:?}", report.best);
    assert!(report.best.compliance < 1.25 * report.history[report.history.len() - 2].compliance);
    let (built, id) = verify(&world, &solution);
    let body = built.body(id);
    assert!(body.faces().count() < 12);
    use pm_face_algorithms::{Containment3, prelude::*};
    // A rib can run along the middle or the sides of the flange.
    // Probe the entire width for detached stripes and a deep section.
    let mut deep = false;
    let index = pm_face_algorithms::FaceIndex::new(body);
    for y in -9..=9 {
        let mut in_rib = false;
        for z in -74..=74 {
            let at = Vec3::new(0.0, f64::from(y), f64::from(z));
            let inside = !matches!(body.classify(at, Some(&index)), Containment3::Outside);
            assert!(!in_rib || inside, "free stripe at {at:?}");
            deep |= inside && z <= 40;
            in_rib = inside;
        }
        assert!(in_rib, "missing flange at {y}");
    }
    assert!(deep, "missing full-depth rib");
}

/// The bent stock profile in the YZ plane, in millimetres.
const ARM: [(f64, f64); 7] = [
    (49.00830258302583, -3.7822864152408617),
    (-9.801660516605166, 69.32656967332002),
    (-122.57841328413285, 67.48155122313553),
    (-122.57841328413285, 114.76014900911339),
    (11.89790975689509, 116.96017065395638),
    (101.59132841328415, 35.42435565117981),
    (101.59132841328415, -8.85608715324824),
];

fn bent_arm(offset: f64) -> (World, Study) {
    let (mut world, mut study) = bar();
    let corners = ARM.into_iter().rev().map(|(y, z)| Vec3::new(offset, y, z)).collect();
    let source = polygon(
        &mut world,
        corners,
        Frame::new(Vec3::X * offset, Vec3::X, Vec3::Y).unwrap(),
        30.0,
    );
    study.source = source;
    study.fixed = vec![planar(&world, source, Vec3::Y)];
    study.loads = vec![(vec![planar(&world, source, -Vec3::Y)], Action::Force(-Vec3::Z * 100.0))];
    study.limits = vec![Limit::MassFraction(0.30)];
    study.material = aluminium();
    (world, study)
}

#[test]
fn an_extrusion_across_a_bent_arm_converges_with_a_thin_web() {
    let (world, mut study) = bent_arm(0.);
    study.shapes = vec![Shape::Extrude(Vec3::Z)];
    study.resolution = Resolution::Automatic(4);
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.mass <= report.best.original_mass * 0.30);
    assert!(report.mass > report.best.original_mass * 0.28);
    let (built, id) = verify(&world, &solution);
    assert!(built.body(id).faces().count() < 24);
}

#[test]
fn mirrored_thick_offsets_restore_the_support_and_the_stepped_holes() {
    let (world, mut study) = drilled_bracket();
    let mut keep = Vec::new();
    for region in &study.retain {
        if let Region::Faces(faces, _) = region {
            keep.extend_from_slice(faces);
        }
    }
    study.retain = vec![Region::Faces(keep, 10.0)];
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap())];
    study.resolution = Resolution::Automatic(4);
    study.limits = vec![Limit::MassFraction(0.60)];
    let result = study.solve(&world, None).unwrap();
    let (part, id) = verify(&world, &result);
    assert!(result.report.mass <= result.report.best.original_mass * 0.60);
    check_volume_cage(&result);
    assert!(part.body(id).model_faces().count() < 100);
}

#[test]
fn periodic_web_keeps_both_complete_annular_contacts() {
    let (mut world, mut study) = bar();
    let outer = 95.44092833501223;
    let inner = 22.57747219783232;
    study.source = washer(&mut world, outer, inner, 50.0);
    let cylinder = |r: f64| {
        world
            .body(study.source)
            .faces()
            .find(|f| matches!(f.surface(),Surface::Cylinder(c) if (c.radius()-r).abs()<1e-8))
            .unwrap()
            .id()
    };
    let walls = [cylinder(inner), cylinder(outer)];
    study.fixed = vec![walls[0]];
    study.loads = vec![
        (vec![walls[1]], Action::Torque(Vec3::Z * 100000.)),
        (vec![walls[1]], Action::Pressure(1.0)),
    ];
    study.shapes.clear();
    study.retain = vec![Region::Faces(walls.to_vec(), 4.0)];
    study.resolution = Resolution::Automatic(4);
    study.material = aluminium();
    study.limits = vec![Limit::MassFraction(0.30)];
    let solution = study.start(&world).unwrap().finish().unwrap();
    let (w, id) = verify(&world, &solution);
    let b = w.body(id);
    assert!(b.faces().count() < 32);
    assert_eq!(
        b.faces()
            .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .count(),
        2
    );
    assert!(solution.report.cage.vertices().count() < 400);
    assert!(solution.report.thickness.as_ref().unwrap().vertices().count() < 6000);
    assert!(
        solution.report.best.stress < 0.1 * study.material.strength,
        "{:?}",
        solution.report.best
    );
    assert!(solution.report.best.displacement < 0.014);
    assert!(solution.report.best.mass <= solution.report.best.original_mass * 0.3);
}

#[test]
fn the_mirrored_arm_has_one_smooth_web_and_an_unbroken_stock_rim() {
    use pm_face_algorithms::{Containment, FaceAlgorithmsFaceRef};

    let (world, mut study) = bent_arm(-15.);
    study.shapes = vec![Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap())];
    study.resolution = Resolution::Volume(10.);
    let solution = study.solve(&world, None).unwrap();
    let best = solution.report.best;
    assert!(best.mass <= best.original_mass * 0.30);
    // Retain at least a third of the original bending stiffness
    // with three tenths of the stock. Check the peak independently.
    assert!(best.stress < 0.04 * study.material.strength, "{best:?}");
    assert!(
        best.compliance < 3.0 * solution.report.history[0].compliance,
        "{best:?}"
    );
    let (built, id) = verify_free_skin(&world, &study, &solution);

    // Follow the sloping stock plane through both sampled transitions.
    // The same trimmed Face must span the middle third of the width throughout the strip.
    let (start, end) = (ARM[4], ARM[5]);
    let slope = (end.1 - start.1) / (end.0 - start.0);
    let covers = |face: pm_topology::FaceRef<'_>| {
        let Surface::Plane(plane) = face.surface() else {
            return false;
        };
        (70..=83).all(|y| {
            let y = f64::from(y);
            let z = start.1 + (y - start.0) * slope;
            [-5.0, 0.0, 5.0].into_iter().all(|x| {
                let p = plane.frame().local(Vec3::new(x, y, z));
                p.z.abs() < pm_numerics::LINEAR_RESOLUTION && matches!(face.classify(p.xy()), Containment::Inside)
            })
        })
    };
    assert!(built.body(id).faces().any(covers));
}
